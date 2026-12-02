"""路由编排（port of osr route.cc 的 astar 单目的地路径 + 路径重建）。

Router 持有图/索引/出边表/搜索缓冲（服务级只读共享）；
profile.fast_search 决定走数组化快路径（bike、关掉头检测的 car）
或字典路径（foot、开掉头检测的 car）。

路径段：起/终点虚拟段（way=None）+ way 上的路由段。
"""

import threading
from dataclasses import dataclass
from array import array

from py_osr.graph import RoutingGraph
from py_osr.matching import NodeCandidate, WayCandidate, match
from py_osr.profiles import Cost, Label, RoutingProfile
from py_osr.search import (
    INF_COST,
    DictResult,
    EdgeTable,
    FastResult,
    PredEntry,
    ProfileEdges,
    SearchBuffers,
    build_edge_table,
    build_profile_edges,
    dest_geometry,
    flat_key,
    make_heuristic,
    run_astar_dict,
    run_astar_fast,
)
from py_osr.spatial import PointIndex
from py_osr.types import Direction, GeoPos, Level, Mode, flip, haversine_m

MAX_MATCH_SQUARED_RATIO = 9.0
BOTTOM_K_DEFINITELY_CONSIDERED = 5
"""与 C++ 一致的匹配剪枝常量。"""


@dataclass(frozen=True)
class RouteLocation:
    """路由请求位置。"""

    pos: GeoPos
    level: Level = Level(0)


@dataclass(frozen=True)
class Segment:
    """路径段。"""

    polyline: tuple[GeoPos, ...]
    from_level: Level
    to_level: Level
    way: int | None
    """None = 起/终点虚拟段。"""
    cost: int
    duration: int
    dist: int
    mode: Mode


@dataclass(frozen=True)
class RoutePath:
    """完整路径。"""

    cost: int
    duration: int
    dist: float
    segments: tuple[Segment, ...]


class Router:
    """路由服务对象：图 + 空间索引 + 出边表 + 搜索缓冲。"""

    def __init__(self, graph: RoutingGraph, index: PointIndex) -> None:
        """构建派生索引（出边表、节点坐标 array 副本、搜索缓冲）。"""
        self.graph = graph
        self.index = index
        self.edge_table: EdgeTable = build_edge_table(graph)
        self._node_lat = array("f", graph.node_lat.tolist())
        self._node_lng = array("f", graph.node_lng.tolist())
        self._pedges: dict[str, ProfileEdges] = {}
        self._buffers = SearchBuffers.create(graph.n_nodes)
        self._search_lock = threading.Lock()
        """快路径缓冲的复用锁（GIL 下本就串行，锁仅防数据竞争）。"""

    def _profile_edges(self, profile: RoutingProfile) -> ProfileEdges:
        """bike / car(no-uturn) 的边成本缓存。"""
        key = type(profile).__name__
        cached = self._pedges.get(key)
        if cached is None:
            cached = build_profile_edges(self.graph, self.edge_table, profile)
            self._pedges[key] = cached
        return cached

    def route(
        self,
        profile: RoutingProfile,
        origin: RouteLocation,
        dest: RouteLocation,
        max_cost: int = 3600,
        direction: Direction = Direction.FORWARD,
        max_match_distance: float = 100.0,
    ) -> RoutePath | None:
        """单起终点路由；None = 不可达。"""
        direct = _try_direct(origin, dest, profile.mode)
        if direct is not None:
            return direct

        g = self.graph
        from_match = match(
            g, self.index, profile, origin.pos, origin.level, False, direction, max_match_distance
        )
        if not from_match:
            return None
        to_match = match(
            g, self.index, profile, dest.pos, dest.level, True, direction, max_match_distance
        )
        if not to_match:
            return None

        beeline = haversine_m(origin.pos, dest.pos)
        limit_sq = beeline**2 / MAX_MATCH_SQUARED_RATIO
        ub_short = profile.upper_bound(min(beeline, 1000.0))
        ub_long = profile.upper_bound(10000.0)

        # 目标集合（所有终点候选标签，一次收集）
        dest_labels: list[Label] = []
        for dest_wc in to_match:
            for nc in (dest_wc.left, dest_wc.right):
                if nc.valid():
                    dest_labels.extend(profile.resolve_all_nodes(g, nc.node, dest.level))

        if profile.fast_search:
            return self._route_fast(
                profile, origin, dest, from_match, to_match, dest_labels,
                max_cost, direction, limit_sq, ub_short, ub_long,
            )
        return self._route_dict(
            profile, origin, dest, from_match, to_match, dest_labels,
            max_cost, direction, limit_sq, ub_short, ub_long,
        )

    # ---------------------------------------------------------------- 快路径

    def _route_fast(
        self,
        profile: RoutingProfile,
        origin: RouteLocation,
        dest: RouteLocation,
        from_match: list[WayCandidate],
        to_match: list[WayCandidate],
        dest_labels: list[Label],
        max_cost: int,
        direction: Direction,
        limit_sq: float,
        ub_short: float,
        ub_long: float,
    ) -> RoutePath | None:
        """数组化 A*（节点键）。"""
        g = self.graph
        goals = {label.node for label in dest_labels}
        centroid, radius = dest_geometry(g.node_lat, g.node_lng, sorted(goals))
        h = make_heuristic(
            self._node_lat, self._node_lng, centroid, radius, profile.lower_bound(1.0)
        )
        pedges = self._profile_edges(profile)

        should_continue = True
        for i, start in enumerate(from_match):
            if not should_continue and _component_seen(g, from_match, i):
                continue
            starts = _fast_starts(g, profile, start, origin, direction, max_cost)
            if not starts:
                continue
            with self._search_lock:
                result = run_astar_fast(
                    self.edge_table, pedges, self._buffers, starts, goals,
                    max_cost, direction, h, ub_short, ub_long,
                )
                should_continue = result.cutoff_hit and should_continue
                best = _best_candidate_fast(
                    g, profile, result, dest.level, to_match, max_cost, direction, start, limit_sq
                )
                if best is not None:
                    path = self._reconstruct_fast(
                        profile, result, origin, dest, start, best, direction
                    )
                    self._buffers.reset()
                    return path
                self._buffers.reset()
        return None

    def _reconstruct_fast(
        self,
        profile: RoutingProfile,
        result: FastResult,
        origin: RouteLocation,
        dest: RouteLocation,
        start: WayCandidate,
        best: tuple[NodeCandidate, int, int],
        direction: Direction,
    ) -> RoutePath:
        """快路径重建：pred 链上的边从出边表解析。"""
        g = self.graph
        table = self.edge_table
        dest_nc, node, total = best
        mode = profile.mode

        segments: list[Segment] = [_virtual_segment(dest_nc, mode)]
        cost = result.cost
        pred = result.pred
        pred_src = result.pred_src
        n = node
        while True:
            e = int(pred[n])
            if e < 0:
                break
            pred_n = int(pred_src[n])
            entry = table.entry[e]
            way = int(g.node_ways_data[entry])
            from_pos = int(g.node_in_way_data[entry])
            to_pos = from_pos + (1 if table.base[e] else -1)
            seg_cost = int(cost[n]) - int(cost[pred_n])
            dist = g.way_node_dist(way, min(from_pos, to_pos))
            duration = profile.way_duration(g, way, dist)
            segments.append(
                _way_segment(g, way, from_pos, to_pos, Cost(seg_cost, duration), dist, mode)
            )
            n = pred_n

        start_nc = start.left if start.left.node == n else start.right
        segments.append(_virtual_segment(start_nc, mode))
        if direction is Direction.FORWARD:
            segments.reverse()
        return RoutePath(
            cost=total,
            duration=sum(s.duration for s in segments),
            dist=float(sum(s.dist for s in segments)),
            segments=tuple(segments),
        )

    # ---------------------------------------------------------------- 字典路径

    def _route_dict(
        self,
        profile: RoutingProfile,
        origin: RouteLocation,
        dest: RouteLocation,
        from_match: list[WayCandidate],
        to_match: list[WayCandidate],
        dest_labels: list[Label],
        max_cost: int,
        direction: Direction,
        limit_sq: float,
        ub_short: float,
        ub_long: float,
    ) -> RoutePath | None:
        """字典 A*（foot / 带掉头检测的 car）。"""
        g = self.graph
        goals = {flat_key(l.node, l.state) for l in dest_labels}
        goal_nodes = sorted({l.node for l in dest_labels})
        centroid, radius = dest_geometry(g.node_lat, g.node_lng, goal_nodes)
        h = make_heuristic(
            self._node_lat, self._node_lng, centroid, radius, profile.lower_bound(1.0)
        )

        should_continue = True
        for i, start in enumerate(from_match):
            if not should_continue and _component_seen(g, from_match, i):
                continue
            starts = _start_labels(g, profile, start, origin, direction, max_cost)
            if not starts:
                continue
            result = run_astar_dict(
                g, profile, starts, goals, max_cost, direction, h, ub_short, ub_long
            )
            should_continue = result.cutoff_hit and should_continue
            best = _best_candidate(
                g, profile, result, dest.level, to_match, max_cost, direction, start, limit_sq
            )
            if best is not None:
                return _reconstruct(g, profile, result, origin, dest, start, best, direction)
        return None


# ---------------------------------------------------------------- 共享子过程


def _try_direct(origin: RouteLocation, dest: RouteLocation, mode: Mode) -> RoutePath | None:
    """起终点极近（< 8 米）时直接连接（对应 C++ try_direct）。"""
    dist = haversine_m(origin.pos, dest.pos)
    if dist >= 8.0:
        return None
    seg = Segment(
        polyline=(origin.pos, dest.pos),
        from_level=origin.level,
        to_level=dest.level,
        way=None,
        cost=60,
        duration=60,
        dist=int(dist),
        mode=mode,
    )
    return RoutePath(cost=60, duration=60, dist=dist, segments=(seg,))


def _start_labels(
    g: RoutingGraph,
    profile: RoutingProfile,
    start: WayCandidate,
    origin: RouteLocation,
    direction: Direction,
    max_cost: int,
) -> list[Label]:
    """起始标签：左右节点候选上的进入成本。"""
    labels: list[Label] = []
    for nc in (start.left, start.right):
        if not nc.valid() or nc.cost >= max_cost:
            continue
        wc = profile.way_cost(
            g, start.way, int(round(nc.dist_to_node)), flip(direction, nc.way_dir)
        )
        if wc is None or wc.cost >= max_cost:
            continue
        for label in profile.resolve_start_nodes(g, start.way, nc.node, origin.level):
            labels.append(Label(label.node, label.state, wc.cost))
    return labels


def _fast_starts(
    g: RoutingGraph,
    profile: RoutingProfile,
    start: WayCandidate,
    origin: RouteLocation,
    direction: Direction,
    max_cost: int,
) -> dict[int, int]:
    """快路径起始（node -> cost，取左右候选最小值）。"""
    starts: dict[int, int] = {}
    for nc in (start.left, start.right):
        if not nc.valid() or nc.cost >= max_cost:
            continue
        wc = profile.way_cost(
            g, start.way, int(round(nc.dist_to_node)), flip(direction, nc.way_dir)
        )
        if wc is None or wc.cost >= max_cost:
            continue
        for label in profile.resolve_start_nodes(g, start.way, nc.node, origin.level):
            cur = starts.get(label.node)
            if cur is None or wc.cost < cur:
                starts[label.node] = wc.cost
    return starts


def _component_seen(
    g: RoutingGraph, matches: list[WayCandidate], idx: int, times: int = 1
) -> bool:
    """同分量候选已出现过 times 次（跳过重复搜索）。"""
    component = int(g.way_component[matches[idx].way])
    seen = 0
    for j in range(idx):
        if int(g.way_component[matches[j].way]) == component:
            seen += 1
            if seen >= times:
                return True
    return False


def _best_candidate(
    g: RoutingGraph,
    profile: RoutingProfile,
    result: DictResult,
    dest_level: Level,
    to_match: list[WayCandidate],
    max_cost: int,
    direction: Direction,
    start: WayCandidate,
    limit_sq: float,
) -> tuple[NodeCandidate, Label, int] | None:
    """字典路径最优终点候选：(节点候选, 终点标签, 总成本)。"""
    best: tuple[NodeCandidate, Label, int] | None = None
    for j, dest in enumerate(to_match):
        if int(g.way_component[start.way]) != int(g.way_component[dest.way]):
            continue
        if dest.dist_to_way**2 > limit_sq and j > BOTTOM_K_DEFINITELY_CONSIDERED:
            break
        for nc in (dest.left, dest.right):
            if not nc.valid():
                continue
            wc_dir = flip(direction.flip(), nc.way_dir)
            for label in profile.resolve_all_nodes(g, nc.node, dest_level):
                target = result.cost.get(flat_key(label.node, label.state))
                if target is None:
                    continue
                if not profile.is_dest_reachable(g, label, dest.way, wc_dir):
                    continue
                dwc = profile.way_cost(g, dest.way, int(round(nc.dist_to_node)), wc_dir)
                if dwc is None:
                    continue
                total = target + dwc.cost
                if best is None or total < best[2]:
                    best = (nc, Label(label.node, label.state, target), total)
        if best is not None:
            return best if best[2] < max_cost else None
    return None


def _best_candidate_fast(
    g: RoutingGraph,
    profile: RoutingProfile,
    result: FastResult,
    dest_level: Level,
    to_match: list[WayCandidate],
    max_cost: int,
    direction: Direction,
    start: WayCandidate,
    limit_sq: float,
) -> tuple[NodeCandidate, int, int] | None:
    """快路径最优终点候选：(节点候选, 终点节点, 总成本)。"""
    best: tuple[NodeCandidate, int, int] | None = None
    for j, dest in enumerate(to_match):
        if int(g.way_component[start.way]) != int(g.way_component[dest.way]):
            continue
        if dest.dist_to_way**2 > limit_sq and j > BOTTOM_K_DEFINITELY_CONSIDERED:
            break
        for nc in (dest.left, dest.right):
            if not nc.valid():
                continue
            wc_dir = flip(direction.flip(), nc.way_dir)
            for label in profile.resolve_all_nodes(g, nc.node, dest_level):
                target = float(result.cost[label.node])
                if target >= INF_COST:
                    continue
                if not profile.is_dest_reachable(g, label, dest.way, wc_dir):
                    continue
                dwc = profile.way_cost(g, dest.way, int(round(nc.dist_to_node)), wc_dir)
                if dwc is None:
                    continue
                total = int(target) + dwc.cost
                if best is None or total < best[2]:
                    best = (nc, label.node, total)
        if best is not None:
            return best if best[2] < max_cost else None
    return None


def _virtual_segment(nc: NodeCandidate, mode: Mode) -> Segment:
    """起/终点虚拟段。"""
    return Segment(
        polyline=nc.path,
        from_level=nc.level,
        to_level=nc.level,
        way=None,
        cost=nc.cost,
        duration=nc.cost,
        dist=int(round(nc.dist_to_node)),
        mode=mode,
    )


def _reconstruct(
    g: RoutingGraph,
    profile: RoutingProfile,
    result: DictResult,
    origin: RouteLocation,
    dest: RouteLocation,
    start: WayCandidate,
    best: tuple[NodeCandidate, Label, int],
    direction: Direction,
) -> RoutePath:
    """字典路径重建：终点段 -> 前驱链 -> 起点段（forward 时整体反转）。"""
    del origin, dest
    dest_nc, label, total = best
    mode = profile.mode

    segments: list[Segment] = [_virtual_segment(dest_nc, mode)]

    n = label
    while True:
        entry: PredEntry | None = result.pred.get(flat_key(n.node, n.state))
        if entry is None:
            break
        pred_label, way, from_pos, to_pos, edge_cost = entry
        dist = g.way_node_dist(way, min(from_pos, to_pos))
        segments.append(_way_segment(g, way, from_pos, to_pos, edge_cost, dist, mode))
        n = pred_label

    start_nc = start.left if start.left.node == n.node else start.right
    segments.append(_virtual_segment(start_nc, mode))

    if direction is Direction.FORWARD:
        segments.reverse()

    return RoutePath(
        cost=total,
        duration=sum(s.duration for s in segments),
        dist=float(sum(s.dist for s in segments)),
        segments=tuple(segments),
    )


def _way_segment(
    g: RoutingGraph,
    way: int,
    from_pos: int,
    to_pos: int,
    cost: Cost,
    dist: int,
    mode: Mode,
) -> Segment:
    """way 上 from_pos -> to_pos 的路由段。"""
    ptr = int(g.way_nodes_ptr[way])
    a = int(g.way_node_point_data[ptr + from_pos])
    b = int(g.way_node_point_data[ptr + to_pos])
    lat, lng = g.polyline(way)
    w_from = Level(int(g.way_from_level[way]))
    w_to = Level(int(g.way_to_level[way]))
    if a <= b:
        pts = tuple(GeoPos(float(lat[i]), float(lng[i])) for i in range(a, b + 1))
        from_level, to_level = w_from, w_to
    else:
        pts = tuple(GeoPos(float(lat[i]), float(lng[i])) for i in range(a, b - 1, -1))
        from_level, to_level = w_to, w_from
    return Segment(
        polyline=pts,
        from_level=from_level,
        to_level=to_level,
        way=way,
        cost=cost.cost,
        duration=cost.duration,
        dist=dist,
        mode=mode,
    )
