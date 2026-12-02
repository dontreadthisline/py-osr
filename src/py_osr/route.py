"""路由编排（port of osr route.cc 的 route_dijkstra 单目的地版本）。

流程：位置匹配 -> 多起点 Dijkstra（时间截断）-> 最优终点候选 -> 路径重建。
路径段：起/终点虚拟段（way=None）+ way 上的路由段。
"""

from dataclasses import dataclass

from py_osr.dijkstra import PredEntry, SearchResult, run_dijkstra
from py_osr.graph import RoutingGraph
from py_osr.matching import NodeCandidate, WayCandidate, match
from py_osr.profiles import Cost, Label, RoutingProfile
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


def route(
    g: RoutingGraph,
    idx: PointIndex,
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

    from_match = match(g, idx, profile, origin.pos, origin.level, False, direction, max_match_distance)
    if not from_match:
        return None
    to_match = match(g, idx, profile, dest.pos, dest.level, True, direction, max_match_distance)
    if not to_match:
        return None

    limit_sq = haversine_m(origin.pos, dest.pos) ** 2 / MAX_MATCH_SQUARED_RATIO
    should_continue = True

    for i, start in enumerate(from_match):
        if not should_continue and _component_seen(g, from_match, i):
            continue
        starts = _start_labels(g, profile, start, origin, direction, max_cost)
        if not starts:
            continue
        result = run_dijkstra(g, profile, starts, max_cost, direction)
        should_continue = result.cutoff_hit and should_continue
        best = _best_candidate(
            g, profile, result, dest.level, to_match, max_cost, direction,
            should_continue, start, limit_sq,
        )
        if best is not None:
            return _reconstruct(g, profile, result, origin, dest, start, best, direction)
    return None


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
    result: SearchResult,
    dest_level: Level,
    to_match: list[WayCandidate],
    max_cost: int,
    direction: Direction,
    should_continue: bool,
    start: WayCandidate,
    limit_sq: float,
) -> tuple[NodeCandidate, Label, int] | None:
    """最优终点候选：(节点候选, 终点标签, 总成本)。"""
    del should_continue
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
                key = profile.label_key(label)
                target = result.cost.get(key)
                if target is None:
                    continue
                if not profile.is_dest_reachable(g, label, dest.way, wc_dir):
                    continue
                dwc = profile.way_cost(g, dest.way, int(round(nc.dist_to_node)), wc_dir)
                if dwc is None:
                    continue
                total = target + dwc.cost
                if best is None or total < best[2]:
                    best = (nc, label, total)
        if best is not None:
            return best if best[2] < max_cost else None
    return None


def _reconstruct(
    g: RoutingGraph,
    profile: RoutingProfile,
    result: SearchResult,
    origin: RouteLocation,
    dest: RouteLocation,
    start: WayCandidate,
    best: tuple[NodeCandidate, Label, int],
    direction: Direction,
) -> RoutePath:
    """路径重建：终点段 -> 前驱链 -> 起点段（forward 时整体反转）。"""
    dest_nc, label, total = best
    mode = profile.mode

    segments: list[Segment] = [
        Segment(
            polyline=dest_nc.path,
            from_level=dest_nc.level,
            to_level=dest_nc.level,
            way=None,
            cost=dest_nc.cost,
            duration=dest_nc.cost,
            dist=int(round(dest_nc.dist_to_node)),
            mode=mode,
        )
    ]

    n = label
    while True:
        entry: PredEntry | None = result.pred.get(profile.label_key(n))
        if entry is None:
            break
        pred_label, way, from_pos, to_pos, nb = entry
        segments.append(_way_segment(g, profile, way, from_pos, to_pos, nb.cost, nb.dist, mode))
        n = pred_label

    start_nc = start.left if start.left.node == n.node else start.right
    segments.append(
        Segment(
            polyline=start_nc.path,
            from_level=start_nc.level,
            to_level=start_nc.level,
            way=None,
            cost=start_nc.cost,
            duration=start_nc.cost,
            dist=int(round(start_nc.dist_to_node)),
            mode=mode,
        )
    )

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
    profile: RoutingProfile,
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
