"""起终点匹配（port of osr lookup.h 的 match / find_next_node）。"""

from dataclasses import dataclass

from py_osr.graph import RoutingGraph
from py_osr.profiles import RoutingProfile
from py_osr.spatial import PointIndex, WayHit
from py_osr.types import (
    INVALID,
    Direction,
    GeoPos,
    Level,
    flip,
    haversine_m,
)

type Polyline = tuple[GeoPos, ...]


@dataclass(frozen=True)
class NodeCandidate:
    """way 上距离查询点最近的路由节点候选（左/右各一）。"""

    level: Level
    way_dir: Direction
    node: int
    """-1 = 无效。"""
    dist_to_node: float
    cost: int
    path: Polyline
    """查询点 -> 节点的折线（含投影点）。"""

    def valid(self) -> bool:
        """是否有有效节点。"""
        return self.node >= 0


INVALID_NODE = NodeCandidate(Level(0), Direction.FORWARD, -1, 0.0, 0, ())


@dataclass(frozen=True)
class WayCandidate:
    """匹配候选 way。"""

    dist_to_way: float
    way: int
    left: NodeCandidate
    right: NodeCandidate


def find_next_node(
    g: RoutingGraph,
    profile: RoutingProfile,
    hit: WayHit,
    query_level: Level,
    dir: Direction,
    reverse: bool,
    search_dir: Direction,
) -> NodeCandidate:
    """沿 way 向 dir 方向找最近路由节点，累计距离与成本。

    对应 C++ lookup::find_next_node。
    """
    way = hit.way
    edge_dir = dir.flip() if reverse else dir
    wc_dir = flip(search_dir, edge_dir)
    if profile.way_cost(g, way, 0, wc_dir) is None:
        return INVALID_NODE

    offset = int(g.poly_ptr[way])
    count = int(g.poly_ptr[way + 1]) - offset
    lat, lng = g.polyline(way)
    start = hit.segment - offset + (1 if dir is Direction.FORWARD else 0)
    # 全局折线点下标区间 [offset, offset+count)
    path: list[GeoPos] = [hit.closest]
    dist = hit.dist_to_way
    last = hit.closest

    indices = range(start, count) if dir is Direction.FORWARD else range(start, -1, -1)
    for i in indices:
        pos = GeoPos(float(lat[i]), float(lng[i]))
        dist += haversine_m(last, pos)
        path.append(pos)
        last = pos
        node = int(g.poly_node[offset + i])
        if node != INVALID:
            cost = _node_cost_feasible(g, profile, way, node, query_level, wc_dir, dist)
            if cost is not None:
                if reverse ^ (search_dir is Direction.BACKWARD):
                    path.reverse()
                return NodeCandidate(
                    level=query_level,
                    way_dir=dir,
                    node=node,
                    dist_to_node=dist,
                    cost=cost,
                    path=tuple(path),
                )
            return INVALID_NODE
    return INVALID_NODE


def _node_cost_feasible(
    g: RoutingGraph,
    profile: RoutingProfile,
    way: int,
    node: int,
    query_level: Level,
    wc_dir: Direction,
    dist: float,
) -> int | None:
    """节点可行时返回到达成本（对应 is_way_node_feasible + way_cost）。"""
    if profile.node_cost(g, node) is None:
        return None
    if not any(profile.resolve_start_nodes(g, way, node, query_level)):
        return None
    wc = profile.way_cost(g, way, int(round(dist)), wc_dir)
    return None if wc is None else wc.cost


def match(
    g: RoutingGraph,
    idx: PointIndex,
    profile: RoutingProfile,
    pos: GeoPos,
    level: Level,
    reverse: bool,
    search_dir: Direction,
    max_match_distance: float,
) -> list[WayCandidate]:
    """位置匹配：返回按距离升序的候选 way（含左右节点候选与成本）。"""
    radius = max_match_distance
    for _ in range(5):
        candidates = _match_once(g, idx, profile, pos, level, reverse, search_dir, radius)
        if candidates:
            return candidates
        radius *= 2.0
    return []


def _match_once(
    g: RoutingGraph,
    idx: PointIndex,
    profile: RoutingProfile,
    pos: GeoPos,
    level: Level,
    reverse: bool,
    search_dir: Direction,
    radius: float,
) -> list[WayCandidate]:
    """单次半径内的匹配。"""
    out: list[WayCandidate] = []
    for hit in idx.query(pos, radius):
        left = find_next_node(g, profile, hit, level, Direction.BACKWARD, reverse, search_dir)
        right = find_next_node(g, profile, hit, level, Direction.FORWARD, reverse, search_dir)
        if left.valid() or right.valid():
            out.append(
                WayCandidate(
                    dist_to_way=hit.dist_to_way,
                    way=hit.way,
                    left=left,
                    right=right,
                )
            )
    return out
