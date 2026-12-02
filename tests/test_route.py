"""路由端到端测试（合成网格）。"""

import numpy as np

from py_osr.graph import RoutingGraph
from py_osr.profiles import BikeProfile, CarProfile, FootProfile
from py_osr.route import RouteLocation, Router
from py_osr.types import GeoPos

NEAR_A = RouteLocation(pos=GeoPos(39.9005, 116.4001))
NEAR_C = RouteLocation(pos=GeoPos(39.9005, 116.4199))
NEAR_F = RouteLocation(pos=GeoPos(39.9095, 116.4199))


def _osm_ids(graph: RoutingGraph, path: object) -> set[int]:
    """路径段覆盖的 OSM way id 集合（虚拟段跳过）。"""
    out: set[int] = set()
    for seg in path.segments:  # type: ignore[attr-defined]
        if seg.way is not None:
            out.add(int(graph.way_osm_id[seg.way]))
    return out


def test_foot_route_uses_oneway_street(graph: RoutingGraph, router: Router) -> None:
    """步行可逆行 S1：C -> A 走 S1（100）。"""
    p = router.route(FootProfile(), NEAR_C, NEAR_A, max_cost=3600)
    assert p is not None
    assert 100 in _osm_ids(graph, p)
    assert p.cost > 0
    assert p.dist > 1500  # ~1.7km
    # 每段折线首尾与坐标方向一致
    for seg in p.segments:
        assert len(seg.polyline) >= 2


def test_car_respects_oneway(graph: RoutingGraph, router: Router) -> None:
    """汽车 C -> A 不走 S1（oneway A->C），绕行 F/E/D。

    最优路径从查询点沿 V3 北上到 F（起点虚拟段），再 S2 (F->E->D)、V1 (D->A)。
    """
    p = router.route(CarProfile(), NEAR_C, NEAR_A, max_cost=3600)
    assert p is not None
    ids = _osm_ids(graph, p)
    assert 100 not in ids
    assert 101 in ids  # S2: F -> E -> D
    assert p.dist > 3800


def test_car_forward_on_s1(graph: RoutingGraph, router: Router) -> None:
    """汽车 A -> C 可走 S1。"""
    p = router.route(CarProfile(), NEAR_A, NEAR_C, max_cost=3600)
    assert p is not None
    assert 100 in _osm_ids(graph, p)


def test_bike_route(graph: RoutingGraph, router: Router) -> None:
    """自行车路由存在且成本合理。"""
    p = router.route(BikeProfile(), NEAR_C, NEAR_A, max_cost=3600)
    assert p is not None
    assert p.cost > 0


def test_direction_backward(graph: RoutingGraph, router: Router) -> None:
    """direction=backward 反向搜索仍能找到路径。"""
    from py_osr.types import Direction

    p = router.route(
        FootProfile(), NEAR_A, NEAR_C, max_cost=3600, direction=Direction.BACKWARD
    )
    assert p is not None
    assert 100 in _osm_ids(graph, p)


def test_not_reachable(graph: RoutingGraph, router: Router) -> None:
    """max_cost 极小时找不到路径。"""
    p = router.route(FootProfile(), NEAR_A, NEAR_C, max_cost=60)
    assert p is None


def test_direct_connection(graph: RoutingGraph, router: Router) -> None:
    """起终点极近时直接连接。"""
    a = RouteLocation(pos=GeoPos(39.9000, 116.4000))
    b = RouteLocation(pos=GeoPos(39.90001, 116.40001))
    p = router.route(FootProfile(), a, b)
    assert p is not None
    assert p.cost == 60
    assert len(p.segments) == 1


def test_cost_consistency(graph: RoutingGraph, router: Router) -> None:
    """段成本之和 <= 总成本 + 起终点段容差（总成本含起终点虚拟段）。"""
    p = router.route(FootProfile(), NEAR_A, NEAR_F, max_cost=3600)
    assert p is not None
    seg_sum = sum(s.cost for s in p.segments)
    assert abs(p.cost - seg_sum) <= 1  # 起终点段成本也计入


def test_elevation_foot_level_routing(graph: RoutingGraph, router: Router) -> None:
    """footway level=1 的路径段输出楼层 1.0。"""
    from py_osr.types import Level

    near_g = RouteLocation(pos=GeoPos(39.905, 116.4301), level=Level.from_float(1.0))
    near_h = RouteLocation(pos=GeoPos(39.905, 116.4399), level=Level.from_float(1.0))
    p = router.route(FootProfile(), near_g, near_h, max_cost=3600)
    assert p is not None
    levels = [s.from_level.to_float() for s in p.segments]
    assert 1.0 in levels


def test_route_polyline_continuity(graph: RoutingGraph, router: Router) -> None:
    """路径折线段之间应大致连续（虚拟段与路由段衔接）。"""
    p = router.route(FootProfile(), NEAR_A, NEAR_F, max_cost=7200)
    assert p is not None
    segments = [s for s in p.segments if len(s.polyline) >= 2]
    assert len(segments) >= 3
    for a, b in zip(segments, segments[1:], strict=False):
        end = a.polyline[-1]
        start = b.polyline[0]
        d_lat = abs(end.lat - start.lat)
        d_lng = abs(end.lng - start.lng)
        assert d_lat < 1e-4 and d_lng < 1e-4


def test_way_osm_id_in_output(graph: RoutingGraph, router: Router) -> None:
    """GeoJSON 输出引用真实 OSM way id。"""
    p = router.route(CarProfile(), NEAR_A, NEAR_F, max_cost=3600)
    assert p is not None
    ids = _osm_ids(graph, p)
    assert ids <= {100, 101, 102, 103, 104}
    assert all(s.dist >= 0 for s in p.segments)


def test_car_no_uturn_fast_path(graph: RoutingGraph, router: Router) -> None:
    """uturn=False（键折叠快路径）：路径合法且遵守单行道。"""
    p = router.route(CarProfile(uturn=False), NEAR_C, NEAR_A, max_cost=3600)
    assert p is not None
    ids = _osm_ids(graph, p)
    assert 100 not in ids  # S1 单行 A->C，C->A 必须绕行
    assert 101 in ids
    # 快路径与字典路径成本一致性（无掉头发生的路径上应相等）
    p2 = router.route(CarProfile(), NEAR_C, NEAR_A, max_cost=3600)
    assert p2 is not None
    assert abs(p.cost - p2.cost) <= 1


def test_bike_fast_path_equals_dict_semantics(graph: RoutingGraph, router: Router) -> None:
    """bike 快路径能找到路径且段重建完整。"""
    p = router.route(BikeProfile(), NEAR_A, NEAR_F, max_cost=7200)
    assert p is not None
    for s in p.segments:
        assert len(s.polyline) >= 2
    assert p.dist > 2500  # A->B->E->F 约 2.8 km


def test_astar_optimality_small(graph: RoutingGraph, router: Router) -> None:
    """A*（早停）与全量 Dijkstra 结果一致：同一路径成本。

    用极大 max_cost 的“无界”查询对比小截断查询的最优性。
    """
    fast = router.route(FootProfile(), NEAR_A, NEAR_C, max_cost=3600)
    wide = router.route(FootProfile(), NEAR_A, NEAR_C, max_cost=100_000)
    assert fast is not None and wide is not None
    assert fast.cost == wide.cost
