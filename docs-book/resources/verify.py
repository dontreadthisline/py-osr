"""核对讲义中的数组、A* 标签、重建与 HTTP 契约。使用开发依赖。"""

import heapq
from array import array
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from fastapi.testclient import TestClient

from block import build
from py_osr.api.app import create_app
from py_osr.matching import match
from py_osr.profiles import CarProfile, make_profile
from py_osr.route import RouteLocation, Router, _start_labels
from py_osr.search import dest_geometry, flat_key, make_heuristic, run_astar_dict
from py_osr.spatial import PointIndex
from py_osr.types import Direction, GeoPos, haversine_m

S = RouteLocation(GeoPos(.00005, -.001))
T = RouteLocation(GeoPos(.00005, .007))
F = Direction.FORWARD


def trace(router):
    g = router.graph
    car = CarProfile()
    start, = match(g, router.index, car, S.pos, S.level, False, F, 100)
    end, = match(g, router.index, car, T.pos, T.level, True, F, 100)
    labels = _start_labels(g, car, start, S, F, 3600)
    goals = {flat_key(x.node, x.state) for x in car.resolve_all_nodes(g, end.left.node, T.level)}
    assert [x.cost for x in labels] == [8, 8] and goals == set(range(64, 70))
    center, radius = dest_geometry(g.node_lat, g.node_lng, [end.left.node])
    h = make_heuristic(array("f", g.node_lat), array("f", g.node_lng),
                       center, radius, car.lower_bound(1))
    popped = []
    pop = heapq.heappop

    def record(heap):
        item = pop(heap)
        _, _, label, cost = item
        popped.append((flat_key(label.node, label.state), cost))
        return item

    with patch("py_osr.search.heapq.heappop", record):
        result = run_astar_dict(g, car, labels, goals, 3600, F, h,
                                car.upper_bound(min(haversine_m(S.pos, T.pos), 1000)),
                                car.upper_bound(10000))
    print("heap", popped)
    assert popped == [(0, 8), (1, 8), (128, 35), (192, 115), (66, 128),
                      (68, 142), (193, 155), (5, 182), (129, 235), (129, 315)]
    print("h(A,B,C,D)", [round(h(i), 2) for i in range(4)])
    print("cost", result.cost)
    assert [result.cost[k] for k in (128, 192, 66, 68)] == [35, 115, 128, 142]
    assert result.pred[66][1:4] == (2, 0, 1)
    for name, seconds in [("bike", 321), ("foot", 752), ("wheelchair", 1126)]:
        route = router.route(make_profile(name), T, S)
        assert route and route.duration == seconds
    with TestClient(create_app(router)) as client:
        request = dict(profile="car", start=dict(lat=.00005, lng=-.001),
                       destination=dict(lat=.00005, lng=.007))
        for change, code in [({"max": 136}, 404), ({"max": 137}, 200),
                             ({"uturn": False}, 200), ({"routing": "astar"}, 400),
                             ({"max": 0}, 422), ({"destination": request["start"], "max": 1}, 200)]:
            response = client.post("/api/route", json=request | change)
            assert response.status_code == code, (change, response.text)
            if code == 200:
                body = response.json()
                if "destination" in change:
                    assert body["metadata"] == {"duration": 60, "distance": 0}
                else:
                    assert body["metadata"] == {"duration": 136, "distance": 901}
                    assert [f["properties"]["osm_way_id"] for f in body["features"]] == [0, 13, 0]
            print(change, code)


def main():
    for variant, speed, expected in [
        ("base", 30, (96, 96, 901)), ("corner", 30, (127, 127, 1159)),
        ("paths", 30, (136, 150, 1345)), ("paths", 31, (96, 96, 1345)),
        ("split", 30, (96, 96, 901)),
    ]:
        with TemporaryDirectory() as root:
            g = build(Path(root), speed, 1, variant == "paths", variant == "corner",
                      variant == "split")
            north = g.way_osm_id.tolist().index(14)
            points = len(g.polyline(north)[0])
            positions = g.way_node_points(north).tolist()
            lengths = g.way_dists(north).tolist()
            assert points == 4
            assert (positions, lengths) == {
                "paths": ([0, 1, 2, 3], [222, 667, 222]),
                "corner": ([0, 1, 3], [222, 703]),
            }.get(variant, ([0, 3], [667]))
            if speed == 30 and variant != "split":
                print("north", variant, points, positions, lengths)
            for n in range(g.n_nodes):
                ways, positions = g.node_ways(n)
                for w, i in zip(ways, positions, strict=True):
                    assert int(g.way_nodes(int(w))[int(i)]) == n
            router = Router(g, PointIndex.build(g))
            east = router.route(CarProfile(), S, T)
            west = router.route(CarProfile(), T, S)
            assert east and west
            assert sum(lengths) + 2 * 117 == west.dist
            actual = east.duration, west.duration, west.dist
            print(variant, speed, actual)
            assert actual == expected
            hits = router.index.query(GeoPos(0, .003), 100)
            assert [int(g.way_osm_id[h.way]) for h in hits] == ([13] if variant == "split" else [])
            if variant == "paths" and speed == 30:
                assert g.way_dist_data.tolist() == [667, 222, 667, 222]
                assert [s.dist for s in west.segments] == [117, 222, 667, 222, 117]
                trace(router)
    with TemporaryDirectory() as root:
        g = build(Path(root), 30, 1, True, False, False, ban_south=True)
        assert not g.way_car[2] and g.way_osm_id[2] == 13
        router = Router(g, PointIndex.build(g))
        for uturn in (True, False):
            route = router.route(CarProfile(uturn=uturn), S, T)
            assert route
            roads = [s.way for s in route.segments if s.way is not None]
            print("ban_south", uturn, [int(g.way_osm_id[w]) for w in roads],
                  route.duration, "allowed", all(g.way_car[w] for w in roads))
            if uturn:
                assert roads == [3, 3, 3]
    print("Baseline checks passed. Check the separate ban_south diagnostic above.")


if __name__ == "__main__":
    main()
