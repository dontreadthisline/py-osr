"""HTTP API 测试（fastapi TestClient）。"""

from fastapi.testclient import TestClient

from py_osr.api import create_app
from py_osr.graph import RoutingGraph
from py_osr.spatial import PointIndex


def _client(graph: RoutingGraph, index: PointIndex) -> TestClient:
    return TestClient(create_app(graph, index))


def test_health(graph: RoutingGraph, index: PointIndex) -> None:
    """/api/health。"""
    with _client(graph, index) as c:
        r = c.get("/api/health")
        assert r.status_code == 200
        body = r.json()
        assert body["status"] == "ok"
        assert body["n_ways"] == graph.n_ways


def test_route_endpoint(graph: RoutingGraph, index: PointIndex) -> None:
    """/api/route foot。"""
    with _client(graph, index) as c:
        r = c.post(
            "/api/route",
            json={
                "start": {"lat": 39.9005, "lng": 116.4001},
                "destination": {"lat": 39.9095, "lng": 116.4199},
                "profile": "foot",
                "max": 3600,
            },
        )
        assert r.status_code == 200
        body = r.json()
        assert body["type"] == "FeatureCollection"
        assert body["metadata"]["duration"] > 0
        assert body["metadata"]["distance"] > 0
        assert len(body["features"]) >= 2
        f = body["features"][0]
        assert f["type"] == "Feature"
        assert f["geometry"]["type"] == "LineString"
        assert len(f["geometry"]["coordinates"][0]) == 2
        assert {"level", "osm_way_id", "cost", "distance"} <= set(f["properties"])


def test_route_endpoint_car_oneway(graph: RoutingGraph, index: PointIndex) -> None:
    """/api/route car 遵守单行道。"""
    with _client(graph, index) as c:
        r = c.post(
            "/api/route",
            json={
                "start": {"lat": 39.9005, "lng": 116.4199},
                "destination": {"lat": 39.9005, "lng": 116.4001},
                "profile": "car",
                "max": 3600,
            },
        )
        assert r.status_code == 200
        ids = {f["properties"]["osm_way_id"] for f in r.json()["features"]}
        assert 100 not in ids


def test_route_not_found(graph: RoutingGraph, index: PointIndex) -> None:
    """不可达 -> 404。"""
    with _client(graph, index) as c:
        r = c.post(
            "/api/route",
            json={
                "start": {"lat": 39.9005, "lng": 116.4001},
                "destination": {"lat": 39.9095, "lng": 116.4199},
                "profile": "foot",
                "max": 60,
            },
        )
        assert r.status_code == 404


def test_route_validation_error(graph: RoutingGraph, index: PointIndex) -> None:
    """非法请求体 -> 422。"""
    with _client(graph, index) as c:
        r = c.post("/api/route", json={"start": {"lat": 200.0, "lng": 0.0}})
        assert r.status_code == 422


def test_levels_endpoint(graph: RoutingGraph, index: PointIndex) -> None:
    """/api/levels 返回降序楼层（含室内 1.0）。"""
    with _client(graph, index) as c:
        r = c.post(
            "/api/levels",
            json={"waypoints": [116.39, 39.89, 116.46, 39.92]},
        )
        assert r.status_code == 200
        levels = r.json()
        assert levels == sorted(levels, reverse=True)
        assert 1.0 in levels
        assert 0.0 in levels


def test_graph_endpoint(graph: RoutingGraph, index: PointIndex) -> None:
    """/api/graph 返回边与几何 Feature。"""
    with _client(graph, index) as c:
        r = c.post(
            "/api/graph",
            json={"waypoints": [116.39, 39.89, 116.46, 39.92]},
        )
        assert r.status_code == 200
        body = r.json()
        types = {f["properties"]["type"] for f in body["features"]}
        assert types == {"edge", "geometry"}
        for f in body["features"]:
            assert f["properties"]["osm_way_id"] > 0
            assert f["properties"]["component"] >= 0


def test_platforms_endpoint(graph: RoutingGraph, index: PointIndex) -> None:
    """无平台数据时返回空集合。"""
    with _client(graph, index) as c:
        r = c.post(
            "/api/platforms",
            json={"waypoints": [116.39, 39.89, 116.46, 39.92]},
        )
        assert r.status_code == 200
        assert r.json() == {"type": "FeatureCollection", "features": []}


def test_unknown_profile(graph: RoutingGraph, index: PointIndex) -> None:
    """未知 profile -> 400。"""
    with _client(graph, index) as c:
        r = c.post(
            "/api/route",
            json={
                "start": {"lat": 39.9, "lng": 116.4},
                "destination": {"lat": 39.91, "lng": 116.41},
                "profile": "rocket",
            },
        )
        assert r.status_code == 400


def test_foot_speed_override(graph: RoutingGraph, index: PointIndex) -> None:
    """footSpeed 覆盖步行速度。"""
    with _client(graph, index) as c:
        r = c.post(
            "/api/route",
            json={
                "start": {"lat": 39.9005, "lng": 116.4001},
                "destination": {"lat": 39.9095, "lng": 116.4199},
                "profile": "foot",
                "max": 3600,
                "footSpeed": 2.0,
            },
        )
        assert r.status_code == 200
        assert r.json()["metadata"]["duration"] > 0
