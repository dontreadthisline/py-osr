"""`py-osr bench`：性能基准（离线测量，不影响服务）。"""

import json
import random
import resource
import statistics
import time
from pathlib import Path
from typing import Annotated

import numpy as np
import typer
from fastapi import FastAPI

from py_osr.graph import RoutingGraph
from py_osr.route import RouteLocation, Router
from py_osr.types import GeoPos

CITY_BBOXES: dict[str, tuple[float, float, float, float]] = {
    # (min_lat, min_lng, max_lat, max_lng) —— 市中心 ~5km 框，保证多数查询可达
    "beijing": (39.89, 116.37, 39.93, 116.43),
    "shanghai": (31.20, 121.45, 31.25, 121.51),
    "chengdu": (30.62, 104.03, 30.68, 104.10),
    "guangzhou": (23.10, 113.26, 23.16, 113.32),
}


def _rss_gb() -> float:
    """当前进程峰值常驻内存（GB，macOS ru_maxrss 单位为字节）。"""
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e9


def _percentiles(xs: list[float]) -> dict[str, float]:
    """p50/p95/mean/max。"""
    if not xs:
        return {}
    s = sorted(xs)
    return {
        "p50": s[len(s) // 2],
        "p95": s[min(len(s) - 1, int(len(s) * 0.95))],
        "mean": statistics.fmean(xs),
        "max": s[-1],
    }


def _random_pairs(
    graph: RoutingGraph, bbox: tuple[float, float, float, float], n: int
) -> list[tuple[GeoPos, GeoPos]]:
    """bbox 内的随机 OD 对（落在折线附近：取折线点 + 抖动）。"""
    min_lat, min_lng, max_lat, max_lng = bbox
    rng = random.Random(42)
    poly_lat = np.asarray(graph.poly_lat)
    poly_lng = np.asarray(graph.poly_lng)
    mask = (
        (poly_lat >= min_lat) & (poly_lat <= max_lat)
        & (poly_lng >= min_lng) & (poly_lng <= max_lng)
    )
    idx = np.flatnonzero(mask)
    pairs = []
    for _ in range(n):
        a = int(rng.choice(idx))
        b = int(rng.choice(idx))
        pa = GeoPos(
            float(poly_lat[a]) + rng.uniform(-1e-4, 1e-4),
            float(poly_lng[a]) + rng.uniform(-1e-4, 1e-4),
        )
        pb = GeoPos(
            float(poly_lat[b]) + rng.uniform(-1e-4, 1e-4),
            float(poly_lng[b]) + rng.uniform(-1e-4, 1e-4),
        )
        pairs.append((pa, pb))
    return pairs


def _bench_routes(
    router: Router,
    profile_name: str,
    pairs: list[tuple[GeoPos, GeoPos]],
    uturn: bool = True,
) -> dict[str, object]:
    """路由延迟（直调，无 HTTP）。"""
    from py_osr.profiles import CarProfile, make_profile

    profile = make_profile(profile_name)
    if profile_name == "car" and not uturn:
        profile = CarProfile(uturn=False)
    latencies: list[float] = []
    found = 0
    costs: list[int] = []
    dists: list[float] = []
    for a, b in pairs:
        t0 = time.perf_counter()
        p = router.route(
            profile,
            RouteLocation(pos=a),
            RouteLocation(pos=b),
            max_cost=7200,
        )
        latencies.append((time.perf_counter() - t0) * 1000.0)
        if p is not None:
            found += 1
            costs.append(p.cost)
            dists.append(p.dist)
    return {
        "profile": profile_name,
        "queries": len(pairs),
        "found": found,
        "latency_ms": _percentiles(latencies),
        "cost_mean": statistics.fmean(costs) if costs else None,
        "distance_mean_m": statistics.fmean(dists) if dists else None,
    }


def _bench_bbox_endpoints(
    graph: RoutingGraph, bbox: tuple[float, float, float, float]
) -> dict[str, object]:
    """/api/levels 与 /api/graph 的 bbox 查询延迟（向量化部分）。"""
    from py_osr.serve.geojson import graph_features, levels_in_bbox

    min_lat, min_lng, max_lat, max_lng = bbox
    lat: list[float] = []
    for _ in range(10):
        t0 = time.perf_counter()
        ways = graph.ways_in_bbox(min_lat, min_lng, max_lat, max_lng).tolist()
        levels_in_bbox(graph, ways)
        lat.append((time.perf_counter() - t0) * 1000.0)
    g_lat: list[float] = []
    for _ in range(5):
        t0 = time.perf_counter()
        ways = graph.ways_in_bbox(min_lat, min_lng, max_lat, max_lng).tolist()
        graph_features(graph, ways)
        g_lat.append((time.perf_counter() - t0) * 1000.0)
    return {
        "bbox": [min_lat, min_lng, max_lat, max_lng],
        "levels_latency_ms": _percentiles(lat),
        "graph_latency_ms": _percentiles(g_lat),
        "ways_in_bbox": len(ways),
    }


def _bench_http(
    app: FastAPI, pairs: list[tuple[GeoPos, GeoPos]], profile: str
) -> dict[str, object]:
    """HTTP 端到端延迟（TestClient，进程内）。"""
    from fastapi.testclient import TestClient

    latencies: list[float] = []
    found = 0
    with TestClient(app) as c:
        for a, b in pairs:
            t0 = time.perf_counter()
            r = c.post(
                "/api/route",
                json={
                    "start": {"lat": a.lat, "lng": a.lng},
                    "destination": {"lat": b.lat, "lng": b.lng},
                    "profile": profile,
                    "max": 7200,
                },
            )
            latencies.append((time.perf_counter() - t0) * 1000.0)
            if r.status_code == 200:
                found += 1
    return {
        "profile": profile,
        "queries": len(pairs),
        "found": found,
        "latency_ms": _percentiles(latencies),
    }


def bench(
    data: Annotated[Path, typer.Option("--data", "-d", help="extract 输出目录", exists=True)],
    n: Annotated[int, typer.Option("--queries", "-n", help="每 profile 路由查询数")] = 20,
    http_n: Annotated[int, typer.Option("--http-queries", help="HTTP 端到端查询数（0 关闭）")] = 10,
    city: Annotated[str, typer.Option(help="随机 OD 的城市 bbox")] = "beijing",
    out: Annotated[Path | None, typer.Option("--out", "-o", help="JSON 结果输出路径")] = None,
) -> None:
    """运行基准并打印 JSON（结果写入 --out）。"""
    from py_osr.serve.api import create_app
    from py_osr.spatial import PointIndex

    result: dict[str, object] = {}

    t0 = time.perf_counter()
    graph = RoutingGraph.load(data)
    t_load = time.perf_counter() - t0
    result["graph"] = {
        "n_ways": graph.n_ways,
        "n_nodes": graph.n_nodes,
        "polyline_points": int(len(graph.poly_lat)),
        "platforms": int(len(graph.platform_ref)),
        "load_time_s": round(t_load, 3),
        "rss_after_load_gb": round(_rss_gb(), 2),
    }

    t0 = time.perf_counter()
    index = PointIndex.build(graph)
    t_index = time.perf_counter() - t0
    t0 = time.perf_counter()
    router = Router(graph, index)
    t_edges = time.perf_counter() - t0
    result["spatial_index"] = {
        "build_time_s": round(t_index, 3),
        "points": int(len(index.point_ids)),
        "edge_table_build_time_s": round(t_edges, 3),
        "rss_after_index_gb": round(_rss_gb(), 2),
    }

    bbox = CITY_BBOXES[city]
    pairs = _random_pairs(graph, bbox, n)
    result["route"] = [_bench_routes(router, name, pairs) for name in ("foot", "bike", "car")]
    result["route_no_uturn"] = [_bench_routes(router, "car", pairs, uturn=False)]
    result["bbox"] = _bench_bbox_endpoints(graph, bbox)

    if http_n > 0:
        app = create_app(router)
        result["http"] = [_bench_http(app, pairs[:http_n], "foot")]

    result["rss_final_gb"] = round(_rss_gb(), 2)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if out is not None:
        out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"osr: benchmark written to {out}")
