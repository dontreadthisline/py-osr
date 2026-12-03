"""FastAPI HTTP 服务（对应 osr-backend 的 /api/route|levels|graph|platforms）。

handler 均为同步函数（FastAPI 自动放入线程池），路由图与空间索引只读共享。
"""

from dataclasses import dataclass
from typing import Annotated

from fastapi import FastAPI, HTTPException, Response
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel, Field

from py_osr.serve.geojson import (
    RouteFeatureCollection,
    GraphFeatureCollection,
    PlatformFeatureCollection,
    graph_features,
    levels_in_bbox,
    platform_features,
    route_to_feature_collection,
)
from py_osr.graph import RoutingGraph
from py_osr.profiles import CarProfile, RoutingProfile, make_profile
from py_osr.route import RouteLocation, Router
from py_osr.types import Direction, GeoPos, Level


class LocationIn(BaseModel):
    """请求位置。"""

    lat: float = Field(ge=-90, le=90)
    lng: float = Field(ge=-180, le=180)
    level: float | None = None


class RouteRequest(BaseModel):
    """POST /api/route 请求体。"""

    start: LocationIn
    destination: LocationIn
    profile: str = "foot"
    direction: str = "forward"
    max: int = Field(default=3600, ge=1, le=100_000)
    routing: str = "dijkstra"
    footSpeed: float | None = Field(default=None, gt=0, le=10)
    uturn: bool = True
    """car 专用：false 关闭掉头检测（键折叠 -> 数组化快路径）。"""


class BboxRequest(BaseModel):
    """POST /api/levels|graph|platforms 请求体。

    waypoints = [minLng, minLat, maxLng, maxLat]（与 C++ web UI 一致）。
    """

    waypoints: Annotated[tuple[float, float, float, float], Field(min_length=4, max_length=4)]
    level: float | None = None
    profile: str = "foot"


class HealthResponse(BaseModel):
    """健康检查。"""

    status: str
    n_ways: int
    n_nodes: int


class ErrorResponse(BaseModel):
    """错误响应。"""

    error: str


@dataclass
class ServiceState:
    """服务共享状态（Router 含搜索缓冲，端点内串行复用）。"""

    router: Router


def _direction_of(name: str) -> Direction:
    match name:
        case "forward":
            return Direction.FORWARD
        case "backward":
            return Direction.BACKWARD
        case _:
            msg = f"unknown direction: {name}"
            raise HTTPException(status_code=400, detail=msg)


def _profile_of(name: str, foot_speed: float | None, uturn: bool = True) -> RoutingProfile:
    try:
        profile = make_profile(name, foot_speed)
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e)) from e
    if isinstance(profile, CarProfile) and not uturn:
        return CarProfile(uturn=False)
    return profile


def _location(loc: LocationIn) -> RouteLocation:
    level = Level.from_float(loc.level) if loc.level is not None else Level(0)
    return RouteLocation(pos=GeoPos(loc.lat, loc.lng), level=level)


def _node_in_bbox(
    g: RoutingGraph, platform_idx: int, min_lat: float, min_lng: float, max_lat: float, max_lng: float
) -> bool:
    """node 平台是否在 bbox 内。"""
    ref = int(g.platform_ref[platform_idx])
    return (
        min_lat <= float(g.node_lat[ref]) <= max_lat
        and min_lng <= float(g.node_lng[ref]) <= max_lng
    )


def create_app(router: Router) -> FastAPI:
    """应用工厂。"""
    state = ServiceState(router=router)
    graph = router.graph
    app = FastAPI(title="py-osr", version="0.1.0")
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_methods=["GET", "POST", "OPTIONS"],
        allow_headers=["*"],
        max_age=3600,
    )

    @app.get("/api/health")
    def health() -> HealthResponse:
        """健康检查。"""
        return HealthResponse(status="ok", n_ways=graph.n_ways, n_nodes=graph.n_nodes)

    @app.post("/api/route", response_model=RouteFeatureCollection)
    def handle_route(req: RouteRequest) -> RouteFeatureCollection:
        """路径规划。"""
        if req.routing not in ("dijkstra",):
            msg = f"routing algorithm not supported: {req.routing}"
            raise HTTPException(status_code=400, detail=msg)
        profile = _profile_of(req.profile, req.footSpeed, req.uturn)
        direction = _direction_of(req.direction)
        p = state.router.route(
            profile,
            _location(req.start),
            _location(req.destination),
            max_cost=req.max,
            direction=direction,
        )
        if p is None:
            raise HTTPException(status_code=404, detail="could not find a valid path")
        return route_to_feature_collection(state.router.graph, p)

    @app.post("/api/levels", response_model=list[float])
    def handle_levels(req: BboxRequest) -> list[float]:
        """bbox 内楼层列表（降序）。"""
        min_lng, min_lat, max_lng, max_lat = req.waypoints
        g = state.router.graph
        ways = g.ways_in_bbox(min_lat, min_lng, max_lat, max_lng).tolist()
        return levels_in_bbox(g, ways)

    @app.post("/api/graph", response_model=GraphFeatureCollection)
    def handle_graph(req: BboxRequest) -> GraphFeatureCollection:
        """bbox 内路由图（边 + way 几何）。"""
        del req.level, req.profile
        min_lng, min_lat, max_lng, max_lat = req.waypoints
        g = state.router.graph
        ways = g.ways_in_bbox(min_lat, min_lng, max_lat, max_lng).tolist()
        return graph_features(g, ways)

    @app.post("/api/platforms", response_model=PlatformFeatureCollection)
    def handle_platforms(req: BboxRequest) -> PlatformFeatureCollection:
        """bbox 内平台。"""
        min_lng, min_lat, max_lng, max_lat = req.waypoints
        g = state.router.graph
        ways = set(g.ways_in_bbox(min_lat, min_lng, max_lat, max_lng).tolist())
        level = Level.from_float(req.level) if req.level is not None else None
        features = platform_features(g, level)
        out = PlatformFeatureCollection(features=[])
        for f in features.features:
            if f.properties.type == "way":
                keep = int(g.platform_ref[f.properties.platform_idx]) in ways
            else:
                keep = _node_in_bbox(
                    g, f.properties.platform_idx, min_lat, min_lng, max_lat, max_lng
                )
            if keep:
                out.features.append(f)
        return out

    @app.options("/api/route")
    def options_route() -> Response:
        """CORS 预检。"""
        return Response(status_code=204)

    return app
