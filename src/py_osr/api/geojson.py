"""GeoJSON 输出（pydantic 模型，对应 osr geojson.h 的已迁移子集）。"""

from typing import Literal

from pydantic import BaseModel

from py_osr.graph import RoutingGraph
from py_osr.route import RoutePath
from py_osr.types import Level


class LineString(BaseModel):
    """GeoJSON 线。"""

    type: Literal["LineString"] = "LineString"
    coordinates: list[list[float]]


class PointGeometry(BaseModel):
    """GeoJSON 点。"""

    type: Literal["Point"] = "Point"
    coordinates: list[float]


class RouteMetadata(BaseModel):
    """路径元数据。"""

    duration: int
    distance: float


class RouteSegmentProperties(BaseModel):
    """路径段属性（与 C++ 输出字段一致）。"""

    level: float
    osm_way_id: int
    cost: int
    distance: int


class RouteFeature(BaseModel):
    """路径段 Feature。"""

    type: Literal["Feature"] = "Feature"
    properties: RouteSegmentProperties
    geometry: LineString


class RouteFeatureCollection(BaseModel):
    """路径输出。"""

    type: Literal["FeatureCollection"] = "FeatureCollection"
    metadata: RouteMetadata
    features: list[RouteFeature]


class GraphEdgeProperties(BaseModel):
    """图查询的边属性。"""

    type: Literal["edge"] = "edge"
    osm_way_id: int
    internal_id: int
    component: int
    distance: int
    car: bool
    bike: bool
    foot: bool
    oneway_car: bool
    oneway_bike: bool
    oneway_reverse: bool
    max_speed: int
    from_level: float
    to_level: float
    is_elevator: bool
    sidewalk_separate: bool
    is_steps: bool
    is_parking: bool
    is_ramp: bool


class GraphGeometryProperties(BaseModel):
    """图查询的 way 几何属性。"""

    type: Literal["geometry"] = "geometry"
    osm_way_id: int
    internal_id: int
    component: int
    car: bool
    bike: bool
    foot: bool
    oneway_car: bool
    oneway_bike: bool
    oneway_reverse: bool
    max_speed: int
    from_level: float
    to_level: float
    is_elevator: bool
    sidewalk_separate: bool
    is_steps: bool
    is_parking: bool
    is_ramp: bool


class GraphEdgeFeature(BaseModel):
    """边 Feature（两个路由节点连线）。"""

    type: Literal["Feature"] = "Feature"
    properties: GraphEdgeProperties
    geometry: LineString


class GraphGeometryFeature(BaseModel):
    """way 几何 Feature（完整折线）。"""

    type: Literal["Feature"] = "Feature"
    properties: GraphGeometryProperties
    geometry: LineString


class GraphFeatureCollection(BaseModel):
    """图查询输出。"""

    type: Literal["FeatureCollection"] = "FeatureCollection"
    features: list[GraphEdgeFeature | GraphGeometryFeature]


class PlatformProperties(BaseModel):
    """平台属性。"""

    type: Literal["way", "node"]
    platform_idx: int
    level: float
    names: str


class PlatformFeature(BaseModel):
    """平台 Feature。"""

    type: Literal["Feature"] = "Feature"
    properties: PlatformProperties
    geometry: LineString | PointGeometry


class PlatformFeatureCollection(BaseModel):
    """平台查询输出。"""

    type: Literal["FeatureCollection"] = "FeatureCollection"
    features: list[PlatformFeature]


def route_to_feature_collection(g: RoutingGraph, p: RoutePath) -> RouteFeatureCollection:
    """RoutePath -> GeoJSON（对应 C++ to_featurecollection）。"""
    features = [
        RouteFeature(
            properties=RouteSegmentProperties(
                level=s.from_level.to_float(),
                osm_way_id=int(g.way_osm_id[s.way]) if s.way is not None else 0,
                cost=s.cost,
                distance=s.dist,
            ),
            geometry=LineString(
                coordinates=[[pt.lng, pt.lat] for pt in s.polyline],
            ),
        )
        for s in p.segments
    ]
    return RouteFeatureCollection(
        metadata=RouteMetadata(duration=p.duration, distance=p.dist),
        features=features,
    )


def graph_features(g: RoutingGraph, ways: list[int]) -> GraphFeatureCollection:
    """bbox 内的 way -> 边 + 几何 Feature（对应 geojson_writer::write_way）。"""
    features: list[GraphEdgeFeature | GraphGeometryFeature] = []
    for w in ways:
        nodes = g.way_nodes(w).tolist()
        dists = g.way_dists(w).tolist()
        common = dict(
            osm_way_id=int(g.way_osm_id[w]),
            internal_id=w,
            component=int(g.way_component[w]),
            car=bool(g.way_car[w]),
            bike=bool(g.way_bike[w]),
            foot=bool(g.way_foot[w]),
            oneway_car=bool(g.way_oneway_car[w]),
            oneway_bike=bool(g.way_oneway_bike[w]),
            oneway_reverse=bool(g.way_oneway_reverse[w]),
            max_speed=int(g.way_speed_kmh[w]),
            from_level=Level(int(g.way_from_level[w])).to_float(),
            to_level=Level(int(g.way_to_level[w])).to_float(),
            is_elevator=bool(g.way_elevator[w]),
            sidewalk_separate=bool(g.way_sidewalk_separate[w]),
            is_steps=bool(g.way_steps[w]),
            is_parking=bool(g.way_is_platform[w]),
            is_ramp=bool(g.way_ramp[w]),
        )
        for i, dist in enumerate(dists):
            a = nodes[i]
            b = nodes[i + 1]
            features.append(
                GraphEdgeFeature(
                    properties=GraphEdgeProperties(distance=int(dist), **common),
                    geometry=LineString(
                        coordinates=[
                            [g.node_lng[a], g.node_lat[a]],
                            [g.node_lng[b], g.node_lat[b]],
                        ]
                    ),
                )
            )
        lat, lng = g.polyline(w)
        features.append(
            GraphGeometryFeature(
                properties=GraphGeometryProperties(**common),
                geometry=LineString(
                    coordinates=[[float(lng[i]), float(lat[i])] for i in range(len(lat))],
                ),
            )
        )
    return GraphFeatureCollection(features=features)


def platform_features(g: RoutingGraph, level: Level | None) -> PlatformFeatureCollection:
    """平台 Feature（level 过滤；None = 不过滤）。"""
    features: list[PlatformFeature] = []
    for i in range(len(g.platform_ref)):
        plat_level = Level(int(g.platform_level[i]))
        if level is not None and not level.is_none and plat_level != level:
            continue
        kind = int(g.platform_kind[i])
        ref = int(g.platform_ref[i])
        if kind == 0:  # node
            geometry: LineString | PointGeometry = PointGeometry(
                coordinates=[float(g.node_lng[ref]), float(g.node_lat[ref])]
            )
            type_name: Literal["way", "node"] = "node"
        else:
            lat, lng = g.polyline(ref)
            geometry = LineString(
                coordinates=[[float(lng[j]), float(lat[j])] for j in range(len(lat))]
            )
            type_name = "way"
        features.append(
            PlatformFeature(
                properties=PlatformProperties(
                    type=type_name,
                    platform_idx=i,
                    level=plat_level.to_float(),
                    names="\n".join(g.platform_names[i]),
                ),
                geometry=geometry,
            )
        )
    return PlatformFeatureCollection(features=features)


def levels_in_bbox(g: RoutingGraph, ways: list[int]) -> list[float]:
    """bbox 内 way 的楼层集合（降序，含 0.0 表示无楼层）。"""
    levels: set[int] = set()
    for w in ways:
        levels.add(int(g.way_from_level[w]))
        levels.add(int(g.way_to_level[w]))
    return sorted((Level(v).to_float() for v in levels), reverse=True)
