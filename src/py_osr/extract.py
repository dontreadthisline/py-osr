"""OSM PBF -> 路由图抽取（对应 osr-extract 的 Python 重写）。

流程（数组优先，后处理全部向量化）：
1. 节点标签 pass：带标签节点的可达性/电梯/平台/楼层信息。
2. way pass：路由相关 way（highway / railway=platform / parking / elevator /
   ferry route / platform）的折线、OSM 节点引用与 way 属性。
3. 后处理：
   - OSM 节点引用计数 + blocking 节点 -> 路由节点集合（对应 node_way_counter.is_multi）；
   - way_nodes / way_node_point / way_node_dist（way 内相邻路由节点距离）；
   - node_ways / node_in_way 转置（节点内按 way 升序）；
   - way 连通分量（起终点候选剪枝）、way bbox、平台列表。

与 C++ 的差异（见 docs/migration.md）：不抽取 turn restriction / conditional /
HGV / 公交铁路 profile；relation 平台与 route 标签不迁移。
"""

import shutil
import time
from array import array
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

import osmium

from py_osr.graph import RoutingGraph
from py_osr.tags import (
    ObjType,
    TagSet,
    bike_accessible,
    car_accessible,
    foot_accessible,
    is_big_street,
    levels_from_bits,
    motor_vehicle_no,
    parse_tags,
    speed_limit_kmh,
    way_is_routable,
)
from py_osr.types import INVALID

_EARTH_R = 6_371_000.0


def _haversine_vec(
    lat1: np.ndarray, lng1: np.ndarray, lat2: np.ndarray, lng2: np.ndarray
) -> np.ndarray:
    """向量化 haversine 距离（米）。"""
    p1, p2 = np.radians(lat1), np.radians(lat2)
    dphi = p2 - p1
    dlmb = np.radians(lng2 - lng1)
    h = np.sin(dphi / 2.0) ** 2 + np.cos(p1) * np.cos(p2) * np.sin(dlmb / 2.0) ** 2
    return np.asarray(2.0 * _EARTH_R * np.arcsin(np.sqrt(h)))


@dataclass(slots=True)
class _NodeRecords:
    """节点 pass 收集器（紧凑 array.array）。"""

    ids: array[int]
    foot: array[int]
    bike: array[int]
    car: array[int]
    elevator: array[int]
    platform: array[int]
    level_bits: array[int]

    @classmethod
    def create(cls) -> "_NodeRecords":
        """空收集器。"""
        return cls(
            ids=array("q"),
            foot=array("b"),
            bike=array("b"),
            car=array("b"),
            elevator=array("b"),
            platform=array("b"),
            level_bits=array("Q"),
        )


@dataclass(slots=True)
class _WayRecords:
    """way pass 收集器（平铺数组）。"""

    osm_id: array[int]
    foot: array[int]
    bike: array[int]
    car: array[int]
    oneway_car: array[int]
    oneway_bike: array[int]
    oneway_reverse: array[int]
    speed_kmh: array[int]
    from_level: array[int]
    to_level: array[int]
    elevator: array[int]
    steps: array[int]
    ramp: array[int]
    big_street: array[int]
    motor_vehicle_no: array[int]
    sidewalk_separate: array[int]
    is_destination: array[int]
    is_platform: array[int]
    name_idx: array[int]
    poly_counts: array[int]
    poly_lat: array[float]
    poly_lng: array[float]
    poly_refs: array[int]

    @classmethod
    def create(cls) -> "_WayRecords":
        """空收集器。"""
        return cls(
            osm_id=array("q"),
            foot=array("b"),
            bike=array("b"),
            car=array("b"),
            oneway_car=array("b"),
            oneway_bike=array("b"),
            oneway_reverse=array("b"),
            speed_kmh=array("h"),
            from_level=array("b"),
            to_level=array("b"),
            elevator=array("b"),
            steps=array("b"),
            ramp=array("b"),
            big_street=array("b"),
            motor_vehicle_no=array("b"),
            sidewalk_separate=array("b"),
            is_destination=array("b"),
            is_platform=array("b"),
            name_idx=array("i"),
            poly_counts=array("q"),
            poly_lat=array("f"),
            poly_lng=array("f"),
            poly_refs=array("q"),
        )

    def n_ways(self) -> int:
        """已收集 way 数。"""
        return len(self.osm_id)


def _obj_tags(obj: object) -> list[tuple[str, str]]:
    """osmium 对象 -> (key, value) 列表。"""
    return [(t.k, t.v) for t in obj.tags]  # type: ignore[attr-defined]


def _collect_node_tags(pbf: Path) -> tuple[_NodeRecords, list[tuple[int, tuple[str, ...]]]]:
    """节点标签 pass：返回（收集器, 平台节点 (id, names)）。"""
    nodes = _NodeRecords.create()
    platform_nodes: list[tuple[int, tuple[str, ...]]] = []
    fp = (
        osmium.FileProcessor(str(pbf))
        .with_filter(osmium.filter.EntityFilter(osmium.osm.osm_entity_bits.NODE))
        .with_filter(osmium.filter.EmptyTagFilter())
    )
    for obj in fp:
        if not isinstance(obj, osmium.osm.Node):
            continue
        t = parse_tags(_obj_tags(obj), ObjType.NODE)
        nodes.ids.append(obj.id)
        nodes.foot.append(foot_accessible(t, ObjType.NODE))
        nodes.bike.append(bike_accessible(t, ObjType.NODE))
        nodes.car.append(car_accessible(t, ObjType.NODE))
        nodes.elevator.append(t.is_elevator)
        is_platform = t.is_platform and not t.is_construction
        nodes.platform.append(is_platform)
        nodes.level_bits.append(t.level_bits)
        if is_platform:
            platform_nodes.append((obj.id, tuple(x for x in (t.name, t.ref) if x)))
    return nodes, platform_nodes


def _collect_ways(
    pbf: Path, names_index: dict[str, int]
) -> tuple[_WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]]]:
    """way pass：返回（收集器, 电梯 way 首节点 -> level bits, 平台 way 记录）。"""
    ways = _WayRecords.create()
    elevator_bits: dict[int, int] = {}
    platform_ways: list[tuple[int, int, tuple[str, ...]]] = []
    fp = (
        osmium.FileProcessor(str(pbf))
        .with_filter(osmium.filter.EntityFilter(osmium.osm.osm_entity_bits.WAY))
        .with_locations("sparse_mem_array")
    )
    skipped = 0
    for obj in fp:
        if not isinstance(obj, osmium.osm.Way):
            continue
        refs = obj.nodes
        if len(refs) < 2:
            continue
        t = parse_tags(_obj_tags(obj), ObjType.WAY)
        if t.is_elevator:
            if refs[0].ref != refs[-1].ref:
                continue  # way 电梯必须是环
            elevator_bits[refs[0].ref] = t.level_bits
        if not way_is_routable(t):
            continue

        lat = array("f")
        lng = array("f")
        ids = array("q")
        valid = True
        for nr in refs:
            loc = nr.location
            if not loc.valid():
                valid = False
                break
            lat.append(loc.lat)
            lng.append(loc.lon)
            ids.append(nr.ref)
        if not valid:
            skipped += 1
            continue

        name = t.name or t.ref
        name_idx = names_index.setdefault(name, len(names_index)) if name else -1
        from_lvl, to_lvl, _ = levels_from_bits(t.level_bits)

        ways.osm_id.append(obj.id)
        ways.foot.append(foot_accessible(t, ObjType.WAY))
        ways.bike.append(bike_accessible(t, ObjType.WAY))
        ways.car.append(car_accessible(t, ObjType.WAY))
        ways.oneway_car.append(t.oneway)
        ways.oneway_bike.append(t.oneway and not t.oneway_bike_no)
        ways.oneway_reverse.append(t.oneway_reverse)
        ways.speed_kmh.append(speed_limit_kmh(t))
        ways.from_level.append(from_lvl)
        ways.to_level.append(to_lvl)
        ways.elevator.append(t.is_elevator)
        ways.steps.append(t.highway == "steps")
        ways.ramp.append(t.is_ramp or (t.highway == "footway" and t.has_incline))
        ways.big_street.append(is_big_street(t))
        ways.motor_vehicle_no.append(motor_vehicle_no(t))
        ways.sidewalk_separate.append(t.sidewalk_separate)
        ways.is_destination.append(t.is_destination)
        is_platform = t.is_platform and not t.is_construction
        ways.is_platform.append(is_platform)
        ways.name_idx.append(name_idx)
        ways.poly_counts.append(len(refs))
        ways.poly_lat.extend(lat)
        ways.poly_lng.extend(lng)
        ways.poly_refs.extend(ids)

        if is_platform:
            platform_ways.append(
                (ways.n_ways() - 1, from_lvl, tuple(x for x in (t.name, t.ref) if x))
            )

    if skipped:
        print(f"osr: skipped {skipped} ways with invalid node locations")
    return ways, elevator_bits, platform_ways


def _ranges(counts: np.ndarray) -> np.ndarray:
    """组内 0..k-1 偏移。"""
    total = int(counts.sum())
    out = np.arange(total, dtype=np.int64)
    starts = np.asarray(np.concatenate(([0], np.cumsum(counts)[:-1])), dtype=np.int64)
    return out - np.repeat(starts, counts)


def _build_components(
    node_ways_ptr: np.ndarray, node_ways_data: np.ndarray, n_ways: int
) -> np.ndarray:
    """共享路由节点的 way 连通分量。"""
    if n_ways == 0:
        return np.zeros(0, np.uint32)
    degree = node_ways_ptr[1:] - node_ways_ptr[:-1]
    multi = np.flatnonzero(degree >= 2)
    if len(multi) == 0:
        return np.zeros(n_ways, np.uint32)
    base = node_ways_ptr[multi]
    counts = degree[multi] - 1
    idx = np.repeat(base, counts) + _ranges(counts) + 1
    src = np.repeat(node_ways_data[base], counts)
    dst = node_ways_data[idx]
    graph = coo_matrix((np.ones(len(src), np.int8), (src, dst)), shape=(n_ways, n_ways))
    _, labels = connected_components(graph, directed=False)
    return np.asarray(labels, dtype=np.uint32)


def _as_bool(buf: array[int]) -> np.ndarray:
    """array('b') -> bool ndarray。"""
    return np.frombuffer(bytes(buf), dtype=np.uint8).astype(bool)


def _as_i64(buf: array[int]) -> np.ndarray:
    """array('q') -> int64 ndarray。"""
    out: np.ndarray = np.frombuffer(bytes(buf), dtype=np.int64)
    return out


def _as_u64(buf: array[int]) -> np.ndarray:
    """array('Q') -> uint64 ndarray（level bits）。"""
    out: np.ndarray = np.frombuffer(bytes(buf), dtype=np.uint64)
    return out


def extract(pbf: Path, out_dir: Path) -> RoutingGraph:
    """抽取 PBF 到 out_dir（目录重建），返回 RoutingGraph 并落盘。"""
    if out_dir.exists():
        shutil.rmtree(out_dir)
    t0 = time.perf_counter()
    print(f"osr: extracting {pbf} -> {out_dir}")

    nodes, platform_nodes = _collect_node_tags(pbf)
    t1 = time.perf_counter()
    print(f"osr: node tag pass: {t1 - t0:.1f}s, {len(nodes.ids)} tagged nodes")

    names_index: dict[str, int] = {}
    ways, elev_way_bits, platform_ways = _collect_ways(pbf, names_index)
    t2 = time.perf_counter()
    print(f"osr: way pass: {t2 - t1:.1f}s, {ways.n_ways()} ways")

    graph = _postprocess(nodes, ways, names_index, platform_nodes, platform_ways, elev_way_bits)
    t3 = time.perf_counter()
    print(f"osr: postprocess: {t3 - t2:.1f}s")
    print(
        f"osr: graph: {graph.n_ways} ways, {graph.n_nodes} routing nodes, "
        f"{len(graph.poly_lat)} polyline points, "
        f"{len(graph.platform_ref)} platforms"
    )
    graph.save(out_dir)
    print(f"osr: save: {time.perf_counter() - t3:.1f}s")
    return graph


def _postprocess(
    nodes: _NodeRecords,
    ways: _WayRecords,
    names_index: dict[str, int],
    platform_nodes: list[tuple[int, tuple[str, ...]]],
    platform_ways: list[tuple[int, int, tuple[str, ...]]],
    elev_way_bits: dict[int, int],
) -> RoutingGraph:
    """收集器 -> RoutingGraph。"""
    n_ways = ways.n_ways()
    poly_lat = np.frombuffer(bytes(ways.poly_lat), np.float32)
    poly_lng = np.frombuffer(bytes(ways.poly_lng), np.float32)
    poly_refs = _as_i64(ways.poly_refs)
    poly_counts = _as_i64(ways.poly_counts)
    poly_ptr = np.concatenate(([0], np.cumsum(poly_counts)))
    poly_way = np.repeat(np.arange(n_ways, dtype=np.int64), poly_counts)

    # ---- 路由节点：引用计数 >= 2，或 blocking（阻拦/电梯/平台）且被引用 ----
    uniq, counts = np.unique(poly_refs, return_counts=True)
    node_ids = _as_i64(nodes.ids)
    node_foot_all = _as_bool(nodes.foot)
    node_bike_all = _as_bool(nodes.bike)
    node_car_all = _as_bool(nodes.car)
    blocking_mask = (
        ~(node_car_all & node_bike_all & node_foot_all)
        | _as_bool(nodes.elevator)
        | _as_bool(nodes.platform)
    )
    counts = counts.astype(np.int64)
    if len(node_ids):
        blocking_ids = np.unique(node_ids[blocking_mask])
        pos = np.searchsorted(uniq, blocking_ids)
        in_range = pos < len(uniq)
        pos_clipped = np.minimum(pos, max(len(uniq) - 1, 0))
        hit = in_range & (uniq[pos_clipped] == blocking_ids)
        counts[pos_clipped[hit]] += 1
    routing_mask = counts >= 2
    routing_osm = uniq[routing_mask]
    n_nodes = int(len(routing_osm))

    # ---- 折线点 -> 路由节点 ----
    if n_nodes and len(poly_refs):
        ppos = np.searchsorted(routing_osm, poly_refs).clip(max=n_nodes - 1)
        point_hit = routing_osm[ppos] == poly_refs
    else:
        ppos = np.zeros(len(poly_refs), np.int64)
        point_hit = np.zeros(len(poly_refs), bool)
    point_node = np.where(point_hit, ppos, INVALID).astype(np.uint32)

    first = np.full(n_nodes, len(poly_lat) if len(poly_lat) else 1, np.int64)
    hits = np.flatnonzero(point_node != INVALID)
    if len(hits):
        np.minimum.at(first, point_node[hits], hits)
        assert (first < (len(poly_lat) if len(poly_lat) else 1)).all(), "routing node without coordinate"
    else:
        first = np.zeros(n_nodes, np.int64)
    node_lat = poly_lat[first].copy() if n_nodes else np.zeros(0, np.float32)
    node_lng = poly_lng[first].copy() if n_nodes else np.zeros(0, np.float32)

    # ---- way 内路由节点序列 ----
    valid = point_node != INVALID
    per_way_counts = np.bincount(poly_way[valid], minlength=n_ways)
    way_nodes_ptr = np.zeros(n_ways + 1, np.int64)
    np.cumsum(per_way_counts, out=way_nodes_ptr[1:])
    way_nodes_data = point_node[valid].copy()
    way_node_point_data = (np.flatnonzero(valid) - poly_ptr[poly_way[valid]]).astype(np.uint32)
    wn_way = poly_way[valid]

    # ---- way 内相邻路由节点距离（米）----
    if len(way_nodes_data) >= 2:
        same_way = wn_way[:-1] == wn_way[1:]
        a = way_nodes_data[:-1][same_way]
        b = way_nodes_data[1:][same_way]
        dist = np.rint(_haversine_vec(node_lat[a], node_lng[a], node_lat[b], node_lng[b]))
        dist_u32 = dist.clip(0, 0xFFFFFFFF).astype(np.uint32)
    else:
        dist_u32 = np.zeros(0, np.uint32)
    node_count = way_nodes_ptr[1:] - way_nodes_ptr[:-1]
    way_dist_ptr = np.zeros(n_ways + 1, np.int64)
    np.cumsum(np.maximum(node_count - 1, 0), out=way_dist_ptr[1:])

    # ---- node -> ways 转置（节点内按 way 升序；in_way 为节点在 way 内的位置）----
    order = np.argsort(way_nodes_data, kind="stable")
    node_ways_ptr = np.zeros(n_nodes + 1, np.int64)
    np.cumsum(np.bincount(way_nodes_data, minlength=n_nodes), out=node_ways_ptr[1:])
    node_ways_data = wn_way[order].astype(np.uint32)
    node_in_way_data = (order - way_nodes_ptr[wn_way[order]]).astype(np.uint32)

    way_component = _build_components(node_ways_ptr, node_ways_data, n_ways)

    # ---- way bbox ----
    min_lng = np.full(n_ways, np.inf, np.float32)
    max_lng = np.full(n_ways, -np.inf, np.float32)
    min_lat = np.full(n_ways, np.inf, np.float32)
    max_lat = np.full(n_ways, -np.inf, np.float32)
    if len(poly_lat):
        np.minimum.at(min_lng, poly_way, poly_lng)
        np.maximum.at(max_lng, poly_way, poly_lng)
        np.minimum.at(min_lat, poly_way, poly_lat)
        np.maximum.at(max_lat, poly_way, poly_lat)
    empty = poly_counts == 0
    way_bbox = np.stack(
        (
            np.where(empty, 0.0, min_lng),
            np.where(empty, 0.0, min_lat),
            np.where(empty, 0.0, max_lng),
            np.where(empty, 0.0, max_lat),
        ),
        axis=1,
    ).astype(np.float32)

    # ---- 路由节点属性 join ----
    node_foot = np.ones(n_nodes, bool)
    node_bike = np.ones(n_nodes, bool)
    node_car = np.ones(n_nodes, bool)
    node_elevator = np.zeros(n_nodes, bool)
    node_from_level = np.zeros(n_nodes, np.uint8)
    node_to_level = np.zeros(n_nodes, np.uint8)
    node_multi_level = np.zeros(n_nodes, bool)
    elev_map: dict[int, int] = {}
    if len(node_ids) and n_nodes:
        nppos = np.searchsorted(routing_osm, node_ids).clip(max=n_nodes - 1)
        ok = routing_osm[nppos] == node_ids
        target = nppos[ok]
        node_foot[target] = node_foot_all[ok]
        node_bike[target] = node_bike_all[ok]
        node_car[target] = node_car_all[ok]
        node_elevator[target] = _as_bool(nodes.elevator)[ok]
        bits_all = _as_u64(nodes.level_bits)[ok]
        for i, bits in zip(target.tolist(), bits_all.tolist(), strict=True):
            f, t, multi = levels_from_bits(int(bits))
            node_from_level[i] = f
            node_to_level[i] = t
            node_multi_level[i] = multi
            if int(bits) != 0:
                elev_map[i] = int(bits)

    # way 电梯首节点：合并楼层
    for osm_id, bits in elev_way_bits.items():
        rpos = int(np.searchsorted(routing_osm, osm_id))
        if rpos < n_nodes and int(routing_osm[rpos]) == osm_id:
            node_elevator[rpos] = True
            merged = elev_map.get(rpos, 0) | int(bits)
            elev_map[rpos] = merged
            f, t, multi = levels_from_bits(merged)
            node_from_level[rpos] = f
            node_to_level[rpos] = t
            node_multi_level[rpos] = multi

    elev_items = sorted(elev_map.items())
    elev_node = np.array([k for k, _ in elev_items], np.uint32)
    elev_bits_arr = np.array([v for _, v in elev_items], np.uint64)

    # ---- 平台 ----
    platform_kind: list[int] = []
    platform_ref: list[int] = []
    platform_level: list[int] = []
    platform_names: list[tuple[str, ...]] = []
    for osm_id, names in platform_nodes:
        rpos = int(np.searchsorted(routing_osm, osm_id))
        if rpos < n_nodes and int(routing_osm[rpos]) == osm_id:
            platform_kind.append(0)
            platform_ref.append(rpos)
            platform_level.append(int(node_from_level[rpos]))
            platform_names.append(names)
    for way_idx, from_lvl, names in platform_ways:
        platform_kind.append(1)
        platform_ref.append(way_idx)
        platform_level.append(from_lvl)
        platform_names.append(names)

    return RoutingGraph(
        n_nodes=n_nodes,
        n_ways=n_ways,
        node_lat=node_lat,
        node_lng=node_lng,
        node_foot=node_foot,
        node_bike=node_bike,
        node_car=node_car,
        node_elevator=node_elevator,
        node_from_level=node_from_level,
        node_to_level=node_to_level,
        node_multi_level=node_multi_level,
        elev_node=elev_node,
        elev_bits=elev_bits_arr,
        way_osm_id=_as_i64(ways.osm_id),
        way_name_idx=np.frombuffer(bytes(ways.name_idx), np.int32),
        names=tuple(sorted(names_index, key=names_index.__getitem__)),
        way_foot=_as_bool(ways.foot),
        way_bike=_as_bool(ways.bike),
        way_car=_as_bool(ways.car),
        way_oneway_car=_as_bool(ways.oneway_car),
        way_oneway_bike=_as_bool(ways.oneway_bike),
        way_oneway_reverse=_as_bool(ways.oneway_reverse),
        way_speed_kmh=np.frombuffer(bytes(ways.speed_kmh), np.uint16),
        way_from_level=np.frombuffer(bytes(ways.from_level), np.uint8),
        way_to_level=np.frombuffer(bytes(ways.to_level), np.uint8),
        way_elevator=_as_bool(ways.elevator),
        way_steps=_as_bool(ways.steps),
        way_ramp=_as_bool(ways.ramp),
        way_big_street=_as_bool(ways.big_street),
        way_motor_vehicle_no=_as_bool(ways.motor_vehicle_no),
        way_sidewalk_separate=_as_bool(ways.sidewalk_separate),
        way_is_destination=_as_bool(ways.is_destination),
        way_is_platform=_as_bool(ways.is_platform),
        way_component=way_component,
        way_bbox=way_bbox,
        way_nodes_ptr=way_nodes_ptr,
        way_nodes_data=way_nodes_data,
        way_node_point_data=way_node_point_data,
        way_dist_ptr=way_dist_ptr,
        way_dist_data=dist_u32,
        node_ways_ptr=node_ways_ptr,
        node_ways_data=node_ways_data,
        node_in_way_data=node_in_way_data,
        poly_ptr=poly_ptr,
        poly_lat=poly_lat.copy(),
        poly_lng=poly_lng.copy(),
        poly_node=point_node,
        platform_kind=np.array(platform_kind, np.uint8),
        platform_ref=np.array(platform_ref, np.uint32),
        platform_level=np.array(platform_level, np.uint8),
        platform_names=tuple(platform_names),
    )
