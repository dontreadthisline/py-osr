"""后处理：收集器 -> RoutingGraph（全向量化）。"""

from array import array

import numpy as np

from py_osr.graph import RoutingGraph
from py_osr.tags import levels_from_bits
from py_osr.types import INVALID

from py_osr.extract.collect import NodeRecords, WayRecords
from py_osr.extract.merge import ranges


_EARTH_R = 6_371_000.0


def haversine_vec(
    lat1: np.ndarray, lng1: np.ndarray, lat2: np.ndarray, lng2: np.ndarray
) -> np.ndarray:
    """向量化 haversine 距离（米）。"""
    p1, p2 = np.radians(lat1), np.radians(lat2)
    dphi = p2 - p1
    dlmb = np.radians(lng2 - lng1)
    h = np.sin(dphi / 2.0) ** 2 + np.cos(p1) * np.cos(p2) * np.sin(dlmb / 2.0) ** 2
    return np.asarray(2.0 * _EARTH_R * np.arcsin(np.sqrt(h)))


def connected_components(
    node_ways_ptr: np.ndarray, node_ways_data: np.ndarray, n_ways: int
) -> np.ndarray:
    """共享路由节点的 way 连通分量（numpy 并查集：钩接 + 指针倍增）。"""
    if n_ways == 0:
        return np.zeros(0, np.uint32)
    degree = node_ways_ptr[1:] - node_ways_ptr[:-1]
    multi = np.flatnonzero(degree >= 2)
    if len(multi) == 0:
        return np.zeros(n_ways, np.uint32)
    base = node_ways_ptr[multi]
    counts = degree[multi] - 1
    idx = np.repeat(base, counts) + ranges(counts) + 1
    src = np.repeat(node_ways_data[base], counts).astype(np.int64)
    dst = node_ways_data[idx].astype(np.int64)

    parent = np.arange(n_ways, dtype=np.int64)
    while True:
        roots_src = parent[src]
        roots_dst = parent[dst]
        np.minimum.at(parent, roots_src, roots_dst)
        np.minimum.at(parent, roots_dst, roots_src)
        # 指针倍增路径压缩，直到全部指向根
        while True:
            grand = parent[parent]
            if np.array_equal(grand, parent):
                break
            parent = grand
        if bool(np.all(parent[src] == parent[dst])):
            break
    return parent.astype(np.uint32)


def as_bool(buf: array[int]) -> np.ndarray:
    """array('b') -> bool ndarray。"""
    return np.frombuffer(bytes(buf), dtype=np.uint8).astype(bool)


def as_i64(buf: array[int]) -> np.ndarray:
    """array('q') -> int64 ndarray。"""
    out: np.ndarray = np.frombuffer(bytes(buf), dtype=np.int64)
    return out


def as_u64(buf: array[int]) -> np.ndarray:
    """array('Q') -> uint64 ndarray（level bits）。"""
    out: np.ndarray = np.frombuffer(bytes(buf), dtype=np.uint64)
    return out


def postprocess(
    nodes: NodeRecords,
    ways: WayRecords,
    names_index: dict[str, int],
    platform_nodes: list[tuple[int, tuple[str, ...]]],
    platform_ways: list[tuple[int, int, tuple[str, ...]]],
    elev_way_bits: dict[int, int],
) -> RoutingGraph:
    """收集器 -> RoutingGraph。"""
    n_ways = ways.n_ways()
    poly_lat = np.frombuffer(bytes(ways.poly_lat), np.float32)
    poly_lng = np.frombuffer(bytes(ways.poly_lng), np.float32)
    poly_refs = as_i64(ways.poly_refs)
    poly_counts = as_i64(ways.poly_counts)
    poly_ptr = np.concatenate(([0], np.cumsum(poly_counts)))
    poly_way = np.repeat(np.arange(n_ways, dtype=np.int64), poly_counts)

    # ---- 路由节点：引用计数 >= 2，或 blocking（阻拦/电梯/平台）且被引用 ----
    uniq, counts = np.unique(poly_refs, return_counts=True)
    node_ids = as_i64(nodes.ids)
    node_foot_all = as_bool(nodes.foot)
    node_bike_all = as_bool(nodes.bike)
    node_car_all = as_bool(nodes.car)
    blocking_mask = (
        ~(node_car_all & node_bike_all & node_foot_all)
        | as_bool(nodes.elevator)
        | as_bool(nodes.platform)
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
        dist = np.rint(haversine_vec(node_lat[a], node_lng[a], node_lat[b], node_lng[b]))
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

    way_component = connected_components(node_ways_ptr, node_ways_data, n_ways)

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
        node_elevator[target] = as_bool(nodes.elevator)[ok]
        bits_all = as_u64(nodes.level_bits)[ok]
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
        way_osm_id=as_i64(ways.osm_id),
        way_name_idx=np.frombuffer(bytes(ways.name_idx), np.int32),
        names=tuple(sorted(names_index, key=names_index.__getitem__)),
        way_foot=as_bool(ways.foot),
        way_bike=as_bool(ways.bike),
        way_car=as_bool(ways.car),
        way_oneway_car=as_bool(ways.oneway_car),
        way_oneway_bike=as_bool(ways.oneway_bike),
        way_oneway_reverse=as_bool(ways.oneway_reverse),
        way_speed_kmh=np.frombuffer(bytes(ways.speed_kmh), np.uint16),
        way_from_level=np.frombuffer(bytes(ways.from_level), np.uint8),
        way_to_level=np.frombuffer(bytes(ways.to_level), np.uint8),
        way_elevator=as_bool(ways.elevator),
        way_steps=as_bool(ways.steps),
        way_ramp=as_bool(ways.ramp),
        way_big_street=as_bool(ways.big_street),
        way_motor_vehicle_no=as_bool(ways.motor_vehicle_no),
        way_sidewalk_separate=as_bool(ways.sidewalk_separate),
        way_is_destination=as_bool(ways.is_destination),
        way_is_platform=as_bool(ways.is_platform),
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
