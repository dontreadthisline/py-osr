"""分片归并与坐标解析（父进程执行）。"""

from array import array
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import DTypeLike as DTypeArg

if TYPE_CHECKING:
    import osmium

from py_osr.extract.collect import (
    NodeRecords,
    WayRecords,
    collect_node_tags,
    collect_ways_shard,
    build_location_index,
)


def sort_node_records(
    nodes: NodeRecords, platform_nodes: list[tuple[int, tuple[str, ...]]]
) -> tuple[NodeRecords, list[tuple[int, tuple[str, ...]]]]:
    """按 OSM id 升序排（join/searchsorted 依赖有序）。"""
    if len(nodes.ids) == 0:
        return nodes, platform_nodes
    order = np.argsort(np.frombuffer(bytes(nodes.ids), np.int64), kind="stable")
    reordered = NodeRecords(
        ids=array("q", take_i64(nodes.ids, order)),
        foot=array("b", take_i8(nodes.foot, order)),
        bike=array("b", take_i8(nodes.bike, order)),
        car=array("b", take_i8(nodes.car, order)),
        elevator=array("b", take_i8(nodes.elevator, order)),
        platform=array("b", take_i8(nodes.platform, order)),
        level_bits=array("Q", take_u64(nodes.level_bits, order)),
    )
    # platform_nodes 与 platform=True 的记录一一对应（原记录序）
    plat_flags = np.frombuffer(bytes(nodes.platform), np.int8).astype(bool)
    plat_records = np.flatnonzero(plat_flags)
    new_plat_records = order[plat_flags[order]]
    plat_pos = np.searchsorted(plat_records, new_plat_records)
    platforms = [platform_nodes[j] for j in plat_pos.tolist()]
    return reordered, platforms


def take_i64(buf: array[int], order: np.ndarray) -> list[int]:
    """int64 数组按序取值。"""
    values: list[int] = np.frombuffer(bytes(buf), np.int64)[order].tolist()
    return values


def take_i8(buf: array[int], order: np.ndarray) -> list[int]:
    """int8 数组按序取值。"""
    values: list[int] = np.frombuffer(bytes(buf), np.int8)[order].tolist()
    return values


def take_u64(buf: array[int], order: np.ndarray) -> list[int]:
    """uint64 数组按序取值。"""
    values: list[int] = np.frombuffer(bytes(buf), np.uint64)[order].tolist()
    return values


def ranges(counts: np.ndarray) -> np.ndarray:
    """组内 0..k-1 偏移。"""
    total = int(counts.sum())
    out = np.arange(total, dtype=np.int64)
    starts = np.asarray(np.concatenate(([0], np.cumsum(counts)[:-1])), dtype=np.int64)
    return out - np.repeat(starts, counts)


def resolve_poly_coords(
    ways: WayRecords,
    platform_ways: list[tuple[int, int, tuple[str, ...]]],
    idx: "osmium.index.LocationTable",
) -> None:
    """向量化坐标解析：distinct ref -> idx.get -> 折线 join。

    无法解析的点（节点缺失位置）触发整 way 剔除（与单进程路径跳过行为一致）。
    """
    refs = np.frombuffer(bytes(ways.poly_refs), np.int64)
    if len(refs) == 0:
        ways.poly_lat = array("f")
        ways.poly_lng = array("f")
        return
    uniq, inverse = np.unique(refs, return_inverse=True)
    lat_lut = np.zeros(len(uniq), np.float32)
    lng_lut = np.zeros(len(uniq), np.float32)
    found = np.zeros(len(uniq), bool)
    get = idx.get
    missing = 0
    for i, node_id in enumerate(uniq.tolist()):
        try:
            loc = get(node_id)
        except KeyError:
            continue
        if loc.valid():
            lat_lut[i] = loc.lat
            lng_lut[i] = loc.lon
            found[i] = True
    missing_ids = uniq[~found]
    if len(missing_ids) > 0:
        print(f"osr: dropping ways with unresolved node locations: {len(missing_ids)} nodes")
        drop_ways_with_refs(ways, platform_ways, np.isin(refs, missing_ids))

    refs2 = np.frombuffer(bytes(ways.poly_refs), np.int64)
    uniq2, inverse2 = (
        np.unique(refs2, return_inverse=True) if len(missing_ids) > 0 else (uniq, inverse)
    )
    if len(missing_ids) > 0:
        lat_lut2 = np.zeros(len(uniq2), np.float32)
        lng_lut2 = np.zeros(len(uniq2), np.float32)
        found2 = np.zeros(len(uniq2), bool)
        for i, node_id in enumerate(uniq2.tolist()):
            try:
                loc = get(node_id)
            except KeyError:
                continue
            if loc.valid():
                lat_lut2[i] = loc.lat
                lng_lut2[i] = loc.lon
                found2[i] = True
        lat_lut, lng_lut = lat_lut2, lng_lut2
    lat = lat_lut[inverse2]
    lng = lng_lut[inverse2]
    ways.poly_lat = array("f")
    ways.poly_lat.frombytes(lat.astype(np.float32).tobytes())
    ways.poly_lng = array("f")
    ways.poly_lng.frombytes(lng.astype(np.float32).tobytes())
    del missing  # 仅诊断用途


def drop_ways_with_refs(
    ways: WayRecords,
    platform_ways: list[tuple[int, int, tuple[str, ...]]],
    bad_points: np.ndarray,
) -> None:
    """剔除引用了坏点的 way（就地重排列）。"""
    if not bad_points.any():
        return
    poly_counts = np.frombuffer(bytes(ways.poly_counts), np.int64)
    poly_way = np.repeat(np.arange(len(poly_counts)), poly_counts)
    bad_ways = np.unique(poly_way[bad_points])
    keep = np.ones(len(poly_counts), bool)
    keep[bad_ways] = False
    keep_idx = np.flatnonzero(keep)
    remap = np.full(len(poly_counts), -1, np.int64)
    remap[keep_idx] = np.arange(len(keep_idx))
    point_keep = np.repeat(keep, poly_counts)

    for name, code in (
        ("osm_id", "q"), ("foot", "b"), ("bike", "b"), ("car", "b"),
        ("oneway_car", "b"), ("oneway_bike", "b"), ("oneway_reverse", "b"),
        ("speed_kmh", "h"), ("from_level", "b"), ("to_level", "b"),
        ("elevator", "b"), ("steps", "b"), ("ramp", "b"), ("big_street", "b"),
        ("motor_vehicle_no", "b"), ("sidewalk_separate", "b"),
        ("is_destination", "b"), ("is_platform", "b"), ("name_idx", "i"),
    ):
        buf = getattr(ways, name)
        kept = np.frombuffer(bytes(buf), DTYPE_OF_TYPECODE[code])[keep]
        setattr(ways, name, frombytes(code, kept))
    kept_counts = poly_counts[keep]
    ways.poly_counts = frombytes("q", kept_counts)
    for name in ("poly_refs",):
        buf = getattr(ways, name)
        kept = np.frombuffer(bytes(buf), np.int64)[point_keep]
        setattr(ways, name, frombytes("q", kept))

    new_platforms: list[tuple[int, int, tuple[str, ...]]] = []
    for way_idx, lvl, names in platform_ways:
        new_idx = int(remap[way_idx])
        if new_idx >= 0:
            new_platforms.append((new_idx, lvl, names))
    platform_ways[:] = new_platforms


def collect_parallel(
    pbf: Path, shards: int
) -> tuple[
    NodeRecords,
    list[tuple[int, tuple[str, ...]]],
    dict[str, int],
    WayRecords,
    dict[int, int],
    list[tuple[int, int, tuple[str, ...]]],
]:
    """多进程收集：way 分片（轻量）+ 父进程 C++ 位置索引并行 + 节点标签分片。"""
    import multiprocessing

    ctx = multiprocessing.get_context("spawn")
    with ctx.Pool(processes=shards) as pool:
        way_async = pool.starmap_async(
            collect_ways_shard, [(pbf, k, shards) for k in range(shards)]
        )
        idx = build_location_index(pbf)
        way_results = way_async.get()
        node_results = pool.starmap(
            collect_node_tags, [(pbf, k, shards) for k in range(shards)]
        )

    nodes = merge_node_records([r[0] for r in node_results])
    platform_nodes = [p for r in node_results for p in r[1]]

    way_parts = [
        (r[0], r[1], r[2], r[3]) for r in way_results
    ]
    ways, elev_bits, platform_ways, names_index = merge_way_results(way_parts)
    resolve_poly_coords(ways, platform_ways, idx)
    return nodes, platform_nodes, names_index, ways, elev_bits, platform_ways


def merge_node_records(records: list[NodeRecords]) -> NodeRecords:
    """拼接节点分片（顺序随后统一排序）。"""
    merged = NodeRecords.create()
    for r in records:
        merged.ids.extend(r.ids)
        merged.foot.extend(r.foot)
        merged.bike.extend(r.bike)
        merged.car.extend(r.car)
        merged.elevator.extend(r.elevator)
        merged.platform.extend(r.platform)
        merged.level_bits.extend(r.level_bits)
    return merged


from numpy.typing import DTypeLike as DTypeArg  # noqa: TC001  (类型别名)


def col(records: list[WayRecords], name: str, dtype: DTypeArg) -> np.ndarray:
    """拼接某 way 列（numpy）。"""
    parts = [np.frombuffer(bytes(getattr(r, name)), dtype) for r in records]
    return np.concatenate(parts)


DTYPE_OF_TYPECODE: dict[str, DTypeArg] = {
    "q": np.int64,
    "Q": np.uint64,
    "b": np.int8,
    "h": np.int16,
    "i": np.int32,
    "f": np.float32,
}


def frombytes(typecode: str, data: np.ndarray) -> array[int]:
    """numpy -> array.array（零 Python 对象开销）。"""
    out = array(typecode)
    out.frombytes(data.astype(DTYPE_OF_TYPECODE[typecode]).tobytes())
    return out


def merge_way_results(
    way_results: list[tuple[WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]], dict[str, int]]]
) -> tuple[WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]], dict[str, int]]:
    """归并 way 分片：按 osm id 排序重建所有列（含折线展开与名称重映射）。"""
    records = [r[0] for r in way_results]
    counts = np.array([r.n_ways() for r in records], np.int64)
    bases = np.concatenate(([0], np.cumsum(counts)))
    n_ways = int(counts.sum())

    osm_ids = col(records, "osm_id", np.int64)
    order = np.argsort(osm_ids, kind="stable")
    final_pos = np.empty(n_ways, np.int64)
    final_pos[order] = np.arange(n_ways)

    has_poly_coords = any(len(r.poly_lat) > 0 for r in records)
    poly_counts = col(records, "poly_counts", np.int64)
    final_counts = poly_counts[order]
    offsets = np.concatenate(([0], np.cumsum(poly_counts)[:-1]))
    point_perm = np.repeat(offsets[order], final_counts) + ranges(final_counts)

    def gather(name: str, dtype: DTypeArg, typecode: str) -> array[int]:
        return frombytes(typecode, col(records, name, dtype)[order])

    def gather_points(name: str, dtype: DTypeArg, typecode: str) -> array[int]:
        return frombytes(typecode, col(records, name, dtype)[point_perm])

    def gather_float(name: str) -> array[float]:
        out = array("f")
        out.frombytes(col(records, name, np.float32)[point_perm].tobytes())
        return out

    # 名称重映射（shard 局部表 -> 全局表）
    names_global: dict[str, int] = {}
    local_maps: list[np.ndarray] = []
    for r in way_results:
        local_names = r[3]
        m = np.full(len(local_names), -1, np.int64)
        for name, local_idx in sorted(local_names.items(), key=lambda kv: kv[1]):
            m[local_idx] = names_global.setdefault(name, len(names_global))
        local_maps.append(m)

    name_idx = col(records, "name_idx", np.int32)
    remapped = np.full(n_ways, -1, np.int32)
    for s in range(len(records)):
        seg = slice(int(bases[s]), int(bases[s + 1]))
        v = name_idx[seg]
        mask = v >= 0
        if mask.any():
            remapped[seg] = np.where(mask, local_maps[s][np.maximum(v, 0)], -1)
    name_idx_final = remapped[order]

    ways = WayRecords(
        osm_id=gather("osm_id", np.int64, "q"),
        foot=gather("foot", np.int8, "b"),
        bike=gather("bike", np.int8, "b"),
        car=gather("car", np.int8, "b"),
        oneway_car=gather("oneway_car", np.int8, "b"),
        oneway_bike=gather("oneway_bike", np.int8, "b"),
        oneway_reverse=gather("oneway_reverse", np.int8, "b"),
        speed_kmh=gather("speed_kmh", np.int16, "h"),
        from_level=gather("from_level", np.int8, "b"),
        to_level=gather("to_level", np.int8, "b"),
        elevator=gather("elevator", np.int8, "b"),
        steps=gather("steps", np.int8, "b"),
        ramp=gather("ramp", np.int8, "b"),
        big_street=gather("big_street", np.int8, "b"),
        motor_vehicle_no=gather("motor_vehicle_no", np.int8, "b"),
        sidewalk_separate=gather("sidewalk_separate", np.int8, "b"),
        is_destination=gather("is_destination", np.int8, "b"),
        is_platform=gather("is_platform", np.int8, "b"),
        name_idx=frombytes("i", name_idx_final),
        poly_counts=frombytes("q", final_counts),
        poly_lat=gather_float("poly_lat") if has_poly_coords else array("f"),
        poly_lng=gather_float("poly_lng") if has_poly_coords else array("f"),
        poly_refs=gather_points("poly_refs", np.int64, "q"),
    )

    # 平台 way 引用：局部下标 -> 最终下标
    platform_ways: list[tuple[int, int, tuple[str, ...]]] = []
    for s, r in enumerate(way_results):
        base = int(bases[s])
        for local, lvl, names in r[2]:
            platform_ways.append((int(final_pos[base + local]), lvl, names))

    # 电梯 way 楼层合并
    elev_bits: dict[int, int] = {}
    for r in way_results:
        for node_id, bits in r[1].items():
            elev_bits[node_id] = elev_bits.get(node_id, 0) | bits
    return ways, elev_bits, platform_ways, names_global

