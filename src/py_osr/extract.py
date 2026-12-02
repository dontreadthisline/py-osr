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


def _append_node(
    nodes: _NodeRecords,
    platform_nodes: list[tuple[int, tuple[str, ...]]],
    obj: osmium.osm.Node,
) -> None:
    """节点标签公共处理。"""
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


def _collect_node_tags(
    pbf: Path, shard: int = 0, shards: int = 1
) -> tuple[_NodeRecords, list[tuple[int, tuple[str, ...]]]]:
    """节点标签 pass（可按全局序号取模分片）：返回（收集器, 平台节点 (id, names)）。"""
    nodes = _NodeRecords.create()
    platform_nodes: list[tuple[int, tuple[str, ...]]] = []
    fp = (
        osmium.FileProcessor(str(pbf))
        .with_filter(osmium.filter.EntityFilter(osmium.osm.osm_entity_bits.NODE))
        .with_filter(osmium.filter.EmptyTagFilter())
    )
    for i, obj in enumerate(fp):
        if i % shards != shard:
            continue
        if not isinstance(obj, osmium.osm.Node):
            continue
        _append_node(nodes, platform_nodes, obj)
    return nodes, platform_nodes


def _sort_node_records(
    nodes: _NodeRecords, platform_nodes: list[tuple[int, tuple[str, ...]]]
) -> tuple[_NodeRecords, list[tuple[int, tuple[str, ...]]]]:
    """按 OSM id 升序排（join/searchsorted 依赖有序）。"""
    if len(nodes.ids) == 0:
        return nodes, platform_nodes
    order = np.argsort(np.frombuffer(bytes(nodes.ids), np.int64), kind="stable")
    reordered = _NodeRecords(
        ids=array("q", _take_i64(nodes.ids, order)),
        foot=array("b", _take_i8(nodes.foot, order)),
        bike=array("b", _take_i8(nodes.bike, order)),
        car=array("b", _take_i8(nodes.car, order)),
        elevator=array("b", _take_i8(nodes.elevator, order)),
        platform=array("b", _take_i8(nodes.platform, order)),
        level_bits=array("Q", _take_u64(nodes.level_bits, order)),
    )
    # platform_nodes 与 platform=True 的记录一一对应（原记录序）
    plat_flags = np.frombuffer(bytes(nodes.platform), np.int8).astype(bool)
    plat_records = np.flatnonzero(plat_flags)
    new_plat_records = order[plat_flags[order]]
    plat_pos = np.searchsorted(plat_records, new_plat_records)
    platforms = [platform_nodes[j] for j in plat_pos.tolist()]
    return reordered, platforms


def _take_i64(buf: array[int], order: np.ndarray) -> list[int]:
    """int64 数组按序取值。"""
    values: list[int] = np.frombuffer(bytes(buf), np.int64)[order].tolist()
    return values


def _take_i8(buf: array[int], order: np.ndarray) -> list[int]:
    """int8 数组按序取值。"""
    values: list[int] = np.frombuffer(bytes(buf), np.int8)[order].tolist()
    return values


def _take_u64(buf: array[int], order: np.ndarray) -> list[int]:
    """uint64 数组按序取值。"""
    values: list[int] = np.frombuffer(bytes(buf), np.uint64)[order].tolist()
    return values


def _append_way(
    ways: _WayRecords,
    obj: osmium.osm.Way,
    t: TagSet,
    refs: osmium.osm.WayNodeList,
    coords: tuple[array[float], array[float]] | None,
    elevator_bits: dict[int, int],
    platform_ways: list[tuple[int, int, tuple[str, ...]]],
    names_index: dict[str, int],
) -> bool:
    """way 公共处理：coords=None 表示分片模式（坐标由父进程向量化解析）。"""
    if len(refs) < 2:
        return False
    if t.is_elevator:
        if refs[0].ref != refs[-1].ref:
            return False  # way 电梯必须是环
        elevator_bits[refs[0].ref] = t.level_bits
    if not way_is_routable(t):
        return False

    ids = array("q")
    for nr in refs:
        ids.append(nr.ref)
    if coords is not None:
        lat, lng = coords
        ways.poly_lat.extend(lat)
        ways.poly_lng.extend(lng)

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
    ways.poly_counts.append(len(ids))
    ways.poly_refs.extend(ids)

    if is_platform:
        platform_ways.append(
            (ways.n_ways() - 1, from_lvl, tuple(x for x in (t.name, t.ref) if x))
        )
    return True


def _collect_ways(
    pbf: Path,
    names_index: dict[str, int],
    shard: int = 0,
    shards: int = 1,
    with_coords: bool = True,
) -> tuple[_WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]]]:
    """way pass：with_coords=False 时子进程不建位置索引（坐标由父进程解析）。"""
    ways = _WayRecords.create()
    elevator_bits: dict[int, int] = {}
    platform_ways: list[tuple[int, int, tuple[str, ...]]] = []
    fp = osmium.FileProcessor(str(pbf)).with_filter(
        osmium.filter.EntityFilter(osmium.osm.osm_entity_bits.WAY)
    )
    if with_coords:
        fp = fp.with_locations("sparse_mem_array")
    skipped = 0
    for i, obj in enumerate(fp):
        if i % shards != shard:
            continue
        if not isinstance(obj, osmium.osm.Way):
            continue
        refs = obj.nodes
        t = parse_tags(_obj_tags(obj), ObjType.WAY)
        if not with_coords:
            _append_way(ways, obj, t, refs, None, elevator_bits, platform_ways, names_index)
            continue
        lat = array("f")
        lng = array("f")
        valid = True
        for nr in refs:
            loc = nr.location
            if not loc.valid():
                valid = False
                break
            lat.append(loc.lat)
            lng.append(loc.lon)
        if not valid:
            skipped += 1
            continue
        _append_way(ways, obj, t, refs, (lat, lng), elevator_bits, platform_ways, names_index)

    if skipped:
        print(f"osr: skipped {skipped} ways with invalid node locations")
    return ways, elevator_bits, platform_ways


def _ranges(counts: np.ndarray) -> np.ndarray:
    """组内 0..k-1 偏移。"""
    total = int(counts.sum())
    out = np.arange(total, dtype=np.int64)
    starts = np.asarray(np.concatenate(([0], np.cumsum(counts)[:-1])), dtype=np.int64)
    return out - np.repeat(starts, counts)


def _connected_components(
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
    idx = np.repeat(base, counts) + _ranges(counts) + 1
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


def extract(pbf: Path, out_dir: Path, shards: int = 1) -> RoutingGraph:
    """抽取 PBF 到 out_dir（目录重建），返回 RoutingGraph 并落盘。

    shards > 1 时节点/way 两遍扫描按全局序号取模分片到多进程（每个子进程
    独立完整扫描文件以获得 locations，代价是内存与 IO 按进程数增长）。
    """
    if out_dir.exists():
        shutil.rmtree(out_dir)
    t0 = time.perf_counter()
    print(f"osr: extracting {pbf} -> {out_dir} (shards={shards})")

    if shards <= 1:
        nodes, platform_nodes = _collect_node_tags(pbf)
        names_index: dict[str, int] = {}
        ways, elev_way_bits, platform_ways = _collect_ways(pbf, names_index)
    else:
        nodes, platform_nodes, names_index, ways, elev_way_bits, platform_ways = (
            _collect_parallel(pbf, shards)
        )

    nodes, platform_nodes = _sort_node_records(nodes, platform_nodes)
    t1 = time.perf_counter()
    print(f"osr: node tag pass: {t1 - t0:.1f}s, {len(nodes.ids)} tagged nodes")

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


def _collect_ways_shard(
    pbf: Path, shard: int, shards: int
) -> tuple[_WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]], dict[str, int]]:
    """way 分片子进程入口（轻量：不带坐标，父进程统一解析）。"""
    names_local: dict[str, int] = {}
    ways, elev_bits, platform_ways = _collect_ways(
        pbf, names_local, shard, shards, with_coords=False
    )
    return ways, elev_bits, platform_ways, names_local


def _build_location_index(pbf: Path) -> "osmium.index.LocationTable":
    """纯 C++ 位置索引 pass（NodeLocationsForWays，无 Python 对象开销）。"""
    idx = osmium.index.create_map("sparse_mem_array")
    nlw = osmium.NodeLocationsForWays(idx)
    osmium.apply(osmium.io.Reader(str(pbf)), nlw)
    return idx


def _resolve_poly_coords(
    ways: _WayRecords,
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
        _drop_ways_with_refs(ways, platform_ways, np.isin(refs, missing_ids))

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


def _drop_ways_with_refs(
    ways: _WayRecords,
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
        kept = np.frombuffer(bytes(buf), _DTYPE_OF_TYPECODE[code])[keep]
        setattr(ways, name, _frombytes(code, kept))
    kept_counts = poly_counts[keep]
    ways.poly_counts = _frombytes("q", kept_counts)
    for name in ("poly_refs",):
        buf = getattr(ways, name)
        kept = np.frombuffer(bytes(buf), np.int64)[point_keep]
        setattr(ways, name, _frombytes("q", kept))

    new_platforms: list[tuple[int, int, tuple[str, ...]]] = []
    for way_idx, lvl, names in platform_ways:
        new_idx = int(remap[way_idx])
        if new_idx >= 0:
            new_platforms.append((new_idx, lvl, names))
    platform_ways[:] = new_platforms


def _collect_parallel(
    pbf: Path, shards: int
) -> tuple[
    _NodeRecords,
    list[tuple[int, tuple[str, ...]]],
    dict[str, int],
    _WayRecords,
    dict[int, int],
    list[tuple[int, int, tuple[str, ...]]],
]:
    """多进程收集：way 分片（轻量）+ 父进程 C++ 位置索引并行 + 节点标签分片。"""
    import multiprocessing

    ctx = multiprocessing.get_context("spawn")
    with ctx.Pool(processes=shards) as pool:
        way_async = pool.starmap_async(
            _collect_ways_shard, [(pbf, k, shards) for k in range(shards)]
        )
        idx = _build_location_index(pbf)
        way_results = way_async.get()
        node_results = pool.starmap(
            _collect_node_tags, [(pbf, k, shards) for k in range(shards)]
        )

    nodes = _merge_node_records([r[0] for r in node_results])
    platform_nodes = [p for r in node_results for p in r[1]]

    way_parts = [
        (r[0], r[1], r[2], r[3]) for r in way_results
    ]
    ways, elev_bits, platform_ways, names_index = _merge_way_results(way_parts)
    _resolve_poly_coords(ways, platform_ways, idx)
    return nodes, platform_nodes, names_index, ways, elev_bits, platform_ways


def _merge_node_records(records: list[_NodeRecords]) -> _NodeRecords:
    """拼接节点分片（顺序随后统一排序）。"""
    merged = _NodeRecords.create()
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


def _col(records: list[_WayRecords], name: str, dtype: DTypeArg) -> np.ndarray:
    """拼接某 way 列（numpy）。"""
    parts = [np.frombuffer(bytes(getattr(r, name)), dtype) for r in records]
    return np.concatenate(parts)


_DTYPE_OF_TYPECODE: dict[str, DTypeArg] = {
    "q": np.int64,
    "Q": np.uint64,
    "b": np.int8,
    "h": np.int16,
    "i": np.int32,
    "f": np.float32,
}


def _frombytes(typecode: str, data: np.ndarray) -> array[int]:
    """numpy -> array.array（零 Python 对象开销）。"""
    out = array(typecode)
    out.frombytes(data.astype(_DTYPE_OF_TYPECODE[typecode]).tobytes())
    return out


def _merge_way_results(
    way_results: list[tuple[_WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]], dict[str, int]]]
) -> tuple[_WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]], dict[str, int]]:
    """归并 way 分片：按 osm id 排序重建所有列（含折线展开与名称重映射）。"""
    records = [r[0] for r in way_results]
    counts = np.array([r.n_ways() for r in records], np.int64)
    bases = np.concatenate(([0], np.cumsum(counts)))
    n_ways = int(counts.sum())

    osm_ids = _col(records, "osm_id", np.int64)
    order = np.argsort(osm_ids, kind="stable")
    final_pos = np.empty(n_ways, np.int64)
    final_pos[order] = np.arange(n_ways)

    has_poly_coords = any(len(r.poly_lat) > 0 for r in records)
    poly_counts = _col(records, "poly_counts", np.int64)
    final_counts = poly_counts[order]
    offsets = np.concatenate(([0], np.cumsum(poly_counts)[:-1]))
    point_perm = np.repeat(offsets[order], final_counts) + _ranges(final_counts)

    def gather(name: str, dtype: DTypeArg, typecode: str) -> array[int]:
        return _frombytes(typecode, _col(records, name, dtype)[order])

    def gather_points(name: str, dtype: DTypeArg, typecode: str) -> array[int]:
        return _frombytes(typecode, _col(records, name, dtype)[point_perm])

    def gather_float(name: str) -> array[float]:
        out = array("f")
        out.frombytes(_col(records, name, np.float32)[point_perm].tobytes())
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

    name_idx = _col(records, "name_idx", np.int32)
    remapped = np.full(n_ways, -1, np.int32)
    for s in range(len(records)):
        seg = slice(int(bases[s]), int(bases[s + 1]))
        v = name_idx[seg]
        mask = v >= 0
        if mask.any():
            remapped[seg] = np.where(mask, local_maps[s][np.maximum(v, 0)], -1)
    name_idx_final = remapped[order]

    ways = _WayRecords(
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
        name_idx=_frombytes("i", name_idx_final),
        poly_counts=_frombytes("q", final_counts),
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

    way_component = _connected_components(node_ways_ptr, node_ways_data, n_ways)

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
