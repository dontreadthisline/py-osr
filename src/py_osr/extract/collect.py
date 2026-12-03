"""osmium 遍历与收集器（extract 子包：节点标签 / way / 位置索引）。

分片模式（with_coords=False）不在子进程构建 osmium 位置索引：
坐标由父进程 C++ 索引统一解析（见 merge.resolve_poly_coords）。
"""

from array import array
from dataclasses import dataclass
from pathlib import Path

import osmium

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


@dataclass(slots=True)
class NodeRecords:
    """节点 pass 收集器（紧凑 array.array）。"""

    ids: array[int]
    foot: array[int]
    bike: array[int]
    car: array[int]
    elevator: array[int]
    platform: array[int]
    level_bits: array[int]

    @classmethod
    def create(cls) -> "NodeRecords":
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
class WayRecords:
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
    def create(cls) -> "WayRecords":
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


def obj_tags(obj: object) -> list[tuple[str, str]]:
    """osmium 对象 -> (key, value) 列表。"""
    return [(t.k, t.v) for t in obj.tags]  # type: ignore[attr-defined]


def append_node(
    nodes: NodeRecords,
    platform_nodes: list[tuple[int, tuple[str, ...]]],
    obj: osmium.osm.Node,
) -> None:
    """节点标签公共处理。"""
    t = parse_tags(obj_tags(obj), ObjType.NODE)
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


def collect_node_tags(
    pbf: Path, shard: int = 0, shards: int = 1
) -> tuple[NodeRecords, list[tuple[int, tuple[str, ...]]]]:
    """节点标签 pass（可按全局序号取模分片）：返回（收集器, 平台节点 (id, names)）。"""
    nodes = NodeRecords.create()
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
        append_node(nodes, platform_nodes, obj)
    return nodes, platform_nodes


def append_way(
    ways: WayRecords,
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


def collect_ways(
    pbf: Path,
    names_index: dict[str, int],
    shard: int = 0,
    shards: int = 1,
    with_coords: bool = True,
) -> tuple[WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]]]:
    """way pass：with_coords=False 时子进程不建位置索引（坐标由父进程解析）。"""
    ways = WayRecords.create()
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
        t = parse_tags(obj_tags(obj), ObjType.WAY)
        if not with_coords:
            append_way(ways, obj, t, refs, None, elevator_bits, platform_ways, names_index)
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
        append_way(ways, obj, t, refs, (lat, lng), elevator_bits, platform_ways, names_index)

    if skipped:
        print(f"osr: skipped {skipped} ways with invalid node locations")
    return ways, elevator_bits, platform_ways


def collect_ways_shard(
    pbf: Path, shard: int, shards: int
) -> tuple[WayRecords, dict[int, int], list[tuple[int, int, tuple[str, ...]]], dict[str, int]]:
    """way 分片子进程入口（轻量：不带坐标，父进程统一解析）。"""
    names_local: dict[str, int] = {}
    ways, elev_bits, platform_ways = collect_ways(
        pbf, names_local, shard, shards, with_coords=False
    )
    return ways, elev_bits, platform_ways, names_local


def build_location_index(pbf: Path) -> "osmium.index.LocationTable":
    """纯 C++ 位置索引 pass（NodeLocationsForWays，无 Python 对象开销）。"""
    idx = osmium.index.create_map("sparse_mem_array")
    nlw = osmium.NodeLocationsForWays(idx)
    osmium.apply(osmium.io.Reader(str(pbf)), nlw)
    return idx

