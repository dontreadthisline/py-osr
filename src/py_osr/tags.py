"""OSM 标签解析与 profile 可达性判定（port of osr/extract/tags.h）。

纯函数：parse_tags -> TagSet（frozen），再由 foot/bike/car_accessible 判定。
条件限制、HGV、公交/铁路 profile 未迁移（见 docs/migration.md）。
"""

import math
import re
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from enum import Enum
from typing import TypedDict

from py_osr.types import MAX_LEVEL, MIN_LEVEL

type TagPair = tuple[str, str]


class Access(Enum):
    """白/黑名单覆盖（对应 osr override）。"""

    NONE = 0
    WHITELIST = 1
    BLACKLIST = 2


class ObjType(Enum):
    """标签所属对象类型（way/relation 与 node 的默认可达性不同）。"""

    NODE = 0
    WAY = 1
    RELATION = 2


_SPEED_RE = re.compile(r"^\s*([0-9]+(?:\.[0-9]+)?)\s*(.*?)\s*$")

_ROAD_FOOT_DEFAULT = frozenset(
    {
        "primary",
        "primary_link",
        "secondary",
        "secondary_link",
        "tertiary",
        "tertiary_link",
        "unclassified",
        "residential",
        "road",
        "living_street",
        "service",
        "track",
        "path",
        "steps",
        "pedestrian",
        "platform",
        "corridor",
        "footway",
        "pier",
    }
)

_ROAD_BIKE_DEFAULT = frozenset(
    {
        "cycleway",
        "primary",
        "primary_link",
        "secondary",
        "secondary_link",
        "tertiary",
        "tertiary_link",
        "residential",
        "unclassified",
        "living_street",
        "road",
        "service",
        "track",
        "path",
    }
)

_ROAD_CAR_DEFAULT = frozenset(
    {
        "motorway",
        "motorway_link",
        "trunk",
        "trunk_link",
        "primary",
        "primary_link",
        "secondary",
        "secondary_link",
        "tertiary",
        "tertiary_link",
        "residential",
        "living_street",
        "unclassified",
        "service",
    }
)

_BIG_STREET = frozenset(
    {
        "motorway",
        "motorway_link",
        "trunk",
        "trunk_link",
        "primary",
        "primary_link",
        "secondary",
        "secondary_link",
        "tertiary",
        "tertiary_link",
        "unclassified",
    }
)

# highway -> 默认限速（km/h）；无 name 的主干道更快（与 C++ 一致）。
_SPEED_BY_HIGHWAY: dict[str, int] = {
    "motorway": 100,
    "motorway_link": 45,
    "trunk": 85,
    "trunk_link": 40,
    "primary_link": 30,
    "secondary_link": 25,
    "tertiary_link": 20,
    "unclassified": 40,
    "residential": 20,
    "living_street": 10,
    "service": 20,
    "track": 12,
    "path": 13,
    "bus_guideway": 50,
    "busway": 50,
}

_SPEED_WITH_NAME: dict[str, int] = {
    "primary": 40,
    "secondary": 60,
    "tertiary": 40,
}


class TagKw(TypedDict, total=False):
    """TagSet 构造参数（保证 parse_tags 的严格类型检查）。"""

    highway: str
    railway: str
    route: str
    barrier: str
    foot: str
    bicycle: str
    access: Access
    vehicle: Access
    motor_vehicle: str
    motorcar: str
    maxspeed: str
    name: str
    ref: str
    is_route: bool
    is_ferry_route: bool
    oneway: bool
    oneway_reverse: bool
    oneway_bike_no: bool
    is_platform: bool
    is_parking: bool
    is_elevator: bool
    is_entrance: bool
    is_construction: bool
    is_ramp: bool
    has_incline: bool
    incline_down: bool
    is_destination: bool
    sidewalk_separate: bool
    landuse: bool
    level_bits: int


@dataclass(frozen=True, slots=True)
class TagSet:
    """路由相关 OSM 标签的归一化结果。"""

    highway: str = ""
    railway: str = ""
    route: str = ""
    barrier: str = ""
    foot: str = ""
    bicycle: str = ""
    access: Access = Access.NONE
    vehicle: Access = Access.NONE
    motor_vehicle: str = ""
    motorcar: str = ""
    maxspeed: str = ""
    name: str = ""
    ref: str = ""

    is_route: bool = False
    is_ferry_route: bool = False
    oneway: bool = False
    oneway_reverse: bool = False
    oneway_bike_no: bool = False  # oneway:bicycle=no
    is_platform: bool = False
    is_parking: bool = False
    is_elevator: bool = False
    is_entrance: bool = False
    is_construction: bool = False
    is_ramp: bool = False
    has_incline: bool = False
    incline_down: bool = False
    is_destination: bool = False
    sidewalk_separate: bool = False
    landuse: bool = False

    level_bits: int = 0
    """各楼层 bit 的并集；bit 下标 = Level.v。"""


def parse_levels(value: str) -> int:
    """解析 level 标签（分号分隔浮点，越界截断），返回楼层 bit 集。"""
    bits = 0
    for raw in value.split(";"):
        token = raw.strip()
        if not token:
            continue
        try:
            f = float(token)
        except ValueError:
            continue
        if not math.isfinite(f):
            continue
        clamped = min(max(f, MIN_LEVEL), MAX_LEVEL)
        bits |= 1 << (int(round((clamped - MIN_LEVEL) / 0.25)) + 1)
    return bits


def parse_speed_kmh(value: str) -> int | None:
    """解析 maxspeed（支持 mph/knots），失败返回 None。"""
    m = _SPEED_RE.match(value)
    if m is None:
        return None
    try:
        number = float(m.group(1))
    except ValueError:
        return None
    unit = m.group(2).lower()
    match unit:
        case "" | "km/h" | "kmh" | "kph" | "kmph":
            return int(number)
        case "mph":
            return int(number * 1.609344)
        case "knots":
            return int(number * 1.852)
        case _:
            return None


def _vehicle_override(value: str) -> Access:
    match value:
        case "private" | "delivery" | "no":
            return Access.BLACKLIST
        case "destination" | "permissive" | "yes":
            return Access.WHITELIST
    return Access.NONE


def _resolve_override(value: Access, default: bool) -> bool:
    """is_accessible 的核心公式：白名单或（默认可达且非黑名单）。"""
    if value is Access.WHITELIST:
        return True
    return default and value is not Access.BLACKLIST


def parse_tags(tags: Iterable[TagPair], obj_type: ObjType) -> TagSet:
    """从 (key, value) 序列构造 TagSet（纯函数）。"""
    kw: TagKw = {}
    level_bits = 0
    oneway_defined = False
    circular = False
    is_relation = obj_type is ObjType.RELATION

    for key, value in tags:
        match key:
            case "highway":
                kw["highway"] = value
                if value == "elevator":
                    kw["is_elevator"] = True
                elif value == "bus_stop":
                    kw["is_platform"] = True
            case "railway":
                kw["railway"] = value
            case "route":
                kw["route"] = value
                if value == "ferry":
                    kw["is_ferry_route"] = True
            case "type" if is_relation and value == "route":
                kw["is_route"] = True
            case "barrier":
                kw["barrier"] = value
            case "foot":
                kw["foot"] = value
            case "bicycle":
                kw["bicycle"] = value
            case "vehicle":
                kw["vehicle"] = _vehicle_override(value)
                if value == "destination":
                    kw["is_destination"] = True
            case "access":
                kw["access"] = _parse_access(value)
            case "motor_vehicle" | "motor_vehicle:forward":
                kw["motor_vehicle"] = value
                if value == "destination":
                    kw["is_destination"] = True
            case "motorcar":
                kw["motorcar"] = value
                if value == "destination":
                    kw["is_destination"] = True
            case "oneway":
                oneway_defined = True
                if value == "-1":
                    kw["oneway"] = True
                    kw["oneway_reverse"] = True
                elif value == "yes":
                    kw["oneway"] = True
            case "junction":
                if value == "roundabout":
                    kw["oneway"] = True
                elif value == "circular":
                    circular = True
            case "oneway:bicycle":
                kw["oneway_bike_no"] = value == "no"
            case "name":
                kw["name"] = value
            case "ref":
                kw["ref"] = value
            case "maxspeed":
                kw["maxspeed"] = value
            case "level" | "indoor:level":
                level_bits |= parse_levels(value)
            case "ramp":
                kw["is_ramp"] = value != "no"
            case "incline":
                kw["has_incline"] = True
                kw["incline_down"] = value == "down" or value.startswith("-")
            case "entrance":
                kw["is_entrance"] = True
            case "construction":
                kw["is_construction"] = True
            case "platform_edge":
                kw["is_platform"] = True
            case "public_transport" if value in ("platform", "stop_position"):
                kw["is_platform"] = True
            case "parking":
                kw["is_parking"] = True
            case "amenity" if value in ("parking", "parking_entrance"):
                kw["is_parking"] = True
            case "building":
                kw["landuse"] = True
                if value == "parking":
                    kw["is_parking"] = True
            case "landuse":
                kw["landuse"] = True
            case "sidewalk" | "sidewalk:both" | "sidewalk:left" | "sidewalk:right":
                if value == "separate":
                    kw["sidewalk_separate"] = True

    if circular and not oneway_defined:
        kw["oneway"] = True
    kw["level_bits"] = level_bits
    return TagSet(**kw)


def _parse_access(value: str) -> Access:
    match value:
        case "no" | "agricultural" | "forestry" | "emergency" | "delivery":
            return Access.BLACKLIST
        case "private":
            return Access.BLACKLIST
        case "designated" | "dismount" | "customers" | "permissive" | "yes":
            return Access.WHITELIST
    return Access.NONE


def foot_accessible(t: TagSet, obj_type: ObjType) -> bool:
    """foot profile 可达性（port of foot_profile::access_override + default_access）。"""
    if t.is_route or t.sidewalk_separate or t.is_ferry_route:
        return False
    if t.barrier in ("yes", "wall", "fence"):
        return False
    match t.foot:
        case "no" | "private" | "use_sidepath":
            return False
        case "yes" | "permissive" | "designated":
            return True
    if t.is_platform or t.is_parking:
        return True
    if t.access is Access.BLACKLIST:
        return False

    if obj_type in (ObjType.WAY, ObjType.RELATION):
        if t.is_elevator or t.is_parking:
            default = True
        else:
            default = t.highway in _ROAD_FOOT_DEFAULT
    else:
        default = True
    return default


def bike_accessible(t: TagSet, obj_type: ObjType) -> bool:
    """bike profile 可达性。"""
    if t.is_route or t.is_ferry_route:
        return False
    if t.barrier in ("yes", "wall", "fence"):
        return False
    match t.bicycle:
        case "no" | "private" | "optional_sidepath" | "use_sidepath":
            return False
        case "yes" | "permissive" | "designated":
            return True
    if t.access is Access.BLACKLIST:
        return False
    if t.vehicle is not Access.NONE:
        return _resolve_override(t.vehicle, _bike_default(t, obj_type))

    return _bike_default(t, obj_type)


def _bike_default(t: TagSet, obj_type: ObjType) -> bool:
    if obj_type in (ObjType.WAY, ObjType.RELATION):
        return t.highway in _ROAD_BIKE_DEFAULT
    return True


_CAR_PASSABLE_BARRIERS = frozenset(
    {
        "cattle_grid",
        "border_control",
        "toll_booth",
        "sally_port",
        "gate",
        "lift_gate",
        "no",
        "entrance",
        "coupure",
        "height_restrictor",
        "arch",
    }
)

_CAR_BLACKLIST = frozenset(
    {
        "private",
        "optional_sidepath",
        "agricultural",
        "forestry",
        "agricultural;forestry",
        "permit",
        "customers",
        "delivery",
        "no",
    }
)

_CAR_WHITELIST = frozenset({"designated", "permissive", "yes"})


def car_accessible(t: TagSet, obj_type: ObjType) -> bool:
    """car profile 可达性。"""
    if (
        t.access is Access.BLACKLIST
        or t.is_route
        or t.is_ferry_route
        or (obj_type is ObjType.WAY and t.highway == "")
    ):
        return False
    if t.access is Access.WHITELIST:
        return True
    if t.barrier and t.barrier not in _CAR_PASSABLE_BARRIERS:
        return False

    for tag in (t.motor_vehicle, t.motorcar):
        if tag in _CAR_BLACKLIST:
            return False
        if tag in _CAR_WHITELIST:
            return True

    if t.is_parking:
        return True
    if t.vehicle is not Access.NONE:
        return _resolve_override(t.vehicle, _car_default(t, obj_type))
    return _car_default(t, obj_type)


def _car_default(t: TagSet, obj_type: ObjType) -> bool:
    if obj_type in (ObjType.WAY, ObjType.RELATION):
        return t.highway in _ROAD_CAR_DEFAULT
    return True


def speed_limit_kmh(t: TagSet) -> int:
    """way 限速（km/h），量化到 osr 的档位 {10,20,30,50,60,80,100,120}。"""
    raw = parse_speed_kmh(t.maxspeed)
    if raw is None:
        base = _SPEED_WITH_NAME.get(t.highway) if t.name else None
        if base is None:
            base = _SPEED_BY_HIGHWAY.get(t.highway)
        if base is not None:
            raw = base
        else:
            match t.railway:
                case "rail" | "narrow_gauge":
                    raw = 80
                case "light_rail" | "subway":
                    raw = 50
                case "tram":
                    raw = 30
                case _:
                    raw = 10
    for limit in (10, 20, 30, 50, 60, 80, 100, 120):
        if raw <= limit:
            return limit
    return 120


def way_is_routable(t: TagSet) -> bool:
    """way 是否进入抽取（对应 way_handler 的前置过滤 + is_accessible）。"""
    if not t.is_elevator and not t.is_parking:
        if t.highway == "" and t.railway == "" and not t.is_ferry_route and not t.is_platform:
            return False
    accessible = (
        foot_accessible(t, ObjType.WAY)
        or bike_accessible(t, ObjType.WAY)
        or car_accessible(t, ObjType.WAY)
    )
    return accessible


def is_big_street(t: TagSet) -> bool:
    """主干道（foot cost 惩罚输入）。"""
    return t.highway in _BIG_STREET


def motor_vehicle_no(t: TagSet) -> bool:
    """motor_vehicle=no / vehicle 黑名单（foot/bike cost 微调输入）。"""
    return t.motor_vehicle == "no" or t.vehicle is Access.BLACKLIST


def levels_from_bits(bits: int) -> tuple[int, int, bool]:
    """(from, to, is_multi) —— 对应 C++ get_levels。from/to 为 Level.v 编码。"""
    if bits == 0:
        return (0, 0, False)
    from_lvl = 0
    to_lvl = 0
    n = 0
    for bit in range(64):
        if bits & (1 << bit):
            if from_lvl == 0:
                from_lvl = bit
            to_lvl = bit
            n += 1
    return (from_lvl, to_lvl, n > 2)


def iter_levels(value: str) -> Iterator[float]:
    """level 字符串 -> 浮点楼层迭代器。"""
    for raw in value.split(";"):
        token = raw.strip()
        if not token:
            continue
        try:
            yield float(token)
        except ValueError:
            continue
