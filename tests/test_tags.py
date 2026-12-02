"""标签解析与 profile 可达性测试。"""

from py_osr.tags import (
    ObjType,
    car_accessible,
    foot_accessible,
    bike_accessible,
    levels_from_bits,
    parse_levels,
    parse_speed_kmh,
    parse_tags,
    speed_limit_kmh,
)


def test_level_bits_roundtrip() -> None:
    """楼层编码：1 与 1.0 均命中 bit 37（level 1.0）。"""
    bits = parse_levels("1")
    assert bits == 1 << 37  # -8 + (37-1)/4 = 1.0
    assert levels_from_bits(bits) == (37, 37, False)
    assert parse_levels("1.0") == bits
    assert parse_levels("0") == 1 << 33
    assert parse_levels("1;2") == parse_levels("1") | parse_levels("2")


def test_level_multi() -> None:
    """多楼层（>2 个 bit）判定。"""
    bits = parse_levels("1;2;3")
    _, _, multi = levels_from_bits(bits)
    assert multi


def test_speed_parsing() -> None:
    """maxspeed 解析与档位量化。"""
    assert parse_speed_kmh("50") == 50
    assert parse_speed_kmh("30 mph") == 48
    assert parse_speed_kmh("walk") is None
    t = parse_tags([("highway", "residential"), ("maxspeed", "50")], ObjType.WAY)
    assert speed_limit_kmh(t) == 50
    t2 = parse_tags([("highway", "motorway")], ObjType.WAY)
    assert speed_limit_kmh(t2) == 100


def test_foot_accessible_defaults() -> None:
    """residential 默认步行可达；foot=no 不可达。"""
    t = parse_tags([("highway", "residential")], ObjType.WAY)
    assert foot_accessible(t, ObjType.WAY)
    t2 = parse_tags([("highway", "footway"), ("foot", "no")], ObjType.WAY)
    assert not foot_accessible(t2, ObjType.WAY)


def test_bike_accessible() -> None:
    """cycleway 可骑；motorway 不可骑。"""
    t = parse_tags([("highway", "cycleway")], ObjType.WAY)
    assert bike_accessible(t, ObjType.WAY)
    t2 = parse_tags([("highway", "motorway")], ObjType.WAY)
    assert not bike_accessible(t2, ObjType.WAY)


def test_car_accessible_oneway() -> None:
    """residential 可行；access=no 不可行。"""
    t = parse_tags([("highway", "residential")], ObjType.WAY)
    assert car_accessible(t, ObjType.WAY)
    t2 = parse_tags([("highway", "residential"), ("access", "no")], ObjType.WAY)
    assert not car_accessible(t2, ObjType.WAY)


def test_roundabout_implies_oneway() -> None:
    """junction=roundabout -> oneway。"""
    t = parse_tags([("highway", "residential"), ("junction", "roundabout")], ObjType.WAY)
    assert t.oneway
    assert not t.oneway_reverse


def test_oneway_minus_one() -> None:
    """oneway=-1 -> 反向单行。"""
    t = parse_tags([("highway", "residential"), ("oneway", "-1")], ObjType.WAY)
    assert t.oneway and t.oneway_reverse
    assert car_accessible(t, ObjType.WAY)


def test_node_barrier_blocks_all() -> None:
    """barrier=fence：foot 不可达，node 默认可达性。"""
    t = parse_tags([("barrier", "fence")], ObjType.NODE)
    assert not foot_accessible(t, ObjType.NODE)
    assert not bike_accessible(t, ObjType.NODE)
    assert not car_accessible(t, ObjType.NODE)
