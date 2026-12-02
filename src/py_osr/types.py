"""基础类型：坐标、楼层、方向、profile 枚举与 numpy 数组别名。

所有公开类型都可直接用于严格类型标注；不使用 dict[str, Any] 之类的逃生舱。
节点/way 索引在值层面用 int（np.uint32 语义域），数组层面用 NDArray 别名。
"""

from dataclasses import dataclass
from enum import Enum

import numpy as np
from numpy.typing import NDArray

type BoolArray = NDArray[np.bool_]
type U8Array = NDArray[np.uint8]
type U16Array = NDArray[np.uint16]
type U32Array = NDArray[np.uint32]
type U64Array = NDArray[np.uint64]
type I32Array = NDArray[np.int32]
type I64Array = NDArray[np.int64]
type F32Array = NDArray[np.float32]
type F64Array = NDArray[np.float64]
type F32XYArray = NDArray[np.float32]  # shape (n, 2) -> [lat, lng]

MIN_LEVEL = -8.0
MAX_LEVEL = 7.5

INVALID: int = 0xFFFFFFFF
"""路由节点无效哨兵。"""

INFEASIBLE: int = 0xFFFFFFFF
"""成本不可达哨兵（对应 C++ kInfeasible）。"""


class Direction(Enum):
    """行进方向。osr 语义：kForward/kBackward。"""

    FORWARD = 0
    BACKWARD = 1

    def flip(self) -> "Direction":
        """反方向。"""
        return Direction.BACKWARD if self is Direction.FORWARD else Direction.FORWARD


def flip(search_dir: Direction, d: Direction) -> Direction:
    """按搜索方向翻转：search_dir 为 forward 时原样返回，否则取反（对应 C++ flip(search_dir, dir)）。"""
    return d if search_dir is Direction.FORWARD else d.flip()


class Profile(Enum):
    """搜索 profile（对应 osr search_profile 的已迁移子集）。"""

    FOOT = "foot"
    WHEELCHAIR = "wheelchair"
    BIKE = "bike"
    CAR = "car"


class Mode(Enum):
    """输出 GeoJSON 中 path segment 的交通模式。"""

    FOOT = "foot"
    WHEELCHAIR = "wheelchair"
    BIKE = "bike"
    CAR = "car"


@dataclass(frozen=True, slots=True)
class Level:
    """osr level_t 的移植：6bit 楼层编码，v == 0 表示无楼层。

    float 语义：无楼层 -> 0.0；有楼层 -> -8 + (v - 1) / 4。
    """

    v: int = 0

    def to_float(self) -> float:
        """数值楼层（无楼层输出 0.0，与 C++ to_float 一致）。"""
        return 0.0 if self.v == 0 else MIN_LEVEL + (self.v - 1) / 4.0

    @property
    def is_none(self) -> bool:
        """是否缺省楼层。"""
        return self.v == 0

    @classmethod
    def from_float(cls, f: float) -> "Level":
        """由浮点楼层编码（越界截断到 [-8, 7.5]）。"""
        clamped = min(max(f, MIN_LEVEL), MAX_LEVEL)
        return cls(int(round((clamped - MIN_LEVEL) / 0.25)) + 1)

    @classmethod
    def from_code(cls, v: int) -> "Level":
        """由编码值构造。"""
        return cls(v)


NO_LEVEL = Level(0)


@dataclass(frozen=True, slots=True)
class GeoPos:
    """WGS84 坐标（度）。"""

    lat: float
    lng: float

    def as_pair(self) -> tuple[float, float]:
        """(lat, lng) 元组。"""
        return (self.lat, self.lng)


def haversine_m(a: GeoPos, b: GeoPos) -> float:
    """球面距离（米），对应 C++ geo::distance。"""
    lat1, lng1, lat2, lng2 = (
        np.radians(a.lat),
        np.radians(a.lng),
        np.radians(b.lat),
        np.radians(b.lng),
    )
    dlat = lat2 - lat1
    dlng = lng2 - lng1
    h = np.sin(dlat / 2.0) ** 2 + np.cos(lat1) * np.cos(lat2) * np.sin(dlng / 2.0) ** 2
    return float(6_371_000.0 * 2.0 * np.arcsin(np.sqrt(h)))


def equirect_m(a: GeoPos, b: GeoPos, cos_lat: float) -> float:
    """等距圆柱近似距离（米），用于匹配阶段的快速距离。"""
    x = (b.lng - a.lng) * 111_320.0 * cos_lat
    y = (b.lat - a.lat) * 110_574.0
    return float(np.hypot(x, y))
