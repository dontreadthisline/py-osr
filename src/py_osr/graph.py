"""路由图数据结构（对应 osr ways::routing 的 CSR 重写）。

设计：所有关系数据都是扁平 numpy CSR 数组，无指针/对象图；
RoutingGraph 本身不可变，访问器是纯函数式切片。
"""

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal

import numpy as np

from py_osr.types import (
    INVALID,
    F32Array,
    I32Array,
    I64Array,
    U8Array,
    U16Array,
    U32Array,
    U64Array,
    BoolArray,
)

type NodeWay = tuple[int, int]
"""(way_idx, 该节点在 way_nodes 中的位置)。"""

_FORMAT_VERSION = 1


@dataclass(frozen=True)
class RoutingGraph:
    """抽取产物的内存表示（不可变容器）。"""

    n_nodes: int
    n_ways: int

    node_lat: F32Array
    node_lng: F32Array
    node_foot: BoolArray
    node_bike: BoolArray
    node_car: BoolArray
    node_elevator: BoolArray
    node_from_level: U8Array
    node_to_level: U8Array
    node_multi_level: BoolArray

    elev_node: U32Array
    """多楼层电梯节点（升序）。"""
    elev_bits: U64Array
    """与 elev_node 对齐的楼层 bit 集。"""

    way_osm_id: I64Array
    way_name_idx: I32Array

    way_foot: BoolArray
    way_bike: BoolArray
    way_car: BoolArray
    way_oneway_car: BoolArray
    way_oneway_bike: BoolArray
    way_oneway_reverse: BoolArray
    way_speed_kmh: U16Array
    way_from_level: U8Array
    way_to_level: U8Array
    way_elevator: BoolArray
    way_steps: BoolArray
    way_ramp: BoolArray
    way_big_street: BoolArray
    way_motor_vehicle_no: BoolArray
    way_sidewalk_separate: BoolArray
    way_is_destination: BoolArray
    way_is_platform: BoolArray
    way_component: U32Array

    way_bbox: F32Array
    """shape (n_ways, 4)：[min_lng, min_lat, max_lng, max_lat]。"""

    way_nodes_ptr: I64Array
    way_nodes_data: U32Array
    way_node_point_data: U32Array
    """与 way_nodes_data 对齐：每个路由节点在 polyline 中的点下标。"""
    way_dist_ptr: I64Array
    way_dist_data: U32Array
    """way 内相邻路由节点间距（米），dists[i] = nodes[i] -> nodes[i+1]。"""

    node_ways_ptr: I64Array
    node_ways_data: U32Array
    node_in_way_data: U32Array

    poly_ptr: I64Array
    poly_lat: F32Array
    poly_lng: F32Array
    poly_node: U32Array
    """每个 polyline 点的路由节点（INVALID 表示普通点）。"""

    names: tuple[str, ...] = ()
    """way 名称表（way_name_idx 索引）。"""

    platform_kind: U8Array = field(default_factory=lambda: np.empty(0, np.uint8))
    """0=node, 1=way。"""
    platform_ref: U32Array = field(default_factory=lambda: np.empty(0, np.uint32))
    platform_level: U8Array = field(default_factory=lambda: np.empty(0, np.uint8))
    platform_names: tuple[tuple[str, ...], ...] = ()

    # ---- 访问器（全部为切片视图，O(1)） ----

    def way_nodes(self, way: int) -> U32Array:
        """way 的路由节点序列。"""
        return self.way_nodes_data[self.way_nodes_ptr[way] : self.way_nodes_ptr[way + 1]]

    def way_node_points(self, way: int) -> U32Array:
        """way 各路由节点对应的 polyline 点下标。"""
        return self.way_node_point_data[self.way_nodes_ptr[way] : self.way_nodes_ptr[way + 1]]

    def way_dists(self, way: int) -> U32Array:
        """way 内相邻路由节点间距（米）。"""
        return self.way_dist_data[self.way_dist_ptr[way] : self.way_dist_ptr[way + 1]]

    def way_node_dist(self, way: int, seg: int) -> int:
        """第 seg 段（nodes[seg] -> nodes[seg+1]）的距离（米）。"""
        return int(self.way_dist_data[self.way_dist_ptr[way] + seg])

    def node_ways(self, node: int) -> tuple[U32Array, U32Array]:
        """节点参与的 (ways, 节点在 way 内位置)。"""
        lo, hi = self.node_ways_ptr[node], self.node_ways_ptr[node + 1]
        return (self.node_ways_data[lo:hi], self.node_in_way_data[lo:hi])

    def polyline(self, way: int) -> tuple[F32Array, F32Array]:
        """way 的 (lat, lng) 折线。"""
        lo, hi = self.poly_ptr[way], self.poly_ptr[way + 1]
        return (self.poly_lat[lo:hi], self.poly_lng[lo:hi])

    def node_pos(self, node: int) -> tuple[float, float]:
        """路由节点坐标 (lat, lng)。"""
        return (float(self.node_lat[node]), float(self.node_lng[node]))

    def point_to_way(self) -> U32Array:
        """每个折线点所属的 way 下标（惰性计算）。"""
        counts = self.poly_ptr[1:] - self.poly_ptr[:-1]
        return np.repeat(np.arange(self.n_ways, dtype=np.uint32), counts)

    def way_is_loop(self, way: int) -> bool:
        """首尾路由节点相同（环路）。"""
        nodes = self.way_nodes(way)
        return len(nodes) >= 2 and nodes[0] == nodes[-1]

    def elevator_bits(self, node: int) -> int:
        """多楼层电梯节点的楼层 bit 集；非多楼层返回 0。"""
        idx = int(np.searchsorted(self.elev_node, node))
        if idx < len(self.elev_node) and int(self.elev_node[idx]) == node:
            return int(self.elev_bits[idx])
        return 0

    def way_name(self, way: int) -> str:
        """way 名称（无则空串）。"""
        idx = int(self.way_name_idx[way])
        return self.names[idx] if idx >= 0 else ""

    def ways_in_bbox(self, min_lat: float, min_lng: float, max_lat: float, max_lng: float) -> U32Array:
        """bbox 相交的 way 下标（向量化的矩形相交判定）。"""
        if self.n_ways == 0:
            return np.empty(0, np.uint32)
        boxes = self.way_bbox
        mask = (
            (boxes[:, 0] <= max_lng)
            & (boxes[:, 1] <= max_lat)
            & (boxes[:, 2] >= min_lng)
            & (boxes[:, 3] >= min_lat)
        )
        return np.flatnonzero(mask).astype(np.uint32)

    # ---- 持久化 ----

    _ARRAY_FIELDS: tuple[str, ...] = (
        "node_lat",
        "node_lng",
        "node_foot",
        "node_bike",
        "node_car",
        "node_elevator",
        "node_from_level",
        "node_to_level",
        "node_multi_level",
        "elev_node",
        "elev_bits",
        "way_osm_id",
        "way_name_idx",
        "way_foot",
        "way_bike",
        "way_car",
        "way_oneway_car",
        "way_oneway_bike",
        "way_oneway_reverse",
        "way_speed_kmh",
        "way_from_level",
        "way_to_level",
        "way_elevator",
        "way_steps",
        "way_ramp",
        "way_big_street",
        "way_motor_vehicle_no",
        "way_sidewalk_separate",
        "way_is_destination",
        "way_is_platform",
        "way_component",
        "way_bbox",
        "way_nodes_ptr",
        "way_nodes_data",
        "way_node_point_data",
        "way_dist_ptr",
        "way_dist_data",
        "node_ways_ptr",
        "node_ways_data",
        "node_in_way_data",
        "poly_ptr",
        "poly_lat",
        "poly_lng",
        "poly_node",
        "platform_kind",
        "platform_ref",
        "platform_level",
    )

    def save(self, out_dir: Path) -> None:
        """写入目录（每数组一个 .npy + manifest.json）。"""
        out_dir.mkdir(parents=True, exist_ok=True)
        for name in self._ARRAY_FIELDS:
            np.save(out_dir / f"{name}.npy", np.asarray(getattr(self, name)))
        manifest = {
            "format_version": _FORMAT_VERSION,
            "n_nodes": self.n_nodes,
            "n_ways": self.n_ways,
            "names": list(self.names),
            "platform_names": [list(x) for x in self.platform_names],
        }
        (out_dir / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")

    @classmethod
    def load(cls, data_dir: Path) -> "RoutingGraph":
        """从目录加载（大数组走 mmap，按需转 RAM）。"""
        manifest = json.loads((data_dir / "manifest.json").read_text(encoding="utf-8"))
        if manifest["format_version"] != _FORMAT_VERSION:
            msg = f"unsupported graph format {manifest['format_version']}"
            raise ValueError(msg)
        mmap_fields = {"poly_lat", "poly_lng", "poly_node", "way_bbox"}
        arrays: dict[str, object] = {}
        for name in cls._ARRAY_FIELDS:
            mode: Literal["r"] | None = "r" if name in mmap_fields else None
            arrays[name] = np.load(data_dir / f"{name}.npy", mmap_mode=mode)
        return cls(
            n_nodes=int(manifest["n_nodes"]),
            n_ways=int(manifest["n_ways"]),
            names=tuple(manifest["names"]),
            platform_names=tuple(tuple(x) for x in manifest["platform_names"]),
            **arrays,  # type: ignore[arg-type]
        )
