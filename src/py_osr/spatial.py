"""空间索引：稀疏桶网格（纯 numpy，替代 C++ mm_rtree 与 scipy cKDTree）。

- 网格单元约 0.002 度（~220 m）；仅存非空单元（CSR：cell_keys + cell_ptr + point_ids）。
- 半径查询：扫查询点半径覆盖的单元（含 2 倍半径兜底超长直线段），向量过滤后逐点精化。
- 相比 cKDTree：省去 1.75 GB float64 副本，构建同为十余秒，查询同为毫秒级。

已知近似（见 docs/migration.md）：way 的最近距离在最近折线点的相邻段上计算。
"""

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from py_osr.graph import RoutingGraph
from py_osr.types import GeoPos, I64Array, U32Array, equirect_m

M_PER_DEG_LAT = 111_320.0

CELL_DEG = 0.002
"""网格单元边长（度）。"""

_LAT_OFF = 46_000
_LNG_OFF = 100_000
_LNG_SPAN = 200_000
"""cell key 编码偏移（lat_cell ∈ [-46k, 46k]，lng_cell ∈ [-100k, 100k]）。"""


def _cell_key(lat_cell: np.ndarray, lng_cell: np.ndarray) -> np.ndarray:
    """(lat_cell, lng_cell) -> int64 线性键。"""
    return (lat_cell.astype(np.int64) + _LAT_OFF) * _LNG_SPAN + (
        lng_cell.astype(np.int64) + _LNG_OFF
    )


@dataclass(frozen=True)
class WayHit:
    """一个候选 way 的匹配结果。"""

    way: int
    point_idx: int
    """way 内最近折线点下标（全局）。"""
    dist_to_way: float
    """米。"""
    segment: int
    """最近折线段（segment, segment+1）的下标（全局）。"""
    closest: GeoPos
    """投影点。"""


@dataclass
class PointIndex:
    """折线点网格索引（服务启动时构建一次）。"""

    cell_keys: I64Array
    cell_ptr: I64Array
    point_ids: U32Array
    point_way: U32Array
    point_lat: NDArray[np.float32]
    point_lng: NDArray[np.float32]
    poly_ptr: I64Array

    @classmethod
    def build(cls, g: RoutingGraph) -> "PointIndex":
        """从路由图构建（单次 argsort 分桶）。"""
        n = len(g.poly_lat)
        if n == 0:
            return cls(
                cell_keys=np.zeros(0, np.int64),
                cell_ptr=np.zeros(1, np.int64),
                point_ids=np.zeros(0, np.uint32),
                point_way=g.point_to_way(),
                point_lat=g.poly_lat,
                point_lng=g.poly_lng,
                poly_ptr=np.asarray(g.poly_ptr),
            )
        lat_cell = np.floor(g.poly_lat.astype(np.float64) / CELL_DEG)
        lng_cell = np.floor(g.poly_lng.astype(np.float64) / CELL_DEG)
        keys = _cell_key(lat_cell, lng_cell)
        order = np.argsort(keys, kind="stable")
        sorted_keys = keys[order]
        change = np.empty(n, bool)
        change[0] = True
        np.not_equal(sorted_keys[1:], sorted_keys[:-1], out=change[1:])
        starts = np.flatnonzero(change)
        cell_keys = sorted_keys[starts]
        cell_ptr = np.concatenate((starts, np.array([n], np.int64)))
        point_ids = order.astype(np.uint32)
        del keys, sorted_keys, lat_cell, lng_cell
        return cls(
            cell_keys=cell_keys,
            cell_ptr=cell_ptr,
            point_ids=point_ids,
            point_way=g.point_to_way(),
            point_lat=g.poly_lat,
            point_lng=g.poly_lng,
            poly_ptr=np.asarray(g.poly_ptr),
        )

    def query(self, pos: GeoPos, radius_m: float) -> list[WayHit]:
        """查询 radius_m 内的候选 way（按距离升序）。"""
        scan_deg = (radius_m / M_PER_DEG_LAT) * 2.0  # 2 倍半径兜底长直线段
        lat_lo = np.floor((pos.lat - scan_deg) / CELL_DEG)
        lat_hi = np.floor((pos.lat + scan_deg) / CELL_DEG)
        lng_lo = np.floor((pos.lng - scan_deg) / CELL_DEG)
        lng_hi = np.floor((pos.lng + scan_deg) / CELL_DEG)
        n_lat = int(lat_hi - lat_lo) + 1
        n_lng = int(lng_hi - lng_lo) + 1
        if n_lat * n_lng > 4096:
            return []
        lat_cells = np.arange(lat_lo, lat_hi + 1)
        lng_cells = np.arange(lng_lo, lng_hi + 1)
        query_keys = _cell_key(
            np.repeat(lat_cells, n_lng), np.tile(lng_cells, n_lat)
        )
        pos_idx = np.searchsorted(self.cell_keys, query_keys)
        pos_idx_ok = pos_idx < len(self.cell_keys)
        clipped = np.minimum(pos_idx, max(len(self.cell_keys) - 1, 0))
        hit = pos_idx_ok & (self.cell_keys[clipped] == query_keys)
        ids = self._gather_points(clipped[hit])
        if len(ids) == 0:
            return []

        cos_lat = float(np.cos(np.radians(pos.lat)))
        plat = self.point_lat[ids]
        plng = self.point_lng[ids]
        dx = (plng - pos.lng) * (M_PER_DEG_LAT * cos_lat)
        dy = (plat - pos.lat) * M_PER_DEG_LAT
        dist = np.hypot(dx, dy)
        near = ids[dist <= radius_m * 2.0]
        if len(near) == 0:
            return []

        best: dict[int, WayHit] = {}
        for pt in near.tolist():
            way = int(self.point_way[pt])
            p = GeoPos(float(self.point_lat[pt]), float(self.point_lng[pt]))
            d = equirect_m(pos, p, cos_lat)
            hit_pt = _refine(self, pt, pos, cos_lat, d)
            if hit_pt.dist_to_way <= radius_m:
                cur = best.get(way)
                if cur is None or hit_pt.dist_to_way < cur.dist_to_way:
                    best[way] = hit_pt
        return sorted(best.values(), key=lambda h: h.dist_to_way)

    def _gather_points(self, cell_positions: NDArray[np.int64]) -> NDArray[np.uint32]:
        """收集命中单元内的点下标。"""
        if len(cell_positions) == 0:
            return np.zeros(0, np.uint32)
        lo = self.cell_ptr[cell_positions]
        hi = self.cell_ptr[cell_positions + 1]
        counts = (hi - lo).astype(np.int64)
        if int(counts.sum()) == 0:
            return np.zeros(0, np.uint32)
        idx = np.repeat(lo, counts) + _ranges(counts)
        out: NDArray[np.uint32] = self.point_ids[idx]
        return out


def _ranges(counts: np.ndarray) -> NDArray[np.int64]:
    """组内 0..k-1 偏移。"""
    total = int(counts.sum())
    out = np.arange(total, dtype=np.int64)
    starts = np.asarray(np.concatenate(([0], np.cumsum(counts)[:-1])), dtype=np.int64)
    result: NDArray[np.int64] = out - np.repeat(starts, counts)
    return result


def _refine(
    idx: PointIndex, pt: int, pos: GeoPos, cos_lat: float, point_dist: float
) -> WayHit:
    """在最近点的相邻段上计算精确（近似）距离与投影。"""
    way = int(idx.point_way[pt])
    way_lo = int(idx.poly_ptr[way])
    way_hi = int(idx.poly_ptr[way + 1]) - 1  # 有效段下标上界（含）
    best_d = point_dist
    best_seg = max(pt - 1, way_lo)
    best_proj = GeoPos(
        float(idx.point_lat[pt]),
        float(idx.point_lng[pt]),
    )
    for seg in (pt - 1, pt):
        if seg < way_lo or seg >= way_hi:
            continue
        a = GeoPos(float(idx.point_lat[seg]), float(idx.point_lng[seg]))
        b = GeoPos(float(idx.point_lat[seg + 1]), float(idx.point_lng[seg + 1]))
        d, proj = _point_segment_distance(pos, a, b, cos_lat)
        if d < best_d:
            best_d, best_seg, best_proj = d, seg, proj
    return WayHit(
        way=way,
        point_idx=pt,
        dist_to_way=best_d,
        segment=best_seg,
        closest=best_proj,
    )


def _point_segment_distance(
    p: GeoPos, a: GeoPos, b: GeoPos, cos_lat: float
) -> tuple[float, GeoPos]:
    """点到线段的等距圆柱距离（米）与投影点。"""
    ax = a.lng * cos_lat
    ay = a.lat
    bx = b.lng * cos_lat
    by = b.lat
    px = p.lng * cos_lat
    py = p.lat
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom == 0.0:
        return (equirect_m(p, a, cos_lat), a)
    t = ((px - ax) * dx + (py - ay) * dy) / denom
    t = min(max(t, 0.0), 1.0)
    qx = ax + t * dx
    qy = ay + t * dy
    proj = GeoPos(qy, qx / cos_lat if cos_lat != 0 else 0.0)
    return (equirect_m(p, proj, cos_lat), proj)
