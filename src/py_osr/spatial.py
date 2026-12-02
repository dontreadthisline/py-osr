"""空间索引：折线点 KDTree + way 候选查询（替代 C++ 的 mm_rtree）。

坐标采用等距圆柱近似：x = lng * cos(lat)、y = lat（单位：度）。
匹配距离按“纬度等效度数”比较（1 度纬度 ~ 111320 米）。

已知近似（详见 docs/migration.md）：
- way 的最近距离在最近折线点的相邻段上计算（超长直线段可能漏配，
  由匹配层的半径倍增重试兜底）；
- KDTree 为点索引而非 way bbox 索引，与 C++ rtree 语义略有差异。
"""

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
from scipy.spatial import cKDTree

from py_osr.graph import RoutingGraph
from py_osr.types import GeoPos, I64Array, U32Array, equirect_m

M_PER_DEG_LAT = 111_320.0


@dataclass(frozen=True)
class WayHit:
    """一个候选 way 的匹配结果。"""

    way: int
    point_idx: int
    """way 内最近折线点下标。"""
    dist_to_way: float
    """米。"""
    segment: int
    """最近折线段（segment, segment+1）的下标。"""
    closest: GeoPos
    """投影点。"""
    point_pos: GeoPos
    """最近折线点坐标。"""


@dataclass
class PointIndex:
    """折线点 KDTree 索引（服务启动时构建一次）。"""

    tree: cKDTree
    point_way: U32Array
    point_lat: NDArray[np.float32]
    point_lng: NDArray[np.float32]
    poly_ptr: I64Array

    @classmethod
    def build(cls, g: RoutingGraph) -> "PointIndex":
        """从路由图构建（全量折线点，float64 内存副本）。"""
        n = len(g.poly_lat)
        cos_lat = np.cos(np.radians(g.poly_lat.astype(np.float64)))
        coords = np.empty((n, 2), np.float64)
        coords[:, 0] = g.poly_lat.astype(np.float64)
        coords[:, 1] = g.poly_lng.astype(np.float64) * cos_lat
        tree = cKDTree(coords, balanced_tree=False, compact_nodes=False)
        return cls(
            tree=tree,
            point_way=g.point_to_way(),
            point_lat=g.poly_lat,
            point_lng=g.poly_lng,
            poly_ptr=np.asarray(g.poly_ptr),
        )

    def query(self, pos: GeoPos, radius_m: float) -> list[WayHit]:
        """查询 radius_m 内的候选 way（按距离升序）。"""
        radius_deg = radius_m / M_PER_DEG_LAT
        x = pos.lat
        y = pos.lng * float(np.cos(np.radians(pos.lat)))
        pts = self.tree.query_ball_point((x, y), r=radius_deg * 2.0)
        if len(pts) == 0:
            return []
        cos_lat = float(np.cos(np.radians(pos.lat)))
        best: dict[int, WayHit] = {}
        for pt in pts:
            pt = int(pt)
            way = int(self.point_way[pt])
            plat = float(self.point_lat[pt])
            plng = float(self.point_lng[pt])
            d = equirect_m(pos, GeoPos(plat, plng), cos_lat)
            hit = _refine(self, way, pt, pos, cos_lat, d)
            if hit.dist_to_way <= radius_m:
                cur = best.get(way)
                if cur is None or hit.dist_to_way < cur.dist_to_way:
                    best[way] = hit
        return sorted(best.values(), key=lambda h: h.dist_to_way)


def _refine(
    idx: PointIndex, way: int, pt: int, pos: GeoPos, cos_lat: float, point_dist: float
) -> WayHit:
    """在最近点的相邻段上计算精确（近似）距离与投影。"""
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
        point_pos=GeoPos(float(idx.point_lat[pt]), float(idx.point_lng[pt])),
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
