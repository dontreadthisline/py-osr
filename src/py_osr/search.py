"""A* 搜索（port of osr routing/astar.h）+ 早停（EarlyTermination）。

两套实现，语义同源（C++ astar：堆序 f=g+h、目标登记、2C+上界 剪枝）：

- 字典版（run_astar_dict）：foot/wheelchair 与开掉头检测的 car。
  键为 int 扁平键 node*64+state（对应 C++ entry 槽位布局）。
- 数组版（run_astar_fast）：bike 与关掉头检测的 car（节点键）。
  出边表 EdgeTable（CSR）+ 每 profile 预计算的边成本数组，
  热路径列转 Python array，成本表 numpy 直址 + 触点式复位。

可采纳启发式（与 C++ 相同）：
- foot: h = dist / (v+0.1)；bike: dist / (v+0.5)；car: 3.6/130 * dist。
早停上界：bound = min(2C + ub(min(beeline,1000)), C + ub(10000))。
"""

import heapq
from array import array
from collections.abc import Callable
from dataclasses import dataclass
from itertools import count
from typing import NamedTuple

import numpy as np
from numpy.typing import NDArray

from py_osr.graph import RoutingGraph
from py_osr.profiles import BikeProfile, CarProfile, Cost, Label, RoutingProfile
from py_osr.types import (
    F64Array,
    I32Array,
    Direction,
    INFEASIBLE,
    GeoPos,
)

INF_COST = float(INFEASIBLE)
"""成本表哨兵。"""

INF_EDGE = 2**31 - 1
"""边成本哨兵（目标节点不可达）。"""

STATE_STRIDE = 64
"""扁平键的 state 维宽（foot level v / car 槽位均 <= 63）。"""


def flat_key(node: int, state: int) -> int:
    """(node, state) -> int 扁平键（state 截断到 63，与 C++ 4bit 槽位截断同类）。"""
    return node * STATE_STRIDE + (state if state < STATE_STRIDE else STATE_STRIDE - 1)


# ---------------------------------------------------------------- 出边表


@dataclass
class EdgeTable:
    """全局出边表（CSR，按节点分组；顺序与 C++ 展开一致：先后再前）。"""

    ptr: array[int]  # 'q'：n_nodes+1
    to: array[int]  # 'I'：目标路由节点
    entry: array[int]  # 'I'：node_ways 扁平表下标（重建用）
    base: array[int]  # 'B'：0=向 i-1，1=向 i+1
    n_edges: int


def build_edge_table(g: RoutingGraph) -> EdgeTable:
    """从 node_ways / way_nodes CSR 构造出边表（全向量化）。"""
    n_entries = len(g.node_ways_data)
    n_nodes = g.n_nodes
    if n_entries == 0:
        return EdgeTable(
            ptr=array("q", [0] * (n_nodes + 1)),
            to=array("I"),
            entry=array("I"),
            base=array("B"),
            n_edges=0,
        )
    way = g.node_ways_data.astype(np.int64)
    pos = g.node_in_way_data.astype(np.int64)
    node = np.repeat(np.arange(n_nodes, dtype=np.int64), np.diff(g.node_ways_ptr))
    k_per_way = np.diff(g.way_nodes_ptr).astype(np.int64)
    k = k_per_way[way]
    has_bwd = pos > 0
    has_fwd = pos < k - 1
    counts = (has_bwd.astype(np.int64) + has_fwd).astype(np.int64)

    rep = np.repeat(np.arange(n_entries, dtype=np.int64), counts)
    off = _ranges(counts)
    is_bwd = off < has_bwd[rep]
    to_pos = np.where(is_bwd, pos[rep] - 1, pos[rep] + 1)
    to_node = g.way_nodes_data[g.way_nodes_ptr[way[rep]] + to_pos]

    edge_node = node[rep]
    edge_ptr = np.zeros(n_nodes + 1, np.int64)
    np.cumsum(np.bincount(edge_node, minlength=n_nodes), out=edge_ptr[1:])

    return EdgeTable(
        ptr=array("q", edge_ptr.tolist()),
        to=array("I", to_node.tolist()),
        entry=array("I", rep.tolist()),
        base=array("B", np.where(is_bwd, 0, 1).tolist()),
        n_edges=int(len(rep)),
    )


def _ranges(counts: np.ndarray) -> np.ndarray:
    """组内 0..k-1 偏移。"""
    total = int(counts.sum())
    out = np.arange(total, dtype=np.int64)
    starts = np.asarray(np.concatenate(([0], np.cumsum(counts)[:-1])), dtype=np.int64)
    return out - np.repeat(starts, counts)


@dataclass(frozen=True)
class ProfileEdges:
    """profile 的边静态成本（数组化，仅 fast_search profile 使用）。"""

    cost: array[int]  # 'i'：边成本（含目标节点成本），INF_EDGE = 不可行
    ok_fwd: bytes  # search_dir=FORWARD 可行
    ok_bwd: bytes


def build_profile_edges(g: RoutingGraph, table: EdgeTable, profile: RoutingProfile) -> ProfileEdges:
    """预计算 bike / car(no-uturn) 的边成本与方向可行性（向量化）。"""
    n = table.n_edges
    if n == 0:
        return ProfileEdges(cost=array("i"), ok_fwd=b"", ok_bwd=b"")
    entry = np.frombuffer(table.entry, dtype=np.uint32).astype(np.int64)
    base = np.frombuffer(table.base, dtype=np.uint8)
    to = np.frombuffer(table.to, dtype=np.uint32).astype(np.int64)
    way = g.node_ways_data[entry].astype(np.int64)
    pos = g.node_in_way_data[entry].astype(np.int64)
    to_pos = pos + np.where(base == 1, 1, -1)
    dist = g.way_dist_data[g.way_dist_ptr[way] + np.minimum(pos, to_pos)].astype(np.float64)

    match profile:
        case BikeProfile():
            adj = np.where(g.way_big_street[way], -0.7, 0.0) + np.where(
                g.way_motor_vehicle_no[way], 0.5, 0.0
            )
            speed = profile.speed + adj
            cost = np.rint(dist / speed).astype(np.int64)
            node_ok = g.node_bike[to]
            oneway = g.way_oneway_bike[way]
            reverse = g.way_oneway_reverse[way]
        case CarProfile():
            kmh = g.way_speed_kmh[way].astype(np.float64)
            base_cost = np.rint(dist * 3.6 / np.maximum(kmh, 1.0))
            dest_way = g.way_is_destination[way]
            cost = np.where(dest_way, base_cost * 5 + 120, base_cost)
            node_ok = g.node_car[to]
            oneway = g.way_oneway_car[way]
            reverse = g.way_oneway_reverse[way]
        case _:
            msg = f"profile {type(profile).__name__} has no fast edges"
            raise TypeError(msg)

    cost = np.where(node_ok, cost, INF_EDGE).astype(np.int64)
    allowed = np.where(reverse, 0, 1)  # 1=FORWARD
    ok_fwd = (~oneway) | (base == allowed)
    ok_bwd = (~oneway) | (base != allowed)
    return ProfileEdges(
        cost=array("i", cost.tolist()),
        ok_fwd=ok_fwd.astype(np.uint8).tobytes(),
        ok_bwd=ok_bwd.astype(np.uint8).tobytes(),
    )


# ---------------------------------------------------------------- 搜索缓冲


@dataclass
class SearchBuffers:
    """数组版搜索的复用缓冲（线程锁保护下复用；触点式复位）。"""

    cost: F64Array
    pred: I32Array
    """前驱边 id（-1 = 起点或未达）。"""
    pred_src: I32Array
    """前驱节点（重建用）。"""
    _touched: list[int]

    @classmethod
    def create(cls, n_nodes: int) -> "SearchBuffers":
        """按节点数分配。"""
        return cls(
            cost=np.full(n_nodes, INF_COST, np.float64),
            pred=np.full(n_nodes, -1, np.int32),
            pred_src=np.full(n_nodes, -1, np.int32),
            _touched=[],
        )

    def reset(self) -> None:
        """复位触点。"""
        if self._touched:
            idx = self._touched
            self.cost[idx] = INF_COST
            self.pred[idx] = -1
            self.pred_src[idx] = -1
            idx.clear()


# ---------------------------------------------------------------- 字典版 A*


type Heuristic = Callable[[int], float]
type PredEntry = tuple[Label, int, int, int, Cost]
"""(前驱标签, way, from_pos, to_pos, 边成本)。"""


@dataclass(frozen=True)
class DictResult:
    """字典版搜索结果。"""

    cost: dict[int, int]
    pred: dict[int, PredEntry]
    cutoff_hit: bool


def run_astar_dict(
    g: RoutingGraph,
    profile: RoutingProfile,
    starts: list[Label],
    goals: set[int],
    max_cost: int,
    search_dir: Direction,
    h: Heuristic,
    ub_short: float,
    ub_long: float,
) -> DictResult:
    """字典版 A*（目标登记 + 早停剪枝）。goals 为扁平键集合。"""
    cost: dict[int, int] = {}
    pred: dict[int, PredEntry] = {}
    heap: list[tuple[float, int, Label, int]] = []
    tie = count()
    cutoff_hit = False
    remaining = len(goals)
    bound = float(INFEASIBLE)

    for label in starts:
        key = flat_key(label.node, label.state)
        if label.cost < cost.get(key, INFEASIBLE):
            cost[key] = label.cost
            heapq.heappush(heap, (label.cost + h(label.node), next(tie), label, label.cost))

    neighbors = profile.neighbors
    push = heapq.heappush
    pop = heapq.heappop
    cost_get = cost.get
    infeasible = INFEASIBLE

    while heap:
        _, _, label, g_cost = pop(heap)
        key = flat_key(label.node, label.state)
        if g_cost > cost_get(key, infeasible):
            continue  # stale
        if key in goals:
            remaining -= 1
            if remaining == 0:
                break
            bound = min(bound, 2 * g_cost + ub_short, g_cost + ub_long)
        if g_cost > bound:
            break
        for e in neighbors(g, label, search_dir):
            total = g_cost + e.cost.cost
            if total >= max_cost:
                cutoff_hit = True
                continue
            nkey = flat_key(e.node, e.state)
            if total < cost_get(nkey, infeasible):
                cost[nkey] = total
                pred[nkey] = (label, e.way, e.from_pos, e.to_pos, e.cost)
                push(heap, (total + h(e.node), next(tie), Label(e.node, e.state, total), total))

    return DictResult(cost=cost, pred=pred, cutoff_hit=cutoff_hit)


# ---------------------------------------------------------------- 数组版 A*


@dataclass(frozen=True)
class FastResult:
    """数组版搜索结果（缓冲视图，读取方用完调用 buffers.reset）。"""

    cost: F64Array
    pred: I32Array
    pred_src: I32Array
    cutoff_hit: bool


def run_astar_fast(
    table: EdgeTable,
    pedges: ProfileEdges,
    buffers: SearchBuffers,
    starts: dict[int, int],
    goals: set[int],
    max_cost: int,
    search_dir: Direction,
    h: Heuristic,
    ub_short: float,
    ub_long: float,
) -> FastResult:
    """数组版 A*（节点键；热路径全 Python array 访问）。"""
    cost = buffers.cost
    pred = buffers.pred
    touched = buffers._touched
    ptr = table.ptr
    to = table.to
    ecost = pedges.cost
    ok = pedges.ok_fwd if search_dir is Direction.FORWARD else pedges.ok_bwd

    heap: list[tuple[float, int, int, int]] = []
    tie = count()
    cutoff_hit = False
    remaining = len(goals)
    bound = float(INFEASIBLE)

    pred_src = buffers.pred_src
    for node, c in starts.items():
        if c < cost[node]:
            cost[node] = c
            pred[node] = -1
            pred_src[node] = -1
            touched.append(node)
            heapq.heappush(heap, (c + h(node), next(tie), node, c))

    push = heapq.heappush
    pop = heapq.heappop
    infeasible = INF_COST
    inf_edge = INF_EDGE

    while heap:
        _, _, n, g_cost = pop(heap)
        if g_cost > cost[n]:
            continue  # stale
        if n in goals:
            remaining -= 1
            if remaining == 0:
                break
            bound = min(bound, 2 * g_cost + ub_short, g_cost + ub_long)
        if g_cost > bound:
            break
        for e in range(ptr[n], ptr[n + 1]):
            if not ok[e]:
                continue
            ec = ecost[e]
            if ec >= inf_edge:
                continue
            total = g_cost + ec
            if total >= max_cost:
                cutoff_hit = True
                continue
            t = to[e]
            if total < cost[t]:
                cost[t] = total
                pred[t] = e
                pred_src[t] = n
                touched.append(t)
                push(heap, (total + h(t), next(tie), t, total))

    return FastResult(cost=cost, pred=pred, pred_src=pred_src, cutoff_hit=cutoff_hit)


# ---------------------------------------------------------------- 启发式


def make_heuristic(
    node_lat: array[float], node_lng: array[float], centroid: GeoPos, radius_m: float, lb_per_m: float
) -> Heuristic:
    """构造 h(node)：到目标质心的等距圆柱距离（减半径）× 下界速率。"""
    clat = centroid.lat
    clng = centroid.lng
    cos_c = float(np.cos(np.radians(clat)))
    m_lat = 111_320.0
    m_lng = 111_320.0 * cos_c

    def h(n: int) -> float:
        dy = (node_lat[n] - clat) * m_lat
        dx = (node_lng[n] - clng) * m_lng
        d = (dx * dx + dy * dy) ** 0.5 - radius_m
        return d * lb_per_m if d > 0.0 else 0.0

    return h


def dest_geometry(
    node_lat: NDArray[np.float32], node_lng: NDArray[np.float32], nodes: list[int]
) -> tuple[GeoPos, float]:
    """目标节点集合的质心与半径（C++ dest_centroid_/dest_radius_）。"""
    ids = np.asarray(nodes, dtype=np.int64)
    if len(ids) == 0:
        return (GeoPos(0.0, 0.0), 0.0)
    lats = node_lat[ids].astype(np.float64)
    lngs = node_lng[ids].astype(np.float64)
    centroid = GeoPos(float(lats.mean()), float(lngs.mean()))
    dx = (lngs - centroid.lng) * 111_320.0 * float(np.cos(np.radians(centroid.lat)))
    dy = (lats - centroid.lat) * 111_320.0
    radius = float(np.hypot(dx, dy).max()) if len(ids) else 0.0
    return (centroid, radius)


__all__ = [
    "EdgeTable",
    "ProfileEdges",
    "SearchBuffers",
    "DictResult",
    "FastResult",
    "PredEntry",
    "build_edge_table",
    "build_profile_edges",
    "run_astar_dict",
    "run_astar_fast",
    "make_heuristic",
    "dest_geometry",
    "flat_key",
    "INF_COST",
    "INF_EDGE",
]
