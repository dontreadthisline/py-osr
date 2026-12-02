"""Dijkstra（时间截断，对应 osr routing/dijkstra.h 的非早停版本）。

纯函数：输入图 + profile + 起始标签 + 截断值，输出成本表与前驱表。
前驱表记录松弛边 (way, from_pos, to_pos, 边成本)，供路径重建使用。
"""

import heapq
from dataclasses import dataclass
from itertools import count

from py_osr.graph import RoutingGraph
from py_osr.profiles import Label, LabelKey, Neighbor, RoutingProfile
from py_osr.types import Direction, INFEASIBLE

type PredEntry = tuple[Label, int, int, int, Neighbor]
"""(前驱标签, way, from_pos, to_pos, 邻接边)。"""


@dataclass(frozen=True)
class SearchResult:
    """一次搜索的结果。"""

    cost: dict[LabelKey, int]
    pred: dict[LabelKey, PredEntry]
    cutoff_hit: bool
    """是否因截断提前停止（结果可能非最优，对应 C++ max_reached_）。"""

    def get_cost(self, key: LabelKey) -> int | None:
        """键成本（None = 未达）。"""
        return self.cost.get(key)


def run_dijkstra(
    g: RoutingGraph,
    profile: RoutingProfile,
    starts: list[Label],
    max_cost: int,
    search_dir: Direction,
) -> SearchResult:
    """从多个起始标签出发、成本截断为 max_cost 的 Dijkstra。"""
    cost: dict[LabelKey, int] = {}
    pred: dict[LabelKey, PredEntry] = {}
    heap: list[tuple[int, int, Label]] = []
    tie = count()
    cutoff_hit = False

    for label in starts:
        key = profile.label_key(label)
        if label.cost < cost.get(key, INFEASIBLE):
            cost[key] = label.cost
            heapq.heappush(heap, (label.cost, next(tie), label))

    label_key = profile.label_key
    neighbors = profile.neighbors

    while heap:
        curr_cost, _, label = heapq.heappop(heap)
        key = label_key(label)
        if curr_cost > cost.get(key, INFEASIBLE):
            continue
        for nb in neighbors(g, label, search_dir):
            total = curr_cost + nb.cost.cost
            if total >= max_cost:
                cutoff_hit = True
                continue
            nb_key = label_key(nb.label)
            if total < cost.get(nb_key, INFEASIBLE):
                cost[nb_key] = total
                pred[nb_key] = (label, nb.way, nb.from_pos, nb.to_pos, nb)
                heapq.heappush(heap, (total, next(tie), nb.label))

    return SearchResult(cost=cost, pred=pred, cutoff_hit=cutoff_hit)
