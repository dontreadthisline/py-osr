"""py-osr: OpenStreetMap router, Python rewrite of motis-project/osr.

数据源为 OSM PBF 抽取物。核心概念（沿用 osr 的领域模型，按 Python 方式重写）：

- 路由节点 (routing node): 被 >= 2 条路由相关 way 共享的 OSM 节点，
  或带阻拦/电梯/平台标签且出现在至少一条 way 中的节点。
- way 的邻接关系不显式存边：节点在 way 内的相邻位置 (i-1, i+1) 即邻居。
- Level: 室内楼层，0 表示“无楼层”（kNoLevel）。
"""

from py_osr.graph import RoutingGraph
from py_osr.route import Router
from py_osr.types import Direction, GeoPos, Level, Profile

__version__ = "0.2.0"

__all__ = [
    "RoutingGraph",
    "Router",
    "Direction",
    "GeoPos",
    "Level",
    "Profile",
    "__version__",
]
