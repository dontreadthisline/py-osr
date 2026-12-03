"""py-osr: OpenStreetMap router，Python 重写 motis-project/osr。

包结构（参考 easy-e2e 的组织方式）：
- 包根：域模型与路由核心（图 / 索引 / profile / A* / 匹配 / 路径重建）
- py_osr.extract：离线子包（PBF -> 路由图，多进程分片）
- py_osr.serve：在线子包（FastAPI + uvicorn 多 worker）
- py_osr.cli：typer 命令（extract / serve / bench）

数据源为 OSM PBF 抽取物。核心概念（沿用 osr 的领域模型）：
路由节点 = 被 >= 2 条路由 way 共享的 OSM 节点（或 blocking 节点）；
邻接即 way 内的前后节点；Level 为室内楼层（0 = 无楼层）。
"""

from py_osr.graph import RoutingGraph
from py_osr.route import RouteLocation, RoutePath, Router
from py_osr.types import Direction, GeoPos, Level, Profile

__version__ = "0.2.0"

__all__ = [
    "RoutingGraph",
    "Router",
    "RouteLocation",
    "RoutePath",
    "Direction",
    "GeoPos",
    "Level",
    "Profile",
    "__version__",
]
