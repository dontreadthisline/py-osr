"""uvicorn 多 worker 入口（进程级并行，绕开 GIL）。

用法：PY_OSR_DATA=<graph 目录> uvicorn py_osr.serve.worker:app --workers N
（cli.py 的 serve --workers 自动设置环境变量。）

注意：每个 worker 独立加载图 + 构建索引（spawn 语义），内存按 worker 数线性增长，
建议 workers <= min(cpu, 内存预算内)。
"""

import os
from pathlib import Path

from fastapi import FastAPI

from py_osr.serve.api import create_app
from py_osr.graph import RoutingGraph
from py_osr.route import Router
from py_osr.spatial import PointIndex

_APP: FastAPI | None = None


def app() -> FastAPI:
    """uvicorn factory：惰性构建（每 worker 一次）。"""
    global _APP
    if _APP is not None:
        return _APP
    data_dir = Path(os.environ["PY_OSR_DATA"])
    print(f"osr: worker loading graph from {data_dir}")
    graph = RoutingGraph.load(data_dir)
    print(f"osr: worker graph: {graph.n_ways} ways, {graph.n_nodes} nodes")
    index = PointIndex.build(graph)
    print("osr: worker index ready")
    router = Router(graph, index)
    _APP = create_app(router)
    return _APP
