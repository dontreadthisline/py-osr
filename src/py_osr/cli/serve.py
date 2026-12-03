"""`py-osr serve`：启动 HTTP 路由服务（在线）。"""

import os
from pathlib import Path
from typing import Annotated

import typer


def serve(
    data: Annotated[
        Path,
        typer.Option(
            "--data",
            "-d",
            help="extract 输出目录",
            exists=True,
        ),
    ],
    host: Annotated[str, typer.Option(help="监听地址")] = "0.0.0.0",
    port: Annotated[int, typer.Option(help="监听端口")] = 8080,
    workers: Annotated[
        int,
        typer.Option(
            help="uvicorn worker 进程数（>1 时每 worker 独立加载，内存线性增长）",
            min=1,
        ),
    ] = 1,
) -> None:
    """加载路由图并启动 uvicorn 服务。"""
    import uvicorn

    if not (data / "manifest.json").exists():
        msg = f"no graph in {data} (run `py-osr extract` first)"
        raise typer.BadParameter(msg, param_hint="--data")

    if workers > 1:
        os.environ["PY_OSR_DATA"] = str(data)
        uvicorn.run(
            "py_osr.serve.worker:app",
            factory=True,
            host=host,
            port=port,
            workers=workers,
            log_level="info",
        )
        return

    from py_osr.graph import RoutingGraph
    from py_osr.route import Router
    from py_osr.spatial import PointIndex
    from py_osr.serve.api import create_app

    print(f"osr: loading graph from {data} ...")
    graph = RoutingGraph.load(data)
    print(f"osr: graph: {graph.n_ways} ways, {graph.n_nodes} nodes")
    print("osr: building spatial index ...")
    index = PointIndex.build(graph)
    print("osr: building edge table ...")
    router = Router(graph, index)
    print("osr: ready")
    uvicorn.run(create_app(router), host=host, port=port, log_level="info")
