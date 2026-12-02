"""命令行入口：py-osr extract / serve / benchmark。"""

import argparse
import multiprocessing
import os
import sys
from pathlib import Path

from py_osr.extract import extract
from py_osr.graph import RoutingGraph
from py_osr.route import Router
from py_osr.spatial import PointIndex


def _cmd_extract(args: argparse.Namespace) -> int:
    pbf = Path(args.in_path)
    if not pbf.exists():
        print(f"error: input file not found: {pbf}", file=sys.stderr)
        return 1
    extract(pbf, Path(args.out), shards=args.shards)
    return 0


def _cmd_serve(args: argparse.Namespace) -> int:
    import uvicorn

    data_dir = Path(args.data)
    if not (data_dir / "manifest.json").exists():
        print(f"error: no graph in {data_dir} (run extract first)", file=sys.stderr)
        return 1

    if args.workers > 1:
        # 多 worker：进程级并行（每 worker 独立加载，内存线性增长）
        os.environ["PY_OSR_DATA"] = str(data_dir)
        uvicorn.run(
            "py_osr.worker:app",
            factory=True,
            host=args.host,
            port=args.port,
            workers=args.workers,
            log_level="info",
        )
        return 0

    print(f"osr: loading graph from {data_dir} ...")
    graph = RoutingGraph.load(data_dir)
    print(f"osr: graph: {graph.n_ways} ways, {graph.n_nodes} nodes")
    print("osr: building spatial index ...")
    index = PointIndex.build(graph)
    print("osr: building edge table ...")
    router = Router(graph, index)
    print("osr: ready")

    from py_osr.api import create_app

    uvicorn.run(create_app(router), host=args.host, port=args.port, log_level="info")
    return 0


def build_parser() -> argparse.ArgumentParser:
    """参数解析。"""
    parser = argparse.ArgumentParser(prog="py-osr", description="OpenStreetMap router (Python)")
    sub = parser.add_subparsers(dest="command", required=True)

    p_extract = sub.add_parser("extract", help="OSM PBF -> 路由图")
    p_extract.add_argument("--in", "-i", dest="in_path", required=True, help="输入 .osm.pbf")
    p_extract.add_argument("--out", "-o", required=True, help="输出目录")
    p_extract.add_argument(
        "--shards",
        type=int,
        default=min(6, multiprocessing.cpu_count()),
        help="抽取并行分片数（1 = 单进程；更多分片受每子进程固定解压成本限制）",
    )
    p_extract.set_defaults(fn=_cmd_extract)

    p_serve = sub.add_parser("serve", help="启动 HTTP 服务")
    p_serve.add_argument("--data", "-d", required=True, help="extract 输出目录")
    p_serve.add_argument("--host", default="0.0.0.0")
    p_serve.add_argument("--port", type=int, default=8080)
    p_serve.add_argument(
        "--workers",
        type=int,
        default=1,
        help="uvicorn worker 进程数（>1 时每 worker 独立加载，内存线性增长）",
    )
    p_serve.set_defaults(fn=_cmd_serve)

    return parser


def main(argv: list[str] | None = None) -> int:
    """入口。"""
    from collections.abc import Callable

    args = build_parser().parse_args(argv)
    fn: Callable[[argparse.Namespace], int] = args.fn
    return fn(args)


if __name__ == "__main__":
    raise SystemExit(main())
