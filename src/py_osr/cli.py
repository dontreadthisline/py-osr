"""命令行入口：py-osr extract / serve / benchmark。"""

import argparse
import sys
from pathlib import Path

from py_osr.extract import extract
from py_osr.graph import RoutingGraph
from py_osr.spatial import PointIndex


def _cmd_extract(args: argparse.Namespace) -> int:
    pbf = Path(args.in_path)
    if not pbf.exists():
        print(f"error: input file not found: {pbf}", file=sys.stderr)
        return 1
    extract(pbf, Path(args.out))
    return 0


def _cmd_serve(args: argparse.Namespace) -> int:
    import uvicorn

    data_dir = Path(args.data)
    if not (data_dir / "manifest.json").exists():
        print(f"error: no graph in {data_dir} (run extract first)", file=sys.stderr)
        return 1
    print(f"osr: loading graph from {data_dir} ...")
    graph = RoutingGraph.load(data_dir)
    print(f"osr: graph: {graph.n_ways} ways, {graph.n_nodes} nodes")
    print("osr: building spatial index ...")
    index = PointIndex.build(graph)
    print("osr: index ready")

    from py_osr.api import create_app

    app = create_app(graph, index)
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")
    return 0


def _cmd_serve_dev(args: argparse.Namespace) -> int:
    """开发模式：默认目录 + 热重载。"""
    args.data = str(Path(__file__).resolve().parent.parent / "osr-data-extract")
    return _cmd_serve(args)


def build_parser() -> argparse.ArgumentParser:
    """参数解析。"""
    parser = argparse.ArgumentParser(prog="py-osr", description="OpenStreetMap router (Python)")
    sub = parser.add_subparsers(dest="command", required=True)

    p_extract = sub.add_parser("extract", help="OSM PBF -> 路由图")
    p_extract.add_argument("--in", "-i", dest="in_path", required=True, help="输入 .osm.pbf")
    p_extract.add_argument("--out", "-o", required=True, help="输出目录")
    p_extract.set_defaults(fn=_cmd_extract)

    p_serve = sub.add_parser("serve", help="启动 HTTP 服务")
    p_serve.add_argument("--data", "-d", required=True, help="extract 输出目录")
    p_serve.add_argument("--host", default="0.0.0.0")
    p_serve.add_argument("--port", type=int, default=8080)
    p_serve.set_defaults(fn=_cmd_serve)

    p_dev = sub.add_parser("serve-dev", help="开发模式（默认数据目录）")
    p_dev.add_argument("--host", default="127.0.0.1")
    p_dev.add_argument("--port", type=int, default=8080)
    p_dev.set_defaults(fn=_cmd_serve_dev)

    return parser


def main(argv: list[str] | None = None) -> int:
    """入口。"""
    from collections.abc import Callable

    args = build_parser().parse_args(argv)
    fn: Callable[[argparse.Namespace], int] = args.fn
    return fn(args)


if __name__ == "__main__":
    raise SystemExit(main())
