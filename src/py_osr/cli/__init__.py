"""py-osr 命令行（typer）：extract（离线）/ serve（在线）/ bench（基准）。"""

import typer

from py_osr.cli import bench, extract, serve  # noqa: F401  (注册副作用导入)

app = typer.Typer(
    name="py-osr",
    help="OpenStreetMap router (Python rewrite of motis-project/osr).",
    no_args_is_help=True,
    rich_markup_mode="rich",
    context_settings={"help_option_names": ["--help", "-h"]},
)

app.command(
    name="extract",
    help="OSM PBF -> 路由图（离线抽取，多进程分片）。",
)(extract.extract)
app.command(
    name="serve",
    help="启动 HTTP 路由服务（在线，FastAPI + uvicorn）。",
)(serve.serve)
app.command(
    name="bench",
    help="性能基准（路由延迟 / bbox 端点 / HTTP / 内存）。",
)(bench.bench)

main = app
