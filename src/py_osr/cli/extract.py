"""`py-osr extract`：OSM PBF -> 路由图（离线）。"""

import multiprocessing
from pathlib import Path
from typing import Annotated

import typer


def extract(
    in_path: Annotated[
        Path,
        typer.Option(
            "--in",
            "-i",
            help="输入 OSM PBF 文件",
            exists=True,
            readable=True,
        ),
    ],
    out: Annotated[Path, typer.Option("--out", "-o", help="输出目录（重建）")],
    shards: Annotated[
        int,
        typer.Option(
            help="并行分片数（1 = 单进程；更多分片受每子进程固定解压成本限制）",
            min=1,
        ),
    ] = min(6, multiprocessing.cpu_count()),
) -> None:
    """抽取 PBF 到路由图目录（含 CSR / 分量 / bbox / 平台）。"""
    from py_osr.extract import extract as run_extract

    run_extract(in_path, out, shards=shards)
