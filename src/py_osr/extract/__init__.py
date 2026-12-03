"""OSM PBF -> 路由图抽取（对应 osr-extract 的 Python 重写，离线子包）。

流程：节点标签 pass -> way pass -> 向量化后处理（CSR / 分量 / bbox / 平台）。
分片模式：子进程轻量（不建位置索引），父进程用纯 C++ handler 建位置索引
并与 way 分片并行，坐标向量化解析（见 merge.collect_parallel）。

与 C++ 的差异（见 docs/migration.md）：不抽取 turn restriction / conditional /
HGV / 公交铁路 profile；relation 平台与 route 标签不迁移。

模块：collect（osmium 遍历）/ merge（归并）/ postprocess（CSR 构建）。
"""

import shutil
import time
from pathlib import Path

from py_osr.graph import RoutingGraph

from py_osr.extract.collect import collect_node_tags, collect_ways
from py_osr.extract.merge import collect_parallel, sort_node_records
from py_osr.extract.postprocess import postprocess


def extract(pbf: Path, out_dir: Path, shards: int = 1) -> RoutingGraph:
    """抽取 PBF 到 out_dir（目录重建），返回 RoutingGraph 并落盘。

    shards > 1 时节点/way 两遍扫描按全局序号取模分片到多进程（每个子进程
    独立完整扫描文件以获得 locations，代价是内存与 IO 按进程数增长）。
    """
    if out_dir.exists():
        shutil.rmtree(out_dir)
    t0 = time.perf_counter()
    print(f"osr: extracting {pbf} -> {out_dir} (shards={shards})")

    if shards <= 1:
        nodes, platform_nodes = collect_node_tags(pbf)
        names_index: dict[str, int] = {}
        ways, elev_way_bits, platform_ways = collect_ways(pbf, names_index)
    else:
        nodes, platform_nodes, names_index, ways, elev_way_bits, platform_ways = (
            collect_parallel(pbf, shards)
        )

    nodes, platform_nodes = sort_node_records(nodes, platform_nodes)
    t1 = time.perf_counter()
    print(f"osr: node tag pass: {t1 - t0:.1f}s, {len(nodes.ids)} tagged nodes")

    t2 = time.perf_counter()
    print(f"osr: way pass: {t2 - t1:.1f}s, {ways.n_ways()} ways")

    graph = postprocess(nodes, ways, names_index, platform_nodes, platform_ways, elev_way_bits)
    t3 = time.perf_counter()
    print(f"osr: postprocess: {t3 - t2:.1f}s")
    print(
        f"osr: graph: {graph.n_ways} ways, {graph.n_nodes} routing nodes, "
        f"{len(graph.poly_lat)} polyline points, "
        f"{len(graph.platform_ref)} platforms"
    )
    graph.save(out_dir)
    print(f"osr: save: {time.perf_counter() - t3:.1f}s")
    return graph

