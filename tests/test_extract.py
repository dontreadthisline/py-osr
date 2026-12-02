"""抽取与图结构测试（合成网格）。"""

from pathlib import Path

import numpy as np

from py_osr.graph import RoutingGraph
from py_osr.types import INVALID


def _way_of(graph: RoutingGraph, osm_id: int) -> int:
    """按 OSM way id 找内部下标。"""
    hits = np.flatnonzero(graph.way_osm_id == osm_id)
    assert len(hits) == 1
    return int(hits[0])


def test_routing_nodes(graph: RoutingGraph) -> None:
    """共享节点成为路由节点：A..F（各 2 条 way）与 H（105/106）。"""
    # G 只属于 way105 一条 way -> 不成为路由节点
    assert graph.n_nodes == 7


def test_way_nodes_structure(graph: RoutingGraph) -> None:
    """way 106 (H-C)：H/C 都是路由节点，序列与折线路由点一致。"""
    w = _way_of(graph, 106)
    nodes = graph.way_nodes(w).tolist()
    assert len(nodes) == 2
    h_node = int(graph.poly_node[graph.poly_ptr[w]])
    c_node = int(graph.poly_node[graph.poly_ptr[w] + 1])
    assert nodes == [h_node, c_node]


def test_way_dist_positive(graph: RoutingGraph) -> None:
    """相邻路由节点距离为正（米）。"""
    w = _way_of(graph, 100)  # A-B-C ~ 850m + 850m
    dists = graph.way_dists(w).tolist()
    assert len(dists) == 2
    assert 700 < dists[0] < 1000
    assert 700 < dists[1] < 1000


def test_node_ways_transpose(graph: RoutingGraph) -> None:
    """node_ways / node_in_way 转置一致。"""
    for n in range(graph.n_nodes):
        ways, positions = graph.node_ways(n)
        for w, pos in zip(ways.tolist(), positions.tolist(), strict=True):
            back = graph.way_nodes(w).tolist()
            assert back[pos] == n
    # B 同时在 S1(100) 与 V2(103)
    b_in_s1 = _way_of(graph, 100)
    # 找 B：S1 的第二个路由节点
    b = int(graph.way_nodes(b_in_s1)[1])
    ways, _ = graph.node_ways(b)
    assert set(ways.tolist()) == {b_in_s1, _way_of(graph, 103)}


def test_polyline_points(graph: RoutingGraph) -> None:
    """折线点数 = way 节点数；poly_node 标记路由节点。"""
    w = _way_of(graph, 100)
    lat, lng = graph.polyline(w)
    assert len(lat) == 3
    assert graph.poly_node[graph.poly_ptr[w]] != INVALID
    assert graph.poly_node[graph.poly_ptr[w] + 1] != INVALID


def test_way_levels(graph: RoutingGraph) -> None:
    """室内 footway level=1。"""
    w = _way_of(graph, 105)
    assert int(graph.way_from_level[w]) == 37  # level 1.0 的编码
    assert int(graph.way_to_level[w]) == 37


def test_oneway_flags(graph: RoutingGraph) -> None:
    """S1 单行正向、S2 单行反向。"""
    s1 = _way_of(graph, 100)
    s2 = _way_of(graph, 101)
    assert graph.way_oneway_car[s1]
    assert not graph.way_oneway_reverse[s1]
    assert graph.way_oneway_car[s2]
    assert graph.way_oneway_reverse[s2]


def test_components(graph: RoutingGraph) -> None:
    """全部 way 连成一个分量（G/H 通过 Link 连到 C）。"""
    assert len(np.unique(graph.way_component)) == 1


def test_save_load_roundtrip(graph: RoutingGraph, graph_dir: Path) -> None:
    """保存/加载后关键字段一致。"""
    from pathlib import Path as _Path

    assert isinstance(graph_dir, _Path)
    g2 = RoutingGraph.load(graph_dir)
    assert g2.n_ways == graph.n_ways
    assert g2.n_nodes == graph.n_nodes
    assert g2.way_nodes(0).tolist() == graph.way_nodes(0).tolist()
    assert g2.poly_lat.tolist() == graph.poly_lat.tolist()
    assert g2.way_speed_kmh.tolist() == graph.way_speed_kmh.tolist()


def test_sharded_extract_equivalence(pbf_path: Path, tmp_path: Path) -> None:
    """分片抽取（2 shards）与单进程抽取产出完全一致。"""
    from py_osr.extract import extract

    single = extract(pbf_path, tmp_path / "single", shards=1)
    sharded = extract(pbf_path, tmp_path / "sharded", shards=2)
    assert single.n_ways == sharded.n_ways
    assert single.n_nodes == sharded.n_nodes
    assert single.way_osm_id.tolist() == sharded.way_osm_id.tolist()
    assert single.way_nodes_data.tolist() == sharded.way_nodes_data.tolist()
    assert single.node_in_way_data.tolist() == sharded.node_in_way_data.tolist()
    assert single.node_ways_data.tolist() == sharded.node_ways_data.tolist()
    assert single.poly_lat.tolist() == sharded.poly_lat.tolist()
    assert single.way_dist_data.tolist() == sharded.way_dist_data.tolist()
    assert single.way_component.tolist() == sharded.way_component.tolist()
    # 名称表顺序在分片合并下可能不同（分片内局部表先后），比较逐 way 解析结果
    single_names = [single.names[i] if i >= 0 else "" for i in single.way_name_idx.tolist()]
    sharded_names = [sharded.names[i] if i >= 0 else "" for i in sharded.way_name_idx.tolist()]
    assert single_names == sharded_names
    assert single.platform_ref.tolist() == sharded.platform_ref.tolist()
