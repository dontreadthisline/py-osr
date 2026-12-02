"""共享 fixture：合成 OSM PBF 与抽取产物。"""

from pathlib import Path

import pytest
from osmium.osm import Location, mutable

import osmium
from py_osr.extract import extract
from py_osr.graph import RoutingGraph
from py_osr.route import Router
from py_osr.spatial import PointIndex

PBF_DIR = Path(__file__).parent / "data"


def _write_grid_pbf(path: Path) -> None:
    """3x2 街区网格：

    A(39.90,116.40) B(39.90,116.41) C(39.90,116.42)   S1: A-B-C oneway=yes
    D(39.91,116.40) E(39.91,116.41) F(39.91,116.42)   S2: D-E-F oneway=-1
    纵向：A-D, B-E, C-F（双向 residential）。
    另加一条 level=1 的室内 footway（G-H）用于楼层测试。
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        path.unlink()
    w = osmium.SimpleWriter(str(path))

    nodes: dict[str, tuple[float, float, dict[str, str]]] = {
        "A": (39.90, 116.40, {}),
        "B": (39.90, 116.41, {}),
        "C": (39.90, 116.42, {}),
        "D": (39.91, 116.40, {}),
        "E": (39.91, 116.41, {}),
        "F": (39.91, 116.42, {}),
        "G": (39.905, 116.43, {"level": "1"}),
        "H": (39.905, 116.44, {"level": "1"}),
    }
    ids = {name: 1000 + i for i, name in enumerate(nodes)}
    for name, (lat, lng, tags) in nodes.items():
        w.add_node(
            mutable.Node(
                id=ids[name],
                location=Location(lng, lat),
                tags=[(k, v) for k, v in tags.items()],
            )
        )

    ways: list[tuple[int, list[str], dict[str, str]]] = [
        (100, ["A", "B", "C"], {"highway": "residential", "oneway": "yes", "name": "S1"}),
        (101, ["D", "E", "F"], {"highway": "residential", "oneway": "-1", "name": "S2"}),
        (102, ["A", "D"], {"highway": "residential", "name": "V1"}),
        (103, ["B", "E"], {"highway": "residential", "name": "V2"}),
        (104, ["C", "F"], {"highway": "residential", "name": "V3"}),
        (105, ["G", "H"], {"highway": "footway", "level": "1", "name": "Indoor"}),
        (106, ["H", "C"], {"highway": "footway", "name": "Link"}),
    ]
    for wid, seq, tags in ways:
        w.add_way(
            mutable.Way(
                id=wid,
                nodes=[ids[n] for n in seq],
                tags=[(k, v) for k, v in tags.items()],
            )
        )
    w.close()


@pytest.fixture(scope="session")
def pbf_path(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """合成 PBF。"""
    path = PBF_DIR / "grid.osm.pbf"
    _write_grid_pbf(path)
    return path


@pytest.fixture(scope="session")
def graph_dir(
    pbf_path: Path, tmp_path_factory: pytest.TempPathFactory
) -> Path:
    """抽取输出目录。"""
    out = tmp_path_factory.mktemp("extract")
    extract(pbf_path, out)
    return out


@pytest.fixture(scope="session")
def graph(graph_dir: Path) -> RoutingGraph:
    """已抽取路由图。"""
    return RoutingGraph.load(graph_dir)


@pytest.fixture(scope="session")
def index(graph: RoutingGraph) -> PointIndex:
    """空间索引。"""
    return PointIndex.build(graph)


@pytest.fixture(scope="session")
def router(graph: RoutingGraph, index: PointIndex) -> Router:
    """路由服务对象（含出边表与搜索缓冲）。"""
    return Router(graph, index)
