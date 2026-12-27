"""四条路的 OSM 实验。每次使用全新的临时目录。"""
import argparse
from pathlib import Path
from tempfile import mkdtemp

import osmium
from osmium.osm import Location, mutable

from py_osr.api.geojson import route_to_feature_collection
from py_osr.profiles import make_profile
from py_osr.extract import extract
from py_osr.graph import RoutingGraph
from py_osr.route import RouteLocation, Router
from py_osr.spatial import PointIndex
from py_osr.types import GeoPos


def build(root: Path, speed: int, shards: int, paths: bool, corner: bool, split: bool,
          ban_south: bool = False):
    coords = dict(W=(-2, 0), P=(-1, 0), A=(0, 0), B=(6, 0),
                  Q=(7, 0), E=(8, 0), C=(0, 2), D=(6, 2))
    if paths or corner:
        coords.update(X=(0, 3))
    if paths:
        coords.update(Y=(6, 3))
    if split:
        coords.update(M=(3, 0))
    ids = {name: i for i, name in enumerate(coords, 1)}
    path = root / "block.osm.pbf"
    with osmium.SimpleWriter(str(path)) as writer:
        for name, (x, y) in coords.items():
            writer.add_node(mutable.Node(id=ids[name], location=Location(x / 1000, y / 1000)))
        for wid, seq, limit in [(11, "WPA", 36), (12, "BQE", 36),
                                (13, "AMB" if split else "AB", 18), (14, "ACDB", speed)]:
            tags = {"highway": "residential", "maxspeed": str(limit)}
            if wid == 13:
                tags["oneway"] = "yes"
                if ban_south:
                    tags["motor_vehicle"] = "no"
            writer.add_way(mutable.Way(id=wid, nodes=[ids[n] for n in seq], tags=tags))
        if paths or corner:
            for wid, seq in ([(15, "CX"), (16, "DY")] if paths else [(15, "CX")]):
                writer.add_way(mutable.Way(id=wid, nodes=[ids[n] for n in seq],
                                           tags={"highway": "footway", "motor_vehicle": "no"}))
    extract(path, root / "graph", shards)
    return RoutingGraph.load(root / "graph")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=int, choices=range(15, 81), default=30)
    ap.add_argument("--shards", type=int, default=1)
    ap.add_argument("--paths", action="store_true", help="在两个拐弯处各接一条步道")
    ap.add_argument("--corner", action="store_true", help="只在 C 处接一条步道")
    ap.add_argument("--split", action="store_true", help="在南街正中间添加折线点 M")
    args = ap.parse_args()
    root = Path(mkdtemp(prefix="osr-block-"))
    print("data:", root / "graph")
    g = build(root, args.speed, args.shards, args.paths, args.corner, args.split)
    idx = PointIndex.build(g)
    for key in ["way_osm_id", "way_speed_kmh", "poly_ptr", "poly_node", "way_nodes_ptr",
                "way_nodes_data", "way_node_point_data", "way_dist_data", "node_ways_ptr",
                "node_ways_data", "node_in_way_data"]:
        print(key, getattr(g, key).tolist())
    for radius in [100, 200]:
        hits = idx.query(GeoPos(0, .003), radius)
        print("midpoint", radius, [int(g.way_osm_id[h.way]) for h in hits])
    a = RouteLocation(GeoPos(.00005, -.001))
    b = RouteLocation(GeoPos(.00005, .007))
    router = Router(g, idx)
    for profile in ["car", "bike", "foot", "wheelchair"]:
        for start, end in [(a, b), (b, a)]:
            route = router.route(make_profile(profile), start, end)
            assert route is not None
            response = route_to_feature_collection(g, route)
            parts = [f.properties for f in response.features]
            print(profile, "→" if start == a else "←", response.metadata,
                  [(p.osm_way_id, p.distance, p.cost) for p in parts])


if __name__ == "__main__":
    main()
