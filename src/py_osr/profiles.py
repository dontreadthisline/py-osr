"""路由 profile：foot / wheelchair / bike / car（port of osr routing/profiles）。

统一标签模型（对应 C++ 各 profile 的 node/label）：

- Label(node, state, cost)
  - foot: state = Level.v（楼层编码）
  - bike: state = 行进方向（0 fwd / 1 bwd），用于单行道
  - car:  state = 到达 way 在 node_ways 中的位置 * 2 + 方向，用于掉头惩罚
- 哈希键 key = (node, state)，与 C++ entry 的槽位语义一致。

成本模型与 C++ 相同（秒）：way_cost + node_cost（+ car 的掉头惩罚）。
Cost.cost 用于搜索（含惩罚），Cost.duration 用于输出（纯旅行时间）。
"""

from collections.abc import Iterator
from dataclasses import dataclass
from typing import NamedTuple, Protocol

from py_osr.graph import RoutingGraph
from py_osr.types import INFEASIBLE, Direction, Level, Mode, flip

type LabelKey = tuple[int, int]

MAX_MATCH_DISTANCE = 100.0
"""默认起终点匹配半径（米）。"""

UTURN_PENALTY_CAR = 120


@dataclass(frozen=True, slots=True)
class Cost:
    """成本二元组（对应 C++ cost_and_duration）。"""

    cost: int
    duration: int


class Label(NamedTuple):
    """搜索标签（NamedTuple：热路径零 dataclass 分配）。"""

    node: int
    state: int
    cost: int


class Edge(NamedTuple):
    """一次松弛产生的邻接边（边际成本）。from/to 为 way_nodes 内位置。"""

    node: int
    state: int
    cost: Cost
    dist: int
    way: int
    from_pos: int
    to_pos: int


class RoutingProfile(Protocol):
    """profile 协议：成本 + 起点解析 + 邻接展开。"""

    @property
    def mode(self) -> Mode: ...

    def label_key(self, label: Label) -> LabelKey: ...

    def way_cost(self, g: RoutingGraph, way: int, dist: int, way_dir: Direction) -> Cost | None:
        """way 上行进 dist 米的成本；None = 不可行。"""
        ...

    def node_cost(self, g: RoutingGraph, node: int) -> Cost | None:
        """节点通过成本；None = 不可行。"""
        ...

    def resolve_start_nodes(
        self, g: RoutingGraph, way: int, node: int, level: Level
    ) -> Iterator[Label]: ...

    def resolve_all_nodes(
        self, g: RoutingGraph, node: int, level: Level
    ) -> Iterator[Label]: ...

    def is_dest_reachable(
        self, g: RoutingGraph, label: Label, way: int, way_dir: Direction
    ) -> bool: ...

    def neighbors(
        self, g: RoutingGraph, label: Label, search_dir: Direction
    ) -> Iterator[Edge]: ...

    @property
    def fast_search(self) -> bool:
        """是否可用节点键数组化搜索（bike 与关闭掉头检测的 car）。"""
        ...

    def lower_bound(self, dist_m: float) -> float:
        """A* 可采纳下界：剩余距离至少需要的秒数。"""
        ...

    def upper_bound(self, dist_m: float) -> float:
        """早停上界（C++ upper_bound_heuristic）。"""
        ...

    def way_duration(self, g: RoutingGraph, way: int, dist: int) -> int:
        """way 行进纯旅行时间（路径重建用）。"""
        ...


def way_pos_in_node(g: RoutingGraph, node: int, way: int, in_way_pos: int) -> int:
    """way 在节点 way 列表中的位置（way 环内多次出现时按 in_way_pos 消歧）。"""
    ways, positions = g.node_ways(node)
    n = len(ways)
    i = 0
    while i < n:
        if ways[i] == way and (
            i + 1 == n or ways[i] != ways[i + 1] or positions[i] == in_way_pos
        ):
            return i
        i += 1
    return 0


# ---------------------------------------------------------------- 楼层工具


def _has_bit(bits: int, v: int) -> bool:
    return (bits & (1 << v)) != 0


def can_use_elevator_node(g: RoutingGraph, node: int, a: Level, b: Level = Level(0)) -> bool:
    """电梯节点是否覆盖楼层 a（与 b）。"""
    if not g.node_elevator[node]:
        return False
    if g.node_multi_level[node]:
        bits = g.elevator_bits(node)
        return (a.is_none or _has_bit(bits, a.v)) and (b.is_none or _has_bit(bits, b.v))
    from_lvl = Level(int(g.node_from_level[node]))
    to_lvl = Level(int(g.node_to_level[node]))
    return (a.is_none or a == from_lvl or a == to_lvl) and (
        b.is_none or b == from_lvl or b == to_lvl
    )


def can_use_elevator_way(g: RoutingGraph, way: int, a: Level, b: Level = Level(0)) -> bool:
    """电梯 way 是否覆盖楼层 a。"""
    if not g.way_elevator[way]:
        return False
    nodes = g.way_nodes(way)
    if len(nodes) == 0:
        return False
    return can_use_elevator_node(g, int(nodes[0]), a, b)


def iter_elevator_levels(g: RoutingGraph, node: int) -> Iterator[Level]:
    """电梯节点可达楼层序列。"""
    if g.node_multi_level[node]:
        bits = g.elevator_bits(node)
        for v in range(64):
            if _has_bit(bits, v):
                yield Level(v)
    else:
        yield Level(int(g.node_from_level[node]))
        yield Level(int(g.node_to_level[node]))


# ---------------------------------------------------------------- foot


@dataclass(frozen=True)
class FootProfile:
    """步行/轮椅（含室内楼层与电梯）。"""

    wheelchair: bool = False
    speed: float = 1.2

    @property
    def mode(self) -> Mode:
        """交通模式。"""
        return Mode.WHEELCHAIR if self.wheelchair else Mode.FOOT

    def __post_init__(self) -> None:
        if self.wheelchair and self.speed == 1.2:
            object.__setattr__(self, "speed", 0.8)

    def label_key(self, label: Label) -> LabelKey:
        """(节点, 楼层)。"""
        return (label.node, label.state)

    def way_cost(self, g: RoutingGraph, way: int, dist: int, way_dir: Direction) -> Cost | None:
        """步行成本：可走性 + 大路/侧路惩罚。"""
        del way_dir  # 步行不区分方向
        if self.wheelchair and g.way_steps[way]:
            return None
        foot_ok = bool(g.way_foot[way])
        if not foot_ok and not g.way_bike[way]:
            return None
        duration = int(round(dist / self.speed)) if self.speed > 0 else 0
        speed = self.speed + (
            (-0.2 if g.way_big_street[way] else 0.0)
            + (0.1 if g.way_motor_vehicle_no[way] else 0.0)
        )
        cost = 0.0 if foot_ok else 90.0
        if g.way_sidewalk_separate[way]:
            cost += 45.0
        cost += round(dist / speed) if speed > 0 else 0
        return Cost(int(cost), duration)

    def node_cost(self, g: RoutingGraph, node: int) -> Cost | None:
        """节点通过成本：不可走 None；电梯 90s。"""
        if not g.node_foot[node]:
            return None
        if g.node_elevator[node]:
            return Cost(90, 90)
        return Cost(0, 0)

    def get_target_level(
        self, g: RoutingGraph, from_node: int, from_level: Level, to_way: int
    ) -> Level | None:
        """从 (from_node, from_level) 走上 to_way 后的楼层（None = 不通）。"""
        w_from = Level(int(g.way_from_level[to_way]))
        w_to = Level(int(g.way_to_level[to_way]))
        if self.wheelchair and g.way_steps[to_way]:
            return None
        if g.way_steps[to_way] or g.way_ramp[to_way]:
            if w_from.is_none and w_to.is_none:
                return Level(0)
            if from_level.is_none:
                return w_to if w_from == Level.from_float(0.0) else w_from
            if w_from == from_level:
                return w_to
            if w_to == from_level:
                return w_from
            return None
        if can_use_elevator_way(g, to_way, from_level):
            return from_level
        if can_use_elevator_node(g, from_node, w_from, from_level):
            return w_from
        if w_from == from_level or w_from.is_none or from_level.is_none:
            return w_from
        return None

    def resolve_start_nodes(
        self, g: RoutingGraph, way: int, node: int, level: Level
    ) -> Iterator[Label]:
        """起点解析（对应 foot::resolve_start_node）。"""
        w_from = Level(int(g.way_from_level[way]))
        w_to = Level(int(g.way_to_level[way]))
        ok = (
            level.is_none
            or w_from == level
            or w_to == level
            or can_use_elevator_node(g, node, level)
            or (level == Level.from_float(0.0) and w_from.is_none and w_to.is_none)
        )
        if ok:
            yield Label(node, w_from.v, 0)

    def resolve_all_nodes(
        self, g: RoutingGraph, node: int, level: Level
    ) -> Iterator[Label]:
        """终点解析（对应 foot::resolve_all）。"""
        ways, _ = g.node_ways(node)
        seen: set[int] = set()
        for w in ways.tolist():
            w_from = Level(int(g.way_from_level[int(w)]))
            w_to = Level(int(g.way_to_level[int(w)]))
            if level.is_none:
                if w_from.v not in seen:
                    seen.add(w_from.v)
                    yield Label(node, w_from.v, 0)
                if w_to.v not in seen:
                    seen.add(w_to.v)
                    yield Label(node, w_to.v, 0)
            elif (
                w_from == level
                or w_to == level
                or w_from.is_none
                or can_use_elevator_node(g, node, level)
            ) and level.v not in seen:
                seen.add(level.v)
                yield Label(node, level.v, 0)

    def is_dest_reachable(
        self, g: RoutingGraph, label: Label, way: int, way_dir: Direction
    ) -> bool:
        """终点可达：way 可行且楼层可达。"""
        if self.way_cost(g, way, 0, way_dir) is None:
            return False
        return self.get_target_level(g, label.node, Level(label.state), way) is not None

    def neighbors(
        self, g: RoutingGraph, label: Label, search_dir: Direction
    ) -> Iterator[Edge]:
        """展开：沿节点所在 way 前后移动（含电梯楼层分支）。"""
        from_level = Level(label.state)
        ways, positions = g.node_ways(label.node)
        for way, i in zip(ways.tolist(), positions.tolist(), strict=True):
            nodes = g.way_nodes(way)
            k = len(nodes)
            for base, to_pos in ((Direction.BACKWARD, i - 1), (Direction.FORWARD, i + 1)):
                if to_pos < 0 or to_pos >= k:
                    continue
                way_dir = flip(search_dir, base)
                target = int(nodes[to_pos])
                node_cost = self.node_cost(g, target)
                if node_cost is None:
                    continue
                dist = g.way_node_dist(way, min(i, to_pos))
                way_cost = self.way_cost(g, way, dist, way_dir)
                if way_cost is None:
                    continue
                step = Cost(way_cost.cost + node_cost.cost, way_cost.duration + node_cost.duration)
                if g.node_elevator[target] and can_use_elevator_node(g, target, from_level):
                    for lvl in iter_elevator_levels(g, target):
                        yield Edge(target, lvl.v, step, dist, way, i, to_pos)
                else:
                    target_level = self.get_target_level(g, target, from_level, way)
                    if target_level is None:
                        continue
                    yield Edge(target, target_level.v, step, dist, way, i, to_pos)

    @property
    def fast_search(self) -> bool:
        """foot 需要楼层状态，走字典搜索。"""
        return False

    def lower_bound(self, dist_m: float) -> float:
        """dist / (v + 0.1)。"""
        return dist_m / (self.speed + 0.1)

    def upper_bound(self, dist_m: float) -> float:
        """dist / (v - 0.2)。"""
        return dist_m / (self.speed - 0.2)

    def way_duration(self, g: RoutingGraph, way: int, dist: int) -> int:
        """纯步行时间。"""
        del way
        return int(round(dist / self.speed)) if self.speed > 0 else 0


# ---------------------------------------------------------------- bike


@dataclass(frozen=True)
class BikeProfile:
    """自行车（默认 4.2 m/s）。"""

    speed: float = 4.2

    @property
    def mode(self) -> Mode:
        """交通模式。"""
        return Mode.BIKE

    def label_key(self, label: Label) -> LabelKey:
        """(节点, 0)：方向状态不参与自行车成本（C++ bike 邻接不使用 n.dir_），
        折叠为节点键以进入数组化快路径。"""
        return (label.node, 0)


    def _direction_allowed(self, g: RoutingGraph, way: int, way_dir: Direction) -> bool:
        oneway = g.way_oneway_bike[way]
        reverse = g.way_oneway_reverse[way]
        return (not oneway) or way_dir is (Direction.BACKWARD if reverse else Direction.FORWARD)

    def way_cost(self, g: RoutingGraph, way: int, dist: int, way_dir: Direction) -> Cost | None:
        """自行车成本。"""
        if not g.way_bike[way] or not self._direction_allowed(g, way, way_dir):
            return None
        speed = self.speed + (
            (-0.7 if g.way_big_street[way] else 0.0)
            + (0.5 if g.way_motor_vehicle_no[way] else 0.0)
        )
        cost = int(round(dist / speed)) if speed > 0 else 0
        duration = int(round(dist / self.speed)) if self.speed > 0 else 0
        return Cost(cost, duration)

    def node_cost(self, g: RoutingGraph, node: int) -> Cost | None:
        """节点可骑性。"""
        return Cost(0, 0) if g.node_bike[node] else None

    def resolve_start_nodes(
        self, g: RoutingGraph, way: int, node: int, level: Level
    ) -> Iterator[Label]:
        """起点：节点键标签。"""
        del way, level
        yield Label(node, 0, 0)

    def resolve_all_nodes(
        self, g: RoutingGraph, node: int, level: Level
    ) -> Iterator[Label]:
        """终点：节点键标签。"""
        del level
        yield Label(node, 0, 0)

    def is_dest_reachable(
        self, g: RoutingGraph, label: Label, way: int, way_dir: Direction
    ) -> bool:
        """终点侧 way 可行。"""
        del label
        return self.way_cost(g, way, 0, way_dir) is not None

    def neighbors(
        self, g: RoutingGraph, label: Label, search_dir: Direction
    ) -> Iterator[Edge]:
        """展开（oneway 由 way_cost 控制；节点键折叠后 state 恒 0）。"""
        ways, positions = g.node_ways(label.node)
        for way, i in zip(ways.tolist(), positions.tolist(), strict=True):
            nodes = g.way_nodes(way)
            k = len(nodes)
            for base, to_pos in ((Direction.BACKWARD, i - 1), (Direction.FORWARD, i + 1)):
                if to_pos < 0 or to_pos >= k:
                    continue
                way_dir = flip(search_dir, base)
                target = int(nodes[to_pos])
                node_cost = self.node_cost(g, target)
                if node_cost is None:
                    continue
                dist = g.way_node_dist(way, min(i, to_pos))
                way_cost = self.way_cost(g, way, dist, way_dir)
                if way_cost is None:
                    continue
                yield Edge(
                    target,
                    0,
                    Cost(way_cost.cost + node_cost.cost, way_cost.duration + node_cost.duration),
                    dist,
                    way,
                    i,
                    to_pos,
                )

    @property
    def fast_search(self) -> bool:
        """节点键数组化快路径。"""
        return True

    def lower_bound(self, dist_m: float) -> float:
        """dist / (v + 0.5)。"""
        return dist_m / (self.speed + 0.5)

    def upper_bound(self, dist_m: float) -> float:
        """dist / (v - 0.7)。"""
        return dist_m / (self.speed - 0.7)

    def way_duration(self, g: RoutingGraph, way: int, dist: int) -> int:
        """纯骑行时间。"""
        del way
        return int(round(dist / self.speed)) if self.speed > 0 else 0


# ---------------------------------------------------------------- car


@dataclass(frozen=True)
class CarProfile:
    """小汽车：限速 + 目的地惩罚 + 掉头惩罚。

    uturn=False 时关闭掉头检测（label 折叠为节点键，走数组化快路径）；
    路径仍然合法，只是不再对掉头加 120s 惩罚。
    """

    uturn_penalty: int = UTURN_PENALTY_CAR
    uturn: bool = True

    @property
    def mode(self) -> Mode:
        """交通模式。"""
        return Mode.CAR

    def label_key(self, label: Label) -> LabelKey:
        """(节点, way_pos*2+dir)；uturn=False 时恒 0（节点键折叠）。"""
        return (label.node, label.state)

    def _direction_allowed(self, g: RoutingGraph, way: int, way_dir: Direction) -> bool:
        oneway = g.way_oneway_car[way]
        reverse = g.way_oneway_reverse[way]
        return (not oneway) or way_dir is (Direction.BACKWARD if reverse else Direction.FORWARD)

    def way_cost(self, g: RoutingGraph, way: int, dist: int, way_dir: Direction) -> Cost | None:
        """汽车成本：dist * 3.6 / 限速；目的地 way 惩罚 x5 + 120。"""
        if not g.way_car[way] or not self._direction_allowed(g, way, way_dir):
            return None
        kmh = int(g.way_speed_kmh[way])
        base = int(round(dist * 3.6 / kmh)) if kmh > 0 else 0
        if g.way_is_destination[way]:
            return Cost(base * 5 + 120, base)
        return Cost(base, base)

    def node_cost(self, g: RoutingGraph, node: int) -> Cost | None:
        """节点可通行性。"""
        return Cost(0, 0) if g.node_car[node] else None

    def resolve_start_nodes(
        self, g: RoutingGraph, way: int, node: int, level: Level
    ) -> Iterator[Label]:
        """起点：匹配 way 的双向标签（uturn=False 时折叠为节点键）。"""
        del level
        if not self.uturn:
            yield Label(node, 0, 0)
            return
        ways, _ = g.node_ways(node)
        for i, w in enumerate(ways.tolist()):
            if w == way:
                yield Label(node, i * 2 + Direction.FORWARD.value, 0)
                yield Label(node, i * 2 + Direction.BACKWARD.value, 0)

    def resolve_all_nodes(
        self, g: RoutingGraph, node: int, level: Level
    ) -> Iterator[Label]:
        """终点：全部 (way_pos, dir)（uturn=False 时折叠为节点键）。"""
        del level
        if not self.uturn:
            yield Label(node, 0, 0)
            return
        ways, _ = g.node_ways(node)
        for i in range(len(ways)):
            yield Label(node, i * 2 + Direction.FORWARD.value, 0)
            yield Label(node, i * 2 + Direction.BACKWARD.value, 0)

    def is_dest_reachable(
        self, g: RoutingGraph, label: Label, way: int, way_dir: Direction
    ) -> bool:
        """终点侧 way 可行（掉头由搜索处理）。"""
        del label
        return self.way_cost(g, way, 0, way_dir) is not None

    def neighbors(
        self, g: RoutingGraph, label: Label, search_dir: Direction
    ) -> Iterator[Edge]:
        """展开（uturn=True 含掉头惩罚；uturn=False 节点键折叠）。"""
        if not self.uturn:
            yield from self._neighbors_node_keyed(g, label, search_dir)
            return
        arrive_way_pos, arrive_dir_v = divmod(label.state, 2)
        arrive_dir = Direction(arrive_dir_v)
        ways, positions = g.node_ways(label.node)
        for way_pos, (way, i) in enumerate(
            zip(ways.tolist(), positions.tolist(), strict=True)
        ):
            nodes = g.way_nodes(way)
            k = len(nodes)
            for base, to_pos in ((Direction.BACKWARD, i - 1), (Direction.FORWARD, i + 1)):
                if to_pos < 0 or to_pos >= k:
                    continue
                way_dir = flip(search_dir, base)
                target = int(nodes[to_pos])
                node_cost = self.node_cost(g, target)
                if node_cost is None:
                    continue
                dist = g.way_node_dist(way, min(i, to_pos))
                way_cost = self.way_cost(g, way, dist, way_dir)
                if way_cost is None:
                    continue
                is_uturn = way_pos == arrive_way_pos and way_dir is arrive_dir.flip()
                target_state = way_pos_in_node(g, target, way, to_pos) * 2 + way_dir.value
                cost = way_cost.cost + node_cost.cost
                if is_uturn:
                    cost += self.uturn_penalty
                yield Edge(
                    target,
                    target_state,
                    Cost(cost, way_cost.duration + node_cost.duration),
                    dist,
                    way,
                    i,
                    to_pos,
                )

    def _neighbors_node_keyed(
        self, g: RoutingGraph, label: Label, search_dir: Direction
    ) -> Iterator[Edge]:
        """uturn=False 的展开：节点键（与快路径 EdgeTable 同语义）。"""
        ways, positions = g.node_ways(label.node)
        for way, i in zip(ways.tolist(), positions.tolist(), strict=True):
            nodes = g.way_nodes(way)
            k = len(nodes)
            for base, to_pos in ((Direction.BACKWARD, i - 1), (Direction.FORWARD, i + 1)):
                if to_pos < 0 or to_pos >= k:
                    continue
                way_dir = flip(search_dir, base)
                target = int(nodes[to_pos])
                node_cost = self.node_cost(g, target)
                if node_cost is None:
                    continue
                dist = g.way_node_dist(way, min(i, to_pos))
                way_cost = self.way_cost(g, way, dist, way_dir)
                if way_cost is None:
                    continue
                yield Edge(
                    target,
                    0,
                    Cost(way_cost.cost + node_cost.cost, way_cost.duration + node_cost.duration),
                    dist,
                    way,
                    i,
                    to_pos,
                )

    @property
    def fast_search(self) -> bool:
        """uturn=False 时启用数组化快路径。"""
        return not self.uturn

    def lower_bound(self, dist_m: float) -> float:
        """3.6 / 130 * dist（130 km/h 上界）。"""
        return (3.6 / 130.0) * dist_m

    def upper_bound(self, dist_m: float) -> float:
        """3.6 / 15 * dist。"""
        return (3.6 / 15.0) * dist_m

    def way_duration(self, g: RoutingGraph, way: int, dist: int) -> int:
        """纯行驶时间（限速，不含目的地惩罚）。"""
        kmh = int(g.way_speed_kmh[way])
        return int(round(dist * 3.6 / kmh)) if kmh > 0 else 0


def make_profile(profile: str, foot_speed: float | None = None) -> RoutingProfile:
    """profile 名 -> 实例（HTTP 层入口）。"""
    match profile:
        case "foot":
            return FootProfile(speed=foot_speed if foot_speed else 1.2)
        case "wheelchair":
            return FootProfile(wheelchair=True, speed=foot_speed if foot_speed else 0.8)
        case "bike":
            return BikeProfile()
        case "car":
            return CarProfile()
        case _:
            msg = f"unknown profile: {profile}"
            raise ValueError(msg)
