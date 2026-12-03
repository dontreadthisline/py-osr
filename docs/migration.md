# 迁移说明：C++ osr -> py-osr

本文记录语义保持、有意简化与未迁移的能力，作为行为差异的权威参考。

## 保持的领域模型

- **路由节点**：被 >= 2 条路由 way 引用的 OSM 节点；或带阻拦/电梯/平台标签
  且被至少 1 条 way 引用的节点（对应 `node_way_counter_.is_multi`）。
- **邻接即 way**：节点的邻居 = 它在每条所属 way 中的前后路由节点；
  `way_node_dist` 存 way 内相邻路由节点间距（米）。
- **成本模型**（秒）：foot（大路/侧路/电梯惩罚、wheelchair 禁台阶）、
  bike（oneway、大路惩罚）、car（限速、目的地 x5+120、掉头 120）。
- **Dijkstra**：时间截断（`max`），逐起点候选搜索 + 分量剪枝 +
  `kMaxMatchingDistanceSquaredRatio=9` 匹配半径剪枝。
- **匹配**：最近 way -> 左右路由节点 -> 进入成本（`flip(search_dir, edge_dir)`
  的方向语义逐条对齐 C++）。
- **路径输出**：GeoJSON FeatureCollection，metadata duration/distance，
  段属性 level/osm_way_id/cost/distance；图/平台/楼层端点属性集合同名。
- **direction 参数**：forward/backward，语义与 C++ 相同（搜索方向翻转）。

## 有意简化（精度/覆盖面的权衡）

1. **匹配最近段近似**：way 距离在 KDTree 最近折线点的相邻两段上计算。
   超长直线段（> 400 m）且无折线点在 2 倍匹配半径内时可能漏候选，
   由匹配层的 4 次半径倍增兜底；实测城区路网无影响。
2. **标签遍历距离**：匹配累计距离用 haversine（C++ 用等距圆柱近似），
   数值略有差异，方向一致。
3. **路径重建**：前驱表直接记录松弛边 (way, from_pos, to_pos)，
   不像 C++ 重新展开 `find_connecting_way`（等价但更直接，也回避了
   C++ 中环路 polyline 回绕的特判）。
4. **car 状态空间**：C++ 每 key 32 槽（way_pos x dir，上限 16 条 way）；
   py-osr 用 (node, way_pos*2+dir) 作 key，节点 way 数超过 16 时依然正确。
5. **平台**：只取 node/way 自身的平台标签（C++ 还合并 relation 平台）。

## 未迁移（按需求裁剪）

- turn restriction（关系型转向限制）与 conditional restriction；
- bus / railway / ferry / HGV profile（含其 way 属性与成本）；
- 双向 Dijkstra（`routing` 参数仅接受 `dijkstra`；A* + 早停已实现）；
- elevation（高程存储与成本）、map matching、sharing mobility、
  timezone / 低排放区、blocked nodes；
- 静态文件服务（osr-backend 的 `-s web`；py-osr 专注 API）。

### 为什么 turn restriction / conditional 未迁移

- turn restriction 需要第三个 relation pass（from/via/to 成员解析到内部索引）、
  按 via 节点的 CSR 限制表、以及邻接展开中的逐边检查（含 only/no 语义与
  方向翻转）。这是抽取 + 路由两侧各数百行的独立子系统；
- conditional restriction 还需要条件表达式解析器（日期/时间/时段）、
  timezone 关系装配与运行时求值——依赖整个 osm_areas/timezone 机制；
- 两者是路径质量/覆盖面问题而非性能问题，作为后续独立工作项
  （C++ 侧参考：extract.cc 的 restriction_relation、ways.h 的 is_restricted）。

## 工程差异

| C++ osr | py-osr |
| --- | --- |
| cista vecvec / mmap / bitvec | numpy CSR 数组 + `.npy` 落盘（大数组 mmap） |
| mm_rtree（way bbox） | 稀疏桶网格（纯 numpy）+ 向量化 bbox 过滤 |
| boost::beast HTTP | FastAPI + uvicorn（handler 进线程池；`--workers` 进程级并行） |
| boost::json | pydantic v2（严格类型，无 dict[str, Any]） |
| 模板化 profile（编译期） | Protocol + frozen dataclass（运行期） |
| 多线程抽取 | 多进程分片（way 轻量子进程 + 父进程 C++ 位置索引）+ numpy 向量化后处理 |
| ankerl hash + 32 槽 entry | int 扁平键字典（foot/uturn:car）/ numpy 直址成本表（bike/no-uturn:car） |
| dial 桶队列 | heapq（f = g + h，A*） |
| exe/backend 可执行（内嵌 HTTP） | 单包三子包：域模型在包根，`py_osr.extract`（离线）/ `py_osr.serve`（在线）/ `py_osr.cli`（typer 命令）分离 |

### 搜索实现（对应 C++ astar.h）

- A* 堆序 f = g + h；目标标签登记 + 早停 bound
  `min(2C + ub(min(beeline,1000)), C + ub(10000))`（与 C++ EarlyTermination 相同）；
- 启发式下界与 C++ 相同且可采纳：foot dist/(v+0.1)、bike dist/(v+0.5)、car 3.6/130*dist；
- bike 标签折叠为节点键（C++ bike 邻接不使用 n.dir_，方向状态不参与成本）；
- car `uturn:false`（API 请求参数）折叠为节点键走数组化快路径；
  `uturn:true`（默认）保留 (way_pos, dir) 槽位语义与 120 s 掉头惩罚。

## 类型与风格约束

- Python 3.14，PEP 695 `type` 别名与延迟注解（无 `from __future__ import annotations`）；
- mypy --strict 通过（src + tests）；
- 除 `pydantic` 校验层外不使用 `Any`/`dict[str, Any]`；
- 纯函数优先：tags/graph/dijkstra/route 均为不可变数据上的函数式实现。
