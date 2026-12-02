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
- A* / 双向 Dijkstra（`routing` 参数仅接受 `dijkstra`）；
- elevation（高程存储与成本）、map matching、sharing mobility、
  timezone / 低排放区、blocked nodes、Dijkstra 早停；
- 静态文件服务（osr-backend 的 `-s web`；py-osr 专注 API）。

## 工程差异

| C++ osr | py-osr |
| --- | --- |
| cista vecvec / mmap / bitvec | numpy CSR 数组 + `.npy` 落盘（大数组 mmap） |
| mm_rtree（way bbox） | scipy cKDTree（折线点）+ 向量化 bbox 过滤 |
| boost::beast HTTP | FastAPI + uvicorn（handler 进线程池） |
| boost::json | pydantic v2（严格类型，无 dict[str, Any]） |
| 模板化 profile（编译期） | Protocol + frozen dataclass（运行期） |
| 多线程抽取 | 单线程抽取 + numpy 向量化后处理 |

## 类型与风格约束

- Python 3.14，PEP 695 `type` 别名与延迟注解（无 `from __future__ import annotations`）；
- mypy --strict 通过（src + tests）；
- 除 `pydantic` 校验层外不使用 `Any`/`dict[str, Any]`；
- 纯函数优先：tags/graph/dijkstra/route 均为不可变数据上的函数式实现。
