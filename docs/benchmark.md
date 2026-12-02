# py-osr 性能评估报告（基线，未做优化）

> 依据需求："暂时不做性能优化，但完成性能评估报告（benchmark 下）"。
> 本文全部数据为当前未优化实现的实测基线，并给出瓶颈归因与后续优化方向。

## 环境

| 项 | 值 |
| --- | --- |
| 机器 | Apple M3（8 核），16 GB 内存 |
| 系统 | macOS 26.5 (arm64) |
| Python | 3.14.3（uv 管理，依赖见 pyproject.toml） |
| 数据 | `china-260712.osm.pbf`（1.5 GB，全国） |
| 抽取产物 | `osr-extract/`（2.5 GB，50 个文件） |

基准脚本：`benchmark/bench.py`（`uv run python benchmark/bench.py -d <目录> -n 20 --city beijing`）。
查询对为北京市中心 bbox（39.89–39.93, 116.37–116.43，约 4.4×5.1 km）内随机 OD，
`max=7200`；延迟为进程内直调（HTTP 组除外）。

> 注：脚本 JSON 里 rss 数值受 macOS `ru_maxrss` 单位（字节）影响偏大 1024 倍，
> 下表已按 MB 修正。

## 1. 抽取（一次性，PBF -> 路由图）

| 阶段 | 耗时 | 说明 |
| --- | ---: | --- |
| 节点标签 pass | 106 s | 6,986,819 个带标签节点（osmium C++ 迭代 + Python 解析） |
| way pass | 437 s | 8,323,806 条路由 way（含折线与 OSM 节点引用收集） |
| 后处理 | 26 s | 全 numpy 向量化（路由节点判定 / CSR / 距离 / 分量 / bbox） |
| 落盘 | 1.8 s | 2.5 GB |
| **合计** | **约 571 s（9.5 分钟）** | 峰值内存约 2.5 GB |

产物规模：8.32 M ways、11.64 M 路由节点、109.1 M 折线点、186 K 平台。

对照：C++ osr（多线程 + 原生）在中国数据上为分钟级；py-osr 单进程约 9.5 分钟，
其中纯 Python 的 way 标签解析占 77%（每个 way 一次 dataclass 构造 + dict 哈希）。

## 2. 服务启动（加载 + 空间索引）

| 项 | 耗时 | 内存（RSS） |
| --- | ---: | ---: |
| 图加载（`.npy`，大数组 mmap） | 0.45 s | 1.30 GB |
| cKDTree 构建（109 M 折线点） | 12.9 s | 累计 3.86 GB |
| 常驻合计 | — | **约 3.9 GB** |

C++ osr 全量 mmap + rtree，常驻约 1–2 GB 且启动近乎即时；py-osr 的 KDTree
需 float64 副本（1.75 GB）是内存大头。

## 3. 路由延迟（进程内直调，20 次随机 OD/组）

| profile | 命中 | p50 | p95 | mean | max |
| --- | ---: | ---: | ---: | ---: | ---: |
| foot | 19/20 | 377 ms | 430 ms | 340 ms | 430 ms |
| bike | 13/20 | 1.68 s | 18.3 s | 2.50 s | 18.3 s |
| car | 15/20 | 24.3 s | 179.8 s | 26.1 s | 179.8 s |

平均路径：foot 3.05 km（成本 2680 s）、bike 3.77 km、car 3.76 km。

未命中原因：`max=7200` 成本截断下长距离（> 5 km 且含惩罚）不可达；
失败查询会搜索到整个成本域耗尽，故其延迟反而最高（bike 18 s、car 180 s 的极值均来自失败查询）。

## 4. bbox 端点与 HTTP 开销

| 端点 | p50 | p95 | 说明 |
| --- | ---: | ---: | --- |
| /api/levels | 13.8 ms | 216 ms | 向量化 bbox 过滤 8.3 M way |
| /api/graph | 96.6 ms | 516 ms | 4533 way -> 边+几何 Feature（pydantic 构造为主） |
| /api/route（HTTP vs 直调，foot） | 355 vs 377 ms（p50） | — | HTTP+pydantic 序列化开销 < 15%，瓶颈在路由本身 |

## 5. 瓶颈归因

按影响从大到小：

1. **car 的状态空间膨胀**（p50 24 s，比 foot 慢 64 倍）：
   car 标签键为 `(node, way_pos*2+dir)`，同一节点的每条关联 way × 双向都是独立
   状态，且掉头检测使有效键数大增；而 Dijkstra 无早停，`max=7200`（约 200 km
   驾驶距离）意味着每次查询都要把可达子图（北京市区规模）完整沉降。
2. **解释器与对象开销**：每次松弛要构造 `Label`/`Neighbor`/`Cost` frozen
   dataclass（约 6 次堆分配）、numpy 标量逐个取值（`way_nodes()[i]` 等切片+
   装箱）。foot 1 ms 级的邻接展开 × 百万级标签 = 数百毫秒。
3. **dict/heap 常数**：成本表与前驱表为 Python dict（C++ 为 ankerl dense hash
   + 定长槽位数组），哈希与内存局部性都更差。
4. **匹配层**（每查询 < 20 ms）：KDTree 半径查询 + 逐点投影，占比小。
5. **图/levels 端点**（p50 14–97 ms）：numpy 过滤本身 ~10 ms，剩余为 pydantic
   Feature 构造。

## 6. 优化方向（未实施，按预期收益排序）

1. **Dijkstra 早停**（到达终点标签即停 + 上界剪枝）：对成功查询预计减少
   50–95% 的沉降量（C++ osr 的 EarlyTermination 版本即此思路）。
2. **car 键折叠**：回到 C++ 的 `key=node + 32 槽 entry` 布局，或按需禁用
   掉头检测（可配置 `--no-uturn`），状态数降一个数量级。
3. **邻接展开向量化/数组化**：成本表改 `numpy` 数组（按 node 下标直址），
   前驱表用 `int32` 数组；去掉 dataclass 分配。
4. **KDTree 换 way-bbox 网格**（省 1.75 GB float64 副本，查询同样为毫秒级）。
5. **多 worker 进程**（uvicorn workers）：GIL 下单进程吞吐受限，进程级并行
   可线性扩展 QPS。
6. 抽取侧：way pass 多进程分块（osmium 天然按 PBF block 切分），预计 4–6 倍加速。

## 7. 结论

- 全国数据的抽取、服务启动与内存占用均在单机可用范围（9.5 min / 13 s / 3.9 GB）。
- foot/bike 城市内路由延迟在 0.4–2 s 量级，可用但离 C++（毫秒级）有 2–3 个数量级差距，
  根因是解释器逐标签开销与无早停的全域沉降。
- car 延迟（24 s p50）当前不适合在线服务，需先落地"早停 + 键折叠"（第 6 节 1/2 项）。
- levels/graph/platforms 端点延迟 14–100 ms，与 C++ 同量级，可直接上线。
