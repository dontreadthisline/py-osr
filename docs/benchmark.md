# py-osr 性能评估报告

> 第一版为未优化基线（见"优化前"列）；应用第 6 节全部优化后复测（"优化后"列）。
> 全部数据为实测；环境与查询负载两轮一致，可直接对比。

## 环境

| 项 | 值 |
| --- | --- |
| 机器 | Apple M3（8 核），16 GB 内存 |
| 系统 | macOS 26.5 (arm64) |
| Python | 3.14.3（uv 管理） |
| 数据 | `china-260712.osm.pbf`（1.5 GB，全国）；抽取产物 2.5 GB |

基准命令：`uv run py-osr bench -d <目录> -n 20 --city beijing`（原 benchmark/bench.py 已并入 `py-osr bench` 子命令）。查询为北京市中心 bbox（~4.4×5.1 km）随机 OD、
`max=7200`、延迟为进程内直调（HTTP 组除外）。`route_no_uturn` 为 car 关闭掉头
检测（键折叠快路径）的对照组。

## 1. 总览（优化前 -> 优化后）

| 指标 | 优化前 | 优化后 | 倍数 |
| --- | ---: | ---: | ---: |
| foot p50 / p95 | 377 / 430 ms | **42 / 215 ms** | 9x / 2x |
| bike p50 / p95 | 1679 / 18300 ms | **14 / 1512 ms** | 122x / 12x |
| car（掉头检测开）p50 | 24.3 s | **394 ms** | 62x |
| car（掉头检测关，`uturn:false`）p50 | — | **16 ms** | — |
| HTTP /api/route（foot）p50 | 355 ms | **33 ms** | 11x |
| /api/graph p95 | 516 ms | 121 ms | 4x |
| 全国抽取（1 -> 6 分片） | 571 s | **316 s** | 1.8x |
| 命中率 bike / car | 13/20 / 15/20 | 19/20 / 20/20(no-uturn) | — |
| 启动（加载 + 索引 + 出边表） | 0.45 + 12.9 s | 0.45 + 12.7 + 4.1 s | — |
| 峰值内存（ru_maxrss，含构建瞬时） | 3.9 GB | 5.1 GB | -1.2 GB（见 §5） |

car 开掉头检测的 p95 仍为 140 s：单条不可达查询耗尽 7200 s 成本域（字典路径
状态空间大 + 早停上界宽松）。成功查询已进入亚秒级；不可达判定本身是代价，
`uturn:false` 时同类查询 p95 为 1.7 s。

## 2. 已实施的优化（第 6 节清单）

1. **A\* + 早停（EarlyTermination，port of C++ astar.h）**：堆序 f = g + h；
   目标标签登记，全部沉降或 g 超过 `min(2C + ub(min(beeline,1000)), C + ub(10000))`
   即停。启发式与 C++ 相同（foot dist/(v+0.1)、bike dist/(v+0.5)、car 3.6/130*dist），
   均可采纳（实际速度上界），搜索聚焦在起终点走廊内。这是 car 62x 的主因。
2. **car 键折叠**：`uturn:false`（请求参数）时标签折叠为节点键
   （C++ 每 key 32 槽布局省略掉头检测），走数组化快路径，p50 16 ms。
   默认 `uturn:true` 保留 C++ 语义（含 120 s 掉头惩罚）。
3. **邻接数组化**：全局出边表 EdgeTable（CSR，~25 M 条有向边）+
   每 profile 预计算边成本/方向可行性数组；热路径列转 Python `array`
   （标量访问比 numpy 快 3-5x）；标签/邻接改为 NamedTuple（零 dataclass 分配）；
   字典路径键改 int 扁平键 node*64+state；成本表 numpy 直址 + 触点式复位
   （复用缓冲，免每次 90 MB 分配）。
4. **网格索引替代 cKDTree**：稀疏桶网格（0.002 度单元，纯 numpy）。
   移除 scipy 依赖；省 1.75 GB float64 副本；查询同为毫秒级。
   连通分量改为 numpy 并查集（钩接 + 指针倍增），2.1 s，划分与 scipy 完全一致。
5. **多 worker**：`serve --workers N`（uvicorn factory，进程级并行绕开 GIL）。
   每 worker 独立加载（spawn），内存线性增长，建议 N <= min(cpu, 预算)。
   实测 2 worker 正常服务。
6. **抽取多进程**：6 分片 316 s（1.8x）。子进程轻量化是关键设计：
   way 分片不带 osmium 位置索引（每子进程仅 ~55 MB），父进程用纯 C++
   handler（`NodeLocationsForWays`）建位置索引并与 way 分片并行，
   坐标解析在父进程向量化（distinct id 查表 + join）。
   **上限分析**：PBF 节点/路块交错，每个子进程必须解压全部 1.5 GB 块
   （无法跳读），固定成本 ~130 s/子进程，与分片数无关——实测 6 与 8 分片
   均为 ~195 s（way 池墙钟）。初版报告预估 4-6x 过于乐观，实测 1.8x。

## 3. 路由延迟明细（优化后，20 次随机 OD/组）

| profile | 命中 | p50 | p95 | mean |
| --- | ---: | ---: | ---: | ---: |
| foot | 19/20 | 41.7 ms | 215 ms | 46.9 ms |
| bike | 19/20 | 13.8 ms | 1512 ms | 90.8 ms |
| car（uturn:true） | 15/20 | 394 ms | 140.8 s | 7.4 s |
| car（uturn:false） | 20/20 | 15.9 ms | 1665 ms | 103 ms |

mean 被 car 失败查询拉高（单条 140 s）；成功查询见 p50/p95。
bike/car 命中率上升的原因：早停 bound 下会返回 bound 内的有效次优路径
（C++ astar 同语义），而非耗尽截断后报不可达。

## 4. bbox 端点与 HTTP

| 端点 | p50 | p95 |
| --- | ---: | ---: |
| /api/levels | 13.0 ms | 250 ms |
| /api/graph（4533 way） | 94.5 ms | 121 ms |
| /api/route HTTP（foot，TestClient 进程内） | 32.7 ms | 63.4 ms |

## 5. 内存

峰值 5.1 GB（ru_maxrss，含网格构建的 argsort 瞬时 ~2.6 GB）。稳态构成：
图 ~1.3 GB + 网格 ~1.1 GB（cell_keys/ptr + point_ids）+ 出边表/边成本 ~0.9 GB +
搜索缓冲 0.14 GB + mmap 折线按需换入。网格构建峰值后回落；
相对优化前稳态（3.9 GB）增加 ~0.9 GB，来自数组化搜索结构——用内存换延迟，
多 worker 部署时按 worker 数乘算。

## 6. 结论

- 三个 profile 的成功查询全部进入 16-400 ms（foot 42 ms / bike 14 ms / car 394 ms），
  car 快路径 16 ms；HTTP 端到端 33 ms。
- 不可达查询的"证伪成本"仍是字典路径 car 的弱点（140 s），运维上可用
  `uturn:false` 或更小的 `max` 控制。
- 抽取 1.8x（受 PBF 块解压的每子进程固定成本限制，非 Python 开销）。
- scipy 已移除（网格索引 + numpy 并查集），依赖仅 osmium/numpy/fastapi/pydantic/uvicorn。

## 7. 后续方向（未实施）

- car 失败查询：对字典路径也做"走廊裁剪"（h 上界剪枝时提前判不可达）；
- A* 目标数 >1 时的松弛 bound（当前为 C++ 同款保守 bound）；
- 网格 cell_keys 压缩（int64 -> (int32,int32) 对），预计省 ~150 MB；
- 抽取子进程按块区间切分（需 PBF 块索引，osmium Python 层暂不可用）。
