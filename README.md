# py-osr

[osr](https://github.com/motis-project/osr)（Open Street Router）的 Python 重写。
不是逐行翻译，而是保留 osr 的领域模型（路由节点 = 共享节点、way 即邻接表、
profile 化成本、时间截断 Dijkstra、GeoJSON 输出），用 Python 原生方式实现：

- **抽取**：`osmium`（pyosmium 4.x）解析 PBF，`numpy` CSR 数组替代 cista vecvec；
  多进程分片（子进程轻量 + 父进程 C++ 位置索引并行）；
- **路由**：foot（含室内楼层/电梯）/ wheelchair / bike / car 四个 profile，
  A* + 早停（port of C++ astar.h）；bike 与 car（uturn:false）走数组化快路径
  （全局出边表 + 预计算边成本）；
- **空间索引**：稀疏桶网格（纯 numpy）替代 C++ mm_rtree；无 scipy 依赖；
- **服务**：FastAPI + pydantic 严格类型校验；`--workers` 多进程并行；
- **CLI**：typer（离线 extract / 在线 api / 基准 bench 三命令）；
- **依赖管理**：uv；**类型检查**：mypy --strict 零错误；**测试**：pytest 43 例。

## 快速开始

```bash
# 抽取（离线；多进程分片，China 全量实测 ~5.3 分钟，产出 2.5 GB）
uv run py-osr extract -i ../osm-data/china-260712.osm.pbf -o ../osm-data/osr-extract --shards 6

# 启动服务（在线；加载 0.5s + 索引 ~17s，--workers N 多进程并行）
uv run py-osr api -d ../osm-data/osr-extract --host 0.0.0.0 --port 8080 --workers 1

# 性能基准（路由延迟 / bbox 端点 / HTTP / 内存）
uv run py-osr bench -d ../osm-data/osr-extract -n 20 -o benchmark/results/beijing.json
```

CLI 为 [typer](https://typer.tiangolo.com/)（与 FastAPI 同作者）：`py-osr --help` 查看全部命令。

## HTTP API

与 C++ osr-backend 相同的四个端点（请求/响应字段保持一致，pydantic 校验）：

| 端点 | 说明 |
| --- | --- |
| `POST /api/route` | `{start:{lat,lng,level?}, destination:{...}, profile, direction, max, routing, footSpeed}` -> GeoJSON FeatureCollection（metadata: duration/distance） |
| `POST /api/levels` | `{waypoints:[minLng,minLat,maxLng,maxLat]}` -> 降序楼层列表 |
| `POST /api/graph` | `{waypoints:[...]}` -> bbox 内边 + way 几何 FeatureCollection |
| `POST /api/platforms` | `{waypoints:[...], level?}` -> 平台 FeatureCollection |
| `GET /api/health` | 健康检查 |

profile 取值：`foot` / `wheelchair` / `bike` / `car`；routing 仅支持 `dijkstra`；
car 可加 `"uturn": false` 关闭掉头检测（数组化快路径，p50 ~16 ms）。

## 开发

```bash
uv run pytest                    # 测试（合成 PBF 端到端，43 例）
uv run mypy --strict src tests   # 类型检查
uv run py-osr bench -d <graph 目录> -n 20  # 性能基准
```

## 文档

- [设计之书（在线版）](https://dontreadthisline.github.io/py-osr/landing.html)：GitHub Pages 托管，随 main 分支 CI 自动构建
- [设计之书（源码）](docs-book/index.qmd)（quarto 构建：`just docs`，预览：`just serve-docs`）：
  项目介绍 -> 算法讲解（数据模型 / 匹配 / 搜索）-> 系统设计（架构 / 抽取 / 基准 / 接口）
- [迁移说明](docs/migration.md)：与 C++ osr 的语义差异、未迁移能力清单
- [性能评估报告](docs/benchmark.md)：抽取/加载/路由/HTTP 延迟与内存测量

## 目录结构

单包 + 三个子包（离线 / 在线 / CLI 分离，域模型在包根）：

```
src/py_osr/
├── types.py       # 坐标/楼层/方向/数组别名
├── tags.py        # OSM 标签解析 + profile 可达性（纯函数）
├── graph.py       # RoutingGraph（不可变容器 + save/load）
├── spatial.py     # 稀疏桶网格点索引
├── matching.py    # 起终点匹配（port of lookup.h）
├── profiles.py    # foot/wheelchair/bike/car 成本模型与邻接展开
├── search.py      # A*（字典/数组双实现）+ 全局出边表
├── route.py       # 路由编排（Router）+ 路径重建
├── extract/       # 离线：PBF -> CSR 路由图（collect/merge/postprocess）
├── api/           # 在线：app（FastAPI 端点）/ geojson / worker（多进程）
└── cli/           # typer 命令：extract / api / bench
```
