# py-osr

基于 OSM PBF 的多 profile 路网路由服务。核心设计是**不建图**：路网以近乎 OSM 原生的形态落库——
节点还是节点，路还是折线，没有任何一张图被物化；邻接由 way 的内部顺序隐含，成本由 profile
在运行期对 way 属性计算。一份数据伺候四种出行方式：

- **抽取**：`osmium`（pyosmium 4.x）解析 PBF，`numpy` CSR 数组落盘（47 个 `.npy`）；
  多进程分片（子进程轻量 + 父进程位置索引并行）；
- **路由**：foot（含室内楼层/电梯）/ wheelchair / bike / car 四个 profile，
  A\* + 早停（时间截断 Dijkstra）；bike 与 car（uturn:false）走数组化快路径
  （全局出边表 + 预计算边成本）；
- **空间索引**：稀疏桶网格（纯 numpy，直接指向折线数组，无坐标副本）；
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

四个业务端点（pydantic 校验）：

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

- [设计之书（在线版）](https://dontreadthisline.github.io/py-osr/)：GitHub Pages 托管，随 main 分支 CI 自动构建
- [设计之书（源码）](docs-book/index.qmd)（quarto 构建：`just docs`，预览：`just serve-docs`）：
  项目介绍 -> 算法讲解（数据模型 / 匹配 / 搜索）-> 系统设计（架构 / 抽取 / 基准 / 接口）
- [能力边界说明](docs/migration.md)：未覆盖能力清单（转向限制、公交/铁路 profile 等）与实现语义细节
- [性能评估报告](docs/benchmark.md)：抽取/加载/路由/HTTP 延迟与内存测量

## 目录结构

单包 + 三个子包（离线 / 在线 / CLI 分离，域模型在包根）：

```
src/py_osr/
├── types.py       # 坐标/楼层/方向/数组别名
├── tags.py        # OSM 标签解析 + profile 可达性（纯函数）
├── graph.py       # RoutingGraph（不可变容器 + save/load）
├── spatial.py     # 稀疏桶网格点索引
├── matching.py    # 起终点匹配（左右门牌 + 候选剪枝）
├── profiles.py    # foot/wheelchair/bike/car 成本模型与邻接展开
├── search.py      # A*（字典/数组双实现）+ 全局出边表
├── route.py       # 路由编排（Router）+ 路径重建
├── extract/       # 离线：PBF -> CSR 路由图（collect/merge/postprocess）
├── api/           # 在线：app（FastAPI 端点）/ geojson / worker（多进程）
└── cli/           # typer 命令：extract / api / bench
```
