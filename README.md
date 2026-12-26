# py-osr · 从 OSM 到一条路线

输入两组经纬度，py-osr 返回分段的 GeoJSON。在仓库的测试街区里，从东向西走，行人走南街，汽车得绕到北街。直走 **1,834 米**，绕行 **3,835 米**。差别出在两条街的单行方向。两次请求读的是同一份路网。

[设计之书](https://dontreadthisline.github.io/py-osr/) · [推算这条路线](https://dontreadthisline.github.io/py-osr/01-intro.html) · [搜索演示](https://dontreadthisline.github.io/py-osr/04-search.html) · [接口与排错](https://dontreadthisline.github.io/py-osr/08-api.html)

## 在测试街区跑一遍

需要 Python 3.14 和 uv。以下命令在仓库根目录执行。第一步调用测试夹具生成很小的合成 OSM PBF。**抽取会递归删除再重建输出目录**，这里用新建的临时目录，替换输入数据时也请保留这个做法。

```bash
uv sync --locked
demo=$(mktemp -d)
uv run python - "$demo/grid.osm.pbf" <<'PY'
import runpy, sys
from pathlib import Path
runpy.run_path("tests/conftest.py")["_write_grid_pbf"](Path(sys.argv[1]))
PY
uv run py-osr extract -i "$demo/grid.osm.pbf" -o "$demo/graph" --shards 1
uv run py-osr api -d "$demo/graph" --host localhost --port 8080 --workers 1
```

在另一终端请求服务。坐标取自 [汽车单行道测试](tests/test_api.py)，只在这份合成数据上有下面的预期值。

```bash
curl -sS http://localhost:8080/api/health
curl -sS http://localhost:8080/api/route -H 'Content-Type: application/json' -d '{
  "start": {"lat": 39.9005, "lng": 116.4199},
  "destination": {"lat": 39.9005, "lng": 116.4001},
  "profile": "car",
  "max": 3600
}'
```

健康检查应报 7 条 way、7 个路由节点。汽车路线的 `metadata` 为 `{"duration":691,"distance":3835.0}`。四段的 `osm_way_id` 依次为 0、101、101、0。0 标记接入段，北街 101 在中间路口拆成两段。改为 `foot`，两段主路变成 100，总时长 1,528 秒。用自己的 PBF 时先确认覆盖起终点及可能的绕行范围。

## 从数据读到代码

1. [抽取](src/py_osr/extract/) 读节点标签和 way，保留折线、通行属性和两套相互索引的路由节点序列。[RoutingGraph](src/py_osr/graph.py) 保存 47 个 NumPy 数组与清单。
2. 启动时建[折线点网格](src/py_osr/spatial.py)和[出边表](src/py_osr/search.py)。[匹配](src/py_osr/matching.py)将坐标投到路段上，从投影点沿两个方向寻找可接入的节点。
3. [Router](src/py_osr/route.py) 按候选顺序尝试有成本上限的 A\*，沿前驱重建折线。[出行方式](src/py_osr/profiles.py)决定状态和计价。步行与轮椅跟踪楼层，默认汽车跟踪来路和方向。骑行和 `car` 配 `uturn:false` 用节点数组，首次查询还要算边成本。
4. [FastAPI](src/py_osr/api/app.py) 提供 `GET /api/health` 和四个 POST。`/api/route` 接受上面的请求。`/api/levels`、`/api/graph`、`/api/platforms` 共用 `{"waypoints":[116.39,39.89,116.46,39.92]}`，分别返回楼层、路网和站台。查询框和 GeoJSON 均经度在前。

## 使用边界

- `routing` 只接受兼容值 `dijkstra`。常规路线的搜索成本必须 **小于** `max`，其中可含惩罚。相距不足 8 米会先直连，固定 60 秒，跳过限额与路网检查。
- 支持 `foot`、`wheelchair`、`bike`、`car`。未抽取关系型转向限制。快路径对中间边缺少方式通行标志检查，反向查询输出也可能断接。请先读[已知限制](docs/migration.md)，勿据此认定路线合法、无障碍或全局最优。
- [北京基准](docs/benchmark.md)包括失败查询和首次建缓存开销。换用自己的路网后，命中数和延迟需要一起测。

## 验证与构书

```bash
uv run pytest -q
uv run mypy --strict src tests
./scripts/build-docs.sh
python -m http.server 4878 --bind localhost --directory docs-book/book
```

测试会重建 `tests/data/grid.osm.pbf`。构书需要 Quarto、Bash 和 Python 3。[书稿](docs-book/index.qmd)渲染后从 [本地首页](http://localhost:4878/) 进入。main 分支的 [Pages 工作流](.github/workflows/pages.yml) 发布同一目录。
