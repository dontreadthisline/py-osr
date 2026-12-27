# py-osr

一个基于 OpenStreetMap 的 Python 路由器。将 PBF 抽取为 NumPy 数组，按步行、轮椅、骑行或汽车模型查路，返回分段的 GeoJSON。移植自 [motis-project/osr](https://github.com/motis-project/osr)，覆盖的规则见[迁移记录](docs/migration.md)。

**[《街道路由的计算方法》](https://dontreadthisline.github.io/py-osr/)** 用同一组配送坐标核对 PBF、NumPy 索引、吸附、A* 状态与 GeoJSON。两条步道改变了路由节点，汽车返程折线保持不变，报告里程从 901 米变为 1,345 米。运行 [verify.py](docs-book/resources/verify.py) 可复算标签和接口边界，另见[汽车快路径的禁行反例](https://dontreadthisline.github.io/py-osr/07-benchmark.html)。

[重做实验](https://dontreadthisline.github.io/py-osr/01-intro.html) · [节点与计长](https://dontreadthisline.github.io/py-osr/02-data-model.html) · [A* 单步演示](https://dontreadthisline.github.io/py-osr/04-search.html) · [HTTP 示例](https://dontreadthisline.github.io/py-osr/08-api.html)

## 在合成街区跑一遍

准备 Python 3.14 和 uv，在仓库根目录执行下列命令。每次运行 [block.py](docs-book/resources/block.py) 都会新建临时目录，写出 PBF 和路网，并通过 Python 接口打印四种方式的往返路线。首行 `data:` 后面是图目录。

```bash
uv sync --locked
log=$(mktemp)
uv run python docs-book/resources/block.py | tee "$log"
uv run python docs-book/resources/block.py --paths
graph=$(sed -n 's/^data: //p' "$log")
uv run py-osr api -d "$graph" --host 127.0.0.1 --port 8080 --workers 1
```

这里加载的是第一次生成的原图。在另一个终端请求汽车东行。

```bash
curl -fsS http://127.0.0.1:8080/api/health
curl -fsS http://127.0.0.1:8080/api/route \
  -H 'Content-Type: application/json' \
  -d '{"start":{"lat":0.00005,"lng":-0.001},
       "destination":{"lat":0.00005,"lng":0.007},
       "profile":"car"}'
```

原图的 `metadata` 给出 901 米、96 秒。三段的 `osm_way_id` 分别为 0、14、0，两端是虚拟接入段。加入步道的图中东行改走 13 号路，耗时 136 秒。若交换起终点，原图西行 96 秒，加步道后西行 150 秒，仍走 14 号路。

## 换成自己的数据

**抽取器会递归删除已有的目标目录。** 用新建的临时父目录保存输出，原始 PBF 留在其他位置。示例假定本地文件名为 `region.osm.pbf`。

```bash
work=$(mktemp -d)
uv run py-osr extract -i region.osm.pbf -o "$work/graph" --shards 1
uv run py-osr api -d "$work/graph" --host 127.0.0.1 --port 8080 --workers 1
```

查询坐标应在新图内。`GET /api/health` 检查规模，`POST /api/graph` 查看折线及路由边，`POST /api/levels` 和 `POST /api/platforms` 查楼层和站台。后三个端点都收 `{"waypoints":[minLng,minLat,maxLng,maxLat]}` 形式的范围。增设工作进程会分别创建点索引和搜索缓冲，先量单进程内存。

## 顺着一次请求读源码

| 位置 | 观察点 |
|---|---|
| [抽取](src/py_osr/extract/postprocess.py) | 折线与相邻路由节点分开存放。边长按节点间大圆距离取整，弯路可能明显低估。 |
| [位置匹配](src/py_osr/matching.py) | 从折线点召回相邻段，再沿道路寻找可用路口。稀疏长线段有漏选风险。 |
| [出行模型](src/py_osr/profiles.py) | 楼层、方向、掉头等规则影响状态键与转移成本。 |
| [搜索](src/py_osr/search.py) | 接口允许的 `routing` 字符串为 `dijkstra`，内部两种搜索实现都以估计剩余成本给堆排序。 |
| [路线编排](src/py_osr/route.py) | 按匹配顺序检查候选，沿前驱还原折线，首尾拼上虚拟段。 |

本版本未抽取完整的 OSM 转向限制关系和条件通行规则。取整、候选选择与提前终止都会影响结果，适合研究路由实现和复现实验。

## 测试与构书

```bash
uv run pytest
uv run mypy src
./scripts/build-docs.sh
python3 -m http.server 4878 --bind 127.0.0.1 --directory docs-book/book
```

测试会重建 `tests/data/grid.osm.pbf`。构书依赖 Quarto、Bash 与 Python 3，产物包含本地数学字体和交互脚本。[在本机阅读](http://127.0.0.1:4878/)。[GitHub Pages 工作流](.github/workflows/pages.yml) 在 main 更新时构建发布。
