#!/usr/bin/env bash
# build-docs.sh — py-osr 设计之书构建 (quarto + 本地 katex)
# 验证项: 页面数、零外网 CDN 引用
set -euo pipefail
cd "$(dirname "$0")/.."

QUARTO_BIN="${QUARTO_BIN:-quarto}"
if ! command -v "$QUARTO_BIN" >/dev/null 2>&1; then
  echo "错误: 未找到 quarto。安装: brew install quarto" >&2
  exit 1
fi

cd docs-book
"$QUARTO_BIN" render

# ---- 入口置换：落地页成为站点根，书首页改名 book.html ------------------------
# GitHub Pages / quarto preview 的根路由是输出目录的 index.html——
# 置换后访问 / 即落地页，书从 book.html 进入。
mv book/index.html book/book.html
mv book/landing.html book/index.html
cd book
python3 - <<'PYTHON'
import json
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

for path in Path(".").glob("*.html"):
    if path.name == "index.html":
        continue
    text = path.read_text()
    for old in ("./", "./index.html", "index.html"):
        text = text.replace(f'href="{old}"', 'href="./book.html"')
    path.write_text(text)

class Anchors(HTMLParser):
    def __init__(self, page):
        super().__init__()
        self.ids = set()
        self.feed(page.read_text(encoding="utf-8"))
        self.close()

    def handle_starttag(self, tag, attrs):
        if anchor := dict(attrs).get("id"):
            self.ids.add(anchor)


root = Path(".")
anchors = {p.name: Anchors(p).ids for p in root.glob("*.html") if p.name != "index.html"}
index = root / "search.json"
items = json.loads(index.read_text(encoding="utf-8"))
indexed = set()
for item in items:
    for field in ("href", "objectID"):
        url = urlsplit(item[field])
        page = url.path.removeprefix("./")
        if page == "index.html":
            page = "book.html"
            item[field] = url._replace(path=page).geturl()
        if url.scheme or url.netloc or page not in anchors or (
            url.fragment and unquote(url.fragment) not in anchors[page]
        ):
            raise SystemExit(f"搜索目标无效: {field}={item[field]}")
        if field == "href":
            indexed.add(page)
if missing := anchors.keys() - indexed:
    raise SystemExit(f"缺少搜索记录: {sorted(missing)}")
index.write_text(json.dumps(items, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(f"搜索目标校验通过: {len(items)} 条，{len(indexed)} 页")
PYTHON
test "$(ls ./*.html | wc -l)" -eq 10
if grep -lE 'https://cdn|https://unpkg|https://jsdelivr' ./*.html; then
  echo "发现 CDN 引用" >&2
  exit 1
fi
for asset in katex.min.js katex.min.css LICENSE.txt fonts/OFL.txt; do
  test -s "resources/libs/katex/$asset" || { echo "缺少 $asset" >&2; exit 1; }
done
echo "构建完成，10 页与随书资源已核验"
