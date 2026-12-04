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
for f in book/*.html; do
  perl -pi -e 's|href="\./index\.html"|href="./book.html"|g; s|href="index\.html"|href="book.html"|g' "$f"
done

# ---- 产物验证 ---------------------------------------------------------------
# 注意: grep 无匹配返回 1，在 pipefail 下会静默杀掉脚本——必须 || true 消化
pages=$({ ls book/*.html 2>/dev/null || true; } | wc -l | tr -d ' ')
if [ "$pages" -lt 10 ]; then
  echo "错误: 预期至少 10 个页面（index 落地 + book 首页 + 8 章），实际 $pages" >&2
  exit 1
fi
echo "页面数: $pages ✓（入口置换完成：/ 即落地页）"

cdn=$({ grep -rlE 'https://cdn|https://unpkg|https://jsdelivr' book/*.html 2>/dev/null || true; } | wc -l | tr -d ' ')
if [ "$cdn" -ne 0 ]; then
  echo "错误: 发现 $cdn 个页面引用外网 CDN" >&2
  exit 1
fi
echo "零外网 CDN 引用 ✓"

if [ -f book/resources/libs/katex/katex.min.js ]; then
  echo "katex 随书打包 ✓"
else
  echo "警告: 未发现随书 katex（数学公式将无法离线渲染）" >&2
fi
echo "构建完成: docs-book/book/index.html"
