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

# ---- 产物验证 ---------------------------------------------------------------
# 注意: grep 无匹配返回 1，在 pipefail 下会静默杀掉脚本——必须 || true 消化
pages=$({ ls book/*.html 2>/dev/null || true; } | wc -l | tr -d ' ')
if [ "$pages" -lt 10 ]; then
  echo "错误: 预期至少 10 个页面（landing + index + 8 章），实际 $pages" >&2
  exit 1
fi
echo "页面数: $pages ✓（含落地页副本）"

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
