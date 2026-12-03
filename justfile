# py-osr 任务入口
# 用法: cd py-osr && just docs / just serve-docs / just test

default: docs

# 构设计之书 (quarto render + 产物验证: 页面数 / 零外网 CDN / katex 打包)
docs:
    ./scripts/build-docs.sh

# 后台预览书 (先构建再预览, 幂等)
# 入口: 落地页 http://localhost:4878/docs-book/landing.html（端口独立于 event-platform 的 4868/4869）
serve-docs: docs
    @lsof -tiTCP:4878 -sTCP:LISTEN | xargs kill 2>/dev/null || true
    (python3 -m http.server 4868 --bind 127.0.0.1 > /dev/null 2>&1 &)
    sleep 1
    @echo "落地页: http://localhost:4878/docs-book/landing.html"
    @echo "书:     http://localhost:4878/docs-book/book/index.html"

# 改 qmd 自动重渲染的交互式预览 (quarto 原生, 独立端口)
watch:
    cd docs-book && quarto preview --port 4879

# 停止后台预览
stop:
    lsof -tiTCP:4878 -sTCP:LISTEN | xargs kill 2>/dev/null || echo "无运行实例"

# 启动路由服务 (真实数据)
api:
    uv run py-osr api -d ../osm-data/osr-extract --host 127.0.0.1 --port 8080

# 跑测试
test:
    uv run pytest tests/ -q

# 类型检查
typecheck:
    uv run mypy --strict src tests
