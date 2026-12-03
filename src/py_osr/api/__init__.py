"""py-osr HTTP API 子包：FastAPI 应用 + GeoJSON 输出 + uvicorn 多 worker。"""

from py_osr.api.app import create_app

__all__ = ["create_app"]
