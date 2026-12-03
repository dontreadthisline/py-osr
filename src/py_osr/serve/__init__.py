"""py-osr 在线服务子包：FastAPI HTTP + uvicorn 多 worker。"""

from py_osr.serve.api import create_app

__all__ = ["create_app"]
