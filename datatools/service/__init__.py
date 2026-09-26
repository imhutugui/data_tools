"""datatools.service — slam_common Service/RPC（R7）的 Python 侧。

传输：eCAL 原生 service（Windows/Linux 双平台，见 docs/R7_RPC_PLAN.md §0）。

组成：
  - slam_service_client  : SlamServiceClient —— 12 个 method 的同步调用封装（真实现）
  - slam_service_server  : SlamServiceStubServer —— 测试桩服务器（期 3 跨语言 e2e 用）

硬性约定（R7 第 3 条，client/server 一致）：
  - 超时必填（默认 500ms；GetCostmap 用 5000ms）；
  - 失败也回包：server 不在线 / 超时 / Parse 失败 / 业务错误一律返回带 Status 的
    Response 对象，绝不抛异常穿透、绝不静默丢弃；
  - 调用方可通过返回对象的 status.error_name / status.code 区分失败原因。
"""

from datatools.service.slam_service_client import SlamServiceClient
from datatools.service.slam_service_server import SlamServiceStubServer

__all__ = ["SlamServiceClient", "SlamServiceStubServer"]
