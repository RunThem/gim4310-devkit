"""SteadyWin GIM4310 电驱通信与控制工具包(GIM 协议 rev2.2).

对外 API:

    from devkit import GimClient, Risk, frames
    from devkit.transport import CanTransport

    with CanTransport("PCAN_USBBUS1", 1_000_000, "pcan") as link:
        with GimClient(link, 0x201, dry_run=False, permission=Risk.MOTION) as motor:
            motor.connect()          # 协议闸门: 确认 GIM 模式, 自动读应答 ID
            motor.ensure_no_fault()  # 先读异常
            motor.start()
            try:
                motor.speed(30, 2000)     # 30 RPM, 2000 ms
            finally:
                motor.stop()

安全边界(无法通过参数绕过):
- 每一帧按风险分级(`safety.Risk`), 高于 `permission` 的帧在 `GuardedTransport.send()`
  被拒绝, 帧不会到达适配器; 停止/中止属于最低的 SAFETY 级, 任何授权等级都可发;
- `connect()` 之前只允许发两种协议下都零力矩的帧(探针, 以及带 MIT 零力矩尾的停止/中止/消异常/
  查异常); 确认 `0x1C = 0` 后才放行标准 GIM 帧, MIT 模式下本工具不发送任何帧;
- 运动类命令受 `safety.Limits` 约束, 超限直接拒绝.
"""

from __future__ import annotations

from . import frames, models, safety
from .client import Ack, Exchange, GimClient, LinkInfo, Reading
from .defaults import (
    DEFAULT_BITRATE,
    DEFAULT_CHANNEL,
    DEFAULT_DRIVE_ID,
    DEFAULT_HOST_ID,
    DEFAULT_INTERFACE,
)
from .errors import (
    ConfigError,
    DevkitError,
    FaultActiveError,
    LinkStateError,
    NoReplyError,
    ProtocolError,
    ResponseError,
    SafetyViolation,
    TransportError,
)
from .models import Feedback, ModelParams
from .safety import CEILING, Limits, Risk
from .transport import CanFrame, CanTransport, GuardedTransport, Transport

__version__ = "0.2.0"

__all__ = [
    "__version__",
    "frames",
    "models",
    "safety",
    "GimClient",
    "Reading",
    "Exchange",
    "Ack",
    "LinkInfo",
    "Feedback",
    "ModelParams",
    "Risk",
    "Limits",
    "CEILING",
    "DEFAULT_DRIVE_ID",
    "DEFAULT_HOST_ID",
    "DEFAULT_BITRATE",
    "DEFAULT_CHANNEL",
    "DEFAULT_INTERFACE",
    "CanTransport",
    "CanFrame",
    "GuardedTransport",
    "Transport",
    "DevkitError",
    "ConfigError",
    "SafetyViolation",
    "LinkStateError",
    "TransportError",
    "ProtocolError",
    "NoReplyError",
    "ResponseError",
    "FaultActiveError",
]
