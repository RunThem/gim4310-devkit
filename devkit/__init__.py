"""SteadyWin GIM4310 只读通信工具包.

对外 API 极简:

    from devkit import GimClient, frames
    from devkit.transport import CanTransport

    with CanTransport("PCAN_USBBUS1", 1_000_000, "pcan") as link:
        with GimClient(link, drive_id=1, dry_run=False) as motor:
            print(motor.read_version().value)

安全边界(无法通过参数绕过):
- 只允许 B1/B2/84/A2/B4 五类纯查询帧上总线(`safety.GuardedTransport`);
- 没有力矩/速度/位置/启动/停止方法;
- 控制帧的编码函数在 `frames.py`, 仅供离线核对, 无发送通道.
"""

from __future__ import annotations

from . import frames, models, safety
from .client import Exchange, GimClient, Reading
from .errors import (
    ConfigError,
    DevkitError,
    FaultActiveError,
    NoReplyError,
    ProtocolError,
    ResponseError,
    SafetyViolation,
    TransportError,
)
from .models import Feedback, ModelParams
from .transport import CanFrame, CanTransport, GuardedTransport, Transport

__version__ = "0.1.0"

__all__ = [
    "__version__",
    "frames",
    "models",
    "safety",
    "GimClient",
    "Reading",
    "Exchange",
    "Feedback",
    "ModelParams",
    "CanTransport",
    "CanFrame",
    "GuardedTransport",
    "Transport",
    "DevkitError",
    "ConfigError",
    "SafetyViolation",
    "TransportError",
    "ProtocolError",
    "NoReplyError",
    "ResponseError",
    "FaultActiveError",
]
