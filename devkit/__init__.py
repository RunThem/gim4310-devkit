"""SteadyWin GIM4310 电驱通信与控制工具包(GIM 协议 rev2.2).

对外 API:

    from devkit import GimClient, frames
    from devkit.transport import CanTransport

    with CanTransport() as link:          # Windows pcan, Linux socketcan
        with GimClient(link, 1) as motor:
            motor.read_fault()
            motor.start()
            try:
                motor.speed(30, 2000)     # 30 RPM, 2000 ms
            finally:
                motor.stop()

命令直接发送: 客户端不做风险分级, 不施加限值, 也不做协议闸门. 运动类命令建议走
`motion.MotionRunner`, 它会在 `finally` 里补发停止帧, 速度目标按 120 RPM/s 爬坡, 停止按
实际转速缓停; `float` 零重力模式全程用 0x93 力矩模式, 待机与手拨期间保持 0 N·m,
松手后输出很小的摩擦前馈缓降力矩; `hold` 静止保持模式在主机侧用 0x94 目标速度 0 把
轴刹停并保持, 默认始终保持目标 0, 可选 --limit-iq-a 设更低的软件力极限.
直接调用 `client.speed`/`client.torque` 是阶跃命令, 不适合自由放置的电机.
"""

from __future__ import annotations

from . import frames, models
from .client import Ack, Exchange, GimClient, Reading
from .clock import Clock, SystemClock
from .defaults import (
    DEFAULT_BITRATE,
    DEFAULT_CHANNEL,
    DEFAULT_DRIVE_ID,
    DEFAULT_HOST_ID,
    DEFAULT_INTERFACE,
    DEFAULT_RETRIES,
    DEFAULT_TIMEOUT_S,
)
from .errors import (
    ConfigError,
    DevkitError,
    NoReplyError,
    ProtocolError,
    ResponseError,
    TransportError,
)
from .machine import MachineParams
from .models import Feedback, ModelParams
from .transport import CanFrame, CanTransport, Transport

__version__ = "0.3.0"

__all__ = [
    "__version__",
    "frames",
    "models",
    "GimClient",
    "Clock",
    "SystemClock",
    "Reading",
    "Exchange",
    "Ack",
    "Feedback",
    "ModelParams",
    "MachineParams",
    "DEFAULT_DRIVE_ID",
    "DEFAULT_HOST_ID",
    "DEFAULT_BITRATE",
    "DEFAULT_CHANNEL",
    "DEFAULT_INTERFACE",
    "DEFAULT_TIMEOUT_S",
    "DEFAULT_RETRIES",
    "CanTransport",
    "CanFrame",
    "Transport",
    "DevkitError",
    "ConfigError",
    "TransportError",
    "ProtocolError",
    "NoReplyError",
    "ResponseError",
]
