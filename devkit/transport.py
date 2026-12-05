"""CAN 传输层.

三层结构:
    Transport(ABC)          -- 只负责收发字节, 不含协议语义
      ├─ CanTransport       -- python-can(默认 pcan 后端, PEAK PCAN-USB)
      └─ SimulatedTransport -- 见 simulator.py, 离线使用
    GuardedTransport        -- 装饰器, 在 `send` 前按风险等级授权

关键点: `GuardedTransport` 是本工程唯一能到达适配器的路径, 高于当前授权等级的帧
在 `send()` 入口即被 SafetyViolation 拦截. 默认只放行只读帧与安全帧; 运动与写入能力必须
显式授予(`permission=Risk.MOTION` 等), 没有环境变量可以绕过. 唯一的环境变量开关
`GIM_DEVKIT_NO_HARDWARE` 只能收紧(禁止打开适配器), 不能放宽.
"""

from __future__ import annotations

import os
from abc import ABC, abstractmethod
from dataclasses import dataclass

from .errors import TransportError
from .frames import FRAME_LEN
from .safety import Risk, check_permission

#: 置位后 `CanTransport.open()` 一律拒绝: 测试套件用它保证绝不触碰真实总线
ENV_NO_HARDWARE = "GIM_DEVKIT_NO_HARDWARE"


@dataclass(frozen=True)
class CanFrame:
    """与 python-can 解耦的最小帧表达."""

    arbitration_id: int
    data: bytes
    timestamp: float = 0.0


class Transport(ABC):
    """字节级收发接口."""

    @abstractmethod
    def send(self, arbitration_id: int, data: bytes) -> None:
        """发送一帧."""

    @abstractmethod
    def recv(self, timeout_s: float) -> CanFrame | None:
        """在 timeout 内收一帧, 超时返回 None."""

    def drain(self, max_frames: int = 64) -> int:
        """丢弃接收队列中的陈旧帧, 返回丢弃数量."""
        dropped = 0
        for _ in range(max_frames):
            if self.recv(0) is None:
                break
            dropped += 1
        return dropped

    def close(self) -> None:  # noqa: B027 - 默认无资源可释放
        """释放底层资源, 可重复调用."""

    def __enter__(self) -> "Transport":
        return self

    def __exit__(self, *exc_info: object) -> None:
        self.close()


class GuardedTransport(Transport):
    """风险分级闸门: 高于授权等级的帧在到达内层之前被拒绝."""

    def __init__(self, inner: Transport, permission: Risk = Risk.READ) -> None:
        if isinstance(inner, GuardedTransport):
            raise ValueError("GuardedTransport 不可重复包装")
        self._inner = inner
        self.permission = Risk(permission)
        self.rejected: list[bytes] = []  # 记录被拒帧, 便于自检/测试

    @property
    def inner(self) -> Transport:
        return self._inner

    def send(self, arbitration_id: int, data: bytes) -> None:
        try:
            check_permission(data, self.permission, context="GuardedTransport")
        except Exception:
            self.rejected.append(bytes(data))
            raise
        self._inner.send(arbitration_id, data)

    def recv(self, timeout_s: float) -> CanFrame | None:
        return self._inner.recv(timeout_s)

    def drain(self, max_frames: int = 64) -> int:
        return self._inner.drain(max_frames)

    def close(self) -> None:
        self._inner.close()


class CanTransport(Transport):
    """基于 python-can 的真实 CAN 通道(默认 pcan / PCAN_USBBUS1).

    本类不做风险裁决: 它只是字节管道. 任何上总线的帧都必须经过
    `GuardedTransport`, 由 `GimClient` 负责包装.
    """

    def __init__(
        self,
        channel: str = "PCAN_USBBUS1",
        bitrate: int = 500_000,  # 与出厂默认一致; CLI 会显式传入
        interface: str = "pcan",
    ) -> None:
        self.channel = channel
        self.bitrate = int(bitrate)
        self.interface = interface
        self._can = None
        self._bus = None

    def open(self) -> "CanTransport":
        if os.environ.get(ENV_NO_HARDWARE):
            # 测试套件的硬保险: 任何路径只要试图打开真实适配器, 立即失败而不是上总线
            raise TransportError(
                f"已设置 {ENV_NO_HARDWARE}, 拒绝打开 CAN 适配器(测试必须用 --sim 或 --dry-run)"
            )
        try:
            import can  # 延迟导入: 离线子命令不应强依赖 python-can
        except ImportError as exc:  # pragma: no cover - 环境已装
            raise TransportError("未安装 python-can, 请执行: pip install python-can") from exc
        try:
            self._bus = can.Bus(
                interface=self.interface,
                channel=self.channel,
                bitrate=self.bitrate,
            )
        except Exception as exc:
            raise TransportError(
                f"打开 CAN 适配器失败({self.interface} / {self.channel} @ {self.bitrate} bps): {exc}"
            ) from exc
        self._can = can
        return self

    def send(self, arbitration_id: int, data: bytes) -> None:
        if self._bus is None or self._can is None:
            raise TransportError("CAN 通道未打开, 先调用 open()")
        payload = bytes(data)
        if len(payload) != FRAME_LEN:
            raise TransportError(f"DLC 必须为 {FRAME_LEN}, 实际 {len(payload)}")
        msg = self._can.Message(
            arbitration_id=int(arbitration_id),
            is_extended_id=False,
            data=payload,
            dlc=FRAME_LEN,
        )
        try:
            self._bus.send(msg)
        except Exception as exc:
            raise TransportError(f"发送失败(ID=0x{int(arbitration_id):03X}): {exc}") from exc

    def recv(self, timeout_s: float) -> CanFrame | None:
        if self._bus is None:
            raise TransportError("CAN 通道未打开, 先调用 open()")
        msg = self._bus.recv(timeout_s)
        if msg is None:
            return None
        if getattr(msg, "is_error_frame", False) or getattr(msg, "is_remote_frame", False):
            return None
        return CanFrame(
            arbitration_id=int(msg.arbitration_id),
            data=bytes(msg.data),
            timestamp=float(getattr(msg, "timestamp", 0.0) or 0.0),
        )

    def close(self) -> None:
        if self._bus is not None:
            try:
                self._bus.shutdown()
            except Exception:
                pass
            self._bus = None
        self._can = None


def detect_interfaces() -> list[dict]:
    """枚举可用 CAN 后端/通道,**不打开总线, 不发送任何帧**."""
    try:
        import can
    except ImportError as exc:  # pragma: no cover
        raise TransportError("未安装 python-can, 请执行: pip install python-can") from exc
    try:
        return list(can.detect_available_configs())
    except Exception as exc:
        raise TransportError(f"枚举 CAN 后端失败: {exc}") from exc
