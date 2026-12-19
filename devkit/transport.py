"""CAN 传输层: python-can 的薄封装.

`Transport` 只负责收发字节, 不含协议语义. 协议编解码在 `frames.py`, 请求/应答在
`client.py`.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from .defaults import DEFAULT_BITRATE, DEFAULT_CHANNEL, DEFAULT_INTERFACE
from .errors import TransportError
from .frames import FRAME_LEN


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

    def close(self) -> None:
        """释放底层资源, 可重复调用."""

    def __enter__(self) -> "Transport":
        return self

    def __exit__(self, *exc_info: object) -> None:
        self.close()


class CanTransport(Transport):
    """基于 python-can 的真实 CAN 通道(默认按平台: Windows pcan, Linux socketcan)."""

    def __init__(
        self,
        channel: str = DEFAULT_CHANNEL,
        bitrate: int = DEFAULT_BITRATE,
        interface: str = DEFAULT_INTERFACE,
    ) -> None:
        self.channel = channel
        self.bitrate = int(bitrate)
        self.interface = interface
        self._can = None
        self._bus = None

    def open(self) -> "CanTransport":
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
