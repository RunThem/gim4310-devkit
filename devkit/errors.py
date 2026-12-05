"""devkit 异常类型.

分层原则: 越靠近总线的异常越靠下(TransportError), 越靠近协议语义的越靠上
(ProtocolError / ResponseError), 授权与链路状态的拒绝单独成类(SafetyViolation / LinkStateError).
"""

from __future__ import annotations


class DevkitError(Exception):
    """devkit 所有异常的基类."""


class ConfigError(DevkitError):
    """调用参数或配置值非法(不会上总线)."""


class SafetyViolation(DevkitError):
    """请求帧超出当前授权等级, 已在传输层之前被拒绝,**该帧未上总线**."""


class TransportError(DevkitError):
    """CAN 适配器/驱动层失败(打开失败, 发送失败, 总线错误)."""


class ProtocolError(DevkitError):
    """协议层失败(帧长非法, 应答不匹配, 解码越界等)."""


class LinkStateError(ProtocolError):
    """链路状态不允许继续: 电驱处于 MIT 模式, 或协议闸门无应答(离线/异常态/升级模式)."""

    def __init__(self, message: str, protocol: str) -> None:
        super().__init__(message)
        self.protocol = str(protocol)


class NoReplyError(ProtocolError):
    """在超时窗口与重试次数内未收到匹配应答."""

    def __init__(self, message: str, request: bytes, attempts: int) -> None:
        super().__init__(message)
        self.request = bytes(request)
        self.attempts = attempts


class ResponseError(ProtocolError):
    """电驱返回了非 0x00 的响应码(RES)."""

    def __init__(self, message: str, code: int, frame: bytes) -> None:
        super().__init__(message)
        self.code = int(code)
        self.frame = bytes(frame)


class FaultActiveError(DevkitError):
    """电驱处于异常态. 按 GIM §3.2.16, 此时它拒绝响应一切指令, 必须先定位根因."""

    def __init__(self, message: str, fault_no: int) -> None:
        super().__init__(message)
        self.fault_no = int(fault_no)
