"""离线模拟电驱(不接硬件时使用).

存在意义: 让 devkit 的解析/流程可以在没有电驱, 也没有 CAN 适配器的机器上
被验证. 模拟器只实现**白名单内的只读命令**的应答; 即便有人绕过安全层,
写入类命令也只返回成功码而不改变任何"物理状态"--因为它本来就没有电机.

所有模拟值都标注为模拟值, 不得当作实机参数引用(AGENTS 待确认清单 Q1/Q2/Q6).
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field

from .frames import (
    CMD_FAULT,
    CMD_INDICATOR,
    CMD_READ_CONFIG,
    CMD_READ_PARAM,
    CMD_VERSION,
    FRAME_LEN,
)
from .models import CONFIG_FLOAT
from .transport import CanFrame, Transport

#: 模拟机型参数(占位值, 非实机数据)
SIM_CONFIGS: dict[tuple[int, int], int | float] = {
    (0x00, 0x00): 14,        # 极对数
    (0x00, 0x01): 10,        # 额定电流 A
    (0x00, 0x02): 300,       # 最大转速 RPM
    (0x00, 0x06): 48,        # 额定电压 V
    (0x00, 0x07): 20000,     # PWM 频率 Hz
    (0x00, 0x08): 120,
    (0x00, 0x09): 40,
    (0x00, 0x0C): 60,
    (0x00, 0x0D): 20,
    (0x00, 0x0E): 30,
    (0x00, 0x0F): 10,
    (0x00, 0x10): 2,
    (0x00, 0x11): 9,         # 减速比
    (0x00, 0x12): 0x01,      # 电驱 CAN ID
    (0x00, 0x13): 0x00,      # 上位机 CAN ID
    (0x00, 0x14): 0,         # 零点位置(16 位)
    (0x00, 0x15): 0,         # 断电位置(16 位)
    (0x00, 0x16): 52,        # 过压门限 V
    (0x00, 0x17): 20,        # 低压门限 V
    (0x00, 0x18): 1_000_000, # CAN 波特率
    (0x00, 0x19): 0,
    (0x00, 0x1A): 0,
    (0x00, 0x1C): 0,         # 0=GIM
    (0x00, 0x20): 85,        # 过温阈值 ℃
    (CONFIG_FLOAT, 0x00): 0.32,     # 相间电阻 Ω
    (CONFIG_FLOAT, 0x01): 0.00018,  # 相间电感 H
    (CONFIG_FLOAT, 0x02): 12.5,     # 反电动势常数 Vrms/kRPM
    (CONFIG_FLOAT, 0x03): 0.45,     # 转矩常数 N·m/A
    (CONFIG_FLOAT, 0x04): 0.001,    # 采样电阻 Ω
    (CONFIG_FLOAT, 0x05): 20.0,     # 采样放大增益
}

SIM_PARAMS: dict[int, int] = {
    0x00: 800, 0x01: 120,
    0x02: 400, 0x03: 90,
    0x04: 200, 0x05: 60, 0x06: 15,
    0x07: 0, 0x08: 0,
}

SIM_INDICATORS: dict[int, float] = {
    0x00: 48.0,   # 母线电压 V
    0x01: 36.0,   # 板载温度 ℃
    0x02: 41.5,   # 电机温度 ℃
    0x03: 0.0,    # 功率 W
    0x04: 0.0, 0x05: 0.0, 0x06: 0.0,
    0x07: 0.0, 0x08: 0.0,
    0x09: 0.0, 0x0A: 0.0,
    0x0B: 0.0, 0x0C: 0.0,
    0x0D: 0.0, 0x0E: 0.0,
    0x0F: 0.0, 0x10: 0.0,
    0x11: 0.0,   # 转子电角
    0x12: 0.35,  # 转子机械角
    0x13: 0.35,  # 输出轴机械角
    0x14: 0.0,   # 输出轴转速 RPM
    0x15: 0.0,   # 输出功率 W
}


@dataclass
class MockGimDrive:
    """一个只读可应答的假电驱."""

    drive_id: int = 0x01
    host_id: int = 0x00
    fault_no: int = 0
    version: int = 0x00010203
    configs: dict[tuple[int, int], int | float] = field(
        default_factory=lambda: dict(SIM_CONFIGS)
    )
    params: dict[int, int] = field(default_factory=lambda: dict(SIM_PARAMS))
    indicators: dict[int, float] = field(
        default_factory=lambda: dict({i: SIM_INDICATORS.get(i, 0.0) for i in range(0x16)})
    )
    #: 非白名单命令的"应答", 仅用于证明安全层拦截有效(正常情况下永远不会触发)
    touch_write_commands: list[int] = field(default_factory=list)

    def handle(self, frame: bytes) -> bytes | None:
        """处理一帧请求, 返回应答帧; 未知命令返回 None(电驱不回复)."""
        data = bytes(frame)
        if len(data) != FRAME_LEN:
            return None
        cmd = data[0]

        if cmd == CMD_VERSION:
            return bytes([CMD_VERSION, 0x00, 0x00, 0x00]) + struct.pack("<I", self.version)

        if cmd == CMD_FAULT:
            return bytes([CMD_FAULT, 0x00, self.fault_no, 0x00, 0x00, 0x00, 0x00, 0x00])

        if cmd == CMD_READ_CONFIG:
            conf_type, conf_id = data[1], data[2]
            value = self.configs.get((conf_type, conf_id))
            if value is None:
                return bytes([CMD_READ_CONFIG, conf_type, conf_id, 0x05, 0x00, 0x00, 0x00, 0x00])
            payload = (
                struct.pack("<f", float(value))
                if conf_type == CONFIG_FLOAT
                else struct.pack("<i", int(value))
            )
            return bytes([CMD_READ_CONFIG, conf_type, conf_id, 0x00]) + payload

        if cmd == CMD_READ_PARAM:
            para_id = data[1]
            value = self.params.get(para_id)
            if value is None:
                return bytes([CMD_READ_PARAM, para_id, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00])
            return bytes([CMD_READ_PARAM, para_id, 0x00, 0x00]) + struct.pack("<I", int(value))

        if cmd == CMD_INDICATOR:
            ind_id = data[1]
            value = self.indicators.get(ind_id)
            if value is None:
                return bytes([CMD_INDICATOR, ind_id, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00])
            return bytes([CMD_INDICATOR, ind_id, 0x00, 0x00]) + struct.pack("<f", float(value))

        # 以下分支在正常路径下不可达: GuardedTransport 已在 send 前拒绝
        if cmd in (0x81, 0x82, 0x83, 0x91, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0xA1, 0xB3, 0xB5, 0xC1):
            self.touch_write_commands.append(cmd)
            return bytes([cmd, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])

        return None

    def model_params(self):
        """从模拟配置里取减速比与转矩常数, 构造 ModelParams."""
        from .models import ModelParams

        return ModelParams(
            gear_ratio=float(self.configs[(0x00, 0x11)]),
            torque_constant_nm_per_a=float(self.configs[(CONFIG_FLOAT, 0x03)]),
        )


class SimulatedTransport(Transport):
    """把 MockGimDrive 包装成 Transport; 发送即产生待收应答."""

    def __init__(self, drive: MockGimDrive | None = None, latency_s: float = 0.0) -> None:
        self.drive = drive or MockGimDrive()
        self.latency_s = float(latency_s)
        self.sent: list[CanFrame] = []
        self._pending: list[CanFrame] = []
        self.closed = False

    def send(self, arbitration_id: int, data: bytes) -> None:
        if self.closed:
            raise RuntimeError("模拟通道已关闭")
        payload = bytes(data)
        self.sent.append(CanFrame(int(arbitration_id), payload))
        if int(arbitration_id) != self.drive.drive_id:
            return  # 目标 ID 不符, 模拟电驱不应答
        reply = self.drive.handle(payload)
        if reply is not None:
            # 应答报文 ID 未在手册中定义(AGENTS §6-5), 模拟器采用电驱 ID
            self._pending.append(CanFrame(self.drive.drive_id, bytes(reply), time.monotonic()))

    def recv(self, timeout_s: float) -> CanFrame | None:
        if self._pending:
            if self.latency_s:
                time.sleep(self.latency_s)
            return self._pending.pop(0)
        if timeout_s > 0:
            time.sleep(min(timeout_s, 0.005))
        return None

    def close(self) -> None:
        self.closed = True
