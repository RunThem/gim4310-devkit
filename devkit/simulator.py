"""离线模拟电驱(不接硬件时使用).

存在意义: 让 devkit 的解析, 流程与安全闸门可以在没有电驱, 也没有 CAN 适配器的机器上
被验证, 也让操作者能在动真电机之前先用 `--sim` 走一遍命令. 模拟器实现:
- 全部只读命令的应答;
- 控制命令(启动/停止/中止/力矩/速度/位置)的应答, 并用一个简化运动学模型维护
  输出轴角度, 转速与力矩, 使反馈帧与指标 `0x13`/`0x14` 随指令变化;
- 写入命令(配置/参数/刷新/重置/消异常)的应答与持久化;
- 异常态行为: 除 `B3` 外一律不应答([GIM §3.2.16]);
- MIT 模式(`0x1C = 1`)的最小应答: 6 字节状态帧与异常查询, 用于验证协议闸门.

所有模拟值都标注为模拟值, 不得当作实机参数引用(实机参数见 docs/01 与 docs/05).
"""

from __future__ import annotations

import math
import struct
import time
from dataclasses import dataclass, field

from .frames import (
    CMD_ABORT,
    CMD_CALIBRATE,
    CMD_CLEAR_FAULT,
    CMD_FAULT,
    CMD_INDICATOR,
    CMD_POSITION,
    CMD_READ_CONFIG,
    CMD_READ_PARAM,
    CMD_REFRESH_CONFIG,
    CMD_RESET_CONFIG,
    CMD_SPEED,
    CMD_START,
    CMD_STOP,
    CMD_TORQUE,
    CMD_UPGRADE,
    CMD_VERSION,
    CMD_WRITE_CONFIG,
    CMD_WRITE_PARAM,
    FRAME_LEN,
)
from .models import (
    CONFIG_FLOAT,
    IND_BOARD_TEMP,
    IND_IQ,
    IND_MOTOR_TEMP,
    IND_OUTPUT_ANGLE,
    IND_OUTPUT_RPM,
    POSITION_MIN_RAD,
    POSITION_SPAN_RAD,
    SPEED_MIN_RAD_S,
    SPEED_SPAN_RAD_S,
    TORQUE_SCALE_NM_PER_UNIT,
)
from .transport import CanFrame, Transport

TWO_PI = 2.0 * math.pi
RPM_TO_RAD_S = TWO_PI / 60.0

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
    (0x00, 0x18): 5,         # CAN 波特率档位, 5 = 500 kbps (与出厂默认一致)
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


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass
class MockGimDrive:
    """一个会应答也会"转动"的假电驱."""

    drive_id: int = 0x01
    host_id: int | None = None
    fault_no: int = 0
    version: int = 0x00010203
    configs: dict[tuple[int, int], int | float] = field(
        default_factory=lambda: dict(SIM_CONFIGS)
    )
    params: dict[int, int] = field(default_factory=lambda: dict(SIM_PARAMS))
    indicators: dict[int, float] = field(
        default_factory=lambda: dict({i: SIM_INDICATORS.get(i, 0.0) for i in range(0x16)})
    )
    #: 收到过的全部非只读命令字(含被固件拒绝的), 供测试对账
    control_log: list[int] = field(default_factory=list)

    # --- 运动学状态(输出轴口径) ---
    enabled: bool = False
    mode: str = ""                 # "" / "speed" / "position" / "torque"
    angle_rad: float = 0.35        # 输出轴机械角, 多圈
    omega_rad_s: float = 0.0       # 输出轴角速度
    torque_nm: float = 0.0         # 输出力矩
    temp_c: float = 36.0
    accel_rpm_s: float = 240.0     # 速度环加速度上限
    inertia_kg_m2: float = 0.004   # 折算到输出轴的转动惯量
    friction_nm: float = 0.02      # 库仑摩擦(力矩模式用)
    max_speed_rad_s: float = 60.0
    trip_rpm: float | None = None  # 设定后超速即报软件异常
    in_bootloader: bool = False
    _target: float = field(default=0.0, repr=False)
    _duration_s: float = field(default=0.0, repr=False)
    _cmd_at: float = field(default=0.0, repr=False)
    _cruise_rad_s: float = field(default=1.0, repr=False)
    _clock: float = field(default_factory=time.monotonic, repr=False)
    _heat: float = field(default=0.0, repr=False)
    restart_lockout_s: float = 0.35   # 停止后拒绝重启的时间窗(实机 0.3~0.4 s)
    _stopped_at: float | None = field(default=None, repr=False)
    _pending: tuple | None = field(default=None, repr=False)  # 未使能时保存的控制指令

    # --- 派生状态 ---------------------------------------------------------
    @property
    def protocol(self) -> int:
        return int(self.configs.get((0x00, 0x1C), 0))

    @property
    def rpm(self) -> float:
        return self.omega_rad_s / RPM_TO_RAD_S

    @property
    def reply_id(self) -> int:
        """应答帧的仲裁 ID: 实机用上位机 ID(配置项 0x13)."""
        if self.host_id is not None:
            return self.host_id
        host = self.configs.get((0x00, 0x13)) or self.drive_id
        return int(host)

    @property
    def torque_full_scale_nm(self) -> float:
        kt = float(self.configs[(CONFIG_FLOAT, 0x03)])
        gear = float(self.configs[(0x00, 0x11)])
        return TORQUE_SCALE_NM_PER_UNIT * kt * gear

    def model_params(self):
        """从模拟配置里取减速比与转矩常数, 构造 ModelParams."""
        from .models import ModelParams

        return ModelParams(
            gear_ratio=float(self.configs[(0x00, 0x11)]),
            torque_constant_nm_per_a=float(self.configs[(CONFIG_FLOAT, 0x03)]),
        )

    def rest(self) -> None:
        """让模拟轴立即静止(测试夹具用)."""
        self.omega_rad_s = 0.0
        self.torque_nm = 0.0
        self.mode = ""

    # --- 运动学 -----------------------------------------------------------
    def _command(self, mode: str, value: float, duration_s: float) -> None:
        self.mode = mode
        self._target = value
        self._duration_s = max(0.0, duration_s)
        self._cmd_at = time.monotonic()
        if mode == "position":
            step = abs(value - self.angle_rad)
            self._cruise_rad_s = min(max(step / max(self._duration_s, 1e-3), 0.05), self.max_speed_rad_s)

    def _advance(self, now: float) -> None:
        dt = now - self._clock
        self._clock = now
        if dt <= 0:
            return
        dt = min(dt, 0.5)
        # 与实机一致: Duration 到期不结束指令, 只有停止帧能停车
        active = self.enabled and bool(self.mode)
        omega, torque = self.omega_rad_s, 0.0

        if not self.enabled:
            step = self.accel_rpm_s * RPM_TO_RAD_S * dt
            omega = 0.0 if abs(omega) <= step else omega - math.copysign(step, omega)
        elif self.mode == "speed":
            target_rpm = self._target if active else 0.0
            limit = self.accel_rpm_s * dt
            rpm = self.rpm + _clamp(target_rpm - self.rpm, -limit, limit)
            omega = rpm * RPM_TO_RAD_S
            torque = math.copysign(self.friction_nm * 1.5, omega) if abs(omega) > 1e-9 else 0.0
        elif self.mode == "position":
            omega = 0.0  # 位置模式要么在巡航, 要么静止; 到点为止, 不受 Duration 截断
            delta = self._target - self.angle_rad
            if abs(delta) > 1e-4:
                omega = math.copysign(min(self._cruise_rad_s, abs(delta) / dt), delta)
            torque = math.copysign(self.friction_nm * 1.5, omega) if abs(omega) > 1e-9 else 0.0
        elif self.mode == "torque":
            if active:
                torque = self._target
            elif abs(omega) > 1e-3:
                torque = -math.copysign(self.friction_nm, omega)
            previous = omega
            omega += torque / self.inertia_kg_m2 * dt
            if not active and previous != 0.0 and math.copysign(1.0, omega) != math.copysign(1.0, previous):
                omega, torque = 0.0, 0.0

        self.omega_rad_s = omega
        self.torque_nm = torque
        self.angle_rad += omega * dt
        self._heat = self._heat * math.exp(-dt / 15.0) + abs(torque) * dt
        target_temp = 36.0 + min(20.0, self._heat * 40.0)
        self.temp_c += (target_temp - self.temp_c) * 0.05 * dt

        if self.trip_rpm is not None and abs(self.rpm) > self.trip_rpm:
            self.fault_no |= 0x80
            self.enabled = False
            self.rest()

    def feedback(self, command: int) -> bytes:
        """按 [GIM §3.2.7] 打包 RES, Temp, Pos0, Pos1, ST0, ST1, ST2."""
        self._advance(time.monotonic())
        pos_int = int(((self.angle_rad - POSITION_MIN_RAD) % POSITION_SPAN_RAD) / POSITION_SPAN_RAD * 65535.0) & 0xFFFF
        speed_int = int(_clamp(round((self.omega_rad_s - SPEED_MIN_RAD_S) / SPEED_SPAN_RAD_S * 4095.0), 0, 4095))
        full = self.torque_full_scale_nm
        torque_int = int(_clamp(round((self.torque_nm / full + 1.0) * 2047.5), 0, 4095))
        # 位置低字节在前(实机定案, 见 frames.decode_feedback); 速度/力矩按手册位域
        return bytes([
            command, 0x00, int(self.temp_c),
            pos_int & 0xFF, pos_int >> 8,
            speed_int >> 4,
            ((speed_int & 0x0F) << 4) | (torque_int >> 8),
            torque_int & 0xFF,
        ])

    # --- 协议 -------------------------------------------------------------
    def handle(self, frame: bytes) -> bytes | None:
        """处理一帧请求, 返回应答帧; 不应答的情况返回 None(电驱不回复)."""
        data = bytes(frame)
        if len(data) != FRAME_LEN or self.in_bootloader:
            return None
        self._advance(time.monotonic())
        cmd = data[0]
        if self.protocol != 0:
            return self._handle_mit(data)

        if cmd == CMD_VERSION:
            return bytes([CMD_VERSION, 0x00, 0x00, 0x00]) + struct.pack("<I", self.version)
        if cmd == CMD_FAULT:
            # 与实机一致: 只有前 3 字节有效, 尾部是缓冲残留(全零); 尾部参数被忽略
            return bytes([CMD_FAULT, 0x00, self.fault_no, 0x00, 0x00, 0x00, 0x00, 0x00])
        if cmd == CMD_CLEAR_FAULT:
            self.control_log.append(cmd)
            self.fault_no = 0
            return bytes([CMD_CLEAR_FAULT, 0x00, 0, 0, 0, 0, 0, 0])

        if self.fault_no:
            # 异常态下拒绝响应一切指令, 只有 B3 能恢复 [GIM §3.2.16]
            self.control_log.append(cmd)
            if cmd == CMD_CLEAR_FAULT:
                self.fault_no = 0
                self.enabled = False
                self.rest()
                return bytes([CMD_CLEAR_FAULT, 0x00, 0, 0, 0, 0, 0, 0])
            return None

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
            self.indicators[IND_BOARD_TEMP] = self.temp_c
            self.indicators[IND_MOTOR_TEMP] = self.temp_c + 5.5
            self.indicators[IND_OUTPUT_ANGLE] = self.angle_rad
            self.indicators[IND_OUTPUT_RPM] = self.rpm
            self.indicators[IND_IQ] = self.torque_nm / float(self.configs[(0x00, 0x11)]) / float(
                self.configs[(CONFIG_FLOAT, 0x03)]
            )
            value = self.indicators.get(ind_id)
            if value is None:
                return bytes([CMD_INDICATOR, ind_id, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00])
            return bytes([CMD_INDICATOR, ind_id, 0x00, 0x00]) + struct.pack("<f", float(value))

        # --- 控制 ---
        if cmd in (CMD_START, CMD_STOP, CMD_ABORT):
            self.control_log.append(cmd)
            if cmd == CMD_START:
                now = time.monotonic()
                if (
                    not self.enabled
                    and self._stopped_at is not None
                    and now - self._stopped_at < self.restart_lockout_s
                ):
                    return bytes([cmd, 0x01, 0, 0, 0, 0, 0, 0])  # 停止后短暂拒绝重启(实机 RES=1)
                self.enabled = True
                self.rest()
                if self._pending is not None:
                    # 与实机一致: 使能瞬间执行使能前保存的最后一条控制指令
                    self._command(*self._pending)
            elif cmd == CMD_STOP:
                self.enabled = False
                self._stopped_at = time.monotonic()
                self.rest()
            else:
                pass  # 0x97 中止: 与实机一致, RES=0 但不停车(只有 0x92 能停车)
            return bytes([cmd, 0x00, 0, 0, 0, 0, 0, 0])

        if cmd in (CMD_TORQUE, CMD_SPEED, CMD_POSITION):
            self.control_log.append(cmd)
            value = struct.unpack("<f", data[1:5])[0]
            duration_s = (data[5] | (data[6] << 8) | (data[7] << 16)) / 1000.0
            if not self.enabled:
                # 与实机一致: 未使能时照样回 RES=0, 指令被保存, 不产生运动
                self._pending = ({CMD_TORQUE: "torque", CMD_SPEED: "speed", CMD_POSITION: "position"}[cmd], value, duration_s)
                return self.feedback(cmd)
            self._command({CMD_TORQUE: "torque", CMD_SPEED: "speed", CMD_POSITION: "position"}[cmd], value, duration_s)
            return self.feedback(cmd)

        # --- 写入 ---
        if cmd == CMD_WRITE_CONFIG:
            self.control_log.append(cmd)
            conf_type, conf_id = data[1], data[2]
            key = (conf_type, conf_id)
            if key == (0x00, 0x15):
                return bytes([cmd, conf_type, conf_id, 0x04, 0, 0, 0, 0])  # 只读寄存器
            if key not in self.configs:
                return bytes([cmd, conf_type, conf_id, 0x05, 0, 0, 0, 0])
            value = struct.unpack("<f", data[4:8])[0] if conf_type == CONFIG_FLOAT else struct.unpack("<i", data[4:8])[0]
            self.configs[key] = value
            if key == (0x00, 0x12):
                self.drive_id = int(value)
            if key == (0x00, 0x13):
                self.host_id = int(value)
            return bytes([cmd, conf_type, conf_id, 0x00, 0, 0, 0, 0])

        if cmd == CMD_WRITE_PARAM:
            self.control_log.append(cmd)
            para_id = data[1]
            if para_id not in self.params:
                return bytes([cmd, para_id, 0x00, 0x05, 0, 0, 0, 0])
            self.params[para_id] = struct.unpack("<I", data[4:8])[0]
            return bytes([cmd, para_id, 0x00, 0x00, 0, 0, 0, 0])

        if cmd in (CMD_REFRESH_CONFIG, CMD_RESET_CONFIG):
            self.control_log.append(cmd)
            if cmd == CMD_RESET_CONFIG:
                self.configs = dict(SIM_CONFIGS)
            return bytes([cmd, 0x00, 0, 0, 0, 0, 0, 0])

        if cmd == CMD_CALIBRATE:
            self.control_log.append(cmd)
            # 手册把该应答首字节印为 0xB4, 与获取指标项冲突; 模拟器照手册
            return bytes([CMD_INDICATOR, data[1], 0x00, 0, 0, 0, 0, 0])

        if cmd == CMD_UPGRADE:
            self.control_log.append(cmd)
            self.in_bootloader = True
            return None

        # 其余未知命令: 回响应码 0x02
        self.control_log.append(cmd)
        return bytes([cmd, 0x02, 0, 0, 0, 0, 0, 0])

    def _handle_mit(self, data: bytes) -> bytes | None:
        """MIT 模式最小应答: 6 字节; 异常查询必回, 动态帧仅使能后回."""
        if data[:6] == b"\xff" * 6 and data[7] == 0xFB:
            return bytes([self.drive_id & 0xFF, self.fault_no, 0, 0, 0, 0])
        if self.fault_no or not self.enabled:
            return None
        pos_int = int((self.angle_rad - POSITION_MIN_RAD) / POSITION_SPAN_RAD * 65535.0) & 0xFFFF
        speed_int = int(_clamp(round((self.omega_rad_s - SPEED_MIN_RAD_S) / SPEED_SPAN_RAD_S * 4095.0), 0, 4095))
        torque_int = 0x800
        return bytes([
            self.drive_id & 0xFF, pos_int >> 8, pos_int & 0xFF,
            speed_int >> 4, ((speed_int & 0x0F) << 4) | (torque_int >> 8), torque_int & 0xFF,
        ])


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
            # 应答报文 ID 未在手册中定义(AGENTS §6-5); 实机用上位机 ID, 模拟器从 reply_id 取
            self._pending.append(CanFrame(self.drive.reply_id, bytes(reply), time.monotonic()))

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
