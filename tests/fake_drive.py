"""测试用的假电驱与假传输层.

只属于测试: 不随 devkit 发布. 行为按 docs/05 的实机结论裁剪:
- 保存最后一条控制指令, 使能瞬间执行;
- 未使能时控制帧同样回 RES=0;
- 停止后 0.35 s 内拒绝启动;
- Duration 到期不停车, 只有停止帧能停车;
- 异常态下除消除异常外一律不应答.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

from devkit.clock import Clock, SystemClock
from devkit.frames import (
    CMD_ABORT,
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
    CMD_VERSION,
    CMD_WRITE_CONFIG,
    CMD_WRITE_PARAM,
    FRAME_LEN,
)
from devkit.models import (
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
    ModelParams,
)
from devkit.transport import CanFrame, Transport

TWO_PI = 2.0 * math.pi
RPM_TO_RAD_S = TWO_PI / 60.0

SIM_CONFIGS: dict[tuple[int, int], int | float] = {
    (0x00, 0x00): 14,
    (0x00, 0x01): 10,
    (0x00, 0x02): 300,
    (0x00, 0x06): 48,
    (0x00, 0x07): 20000,
    (0x00, 0x08): 120,
    (0x00, 0x09): 40,
    (0x00, 0x0C): 60,
    (0x00, 0x0D): 20,
    (0x00, 0x0E): 30,
    (0x00, 0x0F): 10,
    (0x00, 0x10): 2,
    (0x00, 0x11): 9,
    (0x00, 0x12): 0x01,
    (0x00, 0x13): 0x00,
    (0x00, 0x14): 0,
    (0x00, 0x15): 0,
    (0x00, 0x16): 52,
    (0x00, 0x17): 20,
    (0x00, 0x18): 1_000_000,
    (0x00, 0x19): 0,
    (0x00, 0x1A): 0,
    (0x00, 0x1C): 0,
    (0x00, 0x20): 85,
    (CONFIG_FLOAT, 0x00): 0.32,
    (CONFIG_FLOAT, 0x01): 0.00018,
    (CONFIG_FLOAT, 0x02): 12.5,
    (CONFIG_FLOAT, 0x03): 0.45,
    (CONFIG_FLOAT, 0x04): 0.001,
    (CONFIG_FLOAT, 0x05): 20.0,
}

SIM_PARAMS: dict[int, int] = {
    0x00: 800, 0x01: 120,
    0x02: 400, 0x03: 90,
    0x04: 200, 0x05: 60, 0x06: 15,
    0x07: 0, 0x08: 0,
}

SIM_INDICATORS: dict[int, float] = {
    0x00: 48.0,
    0x01: 36.0,
    0x02: 41.5,
    0x03: 0.0,
    0x04: 0.0, 0x05: 0.0, 0x06: 0.0,
    0x07: 0.0, 0x08: 0.0,
    0x09: 0.0, 0x0A: 0.0,
    0x0B: 0.0, 0x0C: 0.0,
    0x0D: 0.0, 0x0E: 0.0,
    0x0F: 0.0, 0x10: 0.0,
    0x11: 0.0,
    0x12: 0.35,
    0x13: 0.35,
    0x14: 0.0,
    0x15: 0.0,
}


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class VirtualClock(Clock):
    """测试用虚拟时钟: sleep 立即推进虚拟秒数."""

    def __init__(self, start: float = 0.0) -> None:
        self._now = float(start)

    def now(self) -> float:
        return self._now

    def sleep(self, seconds: float) -> None:
        if seconds > 0:
            self._now += float(seconds)


@dataclass
class MockGimDrive:
    """一个会应答也会"转动"的假电驱."""

    drive_id: int = 0x01
    fault_no: int = 0
    version: int = 0x00010203
    configs: dict[tuple[int, int], int | float] = field(default_factory=lambda: dict(SIM_CONFIGS))
    params: dict[int, int] = field(default_factory=lambda: dict(SIM_PARAMS))
    indicators: dict[int, float] = field(
        default_factory=lambda: dict({i: SIM_INDICATORS.get(i, 0.0) for i in range(0x16)})
    )
    control_log: list[int] = field(default_factory=list)

    enabled: bool = False
    mode: str = ""
    angle_rad: float = 0.35
    omega_rad_s: float = 0.0
    torque_nm: float = 0.0
    temp_c: float = 36.0
    accel_rpm_s: float = 240.0
    inertia_kg_m2: float = 0.004
    friction_nm: float = 0.02
    max_speed_rad_s: float = 60.0
    restart_lockout_s: float = 0.35
    clock: Clock = field(default_factory=SystemClock, repr=False)
    _target: float = field(default=0.0, repr=False)
    _duration_s: float = field(default=0.0, repr=False)
    _cruise_rad_s: float = field(default=1.0, repr=False)
    _clock: float | None = field(default=None, repr=False)
    _heat: float = field(default=0.0, repr=False)
    _stopped_at: float | None = field(default=None, repr=False)
    _pending: tuple | None = field(default=None, repr=False)

    def __post_init__(self) -> None:
        if self._clock is None:
            self._clock = self.clock.now()

    def set_clock(self, clock: Clock) -> None:
        """切换共享时间源并重置内部时间基准(测试夹具用)."""
        self.clock = clock
        self._clock = clock.now()

    @property
    def rpm(self) -> float:
        return self.omega_rad_s / RPM_TO_RAD_S

    @property
    def reply_id(self) -> int:
        host = self.configs.get((0x00, 0x13)) or self.drive_id
        return int(host)

    def model_params(self) -> ModelParams:
        return ModelParams(
            gear_ratio=float(self.configs[(0x00, 0x11)]),
            torque_constant_nm_per_a=float(self.configs[(CONFIG_FLOAT, 0x03)]),
        )

    def rest(self) -> None:
        self.omega_rad_s = 0.0
        self.torque_nm = 0.0
        self.mode = ""

    # --- 运动学 -----------------------------------------------------------
    def _command(self, mode: str, value: float, duration_s: float) -> None:
        self.mode = mode
        self._target = value
        self._duration_s = max(0.0, duration_s)
        if mode == "position":
            step = abs(value - self.angle_rad)
            self._cruise_rad_s = min(max(step / max(self._duration_s, 1e-3), 0.05), self.max_speed_rad_s)

    def _advance(self, now: float) -> None:
        previous = self._clock if self._clock is not None else now
        dt = now - previous
        self._clock = now
        if dt <= 0:
            return
        dt = min(dt, 0.5)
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
            omega = 0.0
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

    def feedback(self, command: int) -> bytes:
        self._advance(self.clock.now())
        pos_int = int(((self.angle_rad - POSITION_MIN_RAD) % POSITION_SPAN_RAD) / POSITION_SPAN_RAD * 65535.0) & 0xFFFF
        speed_int = int(_clamp(round((self.omega_rad_s - SPEED_MIN_RAD_S) / SPEED_SPAN_RAD_S * 4095.0), 0, 4095))
        full = TORQUE_SCALE_NM_PER_UNIT * float(self.configs[(CONFIG_FLOAT, 0x03)]) * float(self.configs[(0x00, 0x11)])
        torque_int = int(_clamp(round((self.torque_nm / full + 1.0) * 2047.5), 0, 4095))
        return bytes([
            command, 0x00, int(self.temp_c),
            pos_int & 0xFF, pos_int >> 8,
            speed_int >> 4,
            ((speed_int & 0x0F) << 4) | (torque_int >> 8),
            torque_int & 0xFF,
        ])

    # --- 协议 -------------------------------------------------------------
    def handle(self, frame: bytes) -> bytes | None:
        data = bytes(frame)
        if len(data) != FRAME_LEN:
            return None
        self._advance(self.clock.now())
        cmd = data[0]

        if cmd == CMD_VERSION:
            return bytes([CMD_VERSION, 0x00, 0x00, 0x00]) + struct.pack("<I", self.version)
        if cmd == CMD_FAULT:
            return bytes([CMD_FAULT, 0x00, self.fault_no, 0x00, 0x00, 0x00, 0x00, 0x00])
        if cmd == CMD_CLEAR_FAULT:
            self.control_log.append(cmd)
            self.fault_no = 0
            return bytes([CMD_CLEAR_FAULT, 0x00, 0, 0, 0, 0, 0, 0])

        if self.fault_no:
            self.control_log.append(cmd)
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
                now = self.clock.now()
                if (
                    not self.enabled
                    and self._stopped_at is not None
                    and now - self._stopped_at < self.restart_lockout_s
                ):
                    return bytes([cmd, 0x01, 0, 0, 0, 0, 0, 0])
                self.enabled = True
                self.rest()
                if self._pending is not None:
                    self._command(*self._pending)
            elif cmd == CMD_STOP:
                self.enabled = False
                self._stopped_at = self.clock.now()
                self.rest()
            return bytes([cmd, 0x00, 0, 0, 0, 0, 0, 0])

        if cmd in (CMD_TORQUE, CMD_SPEED, CMD_POSITION):
            self.control_log.append(cmd)
            value = struct.unpack("<f", data[1:5])[0]
            duration_s = (data[5] | (data[6] << 8) | (data[7] << 16)) / 1000.0
            mode = {CMD_TORQUE: "torque", CMD_SPEED: "speed", CMD_POSITION: "position"}[cmd]
            if not self.enabled:
                self._pending = (mode, value, duration_s)
                return self.feedback(cmd)
            self._command(mode, value, duration_s)
            return self.feedback(cmd)

        # --- 写入 ---
        if cmd == CMD_WRITE_CONFIG:
            self.control_log.append(cmd)
            conf_type, conf_id = data[1], data[2]
            key = (conf_type, conf_id)
            if key == (0x00, 0x15):
                return bytes([cmd, conf_type, conf_id, 0x04, 0, 0, 0, 0])
            if key not in self.configs:
                return bytes([cmd, conf_type, conf_id, 0x05, 0, 0, 0, 0])
            value = struct.unpack("<f", data[4:8])[0] if conf_type == CONFIG_FLOAT else struct.unpack("<i", data[4:8])[0]
            self.configs[key] = value
            if key == (0x00, 0x12):
                self.drive_id = int(value)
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

        self.control_log.append(cmd)
        return bytes([cmd, 0x02, 0, 0, 0, 0, 0, 0])


class FakeTransport(Transport):
    """把 MockGimDrive 包装成 Transport; 发送即产生待收应答."""

    def __init__(self, drive: MockGimDrive | None = None, clock: Clock | None = None) -> None:
        if drive is None:
            drive = MockGimDrive(clock=clock) if clock is not None else MockGimDrive()
        elif clock is not None:
            drive.set_clock(clock)
        self.drive = drive
        self.clock = drive.clock
        self.sent: list[CanFrame] = []
        self._pending: list[CanFrame] = []
        self.closed = False

    def send(self, arbitration_id: int, data: bytes) -> None:
        if self.closed:
            raise RuntimeError("模拟通道已关闭")
        payload = bytes(data)
        self.sent.append(CanFrame(int(arbitration_id), payload))
        if int(arbitration_id) != self.drive.drive_id:
            return
        reply = self.drive.handle(payload)
        if reply is not None:
            self._pending.append(CanFrame(self.drive.reply_id, bytes(reply), self.clock.now()))

    def recv(self, timeout_s: float) -> CanFrame | None:
        if self._pending:
            return self._pending.pop(0)
        self.clock.sleep(timeout_s)
        return None

    def close(self) -> None:
        self.closed = True


class RecordingTransport(Transport):
    """记录发送内容的假传输层, 不产生应答."""

    def __init__(self, clock: Clock | None = None) -> None:
        self.clock = clock if clock is not None else SystemClock()
        self.sent: list[CanFrame] = []
        self.closed = False

    def send(self, arbitration_id: int, data: bytes) -> None:
        self.sent.append(CanFrame(int(arbitration_id), bytes(data)))

    def recv(self, timeout_s: float) -> CanFrame | None:
        self.clock.sleep(timeout_s)
        return None

    def close(self) -> None:
        self.closed = True
