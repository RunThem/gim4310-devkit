"""GIM 协议客户端: 帧编解码, 超时重试, 查询与控制.

客户端只管"把帧发出去并把应答解回来". 命令是否该发由调用者决定, 客户端不做授权,
不做协议闸门, 也不施加转速/力矩/时长上限.
"""

from __future__ import annotations

from dataclasses import dataclass

from . import frames
from .clock import Clock, SystemClock
from .defaults import DEFAULT_DRIVE_ID, DEFAULT_RETRIES, DEFAULT_TIMEOUT_S
from .errors import ConfigError, NoReplyError, ProtocolError, ResponseError
from .models import (
    CONFIG_FLOAT,
    CONFIG_SPECS,
    DEFAULT_INDICATOR_IDS,
    MODEL_CONFIG_IDS,
    PARAM_SPECS,
    SAFETY_CONFIG_IDS,
    ModelParams,
    config_position_to_rad,
    config_spec,
    describe_fault,
    indicator_spec,
    param_spec,
)
from .transport import Transport


@dataclass
class Exchange:
    """一次请求/应答的完整记录."""

    label: str
    request: bytes
    reply: bytes | None = None
    latency_ms: float | None = None

    @property
    def request_hex(self) -> str:
        return frames.hexdump(self.request)

    @property
    def reply_hex(self) -> str:
        return frames.hexdump(self.reply) if self.reply else ""


@dataclass
class Reading:
    """一次查询的结果; `error` 非空表示该项失败(但序列可继续)."""

    key: str
    name: str
    value: float | int | None
    unit: str
    exchange: Exchange
    note: str = ""
    fmt: str = ""  # "hex8" / "hex2" / ""
    error: str = ""

    @property
    def ok(self) -> bool:
        return not self.error


@dataclass
class Ack:
    """只有响应码的应答(启动/停止/写入类命令)."""

    command: int
    res_code: int
    exchange: Exchange
    note: str = ""

    @property
    def ok(self) -> bool:
        return self.res_code == 0


class GimClient:
    """GIM 协议客户端."""

    def __init__(
        self,
        transport: Transport,
        drive_id: int = DEFAULT_DRIVE_ID,
        *,
        timeout_s: float = DEFAULT_TIMEOUT_S,
        retries: int = DEFAULT_RETRIES,
        model: ModelParams | None = None,
        clock: Clock | None = None,
    ) -> None:
        if transport is None:
            raise ConfigError("必须提供传输层")
        self.drive_id = frames.check_can_id(drive_id)
        self.timeout_s = float(timeout_s)
        self.retries = max(0, int(retries))
        self.model = model
        self.clock = clock if clock is not None else SystemClock()
        self._transport = transport

    # --- 生命周期 ---------------------------------------------------------
    def close(self) -> None:
        self._transport.close()

    def __enter__(self) -> "GimClient":
        return self

    def __exit__(self, *exc_info: object) -> None:
        self.close()

    # --- 底层收发 ---------------------------------------------------------
    def _wait_reply(self, expect_cmds: tuple[int, ...], deadline: float) -> bytes | None:
        while True:
            remaining = deadline - self.clock.now()
            if remaining <= 0:
                return None
            incoming = self._transport.recv(remaining)
            if incoming is None:
                continue
            if len(incoming.data) != frames.FRAME_LEN:
                continue
            if incoming.data[0] in expect_cmds:
                return bytes(incoming.data)

    def _exchange(
        self,
        request: bytes,
        label: str,
        expect_cmds: tuple[int, ...],
        *,
        attempts: int | None = None,
    ) -> Exchange:
        tries = self.retries + 1 if attempts is None else max(1, int(attempts))
        for _ in range(tries):
            started = self.clock.now()
            self._transport.send(self.drive_id, request)
            reply = self._wait_reply(expect_cmds, started + self.timeout_s)
            if reply is not None:
                return Exchange(label, request, reply, (self.clock.now() - started) * 1000.0)
        raise NoReplyError(
            f"等待 0x{expect_cmds[0]:02X} 应答超时({self.timeout_s * 1000:.0f} ms × {tries} 次)",
            request,
            tries,
        )

    @staticmethod
    def _check(frame: bytes, cmd: int) -> None:
        res = frames.res_code(frame)
        if res != 0:
            raise ResponseError(
                f"0x{cmd:02X} 应答失败: {frames.describe_res(res)}(RES=0x{res:02X})",
                res,
                frame,
            )

    def _ack(self, request: bytes, label: str, expect: tuple[int, ...] | None = None) -> Ack:
        """发送只有响应码的命令. 应答 RES 非 0 时保留在 Ack 里, 由调用者判断."""
        cmd = request[0]
        ex = self._exchange(request, label, expect or frames.response_commands(cmd))
        assert ex.reply is not None
        return Ack(cmd, frames.res_code(ex.reply), ex)

    def _control(self, request: bytes, label: str) -> frames.Feedback:
        cmd = request[0]
        ex = self._exchange(request, label, (cmd,))
        assert ex.reply is not None
        self._check(ex.reply, cmd)
        return frames.decode_feedback(ex.reply, self.model)

    # --- 只读查询 ---------------------------------------------------------
    def read_version(self) -> Reading:
        request = frames.encode_get_version()
        ex = self._exchange(request, "获取版本", (frames.CMD_VERSION,))
        self._check(ex.reply, frames.CMD_VERSION)
        value = frames.decode_version_reply(ex.reply)
        return Reading(
            "version", "固件版本", value, "", ex,
            "版本号编码手册未定义, 仅按 32 位无符号整数呈现", "hex8",
        )

    def read_fault(self) -> Reading:
        """`B2` 获取异常."""
        ex = self._exchange(frames.encode_get_fault(), "获取异常", (frames.CMD_FAULT,))
        self._check(ex.reply, frames.CMD_FAULT)
        value = frames.decode_fault_reply(ex.reply)
        return Reading("fault", "异常状态", value, "", ex, describe_fault(value), "hex2")

    def read_config(self, conf_type: int, conf_id: int) -> Reading:
        spec = config_spec(conf_type, conf_id)
        name = spec.name if spec else f"配置项 {conf_type:02X}/{conf_id:02X}"
        key = f"config.{conf_type:02X}.{conf_id:02X}"
        unit = spec.unit if spec else ""
        request = frames.encode_read_config(conf_type, conf_id)
        ex = self._exchange(request, f"获取配置项 {name}", (frames.CMD_READ_CONFIG,))
        self._check(ex.reply, frames.CMD_READ_CONFIG)

        value = frames.decode_config_value(ex.reply, conf_type)
        notes = [spec.note] if spec and spec.note else []
        if spec is not None and spec.position_16bit:
            raw16 = int(value) & 0xFFFF
            notes.append(
                f"16 位原值 {raw16}, 按全周映射 = {config_position_to_rad(value):.4f} rad"
            )
        return Reading(key, name, value, unit, ex, " ; ".join(notes))

    def read_param(self, para_id: int) -> Reading:
        spec = param_spec(para_id)
        name = spec.name if spec else f"参数项 0x{para_id:02X}"
        request = frames.encode_read_param(para_id)
        ex = self._exchange(request, f"获取参数项 {name}", (frames.CMD_READ_PARAM,))
        self._check(ex.reply, frames.CMD_READ_PARAM)
        value = frames.decode_param_value(ex.reply)
        return Reading(f"param.{para_id:02X}", name, value, "", ex, "32 位无符号整数")

    def read_indicator(self, ind_id: int) -> Reading:
        spec = indicator_spec(ind_id)
        name = spec.name if spec else f"指标项 0x{ind_id:02X}"
        unit = spec.unit if spec else ""
        request = frames.encode_read_indicator(ind_id)
        ex = self._exchange(request, f"获取指标项 {name}", (frames.CMD_INDICATOR,))
        self._check(ex.reply, frames.CMD_INDICATOR)
        value = frames.decode_indicator_value(ex.reply, ind_id)
        note = spec.note if spec else ""
        return Reading(f"ind.{ind_id:02X}", name, value, unit, ex, note)

    def indicator(self, ind_id: int) -> float | None:
        """只取数值的便捷读法(运动监视用); 失败返回 None."""
        try:
            value = self.read_indicator(ind_id).value
        except ProtocolError:
            return None
        return None if value is None else float(value)

    # --- 组合查询 ---------------------------------------------------------
    def snapshot(
        self,
        *,
        full: bool = False,
        indicator_ids: tuple[int, ...] | None = None,
    ) -> list[Reading]:
        """按 AGENTS §7 的顺序做一次只读体检.

        顺序: B2 异常 -> B1 版本 -> 安全配置 -> 机型参数 -> 实时指标.
        单项失败不中断整体, 失败信息记在 Reading.error.
        """
        readings: list[Reading] = [self._safe("fault", "异常状态", self.read_fault)]
        readings.append(self._safe("version", "固件版本", self.read_version))

        if full:
            for spec in CONFIG_SPECS:
                readings.append(self._safe_config(spec.conf_type, spec.conf_id))
        else:
            for conf_id in SAFETY_CONFIG_IDS:
                readings.append(self._safe_config(0x00, conf_id))
            for conf_id in MODEL_CONFIG_IDS:
                readings.append(self._safe_config(0x00, conf_id))
            for conf_id in (0x00, 0x03):
                readings.append(self._safe_config(CONFIG_FLOAT, conf_id))

        for ind_id in (indicator_ids or DEFAULT_INDICATOR_IDS):
            spec = indicator_spec(ind_id)
            readings.append(
                self._safe(f"ind.{ind_id:02X}", spec.name if spec else "", self.read_indicator, ind_id)
            )

        if full:
            for spec in PARAM_SPECS:
                readings.append(
                    self._safe(f"param.{spec.para_id:02X}", spec.name, self.read_param, spec.para_id)
                )
        return readings

    def _safe_config(self, conf_type: int, conf_id: int) -> Reading:
        spec = config_spec(conf_type, conf_id)
        name = spec.name if spec else f"配置项 {conf_type:02X}/{conf_id:02X}"
        return self._safe(
            f"config.{conf_type:02X}.{conf_id:02X}", name, self.read_config, conf_type, conf_id
        )

    def _safe(self, key: str, name: str, fn, *args) -> Reading:
        try:
            return fn(*args)
        except ProtocolError as exc:
            return Reading(key, name or key, None, "", Exchange(key, b""), error=f"{type(exc).__name__}: {exc}")

    # --- 安全帧 -----------------------------------------------------------
    def stop(self) -> Ack:
        """`0x92` 停止电机: 唯一能停车的帧."""
        return self._ack(frames.encode_stop(), "停止电机")

    # --- 运动控制 ---------------------------------------------------------
    def start(self) -> Ack:
        """`0x91` 启动电机(使能)."""
        return self._ack(frames.encode_start(), "启动电机")

    def speed(self, speed_rpm: float, duration_ms: int) -> frames.Feedback:
        """`0x94` 速度控制, 目标 RPM(输出轴), 时长 ms."""
        return self._control(frames.encode_speed_control(speed_rpm, duration_ms), "速度控制")

    def position(self, pos_rad: float, duration_ms: int) -> frames.Feedback:
        """`0x95` 位置控制, 目标 rad(多圈, 输出轴), 时长 ms."""
        return self._control(frames.encode_position_control(pos_rad, duration_ms), "位置控制")

    def torque(self, torque_nm: float, duration_ms: int) -> frames.Feedback:
        """`0x93` 力矩控制, 目标 N·m, 时长 ms. 空载时轴会持续加速."""
        return self._control(frames.encode_torque_control(torque_nm, duration_ms), "力矩控制")

    # --- 写入 -------------------------------------------------------------
    def write_config(self, conf_type: int, conf_id: int, value: int | float) -> Ack:
        """`0x83` 修改配置项."""
        spec = config_spec(conf_type, conf_id)
        if spec is not None and spec.readonly:
            raise ConfigError(f"配置项 {spec.key}({spec.name})只读, 不可写")
        request = frames.encode_write_config(conf_type, conf_id, value)
        label = f"修改配置项 {spec.name}" if spec else f"修改配置项 {conf_type:02X}/{conf_id:02X}"
        return self._ack(request, label)

    def write_param(self, para_id: int, value: int) -> Ack:
        """`0xA1` 修改参数项(控制环增益)."""
        spec = param_spec(para_id)
        request = frames.encode_write_param(para_id, value)
        return self._ack(request, f"修改参数项 {spec.name if spec else f'0x{para_id:02X}'}")

    def refresh_config(self) -> Ack:
        """`0x82` 刷新配置, 使已修改的配置项生效."""
        return self._ack(frames.encode_refresh_config(), "刷新配置")

    def reset_config(self) -> Ack:
        """`0x81` 重置配置: 全部配置项回默认值."""
        return self._ack(frames.encode_reset_config(), "重置配置")

    def send_raw(self, frame: bytes) -> Exchange:
        """发送任意 8 字节帧, 按首字节等待应答."""
        frame = frames.check_frame(frame)
        return self._exchange(frame, "raw", frames.response_commands(frame[0]))
