"""GIM 协议客户端: 帧编解码, 超时重试, 协议闸门, 风险授权.

对外提供全部 GIM 命令: 5 类只读查询, 3 条安全帧(停止/中止/消异常), 4 条运动帧
(启动/力矩/速度/位置), 以及写入与破坏性命令. 能力是完整的, **能否发送由授权等级决定**:

1. `permission` 决定本实例最多能发哪一级的帧; `GuardedTransport` 在 `send` 前再查一次;
2. `dry_run=True` 时根本不碰传输层, 只返回"计划帧";
3. `connect()` 先用双协议安全探针确认 `0x1C = 0`(GIM 模式)并自动读回应答 ID;
   MIT 模式下拒绝一切 GIM 帧, 因为 GIM 的 `0x92`/`B2` 等尾部全零的帧在 MIT 解析下
   等于满负力矩(docs/05 §4);
4. `ensure_no_fault()` 在发任何非 B2 帧之前先读异常(AGENTS §2.1 / §2.3-1).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

from . import frames
from .defaults import (
    DEFAULT_DRIVE_ID,
    DEFAULT_HOST_ID,
    DEFAULT_RETRIES,
    DEFAULT_TIMEOUT_S,
)
from .errors import (
    ConfigError,
    FaultActiveError,
    LinkStateError,
    NoReplyError,
    ProtocolError,
    ResponseError,
    SafetyViolation,
)
from .models import (
    CONF_GEAR_RATIO,
    CONF_HOST_ID,
    CONF_TORQUE_CONSTANT,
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
from .safety import (
    MIT_FAULT_QUERY,
    PROBE_READ_PROTOCOL,
    RISK_ARMS,
    Limits,
    Risk,
    classify,
    config_item_risk,
    is_mit_safe,
    with_mit_zero_tail,
)
from .transport import GuardedTransport, Transport


@dataclass
class Exchange:
    """一次请求/应答的完整记录, dry-run 时 sent=False."""

    label: str
    request: bytes
    reply: bytes | None = None
    sent: bool = False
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

    @property
    def sent(self) -> bool:
        return self.exchange.sent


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


@dataclass(frozen=True)
class LinkInfo:
    """`connect()` 的结论."""

    protocol: str            # "gim" / "mit" / "unknown" / "assumed"(dry-run)
    drive_id: int
    host_id: int | None
    protocol_value: int | None = None
    model: ModelParams | None = None
    exchanges: tuple[Exchange, ...] = ()


class GimClient:
    """GIM 协议客户端."""

    def __init__(
        self,
        transport: Transport | None = None,
        drive_id: int = DEFAULT_DRIVE_ID,
        *,
        host_id: int | None = None,
        dry_run: bool = True,
        timeout_s: float = DEFAULT_TIMEOUT_S,
        retries: int = DEFAULT_RETRIES,
        permission: Risk = Risk.READ,
        limits: Limits | None = None,
        model: ModelParams | None = None,
    ) -> None:
        self.drive_id = frames.check_can_id(drive_id)
        self._host_id_explicit = host_id is not None
        self.host_id = None if host_id is None else frames.check_can_id(host_id)
        self.dry_run = bool(dry_run)
        self.timeout_s = float(timeout_s)
        self.retries = max(0, int(retries))
        self.permission = Risk(permission)
        self.limits = limits or Limits()
        self.model = model
        self.protocol: str | None = None

        if not self.dry_run and transport is None:
            raise ConfigError("非 dry-run 模式必须提供传输层")
        self._transport: GuardedTransport | None = (
            GuardedTransport(transport, permission=self.permission) if transport is not None else None
        )

    # --- 生命周期 ---------------------------------------------------------
    def close(self) -> None:
        if self._transport is not None:
            self._transport.close()

    def __enter__(self) -> "GimClient":
        return self

    def __exit__(self, *exc_info: object) -> None:
        self.close()

    @property
    def exchange_enabled(self) -> bool:
        return not self.dry_run and self._transport is not None

    @property
    def reply_ids(self) -> set[int]:
        """可接受的应答报文 ID.

        电驱用上位机 ID(配置项 `0x13`)作应答仲裁 ID, 本机实测目标 `0x201` / 应答 `0x202`.
        同时接受电驱 ID 与 `host_id`; `host_id` 未知时尚未 `connect()`, 此时按"只连了一台
        电驱"处理, 不过滤仲裁 ID.
        """
        ids = {self.drive_id}
        if self.host_id is not None:
            ids.add(self.host_id)
        return ids

    # --- 授权与链路状态 ----------------------------------------------------
    def grant(self, risk: Risk) -> None:
        """提升本实例的授权等级(只能升不能降). 用于破坏性命令在口令核对通过之后."""
        risk = Risk(risk)
        if risk > self.permission:
            self.permission = risk
            if self._transport is not None:
                self._transport.permission = risk

    def require(self, risk: Risk) -> None:
        risk = Risk(risk)
        if risk > self.permission:
            raise SafetyViolation(f"{risk.name} 级操作未授权: 解锁需 {RISK_ARMS[risk]}")

    def require_gim(self) -> None:
        """协议闸门: 只有确认 `0x1C = 0` 后才允许发 GIM 帧(停止/中止/查异常除外)."""
        if self.dry_run or self.protocol == "gim":
            return
        if self.protocol == "mit":
            raise LinkStateError(
                "电驱处于 MIT 模式(配置项 0x1C != 0). GIM 帧在该模式下会被当作 MIT 动态帧解析, "
                "尾部全零即满负力矩(docs/05 §4), 故拒绝发送. 切回 GIM 需改写配置项 0x1C, "
                "本工具不提供 MIT 模式下的发送通道.",
                "mit",
            )
        raise LinkStateError(
            "协议闸门无应答: 电驱可能离线, 处于异常态或升级模式. 此时只放行 fault / stop / abort.",
            "unknown",
        )

    # --- 底层收发 ---------------------------------------------------------
    def _wait_reply(
        self,
        expect_cmds: tuple[int, ...],
        deadline: float,
        *,
        any_id: bool = False,
        any_frame: bool = False,
    ) -> bytes | None:
        assert self._transport is not None
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            incoming = self._transport.recv(remaining)
            if incoming is None:
                continue
            if any_frame:
                return bytes(incoming.data)
            if not any_id and incoming.arbitration_id not in self.reply_ids:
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
        any_id: bool = False,
        attempts: int | None = None,
        gate: bool = True,
    ) -> Exchange:
        risk = classify(request)
        self.require(risk)
        if gate and not is_mit_safe(request):
            # 协议闸门: 除两种协议下都无副作用的帧(探针, 带 MIT 零力矩尾的安全命令)之外,
            # 必须先确认 GIM 模式. 标准帧尾部全零, 在 MIT 解析下是满负力矩.
            self.require_gim()
        if not self.exchange_enabled:
            return Exchange(label, request)
        assert self._transport is not None
        any_id = any_id or self.host_id is None
        tries = self.retries + 1 if attempts is None else max(1, int(attempts))
        for _ in range(tries):
            started = time.monotonic()
            self._transport.send(self.drive_id, request)
            reply = self._wait_reply(expect_cmds, started + self.timeout_s, any_id=any_id)
            if reply is not None:
                return Exchange(label, request, reply, True, (time.monotonic() - started) * 1000.0)
        raise NoReplyError(
            f"等待 0x{expect_cmds[0]:02X} 应答超时({self.timeout_s * 1000:.0f} ms × {tries} 次)",
            request,
            tries,
        )

    def _try(
        self,
        request: bytes,
        expect_cmds: tuple[int, ...],
        *,
        any_frame: bool = False,
    ) -> Exchange | None:
        """单次尝试, 无应答返回 None(协议闸门用)."""
        try:
            if any_frame:
                return self._exchange_any_frame(request)
            return self._exchange(
                request, "协议闸门", expect_cmds, any_id=True, attempts=1, gate=False
            )
        except NoReplyError:
            return None

    def _exchange_any_frame(self, request: bytes) -> Exchange:
        """发送后接收任意一帧(MIT 查询异常的应答首字节是 CAN ID, 无法按命令字匹配)."""
        self.require(classify(request))
        assert self._transport is not None
        started = time.monotonic()
        self._transport.send(self.drive_id, request)
        reply = self._wait_reply((), started + self.timeout_s, any_id=True, any_frame=True)
        if reply is None:
            raise NoReplyError("MIT 查询异常无应答", request, 1)
        return Exchange("协议闸门", request, reply, True, (time.monotonic() - started) * 1000.0)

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
        """发送只有响应码的命令. 应答 RES 非 0 时抛 ResponseError."""
        cmd = request[0]
        ex = self._exchange(request, label, expect or frames.response_commands(cmd))
        if not ex.sent:
            return Ack(cmd, 0, ex, "dry-run: 未发送, 仅显示计划帧")
        assert ex.reply is not None
        return Ack(cmd, frames.res_code(ex.reply), ex)

    def _control(self, request: bytes, label: str) -> frames.Feedback:
        cmd = request[0]
        ex = self._exchange(request, label, (cmd,))
        if not ex.sent:
            return frames.Feedback(cmd, 0, 0, 0, 0.0, 0, 0.0, 0, None, "dry-run: 未发送, 仅显示计划帧")
        assert ex.reply is not None
        self._check(ex.reply, cmd)
        return frames.decode_feedback(ex.reply, self.model)

    def _check_duration(self, duration_ms: int) -> None:
        if not 0 < int(duration_ms) <= int(self.limits.max_duration_s * 1000):
            raise ConfigError(
                f"时长 {duration_ms} ms 超出允许范围 1..{int(self.limits.max_duration_s * 1000)} ms"
            )

    # --- 链路 -------------------------------------------------------------
    def connect(self) -> LinkInfo:
        """协议闸门 + 自动读取应答 ID 与机型参数. dry-run 时只返回假定值.

        第一步只发两种协议下都不产生力矩的探针: 读配置项 `0x1C`(帧尾 `08 00`), 无应答时
        再发 MIT 查询异常. 只有确认 GIM 模式后才发标准只读帧.
        """
        if not self.exchange_enabled:
            self.protocol = "assumed"
            if self.host_id is None:
                self.host_id = DEFAULT_HOST_ID
            return LinkInfo("assumed", self.drive_id, self.host_id)

        exchanges: list[Exchange] = []
        protocol_value: int | None = None
        protocol = "unknown"
        # MIT 模式下已使能的电驱对任何 8 字节帧都回 6 字节状态帧, 必须按帧长排除
        probe = self._try(PROBE_READ_PROTOCOL, (frames.CMD_READ_CONFIG,))
        if (
            probe is not None
            and probe.reply is not None
            and len(probe.reply) == frames.FRAME_LEN
        ):
            exchanges.append(probe)
            if frames.res_code(probe.reply) == 0:
                protocol_value = int(frames.decode_config_value(probe.reply, 0x00))
                protocol = "gim" if protocol_value == 0 else "mit"
        else:
            mit = self._try(MIT_FAULT_QUERY, (0xFF,), any_frame=True)
            if mit is not None and mit.reply is not None:
                exchanges.append(mit)
                if len(mit.reply) == 6:  # MIT 状态/异常帧固定 6 字节; GIM 未知命令应答是 8 字节
                    protocol = "mit"
        self.protocol = protocol

        model = self.model
        if protocol == "gim":
            if not self._host_id_explicit:
                host = self._try(frames.encode_read_config(0x00, CONF_HOST_ID), (frames.CMD_READ_CONFIG,))
                if host is not None and host.reply is not None:
                    exchanges.append(host)
                    if frames.res_code(host.reply) == 0:
                        value = int(frames.decode_config_value(host.reply, 0x00))
                        self.host_id = value if 0 < value <= frames.MAX_CAN_ID else None
            if self.host_id is None:
                self.host_id = DEFAULT_HOST_ID
            if model is None:
                gear = self.read_config(0x00, CONF_GEAR_RATIO)
                kt = self.read_config(CONFIG_FLOAT, CONF_TORQUE_CONSTANT)
                if gear.ok and kt.ok:
                    model = ModelParams(float(gear.value), float(kt.value))
                    exchanges += [gear.exchange, kt.exchange]
            self.model = model
        return LinkInfo(protocol, self.drive_id, self.host_id, protocol_value, model, tuple(exchanges))

    # --- 只读查询 ---------------------------------------------------------
    def read_version(self) -> Reading:
        request = frames.encode_get_version()
        ex = self._exchange(request, "获取版本", (frames.CMD_VERSION,))
        if not ex.sent:
            return Reading("version", "固件版本", None, "", ex, "dry-run: 未发送, 仅显示计划帧", "hex8")
        self._check(ex.reply, frames.CMD_VERSION)
        value = frames.decode_version_reply(ex.reply)
        return Reading(
            "version", "固件版本", value, "", ex,
            "版本号编码手册未定义, 仅按 32 位无符号整数呈现", "hex8",
        )

    def read_fault(self) -> Reading:
        """`B2` 获取异常. 协议未确认时自动改用 MIT 零力矩尾的探针形式."""
        request = self._safety_request(frames.encode_get_fault())
        ex = self._exchange(request, "获取异常", (frames.CMD_FAULT,))
        if not ex.sent:
            return Reading("fault", "异常状态", None, "", ex, "dry-run: 未发送, 仅显示计划帧", "hex2")
        self._check(ex.reply, frames.CMD_FAULT)
        value = frames.decode_fault_reply(ex.reply)
        return Reading("fault", "异常状态", value, "", ex, describe_fault(value), "hex2")

    def ensure_no_fault(self) -> Reading:
        """先读异常; 非 0 则拒绝继续(AGENTS §2.1 / §2.3-1)."""
        reading = self.read_fault()
        if reading.exchange.sent and reading.value not in (0, None):
            fault_no = int(reading.value)
            raise FaultActiveError(
                f"电驱处于异常态(0x{fault_no:02X}: {describe_fault(fault_no)}), "
                "异常未排除前不发送其它帧; 先定位根因, 确认后用 clear 子命令(0xB3)消除",
                fault_no,
            )
        return reading

    def read_config(self, conf_type: int, conf_id: int) -> Reading:
        spec = config_spec(conf_type, conf_id)
        name = spec.name if spec else f"配置项 {conf_type:02X}/{conf_id:02X}"
        key = f"config.{conf_type:02X}.{conf_id:02X}"
        unit = spec.unit if spec else ""
        request = frames.encode_read_config(conf_type, conf_id)
        ex = self._exchange(request, f"获取配置项 {name}", (frames.CMD_READ_CONFIG,))
        if not ex.sent:
            return Reading(key, name, None, unit, ex, "dry-run: 未发送, 仅显示计划帧")
        self._check(ex.reply, frames.CMD_READ_CONFIG)

        value = frames.decode_config_value(ex.reply, conf_type)
        notes = [spec.note] if spec and spec.note else []
        if spec is not None and spec.position_16bit:
            raw16 = int(value) & 0xFFFF
            notes.append(
                f"16 位原值 {raw16}, 按全周映射 = {config_position_to_rad(value):.4f} rad"
            )
        return Reading(key, name, value, unit, ex, ";".join(notes))

    def read_param(self, para_id: int) -> Reading:
        spec = param_spec(para_id)
        name = spec.name if spec else f"参数项 0x{para_id:02X}"
        request = frames.encode_read_param(para_id)
        ex = self._exchange(request, f"获取参数项 {name}", (frames.CMD_READ_PARAM,))
        if not ex.sent:
            return Reading(f"param.{para_id:02X}", name, None, "", ex, "dry-run: 未发送, 仅显示计划帧")
        self._check(ex.reply, frames.CMD_READ_PARAM)
        value = frames.decode_param_value(ex.reply)
        return Reading(f"param.{para_id:02X}", name, value, "", ex, "32 位无符号整数")

    def read_indicator(self, ind_id: int) -> Reading:
        spec = indicator_spec(ind_id)
        name = spec.name if spec else f"指标项 0x{ind_id:02X}"
        unit = spec.unit if spec else ""
        request = frames.encode_read_indicator(ind_id)
        ex = self._exchange(request, f"获取指标项 {name}", (frames.CMD_INDICATOR,))
        if not ex.sent:
            return Reading(f"ind.{ind_id:02X}", name, None, unit, ex, "dry-run: 未发送, 仅显示计划帧")
        self._check(ex.reply, frames.CMD_INDICATOR)
        value = frames.decode_indicator_value(ex.reply)
        note = spec.note if spec else ""
        return Reading(f"ind.{ind_id:02X}", name, value, unit, ex, note)

    def indicator(self, ind_id: int) -> float | None:
        """只取数值的便捷读法(运动监视用); dry-run 或失败返回 None."""
        if not self.exchange_enabled:
            return None
        return_value = self.read_indicator(ind_id).value
        return None if return_value is None else float(return_value)

    # --- 组合查询 ---------------------------------------------------------
    def snapshot(
        self,
        *,
        full: bool = False,
        indicator_ids: tuple[int, ...] | None = None,
    ) -> list[Reading]:
        """按 AGENTS §7 的顺序做一次只读体检.

        顺序: B2 异常 → B1 版本 → 安全配置 → 机型参数 → 实时指标.
        异常非 0 时抛 FaultActiveError(此时不继续发帧).
        单项失败不中断整体, 失败信息记在 Reading.error.
        """
        readings: list[Reading] = [self.ensure_no_fault()]
        readings.append(self._safe("version", "固件版本", self.read_version))

        if full:
            for spec in CONFIG_SPECS:
                readings.append(self._safe_config(spec.conf_type, spec.conf_id))
        else:
            for conf_id in SAFETY_CONFIG_IDS:
                readings.append(self._safe_config(0x00, conf_id))
            for conf_id in MODEL_CONFIG_IDS:
                readings.append(self._safe_config(0x00, conf_id))
            for conf_id in (0x00, CONF_TORQUE_CONSTANT):
                readings.append(self._safe_config(CONFIG_FLOAT, conf_id))

        for ind_id in (indicator_ids or DEFAULT_INDICATOR_IDS):
            spec = indicator_spec(ind_id)
            readings.append(self._safe(f"ind.{ind_id:02X}", spec.name if spec else "", self.read_indicator, ind_id))

        if full:
            for spec in PARAM_SPECS:
                readings.append(self._safe(f"param.{spec.para_id:02X}", spec.name, self.read_param, spec.para_id))
        return readings

    def _safe_config(self, conf_type: int, conf_id: int) -> Reading:
        spec = config_spec(conf_type, conf_id)
        name = spec.name if spec else f"配置项 {conf_type:02X}/{conf_id:02X}"
        return self._safe(f"config.{conf_type:02X}.{conf_id:02X}", name, self.read_config, conf_type, conf_id)

    def _safe(self, key: str, name: str, fn, *args) -> Reading:
        try:
            return fn(*args)
        except (ProtocolError, FaultActiveError) as exc:
            return Reading(
                key, name or key, None, "", Exchange(key, b""),
                error=f"{type(exc).__name__}: {exc}",
            )

    def _safety_request(self, frame: bytes) -> bytes:
        """安全命令的请求帧. 协议未确认(GIM 之外)时换成 MIT 零力矩尾, 确认 GIM 后用标准帧."""
        if self.exchange_enabled and self.protocol != "gim":
            return with_mit_zero_tail(frame)
        return bytes(frame)

    # --- 安全帧 -----------------------------------------------------------
    def stop(self) -> Ack:
        """`0x92` 停止电机: 终止运行状态. 任何授权等级都可发, 协议未确认时也可发."""
        self._gim_or_unknown()
        return self._ack(self._safety_request(frames.encode_stop()), "停止电机")

    def abort(self) -> Ack:
        """`0x97` 中止当前控制指令(保持使能). 任何授权等级都可发, 协议未确认时也可发."""
        self._gim_or_unknown()
        return self._ack(self._safety_request(frames.encode_abort()), "中止控制")

    def _gim_or_unknown(self) -> None:
        """MIT 模式下本工具不提供任何发送通道(连安全帧也不发, MIT 的停止是 FF..FD)."""
        if self.dry_run or self.protocol in ("gim", "unknown", None):
            return
        self.require_gim()

    # --- 运动控制 ---------------------------------------------------------
    def start(self) -> Ack:
        """`0x91` 启动电机(使能). 需 MOTION 级."""
        self.require_gim()
        return self._ack(frames.encode_start(), "启动电机")

    def speed(self, speed_rpm: float, duration_ms: int) -> frames.Feedback:
        """`0x94` 速度控制, 目标 RPM(输出轴), 时长 ms. 需 MOTION 级."""
        self.require_gim()
        if abs(float(speed_rpm)) > self.limits.max_rpm:
            raise ConfigError(
                f"目标转速 {speed_rpm:g} RPM 超过上限 {self.limits.max_rpm:g} RPM"
                "(--max-rpm 可调, 硬上限 500)"
            )
        self._check_duration(duration_ms)
        return self._control(frames.encode_speed_control(speed_rpm, duration_ms), "速度控制")

    def position(self, pos_rad: float, duration_ms: int) -> frames.Feedback:
        """`0x95` 位置控制, 目标 rad(多圈, 输出轴), 时长 ms. 需 MOTION 级."""
        self.require_gim()
        self._check_duration(duration_ms)
        return self._control(frames.encode_position_control(pos_rad, duration_ms), "位置控制")

    def torque(self, torque_nm: float, duration_ms: int) -> frames.Feedback:
        """`0x93` 力矩控制, 目标 N·m, 时长 ms. 需 MOTION 级. 空载时轴会持续加速."""
        self.require_gim()
        if abs(float(torque_nm)) > self.limits.max_torque_nm:
            raise ConfigError(
                f"目标力矩 {torque_nm:g} N·m 超过上限 {self.limits.max_torque_nm:g} N·m"
                "(--max-torque 可调, 硬上限 2)"
            )
        self._check_duration(duration_ms)
        return self._control(frames.encode_torque_control(torque_nm, duration_ms), "力矩控制")

    # --- 写入 -------------------------------------------------------------
    def write_config(self, conf_type: int, conf_id: int, value: int | float) -> Ack:
        """`0x83` 修改配置项. 一般项需 WRITE 级; ID/波特率/协议/零点需 DESTRUCTIVE 级."""
        self.require_gim()
        self.require(config_item_risk(conf_type, conf_id))
        spec = config_spec(conf_type, conf_id)
        if spec is not None and spec.readonly:
            raise ConfigError(f"配置项 {spec.key}({spec.name})只读, 不可写")
        request = frames.encode_write_config(conf_type, conf_id, value)
        label = f"修改配置项 {spec.name}" if spec else f"修改配置项 {conf_type:02X}/{conf_id:02X}"
        return self._ack(request, label)

    def write_param(self, para_id: int, value: int) -> Ack:
        """`0xA1` 修改参数项(控制环增益). 需 WRITE 级."""
        self.require_gim()
        self.require(Risk.WRITE)
        spec = param_spec(para_id)
        request = frames.encode_write_param(para_id, value)
        return self._ack(request, f"修改参数项 {spec.name if spec else f'0x{para_id:02X}'}")

    def refresh_config(self) -> Ack:
        """`0x82` 刷新配置, 使已修改的配置项生效. 需 WRITE 级."""
        self.require_gim()
        return self._ack(frames.encode_refresh_config(), "刷新配置")

    def clear_fault(self) -> Ack:
        """`0xB3` 消除异常. 需 WRITE 级; 未定位根因不要清除. 协议未确认时也可发(零力矩尾)."""
        self._gim_or_unknown()
        return self._ack(self._safety_request(frames.encode_clear_fault()), "消除异常")

    def reset_config(self) -> Ack:
        """`0x81` 重置配置: 全部配置项回默认值. 需 DESTRUCTIVE 级."""
        self.require_gim()
        self.require(Risk.DESTRUCTIVE)
        return self._ack(frames.encode_reset_config(), "重置配置")

    def calibrate(self, cali_type: int) -> Ack:
        """`0xB5` 校准: 电机将自行转动. 需 DESTRUCTIVE 级.

        手册把该应答首字节印为 0xB4, 与获取指标项冲突; 应答匹配同时容忍两值
        (`frames.response_commands`), RES 都在 BYTE2.
        """
        self.require_gim()
        self.require(Risk.DESTRUCTIVE)
        return self._ack(frames.encode_calibrate(cali_type), "校准")

    def upgrade_mode(self) -> Exchange:
        """`0xC1` 进入升级模式: 电驱不再回复, 需重新上电. 需 DESTRUCTIVE 级."""
        self.require_gim()
        self.require(Risk.DESTRUCTIVE)
        request = frames.encode_upgrade_mode()
        if not self.exchange_enabled:
            return Exchange("进入升级模式", request)
        assert self._transport is not None
        self._transport.send(self.drive_id, request)
        return Exchange("进入升级模式", request, None, True, 0.0)

    def send_raw(self, frame: bytes) -> Exchange:
        """发送任意 8 字节帧, 风险等级按命令字判定(未知命令字拒绝).

        协议未确认时, 安全命令的尾部会被换成 MIT 零力矩编码; 其它帧被协议闸门拦下.
        """
        frame = bytes(frame)
        risk = classify(frame)
        self.require(risk)
        request = self._safety_request(frame)
        expect = frames.response_commands(request[0])
        return self._exchange(request, "raw", expect)
