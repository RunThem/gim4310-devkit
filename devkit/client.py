"""只读客户端: 把帧编解码, 超时重试, 安全闸门组装成可用的 API.

对外只暴露白名单内的 5 类查询. 力矩/速度/位置/启动/停止等**没有对应方法**,
因为本工具不承担控制职责; 离线编码函数在 `frames.py`, 且不具备发送通道.

三条硬约束落在代码里:
1. `_exchange` 发送前调用 `assert_read_only`, 传输层 `GuardedTransport` 再查一次;
2. `dry_run=True` 时**根本不碰传输层**, 只返回"计划帧";
3. `ensure_no_fault()` 在发任何非 B2 帧之前先读异常(AGENTS §2.1 / §2.3-1).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

from . import frames
from .errors import (
    ConfigError,
    FaultActiveError,
    NoReplyError,
    ProtocolError,
    ResponseError,
)
from .models import (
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
from .safety import assert_read_only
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


class GimClient:
    """GIM 协议只读客户端."""

    def __init__(
        self,
        transport: Transport | None = None,
        drive_id: int = 0x01,
        *,
        host_id: int | None = None,
        dry_run: bool = True,
        timeout_s: float = 0.25,
        retries: int = 2,
        model: ModelParams | None = None,
    ) -> None:
        self.drive_id = frames.check_can_id(drive_id)
        self.host_id = None if host_id is None else frames.check_can_id(host_id)
        self.dry_run = bool(dry_run)
        self.timeout_s = float(timeout_s)
        self.retries = max(0, int(retries))
        self.model = model

        if not self.dry_run and transport is None:
            raise ConfigError("非 dry-run 模式必须提供传输层")
        self._transport: GuardedTransport | None = (
            GuardedTransport(transport) if transport is not None else None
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
        故同时接受电驱 ID 与 `host_id`; 未给 `host_id` 时只接受目标 ID 本身.
        """
        ids = {self.drive_id}
        if self.host_id is not None:
            ids.add(self.host_id)
        return ids

    # --- 底层收发 ---------------------------------------------------------
    def _wait_reply(self, expect_cmd: int, deadline: float) -> bytes | None:
        accepted = frames.response_commands(expect_cmd)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            assert self._transport is not None
            incoming = self._transport.recv(remaining)
            if incoming is None:
                continue
            if incoming.arbitration_id not in self.reply_ids:
                continue
            if len(incoming.data) != frames.FRAME_LEN:
                continue
            if incoming.data[0] in accepted:
                return incoming.data

    def _exchange(self, request: bytes, label: str, expect_cmd: int) -> Exchange:
        assert_read_only(request, context="GimClient")
        if not self.exchange_enabled:
            return Exchange(label, request)
        assert self._transport is not None

        attempts = self.retries + 1
        for _ in range(attempts):
            started = time.monotonic()
            self._transport.send(self.drive_id, request)
            reply = self._wait_reply(expect_cmd, started + self.timeout_s)
            if reply is not None:
                return Exchange(label, request, reply, True, (time.monotonic() - started) * 1000.0)
        raise NoReplyError(
            f"等待 0x{expect_cmd:02X} 应答超时({self.timeout_s * 1000:.0f} ms × {attempts} 次)",
            request,
            attempts,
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

    # --- 只读查询 ---------------------------------------------------------
    def read_version(self) -> Reading:
        request = frames.encode_get_version()
        ex = self._exchange(request, "获取版本", frames.CMD_VERSION)
        if not ex.sent:
            return Reading("version", "固件版本", None, "", ex, "dry-run: 未发送, 仅显示计划帧", "hex8")
        self._check(ex.reply, frames.CMD_VERSION)
        value = frames.decode_version_reply(ex.reply)
        return Reading(
            "version", "固件版本", value, "", ex,
            "版本号编码手册未定义, 仅按 32 位无符号整数呈现", "hex8",
        )

    def read_fault(self) -> Reading:
        request = frames.encode_get_fault()
        ex = self._exchange(request, "获取异常", frames.CMD_FAULT)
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
                "异常未排除前不发送其它帧; 先定位根因, 不要直接 0xB3 清除",
                fault_no,
            )
        return reading

    def read_config(self, conf_type: int, conf_id: int) -> Reading:
        spec = config_spec(conf_type, conf_id)
        name = spec.name if spec else f"配置项 {conf_type:02X}/{conf_id:02X}"
        key = f"config.{conf_type:02X}.{conf_id:02X}"
        unit = spec.unit if spec else ""
        request = frames.encode_read_config(conf_type, conf_id)
        ex = self._exchange(request, f"获取配置项 {name}", frames.CMD_READ_CONFIG)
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
        ex = self._exchange(request, f"获取参数项 {name}", frames.CMD_READ_PARAM)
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
        ex = self._exchange(request, f"获取指标项 {name}", frames.CMD_INDICATOR)
        if not ex.sent:
            return Reading(f"ind.{ind_id:02X}", name, None, unit, ex, "dry-run: 未发送, 仅显示计划帧")
        self._check(ex.reply, frames.CMD_INDICATOR)
        value = frames.decode_indicator_value(ex.reply)
        note = spec.note if spec else ""
        return Reading(f"ind.{ind_id:02X}", name, value, unit, ex, note)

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
            for conf_id in (0x00, 0x03):
                readings.append(self._safe_config(0x01, conf_id))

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
