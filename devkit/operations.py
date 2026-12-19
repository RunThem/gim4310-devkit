"""CLI 命令操作: 接收已连接的客户端, 返回结构化结果.

操作函数不打开链路, 不打印, 也不决定退出码; 文本/JSON 渲染与退出策略由入口层
`cli.py` 和 `render.py` 负责. 测试可以直接注入假客户端并断言返回对象.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from typing import Callable

from . import frames
from .client import Ack, Exchange, GimClient, Reading
from .errors import ConfigError, NoReplyError
from .machine import MachineParams
from .models import (
    CONFIG_FLOAT,
    CONFIG_INT,
    CONFIG_SPECS,
    CONF_GEAR_RATIO,
    CONF_TORQUE_CONSTANT,
    DEFAULT_INDICATOR_IDS,
    IND_OUTPUT_RPM,
    PARAM_SPECS,
    config_spec,
    param_spec,
)
from .motion import MotionEvent, MotionReport, MotionRunner

EXIT_OK = 0
EXIT_PROTOCOL = 1
EXIT_USAGE = 2
EXIT_TRANSPORT = 3
EXIT_INTERRUPTED = 130

#: 配置项别名 -> (ConfType, ConfID), 供 `config get/set <别名>`
CONFIG_ALIASES: dict[str, tuple[int, int]] = {
    "poles": (CONFIG_INT, 0x00),
    "rated-current": (CONFIG_INT, 0x01),
    "max-speed": (CONFIG_INT, 0x02),
    "rated-voltage": (CONFIG_INT, 0x06),
    "gear": (CONFIG_INT, 0x11),
    "id": (CONFIG_INT, 0x12),
    "host-id": (CONFIG_INT, 0x13),
    "zero": (CONFIG_INT, 0x14),
    "ovp": (CONFIG_INT, 0x16),
    "uvp": (CONFIG_INT, 0x17),
    "bitrate": (CONFIG_INT, 0x18),
    "protocol": (CONFIG_INT, 0x1C),
    "ot-warning": (CONFIG_INT, 0x20),
    "resistance": (CONFIG_FLOAT, 0x00),
    "inductance": (CONFIG_FLOAT, 0x01),
    "ke": (CONFIG_FLOAT, 0x02),
    "kt": (CONFIG_FLOAT, 0x03),
}

# --- CLI 参数解析工具 --------------------------------------------------------
def parse_int_auto(text: str) -> int:
    """接受 `1`, `0x01`, `01` 三种写法."""
    raw = str(text).strip()
    try:
        return int(raw, 0) if raw.lower().startswith("0x") else int(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"不是合法整数: {text}") from exc


def parse_bitrate(text: str) -> int:
    raw = str(text).strip().lower().replace("bps", "")
    multiplier = 1
    if raw.endswith("k"):
        multiplier, raw = 1000, raw[:-1]
    elif raw.endswith("m"):
        multiplier, raw = 1_000_000, raw[:-1]
    try:
        value = int(float(raw) * multiplier)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"不是合法波特率: {text}") from exc
    if not 10_000 <= value <= 1_000_000:
        raise argparse.ArgumentTypeError("GIM 手册要求波特率 ≤ 1 Mbps, 且不应低于 10 kbps")
    return value


def parse_hex_bytes(text: str) -> bytes:
    cleaned = text.replace(",", " ").replace("0x", " ").replace("0X", " ")
    tokens = cleaned.split()
    try:
        return bytes(int(token, 16) for token in tokens)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"不是合法十六进制帧: {text}") from exc


def resolve_config_item(text: str, conf_type: int | None = None) -> tuple[int, int]:
    """把 `0x11` / `17` / `1/0x03` / `kt` 解析成 (ConfType, ConfID)."""
    raw = str(text).strip().lower()
    if raw in CONFIG_ALIASES:
        return CONFIG_ALIASES[raw]
    if "/" in raw:
        type_text, id_text = raw.split("/", 1)
        return parse_int_auto(type_text), parse_int_auto(id_text)
    conf_id = parse_int_auto(raw)
    return (CONFIG_INT if conf_type is None else conf_type), conf_id


def parse_config_value(text: str, conf_type: int) -> int | float:
    return float(text) if conf_type == CONFIG_FLOAT else parse_int_auto(text)


# --- 结构化结果 --------------------------------------------------------------
@dataclass(frozen=True)
class ReadingsResult:
    readings: list[Reading]

    @property
    def ok(self) -> bool:
        return all(reading.ok for reading in self.readings)

    @property
    def status(self) -> int:
        return EXIT_OK if self.ok else EXIT_PROTOCOL


@dataclass(frozen=True)
class WriteResult:
    what: str
    ack: Ack
    readback: Reading | None = None
    note: str = ""

    @property
    def status(self) -> int:
        return EXIT_OK if self.ack.ok else EXIT_PROTOCOL


@dataclass(frozen=True)
class StopResult:
    ack: Ack
    rpm_after: float | None

    @property
    def status(self) -> int:
        return EXIT_OK if self.ack.ok else EXIT_PROTOCOL


@dataclass(frozen=True)
class RawResult:
    frame: bytes
    exchange: Exchange

    @property
    def status(self) -> int:
        return EXIT_OK


@dataclass(frozen=True)
class MotionResult:
    report: MotionReport

    @property
    def status(self) -> int:
        return EXIT_OK if self.report.ok else EXIT_PROTOCOL


Presenter = Callable[[MotionEvent], None]


# --- 只读 --------------------------------------------------------------------
def _derived_readings(readings: list[Reading]) -> list[tuple[tuple[int, int], Reading]]:
    """由同一份 MachineParams 推导输出转速上限与力矩指令上限."""
    machine = MachineParams.from_readings(readings)
    if machine is None:
        return []
    derived: list[tuple[tuple[int, int], Reading]] = []
    if machine.output_limit_rpm is not None:
        derived.append((
            (CONFIG_INT, CONF_GEAR_RATIO),
            Reading(
                key="derived.output_limit_rpm",
                name="输出轴转速上限",
                value=round(machine.output_limit_rpm, 3),
                unit="RPM",
                exchange=Exchange("derived", b""),
                note="0x02 电机侧限幅 / 0x11; 超过的命令被拒并置 0x04",
            ),
        ))
    if machine.torque_limit_nm is not None:
        derived.append((
            (CONFIG_FLOAT, CONF_TORQUE_CONSTANT),
            Reading(
                key="derived.torque_limit_nm",
                name="力矩指令上限",
                value=round(machine.torque_limit_nm, 3),
                unit="N·m",
                exchange=Exchange("derived", b""),
                note="0x01 × Kt × 0x11; 超过会被静默拒绝",
            ),
        ))
    return derived


def _insert_derived(
    readings: list[Reading],
    extras: list[tuple[tuple[int, int], Reading]],
) -> list[Reading]:
    merged = list(readings)
    for anchor, extra in extras:
        index = next(
            (i for i, reading in enumerate(merged) if reading.config == anchor),
            len(merged),
        )
        merged.insert(index + 1, extra)
    return merged


def status(client: GimClient, args: argparse.Namespace, presenter: Presenter | None = None) -> ReadingsResult:
    readings = client.snapshot(full=args.full)
    return ReadingsResult(_insert_derived(readings, _derived_readings(readings)))


def read(client: GimClient, args: argparse.Namespace, presenter: Presenter | None = None) -> ReadingsResult:
    """version / fault / indicator 共用."""
    if args.command == "fault":
        readings = [client.read_fault()]
    elif args.command == "version":
        readings = [client.read_version()]
    else:
        readings = [client.read_indicator(ind_id) for ind_id in args.item or DEFAULT_INDICATOR_IDS]
    return ReadingsResult(readings)


# --- 配置项与参数项 ----------------------------------------------------------
def _readback_after_write(
    client: GimClient, ack: Ack, conf_type: int, conf_id: int, value
) -> tuple[Reading | None, str]:
    """写入后回读. 改电驱 CAN ID(`0x12`)后先按新 ID 回读; 新 ID 无应答则退回旧 ID,
    并提示该项可能要 `config refresh` 或重新上电才生效."""
    if not ack.ok:
        return None, ""
    if (conf_type, conf_id) != (CONFIG_INT, 0x12) or int(value) == client.drive_id:
        return client.read_config(conf_type, conf_id), ""
    old_id = client.drive_id
    try:
        new_id = frames.check_can_id(int(value))
    except ConfigError:
        return client.read_config(conf_type, conf_id), "新 ID 非法, 未按新 ID 回读"
    client.drive_id = new_id
    try:
        return client.read_config(conf_type, conf_id), ""
    except NoReplyError:
        client.drive_id = old_id
        return (
            client.read_config(conf_type, conf_id),
            f"新 ID 0x{new_id:03X} 暂无应答, 已按旧 ID 0x{old_id:03X} 回读; "
            "该项可能需 `config refresh` 或重新上电后生效, 之后请用 --id 0x"
            f"{new_id:03X} 重连",
        )


def config(client: GimClient, args: argparse.Namespace, presenter: Presenter | None = None):
    """config get/set/dump/refresh/reset."""
    action = args.action
    if action == "get":
        conf_type, conf_id = resolve_config_item(args.item, args.type)
        return ReadingsResult([client.read_config(conf_type, conf_id)])
    if action == "dump":
        readings = [
            client.read_config(spec.conf_type, spec.conf_id)
            for spec in CONFIG_SPECS
            if args.type is None or spec.conf_type == args.type
        ]
        return ReadingsResult(readings)
    if action == "set":
        conf_type, conf_id = resolve_config_item(args.item, args.type)
        value = parse_config_value(args.value, conf_type)
        spec = config_spec(conf_type, conf_id)
        what = f"配置项 {spec.name if spec else f'0x{conf_type:02X}/0x{conf_id:02X}'}"
        ack = client.write_config(conf_type, conf_id, value)
        after, note = _readback_after_write(client, ack, conf_type, conf_id, value)
        return WriteResult(what=what, ack=ack, readback=after, note=note)
    if action == "refresh":
        return WriteResult(what="刷新配置", ack=client.refresh_config())
    if action == "reset":
        return WriteResult(what="重置配置", ack=client.reset_config())
    raise ConfigError(f"未知 config 动作: {action}")  # pragma: no cover


def param(client: GimClient, args: argparse.Namespace, presenter: Presenter | None = None):
    """param get/set/dump."""
    action = args.action
    if action == "get":
        return ReadingsResult([client.read_param(args.item)])
    if action == "dump":
        return ReadingsResult([client.read_param(spec.para_id) for spec in PARAM_SPECS])
    if action == "set":
        spec = param_spec(args.item)
        what = f"参数项 0x{args.item:02X} {spec.name if spec else ''}".rstrip()
        ack = client.write_param(args.item, args.value)
        after = client.read_param(args.item) if ack.ok else None
        return WriteResult(what=what, ack=ack, readback=after)
    raise ConfigError(f"未知 param 动作: {action}")  # pragma: no cover


# --- 安全帧与 raw -------------------------------------------------------------
def stop(client: GimClient, args: argparse.Namespace, presenter: Presenter | None = None) -> StopResult:
    ack = client.stop()
    rpm = client.indicator(IND_OUTPUT_RPM)
    return StopResult(ack=ack, rpm_after=rpm)


def raw(client: GimClient, args: argparse.Namespace, presenter: Presenter | None = None) -> RawResult:
    frame = bytes(args.hex)
    if len(frame) != frames.FRAME_LEN:
        raise ConfigError(f"帧必须为 8 字节, 实际 {len(frame)} 字节")
    return RawResult(frame=frame, exchange=client.send_raw(frame))


# --- 运动 --------------------------------------------------------------------
def motion(client: GimClient, args: argparse.Namespace, presenter: Presenter | None = None) -> MotionResult:
    mode = args.motion_mode
    plan = mode.plan_from_args(args)
    runner = MotionRunner(client, hz=args.hz)
    runner.on_event = presenter
    return MotionResult(report=runner.run(plan))
