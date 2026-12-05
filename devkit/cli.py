"""命令行界面.

设计要点:
- 常用命令零参数可用: 连接参数默认取本机实测值(`defaults.py`), 应答 ID 自动读回;
- 只读命令默认真正发送, `--dry-run` 只打印计划帧, `--sim` 用模拟电驱代替硬件;
- 运动与写入按风险分级解锁: `--run`(运动) / `--yes`(写入) / `--yes --confirm <口令>`
  (破坏性). 未解锁时命令照常解析, 明确说明缺哪个开关, 或用 `--dry-run` 看计划帧;
- 运动类命令(spin/move/jog/torque)一律经 `motion.MotionRunner`: 前置检查, 监视跳闸,
  `finally` 无条件停止. 没有绕开它的"只发一帧"入口; `raw` 也要过同样的授权等级.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from contextlib import contextmanager

from . import frames
from .client import Ack, GimClient, LinkInfo, Reading
from .defaults import (
    DEFAULT_BITRATE,
    DEFAULT_CHANNEL,
    DEFAULT_DRIVE_ID,
    DEFAULT_INTERFACE,
    DEFAULT_RETRIES,
    DEFAULT_TIMEOUT_S,
)
from .discovery import (
    IDENTIFY_ITEMS,
    PROBES,
    decode_config_reply,
    format_probe_table,
    identify,
    parse_id_range,
    scan,
)
from .errors import (
    ConfigError,
    DevkitError,
    FaultActiveError,
    LinkStateError,
    NoReplyError,
    ProtocolError,
    ResponseError,
    SafetyViolation,
    TransportError,
)
from .models import (
    CONFIG_FLOAT,
    CONFIG_INT,
    CONFIG_SPECS,
    DEFAULT_INDICATOR_IDS,
    FAULT_BITS,
    IND_BOARD_TEMP,
    IND_IQ,
    IND_OUTPUT_ANGLE,
    IND_OUTPUT_RPM,
    INDICATOR_SPECS,
    PARAM_SPECS,
    ModelParams,
    config_position_to_rad,
    config_spec,
    describe_fault,
    indicator_spec,
    param_spec,
)
from .motion import DEFAULT_CRUISE_RPM, MotionPlan, MotionReport, MotionRunner
from .safety import (
    CEILING,
    COMMAND_CONFIRM_PHRASES,
    COMMAND_INFO,
    CONFIG_CONFIRM_PHRASES,
    RISK_ARMS,
    RISK_NAMES,
    SAFETY_COMMANDS,
    Limits,
    Risk,
    classify,
    config_item_risk,
    confirm_phrase_for_config,
    risk_listing,
    sanitize_limits,
)
from .simulator import MockGimDrive, SimulatedTransport
from .transport import CanTransport, GuardedTransport, detect_interfaces

EXIT_OK = 0
EXIT_PROTOCOL = 1
EXIT_USAGE = 2
EXIT_TRANSPORT = 3
EXIT_SAFETY = 4
EXIT_TRIP = 5
EXIT_INTERRUPTED = 130

#: 运动监视的实时行
LIVE_FORMAT = "  t=%5.2fs  rpm=%8.2f  angle=%9.4f rad  temp=%5.1f C  iq=%6.3f A"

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

MOTION_COMMANDS = ("spin", "move", "jog", "torque")


# --- 参数解析工具 ------------------------------------------------------------
def _utf8_stdio() -> None:
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, "reconfigure", None)
        if callable(reconfigure):
            try:
                reconfigure(encoding="utf-8")
            except Exception:
                pass


def _int_auto(text: str) -> int:
    """接受 `1`, `0x01`, `01` 三种写法."""
    raw = str(text).strip()
    try:
        return int(raw, 0) if raw.lower().startswith("0x") else int(raw)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"不是合法整数: {text}") from exc


def _bitrate(text: str) -> int:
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


def _hex_bytes(text: str) -> bytes:
    cleaned = text.replace(",", " ").replace("0x", " ").replace("0X", " ")
    tokens = cleaned.split()
    try:
        return bytes(int(token, 16) for token in tokens)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"不是合法十六进制帧: {text}") from exc


def _item_list(text: str) -> tuple[int, ...]:
    parts = [p for p in str(text).replace(" ", "").split(",") if p]
    return tuple(_int_auto(p) for p in parts)


def _display_width(text: object) -> int:
    """终端显示宽度(CJK 全角字符计 2 列), 用于对齐表格."""
    from unicodedata import east_asian_width

    return sum(2 if east_asian_width(char) in ("W", "F") else 1 for char in str(text))


def _pad(text: object, width: int) -> str:
    text = str(text)
    return text + " " * max(0, width - _display_width(text))


def resolve_config_item(text: str, conf_type: int | None = None) -> tuple[int, int]:
    """把 `0x11` / `17` / `1/0x03` / `kt` 解析成 (ConfType, ConfID)."""
    raw = str(text).strip().lower()
    if raw in CONFIG_ALIASES:
        return CONFIG_ALIASES[raw]
    if "/" in raw:
        type_text, id_text = raw.split("/", 1)
        return _int_auto(type_text), _int_auto(id_text)
    conf_id = _int_auto(raw)
    # 未指定类型时按 int32 段解释; float 段请用 `1/0x03` 或别名
    return (CONFIG_INT if conf_type is None else conf_type), conf_id


def _parse_config_value(text: str, conf_type: int) -> int | float:
    return float(text) if conf_type == CONFIG_FLOAT else _int_auto(text)


# --- 输出 --------------------------------------------------------------------
def format_value(reading: Reading) -> str:
    if reading.value is None:
        return "-"
    value = reading.value
    if reading.fmt == "hex8":
        return f"0x{int(value):08X}(十进制 {int(value)})"
    if reading.fmt == "hex2":
        return f"0x{int(value):02X}"
    text = f"{value:.6g}" if isinstance(value, float) else str(value)
    return f"{text} {reading.unit}".strip()


def reading_payload(reading: Reading) -> dict:
    return {
        "key": reading.key,
        "name": reading.name,
        "value": reading.value,
        "unit": reading.unit,
        "note": reading.note,
        "error": reading.error,
        "sent": reading.exchange.sent,
        "request": reading.exchange.request_hex,
        "reply": reading.exchange.reply_hex,
        "latency_ms": None
        if reading.exchange.latency_ms is None
        else round(reading.exchange.latency_ms, 2),
    }


def ack_payload(ack: Ack) -> dict:
    return {
        "ok": ack.res_code == 0,
        "command": f"0x{ack.command:02X}",
        "res": f"0x{ack.res_code:02X}",
        "res_text": frames.describe_res(ack.res_code),
        "sent": ack.exchange.sent,
        "request": ack.exchange.request_hex,
        "reply": ack.exchange.reply_hex,
    }


def print_ack(ack: Ack, *, show_frames: bool, verbose: bool) -> None:
    if not ack.exchange.sent:
        print(f"  · {ack.exchange.label}: [dry-run 未发送]")
        print(f"      计划帧: {ack.exchange.request_hex}")
        return
    print(f"  · {ack.exchange.label}: RES = 0x{ack.res_code:02X}({frames.describe_res(ack.res_code)})")
    if show_frames or verbose:
        print(f"      请求帧: {ack.exchange.request_hex}")
        print(f"      应答帧: {ack.exchange.reply_hex}")


def print_readings(readings: list[Reading], *, show_frames: bool, verbose: bool) -> None:
    for reading in readings:
        if reading.error:
            print(f"  × {reading.name}: {reading.error}")
            if show_frames and reading.exchange.request:
                print(f"      请求帧: {reading.exchange.request_hex}")
            continue
        if not reading.sent:
            print(f"  · {reading.name} = -  [dry-run 未发送]")
            print(f"      计划帧: {reading.exchange.request_hex}")
            continue

        print(f"  · {reading.name} = {format_value(reading)}")
        if reading.note:
            print(f"      说明: {reading.note}")
        if show_frames or verbose:
            print(f"      请求帧: {reading.exchange.request_hex}")
            print(f"      应答帧: {reading.exchange.reply_hex}")
            if reading.exchange.latency_ms is not None:
                print(f"      往返: {reading.exchange.latency_ms:.2f} ms")


def summarize(readings: list[Reading]) -> tuple[int, int, int, int]:
    total = len(readings)
    sent = sum(1 for r in readings if r.sent)
    failed = sum(1 for r in readings if not r.ok)
    return total, sent, total - sent, failed


def print_summary(readings: list[Reading]) -> None:
    total, sent, dry, failed = summarize(readings)
    detail = f"已发送 {sent}, dry-run {dry}" if dry else f"已发送 {sent}"
    print(f"\n共 {total} 项: {detail}, 失败 {failed}")


def print_readings_result(args, readings: list[Reading]) -> int:
    if args.json:
        print(json.dumps({"ok": all(r.ok for r in readings), "readings": [reading_payload(r) for r in readings]},
                         ensure_ascii=False, indent=2))
    else:
        print_readings(readings, show_frames=args.show_frames, verbose=args.verbose)
        print_summary(readings)
    return EXIT_OK if all(r.ok for r in readings) else EXIT_PROTOCOL


def print_rows(rows: list[tuple], args) -> None:
    if args.json:
        print(json.dumps({"ok": True, "rows": rows}, ensure_ascii=False, indent=2))
        return
    widths = [max(_display_width(row[i]) for row in rows) for i in range(len(rows[0]))]
    for row in rows:
        print("  ".join(_pad(cell, width) for cell, width in zip(row, widths)).rstrip())


# --- 链路 --------------------------------------------------------------------
def _limits(args) -> Limits:
    overrides = {
        "max_rpm": getattr(args, "max_rpm", None),
        "max_torque_nm": getattr(args, "max_torque", None),
        "max_duration_s": getattr(args, "max_seconds", None),
        "max_move_rad": getattr(args, "max_move", None),
        "max_temp_c": getattr(args, "max_temp", None),
    }
    return sanitize_limits(**{key: value for key, value in overrides.items() if value is not None})


def build_client(args, permission: Risk) -> GimClient:
    dry_run = bool(getattr(args, "dry_run", False))
    transport = None
    if not dry_run:
        if getattr(args, "sim", False):
            drive = MockGimDrive(drive_id=args.drive_id)
            drive.configs[(CONFIG_INT, 0x12)] = args.drive_id
            drive.configs[(CONFIG_INT, 0x13)] = args.drive_id + 1  # 与实机一致: 应答 ID = 目标 ID + 1
            transport = SimulatedTransport(drive)
        else:
            transport = CanTransport(args.channel, args.bitrate, args.interface).open()
    return GimClient(
        transport,
        args.drive_id,
        host_id=args.host_id,
        dry_run=dry_run,
        timeout_s=args.timeout,
        retries=args.retries,
        permission=permission,
        limits=_limits(args),
    )


def describe_link(info: LinkInfo, args) -> str:
    if getattr(args, "dry_run", False):
        mode = "dry-run(不打开总线, 不发送任何帧)"
    elif getattr(args, "sim", False):
        mode = "模拟器(无硬件, 无总线)"
    else:
        mode = f"CAN {args.channel}/{args.interface}"
    protocol = {"gim": "协议=GIM", "mit": "协议=MIT(!)", "unknown": "协议=未确认", "assumed": "协议=GIM(假定)"}.get(
        info.protocol, info.protocol
    )
    return (
        f"[链路] {mode}  ID=0x{info.drive_id:03X}  应答 ID=0x{(info.host_id or 0):03X}  "
        f"{args.bitrate / 1e6:g} Mbps  {protocol}"
    )


@contextmanager
def open_link(args, permission: Risk, *, gate: bool = True, allow_unknown: bool = False):
    """打开链路 -> 协议闸门 -> 异常闸门. 退出时无论如何都关闭总线.

    `gate=False`: 命令自己处理异常态(fault / clear / status / stop).
    `allow_unknown=True`: 协议未确认也放行, 仅限安全命令(停止/中止/消异常/查异常). 客户端会
    自动把它们改成 MIT 零力矩尾, 所以两种协议下都无副作用; MIT 模式本身已被闸门识别并拒绝.
    """
    client = build_client(args, permission)
    info_stream = sys.stderr if args.json else sys.stdout
    try:
        info = client.connect()
        print(describe_link(info, args), file=info_stream)
        if gate:
            client.ensure_no_fault()
        if not allow_unknown and info.protocol == "unknown" and not client.dry_run:
            if gate:
                # 上面的 ensure_no_fault 已用 MIT 安全探针读过异常且无应答
                client.require_gim()
            else:
                # 命令自己处理异常态: 再发一次 MIT 安全的异常探针, 报出具体异常码.
                # 标准 B2 帧在 MIT 下是满负力矩, 协议未确认前不能发.
                try:
                    reading = client.read_fault()
                except NoReplyError:
                    reading = None
                client.require_gim()
                if reading is not None and reading.value:
                    raise FaultActiveError(
                        f"电驱处于异常态(0x{int(reading.value):02X}: {describe_fault(reading.value)}), "
                        "异常未排除前电驱拒绝应答; 先定位根因, 确认后用 `clear --yes` 消除",
                        int(reading.value),
                    )
        yield client, info
    finally:
        client.close()


def _confirm(args, phrase: str | None, what: str) -> None:
    """破坏性操作: 必须 `--yes` 且口令逐字匹配."""
    phrase = phrase or "CONFIRM"
    if not getattr(args, "yes", False):
        raise SafetyViolation(f"{what} 属破坏性操作: 需要 --yes --confirm {phrase}")
    given = getattr(args, "confirm", None)
    if given != phrase:
        raise SafetyViolation(
            f"{what} 的确认口令不匹配: 需要 --confirm {phrase}" + (f", 实际 {given!r}" if given else "")
        )


def _granted(args) -> Risk:
    """命令行开关授予的最高等级."""
    if getattr(args, "yes", False):
        return Risk.WRITE
    if getattr(args, "run", False):
        return Risk.MOTION
    return Risk.READ


def _arm(args, risk: Risk, what: str, phrase: str | None = None) -> Risk:
    """核对授权等级, 返回应当授予客户端的等级.

    dry-run 下不要求开关(反正不发送), 但破坏性操作在真正执行前必须口令匹配.
    """
    risk = Risk(risk)
    if args.dry_run:
        return risk
    if risk == Risk.MOTION and not getattr(args, "run", False):
        # 运动必须由 --run 单独表态: --yes(写配置)不能代替
        raise SafetyViolation(f"{what} 属运动级操作: 解锁需 --run")
    granted = _granted(args)
    if risk == Risk.DESTRUCTIVE:
        _confirm(args, phrase, what)
        return Risk.DESTRUCTIVE
    if granted < risk:
        raise SafetyViolation(f"{what} 属{RISK_NAMES[risk]}级操作: 解锁需 {RISK_ARMS[risk]}")
    return granted


# --- 子命令: 离线 --------------------------------------------------------------
def cmd_ports(args) -> int:
    configs = detect_interfaces()
    if args.json:
        print(json.dumps({"ok": True, "interfaces": configs}, ensure_ascii=False, indent=2))
        return EXIT_OK
    if not configs:
        print("未枚举到任何 CAN 后端/通道. 检查适配器连接与驱动安装.")
        return EXIT_OK
    print(f"枚举到 {len(configs)} 个可用 CAN 配置(未打开总线, 未发送帧):")
    for index, config in enumerate(configs, 1):
        fields = "  ".join(f"{key}={value}" for key, value in config.items())
        print(f"  {index}. {fields}")
    print("\n提示: 本机实测适配器为 PEAK PCAN-USB, 通道通常为 PCAN_USBBUS1, 后端 pcan.")
    return EXIT_OK


def cmd_list(args) -> int:
    if args.what == "config":
        rows = [("类型", "ID", "名称", "单位", "别名", "备注")]
        alias_by_key = {key: name for name, key in CONFIG_ALIASES.items()}
        for spec in CONFIG_SPECS:
            rows.append((
                "int32" if spec.conf_type == CONFIG_INT else "float32",
                f"0x{spec.conf_id:02X}", spec.name, spec.unit,
                alias_by_key.get((spec.conf_type, spec.conf_id), ""), spec.note,
            ))
    elif args.what == "param":
        rows = [("ID", "名称", "单位", "备注")]
        rows += [(f"0x{spec.para_id:02X}", spec.name, spec.unit, spec.note) for spec in PARAM_SPECS]
    elif args.what == "indicator":
        rows = [("ID", "名称", "单位", "备注")]
        rows += [(f"0x{spec.ind_id:02X}", spec.name, spec.unit, spec.note) for spec in INDICATOR_SPECS]
    elif args.what == "fault":
        rows = [("位", "含义")] + [(f"0x{mask:02X}", text) for mask, text in FAULT_BITS]
    else:
        rows = [("命令字", "名称", "等级", "解锁", "后果")]
        rows += [
            (f"0x{cmd:02X}", name, RISK_NAMES[risk], RISK_ARMS[risk], effect)
            for cmd, risk, name, effect in risk_listing()
        ]
    print_rows(rows, args)
    return EXIT_OK


def _phrase_rows() -> list[tuple[str, str]]:
    rows = [(COMMAND_INFO[cmd][0], phrase) for cmd, phrase in COMMAND_CONFIRM_PHRASES.items()]
    rows += [(f"配置项 0x{conf_id:02X} {config_spec(CONFIG_INT, conf_id).name}", phrase)
             for conf_id, phrase in CONFIG_CONFIRM_PHRASES.items()]
    return rows


def cmd_safety(args) -> int:
    if args.json:
        print(json.dumps({
            "ok": True,
            "commands": [
                {"cmd": f"0x{cmd:02X}", "name": name, "risk": RISK_NAMES[risk], "arm": RISK_ARMS[risk], "effect": effect}
                for cmd, risk, name, effect in risk_listing()
            ],
            "ceiling": {key: value for key, value in CEILING.__dict__.items()},
            "confirm_phrases": [{"what": what, "phrase": phrase} for what, phrase in _phrase_rows()],
        }, ensure_ascii=False, indent=2))
        return EXIT_OK
    print("安全模型: 每一帧按风险分级, 高于当前授权等级的帧在到达适配器之前被拒绝.")
    current = None
    for cmd, risk, name, effect in risk_listing():
        if risk != current:
            current = risk
            print(f"\n[{RISK_NAMES[risk]}级] 解锁: {RISK_ARMS[risk]}")
        print(f"  0x{cmd:02X}  {_pad(name, 10)}  {effect}")
    print("\n破坏性操作的确认口令(--yes --confirm <口令>):")
    for what, phrase in _phrase_rows():
        print(f"  {_pad(what, 24)} {phrase}")
    print("\n硬上限(命令行 --max-* 只能在硬上限以内调整):")
    for key, value in CEILING.__dict__.items():
        print(f"  {key} = {value:g}")
    print("\n运动类命令(spin/move/jog/torque)固定走: 倒计时 -> 前置检查 -> 速度 0 覆盖残留指令 -> 启动 -> "
          "速度 0 保持 -> 指令 -> 监视 -> 停止 -> 核对静止.")
    print("实机定案(docs/05 §1): 只有 0x92 能停车. Duration 到期不停车, 0x97 中止也不停车;")
    print("电驱保存最后一条控制指令并在使能瞬间执行; 未使能时控制帧照样回 RES=0.")
    return EXIT_OK


def cmd_decode(args) -> int:
    data = args.hex
    if len(data) != frames.FRAME_LEN:
        raise ConfigError(f"帧必须为 8 字节, 实际 {len(data)} 字节")
    model = None
    if args.kt is not None or args.gear is not None:
        if args.kt is None or args.gear is None:
            raise ConfigError("力矩换算需要同时给出 --kt 与 --gear")
        model = ModelParams(gear_ratio=args.gear, torque_constant_nm_per_a=args.kt)

    if args.kind == "feedback" or data[0] in (frames.CMD_TORQUE, frames.CMD_SPEED, frames.CMD_POSITION):
        feedback = frames.decode_feedback(data, model)
        payload = {
            "kind": "feedback",
            "command": f"0x{feedback.command:02X}",
            "res": f"0x{feedback.res_code:02X}",
            "temp_c": feedback.temp_c,
            "pos_int": feedback.pos_int,
            "pos_rad": round(feedback.pos_rad, 6),
            "speed_int": feedback.speed_int,
            "speed_rad_s": round(feedback.speed_rad_s, 6),
            "speed_rpm": round(feedback.speed_rpm, 3),
            "torque_int": feedback.torque_int,
            "torque_nm": None if feedback.torque_nm is None else round(feedback.torque_nm, 6),
            "note": feedback.note,
        }
        if args.json:
            print(json.dumps({"ok": True, **payload}, ensure_ascii=False, indent=2))
            return EXIT_OK
        print(f"帧: {frames.hexdump(data)}")
        print(f"类型: 0x{feedback.command:02X} 控制帧应答(RES=0x{feedback.res_code:02X})")
        print(f"温度: {feedback.temp_c} ℃")
        print(f"位置: {feedback.pos_int} → {feedback.pos_rad:.6f} rad(±12.5 rad 映射)")
        print(f"速度: {feedback.speed_int} → {feedback.speed_rad_s:.6f} rad/s(折算 {feedback.speed_rpm:.2f} RPM)")
        torque_text = "未提供 Kt/GR, 不换算" if feedback.torque_nm is None else f"{feedback.torque_nm:.6f} N·m"
        print(f"力矩: {feedback.torque_int} → {torque_text}")
        if feedback.note:
            print(f"说明: {feedback.note}")
        print("提示: 速度单位手册自相矛盾(AGENTS §6-4), 高速闭环勿用此 12 位反馈.")
        return EXIT_OK

    cmd = args.cmd if args.cmd is not None else data[0]
    payload: dict = {"kind": "reply", "command": f"0x{data[0]:02X}", "res": f"0x{frames.res_code(data):02X}"}
    lines = [f"帧: {frames.hexdump(data)}", f"命令字: 0x{data[0]:02X}"]

    if cmd == frames.CMD_VERSION:
        version = frames.decode_version_reply(data)
        payload["version"] = version
        lines.append(f"版本号: 0x{version:08X}(十进制 {version})")
        lines.append("说明: 版本号编码手册未定义, 仅按 32 位无符号整数呈现")
    elif cmd == frames.CMD_FAULT:
        fault_no = frames.decode_fault_reply(data)
        payload["fault_no"] = fault_no
        payload["fault_text"] = describe_fault(fault_no)
        lines.append(f"异常码: 0x{fault_no:02X}({describe_fault(fault_no)})")
    elif cmd in (frames.CMD_READ_CONFIG, frames.CMD_WRITE_CONFIG):
        conf_type, conf_id = data[1], data[2]
        spec = config_spec(conf_type, conf_id)
        res = frames.res_code(data)
        payload.update({"conf_type": conf_type, "conf_id": conf_id, "res_code": res})
        lines.append(f"配置项: ConfType=0x{conf_type:02X} ConfID=0x{conf_id:02X}"
                     f"{'(' + spec.name + ')' if spec else ''}")
        lines.append(f"响应码: 0x{res:02X}({frames.describe_res(res)})")
        if res == 0:
            value = frames.decode_config_value(data, conf_type)
            payload["value"] = value
            lines.append(f"取值: {value:.6g} {spec.unit if spec else ''}".rstrip())
            if spec and spec.position_16bit:
                lines.append(f"(16 位原值 {int(value) & 0xFFFF} → 全周映射 {config_position_to_rad(value):.4f} rad)")
    elif cmd in (frames.CMD_READ_PARAM, frames.CMD_WRITE_PARAM):
        para_id = data[1]
        spec = param_spec(para_id)
        res = frames.res_code(data)
        payload.update({"para_id": para_id, "res_code": res})
        lines.append(f"参数项: 0x{para_id:02X}{'(' + spec.name + ')' if spec else ''}")
        lines.append(f"响应码: 0x{res:02X}({frames.describe_res(res)})")
        if res == 0:
            value = frames.decode_param_value(data)
            payload["value"] = value
            lines.append(f"取值: {value}(32 位无符号)")
    elif cmd in (frames.CMD_INDICATOR, frames.CMD_CALIBRATE):
        ind_id = data[1]
        spec = indicator_spec(ind_id)
        res = frames.res_code(data)
        payload.update({"ind_id": ind_id, "res_code": res})
        lines.append(f"指标项: 0x{ind_id:02X}{'(' + spec.name + ')' if spec else ''}")
        lines.append(f"响应码: 0x{res:02X}({frames.describe_res(res)})")
        if res == 0:
            value = frames.decode_indicator_value(data)
            payload["value"] = value
            lines.append(f"取值: {value:.6g} {spec.unit if spec else ''}".rstrip())
    else:
        lines.append(f"响应码: 0x{frames.res_code(data):02X}({frames.describe_res(frames.res_code(data))})")
        lines.append("该命令字无结构化解码, 仅显示原始字节")

    if args.json:
        print(json.dumps({"ok": True, **payload}, ensure_ascii=False, indent=2))
    else:
        print("\n".join(lines))
    return EXIT_OK


def cmd_plan(args) -> int:
    kind = args.plan_kind
    duration = getattr(args, "duration", None)
    if kind == "torque":
        frame = frames.encode_torque_control(args.nm, duration)
        meaning = f"力矩控制 {args.nm} N·m, 时长 {duration} ms"
    elif kind == "speed":
        frame = frames.encode_speed_control(args.rpm, duration)
        meaning = f"速度控制 {args.rpm} RPM, 时长 {duration} ms"
    elif kind == "position":
        frame = frames.encode_position_control(args.rad, duration)
        meaning = f"位置控制 {args.rad} rad(多圈), 时长 {duration} ms"
    elif kind == "calibrate":
        frame = frames.encode_calibrate(args.cali_type)
        meaning = f"校准 CaliType={args.cali_type}(0=相序, 1=编码器)"
    else:
        frame, meaning = {
            "start": (frames.encode_start(), "启动电机"),
            "stop": (frames.encode_stop(), "停止电机"),
            "abort": (frames.encode_abort(), "中止控制"),
            "clear": (frames.encode_clear_fault(), "消除异常"),
            "upgrade": (frames.encode_upgrade_mode(), "进入升级模式"),
        }[kind]
    risk = classify(frame)
    effect = COMMAND_INFO[frame[0]][1]
    if args.json:
        print(json.dumps({
            "ok": True, "kind": kind, "frame": frames.hexdump(frame), "meaning": meaning,
            "risk": RISK_NAMES[risk], "arm": RISK_ARMS[risk], "effect": effect,
        }, ensure_ascii=False, indent=2))
        return EXIT_OK
    print("[模式] 离线(不涉及总线)")
    print(f"帧        : {frames.hexdump(frame)}")
    print(f"含义      : {meaning}")
    print(f"后果      : {effect}")
    print(f"风险等级  : {RISK_NAMES[risk]}级, 解锁需 {RISK_ARMS[risk]}")
    print("结论      : 本命令只编码不发送. 真正发送请用对应子命令并带解锁开关.")
    return EXIT_OK


# --- 子命令: 设备发现 ----------------------------------------------------------
def cmd_discover(args) -> int:
    """按 AGENTS §6-7 的鸡生蛋问题做实机定位: 只发零力矩探针帧(PROBES)."""
    try:
        scan_ids = parse_id_range(args.id_range)
    except ValueError as exc:
        raise ConfigError(str(exc)) from exc

    info_stream = sys.stderr if args.json else sys.stdout
    print("[模式] 设备发现: 只发零力矩探针, 两种协议下都不产生力矩.", file=info_stream)
    print(f"[链路] CAN {args.channel}/{args.interface}  {args.bitrate / 1e6:g} Mbps", file=info_stream)
    estimate = len(scan_ids) * len(PROBES) * args.probe_ms / 1000.0
    if not args.json:
        print(file=info_stream)
        print(format_probe_table(), file=info_stream)
        print(
            f"\n扫描计划: {len(scan_ids)} 个 ID({args.id_range}), {len(PROBES)} 轮探针, "
            f"单点超时 {args.probe_ms:.1f} ms, 最坏耗时约 {estimate:.1f} s",
            file=info_stream,
        )

    if args.dry_run:
        print("\n本次不会打开适配器, 不会发送任何帧. 要真正扫描, 去掉 --dry-run.", file=info_stream)
        if args.json:
            print(json.dumps({
                "ok": True, "dry_run": True, "scan_ids": scan_ids,
                "probes": [{"key": p.key, "frame": p.hex, "gim": p.gim_meaning, "mit": p.mit_meaning}
                           for p in PROBES],
                "estimate_s": round(estimate, 3),
            }, ensure_ascii=False, indent=2))
        return EXIT_OK

    transport = GuardedTransport(CanTransport(args.channel, args.bitrate, args.interface).open())
    progress = None
    if args.verbose and not args.json:
        def progress(probe, can_id) -> None:
            print(f"\r  扫描中: 探针 {probe.key}  ID=0x{can_id:03X}", end="", file=info_stream)

    try:
        result = scan(
            transport, scan_ids,
            per_id_timeout_s=args.probe_ms / 1000.0,
            max_hits=args.max_hits, progress=progress,
        )
        if args.verbose and not args.json:
            print(file=info_stream)
        ident_hits: list = []
        if result.found and args.identify:
            for can_id in dict.fromkeys(h.target_id for h in result.hits):
                ident_hits.extend(identify(transport, can_id))
    finally:
        transport.close()

    if args.json:
        print(json.dumps({
            "ok": result.found,
            "probes_sent": result.probes_sent,
            "elapsed_s": round(result.elapsed_s, 3),
            "aborted": result.aborted,
            "hits": [{"target_id": h.target_id, "reply_id": h.reply_id, "probe": h.probe_key,
                      "reply": h.reply_hex, "kind": h.kind, "latency_ms": round(h.latency_ms, 3)}
                     for h in result.hits],
            "identify": [{"item": h.probe_key, "reply": h.reply_hex, "kind": h.kind} for h in ident_hits],
        }, ensure_ascii=False, indent=2))
        return EXIT_OK if result.found else EXIT_PROTOCOL

    if result.aborted:
        print(f"\n[中止] {result.aborted}", file=info_stream)
        return EXIT_TRANSPORT
    if not result.found:
        print(f"\n未命中. 已发 {result.probes_sent} 帧, 耗时 {result.elapsed_s:.2f} s, 未收到任何应答.", file=info_stream)
        print(
            "判读: 无应答说明电驱未上电, 不在所扫 ID 段内, 拒绝这些探针(固件严格校验保留字节), "
            "或处于升级模式. 确认 --range 已覆盖 1-127 与 128-1023 两段; 下一步查 docs/04 §7 的无应答排查.",
            file=info_stream,
        )
        return EXIT_PROTOCOL

    print(f"\n命中 {len(result.hits)} 个应答(耗时 {result.elapsed_s:.2f} s):")
    for hit in result.hits:
        print(f"  目标 ID 0x{hit.target_id:03X}  应答 ID 0x{hit.reply_id:03X}  探针 {hit.probe_key}")
        print(f"    应答帧 {hit.reply_hex}")
        print(f"    判读   {hit.kind}")
        print(f"    往返   {hit.latency_ms:.2f} ms")

    if ident_hits:
        print("\n关键配置项回读(帧尾 08 00, 两种协议下均零力矩):")
        labels = dict(IDENTIFY_ITEMS)
        for hit in ident_hits:
            conf_id = int(hit.probe_key.split("_")[1], 16)
            res, value = decode_config_reply(hit)
            name = labels.get(conf_id, f"配置项 0x{conf_id:02X}")
            if res is None:
                print(f"  0x{conf_id:02X} {name}: 非配置应答({hit.reply_hex}, {hit.kind})")
            elif res != 0:
                print(f"  0x{conf_id:02X} {name}: 失败 {frames.describe_res(res)}")
            else:
                print(f"  0x{conf_id:02X} {name}: {value}")

    best = result.best_id
    if best is not None:
        print("\n下一步:")
        print(f"  python devkit.py status --id 0x{best:03X}", file=info_stream)
        print(
            "  status 会先过协议闸门: 只有 0x1C = 0(GIM)才发标准只读帧; 若为 MIT 模式会直接拒绝.",
            file=info_stream,
        )
    return EXIT_OK


# --- 子命令: 只读 --------------------------------------------------------------
def cmd_status(args) -> int:
    with open_link(args, Risk.READ, gate=False) as (client, _):
        readings = client.snapshot(full=args.full)
    return print_readings_result(args, readings)


def cmd_read(args) -> int:
    """version / fault / indicator 共用."""
    is_fault = args.command == "fault"
    with open_link(args, Risk.READ, gate=False, allow_unknown=is_fault) as (client, _):
        if is_fault:
            readings = [client.read_fault()]
        elif args.command == "version":
            readings = [client.ensure_no_fault(), client.read_version()]
        else:
            readings = [client.ensure_no_fault()]
            readings += [client.read_indicator(ind_id) for ind_id in args.item or DEFAULT_INDICATOR_IDS]
    return print_readings_result(args, readings)


def cmd_monitor(args) -> int:
    ids = tuple(args.item) if args.item else (IND_OUTPUT_RPM, IND_OUTPUT_ANGLE, IND_BOARD_TEMP, IND_IQ)
    names = []
    for ind_id in ids:
        spec = indicator_spec(ind_id)
        names.append(f"{spec.name}({spec.unit})" if spec else f"指标 0x{ind_id:02X}")
    period = 1.0 / args.hz
    rows: list[dict] = []
    with open_link(args, Risk.READ) as (client, _):
        if not args.json:
            print(_pad("t(s)", 8) + "  ".join(_pad(name, 20) for name in names))
        started = time.monotonic()
        next_t = started
        try:
            while args.seconds <= 0 or time.monotonic() - started < args.seconds:
                time.sleep(max(0.0, next_t - time.monotonic()))
                next_t += period
                now = time.monotonic()
                row = {"t": round(now - started, 3)}
                for ind_id in ids:
                    row[f"0x{ind_id:02X}"] = client.indicator(ind_id)
                rows.append(row)
                if not args.json:
                    cells = [_pad(f"{row['t']:.3f}", 8)] + [
                        _pad("-" if row[f"0x{i:02X}"] is None else f"{row[f'0x{i:02X}']:.4f}", 20) for i in ids
                    ]
                    print("  ".join(cells).rstrip(), flush=True)
        except KeyboardInterrupt:
            print("\n[监视] 已中断.", file=sys.stderr)
    if args.json:
        print(json.dumps({"ok": True, "ids": [f"0x{i:02X}" for i in ids], "rows": rows}, ensure_ascii=False))
    return EXIT_OK


def cmd_config(args) -> int:
    """config get/set/dump/refresh/reset."""
    action = args.action
    if action == "get":
        conf_type, conf_id = resolve_config_item(args.item, args.type)
        with open_link(args, Risk.READ) as (client, _):
            readings = [client.read_config(conf_type, conf_id)]
        return print_readings_result(args, readings)

    if action == "dump":
        with open_link(args, Risk.READ) as (client, _):
            readings = [
                client.read_config(spec.conf_type, spec.conf_id)
                for spec in CONFIG_SPECS
                if args.type is None or spec.conf_type == args.type
            ]
        return print_readings_result(args, readings)

    if action == "set":
        conf_type, conf_id = resolve_config_item(args.item, args.type)
        value = _parse_config_value(args.value, conf_type)
        spec = config_spec(conf_type, conf_id)
        what = f"配置项 {spec.key + ' ' + spec.name if spec else f'0x{conf_type:02X}/0x{conf_id:02X}'}"
        risk = config_item_risk(conf_type, conf_id)
        permission = _arm(args, risk, f"修改{what}", confirm_phrase_for_config(conf_type, conf_id))
        with open_link(args, permission) as (client, _):
            ack = client.write_config(conf_type, conf_id, value)
            after, note = _readback_after_write(client, ack, conf_type, conf_id, value)
        return _print_write_result(args, ack, after, what, note=note)

    if action == "refresh":
        with open_link(args, _arm(args, Risk.WRITE, "刷新配置")) as (client, _):
            ack = client.refresh_config()
        return _print_write_result(args, ack, None, "刷新配置")

    if action == "reset":
        permission = _arm(args, Risk.DESTRUCTIVE, "重置配置", COMMAND_CONFIRM_PHRASES[frames.CMD_RESET_CONFIG])
        with open_link(args, permission) as (client, _):
            ack = client.reset_config()
        return _print_write_result(args, ack, None, "重置配置")

    raise ConfigError(f"未知 config 动作: {action}")  # pragma: no cover


def _readback_after_write(client: GimClient, ack: Ack, conf_type: int, conf_id: int, value) -> tuple[Reading | None, str]:
    """写入后回读. 改电驱 CAN ID(`0x12`)后先按新 ID 回读; 新 ID 无应答则退回旧 ID, 并提示
    该项可能要 `config refresh` 或重新上电才生效."""
    if not ack.exchange.sent or not ack.ok:
        return (client.read_config(conf_type, conf_id) if ack.exchange.sent else None), ""
    if (conf_type, conf_id) != (CONFIG_INT, 0x12) or int(value) == client.drive_id:
        return client.read_config(conf_type, conf_id), ""
    old_id = client.drive_id
    client.drive_id = int(value)
    try:
        return client.read_config(conf_type, conf_id), ""
    except NoReplyError:
        client.drive_id = old_id
        return (
            client.read_config(conf_type, conf_id),
            f"新 ID 0x{int(value):03X} 暂无应答, 已按旧 ID 0x{old_id:03X} 回读; "
            "该项可能需 `config refresh` 或重新上电后生效, 之后请用 --id 0x"
            f"{int(value):03X} 重连",
        )


def _print_write_result(args, ack: Ack, after: Reading | None, what: str, *, note: str = "") -> int:
    payload = ack_payload(ack)
    if after is not None:
        payload["readback"] = reading_payload(after)
    if note:
        payload["note"] = note
    if args.json:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL
    print(f"  {what}")
    print_ack(ack, show_frames=args.show_frames, verbose=args.verbose)
    if after is not None and after.sent:
        print(f"  回读: {format_value(after)}")
    if note:
        print(f"  注意: {note}")
    if ack.res_code == 0 and ack.exchange.sent and not args.dry_run:
        print("  提示: 部分配置项需 `config refresh`(0x82)或重新上电后生效.")
    return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL


def cmd_param(args) -> int:
    """param get/set/dump."""
    action = args.action
    if action == "get":
        with open_link(args, Risk.READ) as (client, _):
            readings = [client.read_param(args.item)]
        return print_readings_result(args, readings)

    if action == "dump":
        with open_link(args, Risk.READ) as (client, _):
            readings = [client.read_param(spec.para_id) for spec in PARAM_SPECS]
        return print_readings_result(args, readings)

    if action == "set":
        spec = param_spec(args.item)
        what = f"参数项 0x{args.item:02X} {spec.name if spec else ''}".rstrip()
        with open_link(args, _arm(args, Risk.WRITE, f"修改{what}")) as (client, _):
            ack = client.write_param(args.item, args.value)
            after = client.read_param(args.item) if ack.exchange.sent else None
        return _print_write_result(args, ack, after, what)

    raise ConfigError(f"未知 param 动作: {action}")  # pragma: no cover


# --- 子命令: 安全帧与维护 ------------------------------------------------------
def cmd_stop(args) -> int:
    with open_link(args, Risk.READ, gate=False, allow_unknown=True) as (client, _):
        ack = client.stop()
        rpm = None
        if client.protocol == "gim":
            try:
                rpm = client.indicator(IND_OUTPUT_RPM)
            except NoReplyError:
                rpm = None
    if args.json:
        print(json.dumps({**ack_payload(ack), "rpm_after": rpm}, ensure_ascii=False, indent=2))
        return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL
    print(f"  0x92 停止: RES = 0x{ack.res_code:02X}({frames.describe_res(ack.res_code)})")
    if rpm is not None:
        print(f"  停止后输出轴转速: {rpm:.3f} RPM")
    return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL


def cmd_abort(args) -> int:
    with open_link(args, Risk.READ, gate=False, allow_unknown=True) as (client, _):
        ack = client.abort()
    if args.json:
        print(json.dumps(ack_payload(ack), ensure_ascii=False, indent=2))
        return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL
    print(f"  0x97 中止: RES = 0x{ack.res_code:02X}({frames.describe_res(ack.res_code)})")
    print("  说明: 中止只结束当前控制指令, 电驱仍处于使能态; 要退出使能请再发 stop.")
    return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL


def cmd_clear(args) -> int:
    with open_link(args, _arm(args, Risk.WRITE, "消除异常"), gate=False) as (client, _):
        before = client.read_fault()
        ack = client.clear_fault()
        after = client.read_fault()
    if args.json:
        print(json.dumps({**ack_payload(ack), "fault_before": before.value, "fault_after": after.value},
                         ensure_ascii=False, indent=2))
        return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL
    print(f"  清除前异常码: 0x{(before.value or 0):02X}({describe_fault(before.value or 0)})")
    print(f"  0xB3 消除异常: RES = 0x{ack.res_code:02X}({frames.describe_res(ack.res_code)})")
    print(f"  清除后异常码: 0x{(after.value or 0):02X}({describe_fault(after.value or 0)})")
    return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL


def cmd_calibrate(args) -> int:
    what = "校准(电机将自行转动)"
    permission = _arm(args, Risk.DESTRUCTIVE, what, COMMAND_CONFIRM_PHRASES[frames.CMD_CALIBRATE])
    with open_link(args, permission) as (client, _):
        ack = client.calibrate(args.cali_type)
    if args.json:
        print(json.dumps(ack_payload(ack), ensure_ascii=False, indent=2))
    else:
        print(f"  0xB5 校准 CaliType={args.cali_type}: RES = 0x{ack.res_code:02X}({frames.describe_res(ack.res_code)})")
    return EXIT_OK if ack.res_code == 0 else EXIT_PROTOCOL


def cmd_upgrade(args) -> int:
    what = "进入升级模式(电驱不再回复, 需重新上电)"
    permission = _arm(args, Risk.DESTRUCTIVE, what, COMMAND_CONFIRM_PHRASES[frames.CMD_UPGRADE])
    with open_link(args, permission) as (client, _):
        exchange = client.upgrade_mode()
    if args.json:
        print(json.dumps({"ok": exchange.sent, "request": exchange.request_hex}, ensure_ascii=False, indent=2))
    else:
        print(f"  0xC1 已发送: {exchange.request_hex}")
        print("  电驱进入升级模式后不再回复任何帧, 需重新上电才能恢复.")
    return EXIT_OK


def cmd_raw(args) -> int:
    frame = bytes(args.hex)
    risk = classify(frame)  # 未知命令字在这里就被拒绝
    name = COMMAND_INFO.get(frame[0], ("", ""))[0]
    what = f"raw {frames.hexdump(frame)}({name})"
    permission = _arm(args, risk, what, COMMAND_CONFIRM_PHRASES.get(frame[0]))
    gate = frame[0] not in (frames.CMD_FAULT, frames.CMD_CLEAR_FAULT)
    with open_link(args, permission, gate=gate,
                   allow_unknown=frame[0] in SAFETY_COMMANDS) as (client, _):
        exchange = client.upgrade_mode() if frame == frames.encode_upgrade_mode() else client.send_raw(frame)
    payload = {
        "ok": exchange.sent, "risk": RISK_NAMES[risk], "request": exchange.request_hex,
        "reply": exchange.reply_hex, "latency_ms": exchange.latency_ms,
    }
    if args.json:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    else:
        print(f"  已发送 0x{frame[0]:02X}({name}, {RISK_NAMES[risk]}级): {exchange.request_hex}")
        print(f"  应答帧: {exchange.reply_hex or '(无; 该命令不回复或 dry-run)'}")
        if exchange.latency_ms is not None:
            print(f"  往返: {exchange.latency_ms:.2f} ms")
    return EXIT_OK


# --- 子命令: 运动 --------------------------------------------------------------
def _target_rad(args) -> float:
    if args.rad is not None:
        return args.rad
    if args.deg is not None:
        return math.radians(args.deg)
    return args.turns * 2.0 * math.pi


def _build_plan(args, runner: MotionRunner) -> MotionPlan:
    if args.command == "spin":
        return runner.plan_spin(args.rpm, args.seconds)
    if args.command == "torque":
        return runner.plan_torque(args.nm, args.seconds)
    return runner.plan_move(
        _target_rad(args),
        relative=args.command == "jog",
        seconds=args.seconds,
        cruise_rpm=args.rpm if args.rpm is not None else DEFAULT_CRUISE_RPM,
    )


def _print_plan(args, plan: MotionPlan) -> int:
    if args.json:
        print(json.dumps({
            "ok": True, "dry_run": True, "kind": plan.kind, "describe": plan.describe,
            "trip_rpm": round(plan.trip_rpm, 2),
            "frames": [{"label": label, "frame": frames.hexdump(frame)} for label, frame in plan.frame_list()],
        }, ensure_ascii=False, indent=2))
        return EXIT_OK
    print(f"\n[计划] {plan.describe}")
    print(f"  超速跳闸阈值 {plan.trip_rpm:.1f} RPM" if plan.trip_rpm > 0 else "  超速跳闸阈值 运行时按隐含转速解算")
    print("  计划帧(按发送顺序; 停止帧写在 finally, 必发):")
    for label, frame in plan.frame_list():
        print(f"    {_pad(label, 14)} {frames.hexdump(frame)}")
    print("\n  本次不会打开适配器. 实际执行加 --run; 先在模拟器上演练加 --sim --run.")
    return EXIT_OK


def _make_printer(args):
    """把执行器事件打印成实时行. JSON 模式不打印, 保持 stdout 只有 JSON."""
    if args.json:
        return None
    out = sys.stdout
    tty = out.isatty()
    state = {"live": False, "row": -1.0}

    def end_live() -> None:
        if state["live"]:
            print(file=out, flush=True)
            state["live"] = False

    def say(text: str) -> None:
        end_live()
        print(text, file=out, flush=True)

    def printer(kind: str, payload: dict) -> None:
        if kind == "countdown":
            say(f"  倒计时 {payload['seconds']} s(Ctrl-C 取消)...")
        elif kind == "neutralize":
            say(f"  0x94 速度 0 覆盖残留指令: RES = 0x{payload['res']:02X}")
        elif kind == "enable_retry":
            say(f"  0x91 启动 RES = 0x{payload['res']:02X}, {payload['delay_s']:g} s 后重试({payload['attempt']})")
        elif kind == "enable":
            say(f"  0x91 启动: RES = 0x{payload['res']:02X}")
        elif kind == "hold":
            say(f"  0x94 速度 0 保持: RES = 0x{payload['res']:02X}")
        elif kind == "command":
            fb = payload["feedback"]
            if fb.torque_nm is None:
                say(f"  指令应答: RES = 0x{fb.res_code:02X}  反馈 temp={fb.temp_c} C pos={fb.pos_rad:+.4f} rad "
                    f"speed={fb.speed_rad_s:+.3f} rad/s")
            else:
                say(f"  指令应答: RES = 0x{fb.res_code:02X}  反馈 temp={fb.temp_c} C pos={fb.pos_rad:+.4f} rad "
                    f"speed={fb.speed_rad_s:+.3f} rad/s torque={fb.torque_nm:+.4f} N·m")
        elif kind == "sample":
            sample = payload["sample"]
            line = LIVE_FORMAT % (sample.t, sample.rpm or 0.0, sample.angle_rad or 0.0, sample.temp_c or 0.0, sample.iq_a or 0.0)
            if tty:
                print("\r" + line + "   ", end="", file=out, flush=True)
                state["live"] = True
            elif sample.t - state["row"] >= 0.5:
                state["row"] = sample.t
                say(line)
        elif kind == "trip":
            say(f"  !! 跳闸: {payload['reason']}")
        elif kind == "error":
            say(f"  !! 异常: {payload['message']}")
        elif kind == "stop":
            res_text = ", ".join("无应答" if res < 0 else f"0x{res:02X}" for res in payload["stop_res"])
            say(f"  0x92 停止: RES = {res_text}; 复检异常码 0x{(payload['fault_after'] or 0):02X}")

    return printer


def _print_report(args, report: MotionReport) -> int:
    code = EXIT_OK if report.ok else (EXIT_TRIP if report.trips else EXIT_PROTOCOL)
    if args.json:
        print(json.dumps(report.to_dict(), ensure_ascii=False))
        return code
    print(f"\n[结果] {'正常' if report.ok else '需关注'}")
    print(f"  响应码    启动 {_res(report.res_start)} / 速度 0 保持 {_res(report.res_hold)} / 指令 {_res(report.res_command)}")
    stop_text = ", ".join("无应答" if res < 0 else f"0x{res:02X}" for res in report.stop_res) or "-"
    rpm_before = "-" if report.rpm_before_stop is None else f"{report.rpm_before_stop:.2f} RPM"
    print(f"  停止      {stop_text}; 停止前转速 {rpm_before}")
    print(f"  峰值转速  {report.peak_rpm:.2f} RPM(跳闸阈值 {report.trip_rpm:.1f})")
    travel = "-" if report.travel_deg is None else f"{report.travel_deg:+.2f}°({report.travel_rad:+.5f} rad)"
    start = "-" if report.angle_start is None else f"{report.angle_start:+.5f}"
    end = "-" if report.angle_end is None else f"{report.angle_end:+.5f}"
    print(f"  角度行程  {travel}; 起 {start} rad, 止 {end} rad")
    temp = "-" if report.temp_max is None else f"{report.temp_max:.1f} C"
    print(f"  最高温度  {temp}; Iq 峰值 {report.iq_peak:.3f} A")
    print(f"  异常码    运行前 {_res(report.fault_before)}, 运行后 {_res(report.fault_after)}")
    fb = report.feedback
    if fb is not None and report.res_command == 0:
        torque = "不换算" if fb.torque_nm is None else f"{fb.torque_nm:+.4f} N·m"
        print(f"  指令反馈  temp={fb.temp_c} C  pos={fb.pos_rad:+.5f} rad  speed={fb.speed_rad_s:+.4f} rad/s"
              f"(折算 {fb.speed_rpm:+.2f} RPM)  torque={torque}")
    for trip in report.trips:
        print(f"  !! {trip}")
    if report.error:
        print(f"  !! {report.error}")
    if report.executed and not report.stopped_cleanly:
        print("  !! 停止帧未被电驱确认: 请现场确认轴已停止, 必要时切断动力电源.")
    return code


def _res(value: int | None) -> str:
    return "-" if value is None else f"0x{value:02X}"


def cmd_motion(args) -> int:
    permission = _arm(args, Risk.MOTION, f"{args.command}(会让电机转动)")
    with open_link(args, permission) as (client, _):
        runner = MotionRunner(client, hz=args.hz, countdown_s=args.countdown)
        plan = _build_plan(args, runner)
        if args.dry_run:
            return _print_plan(args, plan)
        info = sys.stderr if args.json else sys.stdout
        print(f"\n[运动] {plan.describe}", file=info)
        trip_text = f"{plan.trip_rpm:.1f} RPM" if plan.trip_rpm > 0 else "运行时按隐含转速解算"
        print(
            f"  限值: 转速 ≤ {runner.limits.max_rpm:g} RPM, 力矩 ≤ {runner.limits.max_torque_nm:g} N·m, "
            f"时长 ≤ {runner.limits.max_duration_s:g} s, 温度 < {runner.limits.max_temp_c:g} C; "
            f"跳闸阈值 {trip_text}",
            file=info, flush=True,
        )
        runner.on_event = _make_printer(args)
        report = runner.run(plan)
    return _print_report(args, report)


# --- 参数结构 ----------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--json", action="store_true", default=argparse.SUPPRESS, help="以 JSON 输出(元信息走 stderr)")
    common.add_argument("--show-frames", action="store_true", default=argparse.SUPPRESS, help="显示原始请求/应答帧")
    common.add_argument("-v", "--verbose", action="store_true", default=argparse.SUPPRESS, help="显示耗时等细节")

    def option_group(*, hidden: bool) -> argparse.ArgumentParser:
        """连接, 模式与解锁选项. `hidden=True` 时挂在主解析器上但不出现在 `--help`,
        让顶层帮助只列子命令; 具体选项在 `<子命令> --help` 的分组里看."""
        h = argparse.SUPPRESS if hidden else None
        group = argparse.ArgumentParser(add_help=False)

        def section(title: str, *specs: tuple) -> None:
            if hidden:
                sec = group
            else:
                sec = group.add_argument_group(title)
            for args, kw, text in specs:
                kw = dict(kw)
                kw["help"] = h or text
                kw.setdefault("default", argparse.SUPPRESS)
                sec.add_argument(*args, **kw)

        section(
            "连接",
            (("--id",), {"dest": "drive_id", "type": _int_auto}, "电驱 CAN ID(出厂默认 1; ID 未知时用 discover)"),
            (("--host-id",), {"dest": "host_id", "type": _int_auto}, "应答仲裁 ID; 默认从配置项 0x13 自动读取"),
            (("--bitrate",), {"type": _bitrate}, "波特率 500k / 1M / 500000(默认 500k)"),
            (("--channel",), {}, "适配器通道(默认 PCAN_USBBUS1)"),
            (("--interface",), {}, "python-can 后端(默认 pcan)"),
            (("--timeout",), {"type": float}, "单次应答超时秒数(默认 0.25)"),
            (("--retries",), {"type": int}, "重试次数(默认 2)"),
        )
        section(
            "模式",
            (("--dry-run",), {"action": "store_true"}, "只打印计划帧, 不打开总线, 不发送任何帧"),
            (("--sim",), {"action": "store_true"}, "用内置模拟电驱代替硬件"),
        )
        section(
            "解锁(只是防误操作开关, 不代替授权)",
            (("--run",), {"action": "store_true"}, "解锁运动级: 启动/速度/位置/力矩"),
            (("-y", "--yes"), {"action": "store_true"}, "解锁写入级; 与 --confirm 一起解锁破坏性级"),
            (("--confirm",), {"metavar": "口令"}, "破坏性操作的确认口令(RESET / CALIBRATE / UPGRADE / RELINK / ZERO)"),
        )
        section(
            "运动参数",
            (("--countdown",), {"type": float, "metavar": "秒"}, "使能前倒计时(默认 3, 0 为跳过)"),
            (("--hz",), {"type": float}, "监视/监视频率(默认 20)"),
            (("--max-rpm",), {"type": float}, "转速上限(硬上限 500)"),
            (("--max-torque",), {"type": float}, "力矩上限 N·m(硬上限 2)"),
            (("--max-seconds",), {"type": float}, "单次指令时长上限(硬上限 120)"),
            (("--max-move",), {"type": float}, "单次位置步长上限 rad(硬上限 100 pi)"),
            (("--max-temp",), {"type": float}, "温度跳闸点 C(硬上限 70)"),
        )
        return group

    options = option_group(hidden=False)
    link_parents = [common, options]

    parser = argparse.ArgumentParser(
        prog="devkit.py",
        description="SteadyWin GIM4310 电驱通信与控制工具(GIM 协议 rev2.2). 只读默认发送; 运动需 --run; 写入需 --yes; 破坏性需 --yes --confirm <口令>.",
        epilog=(
            "示例: \n"
            "  python devkit.py status                        # 只读体检(出厂默认 ID 1 / 500k / PCAN_USBBUS1)\n"
            "  python devkit.py monitor --hz 10               # 实时看转速/角度/温度, Ctrl-C 结束\n"
            "  python devkit.py config get gear               # 别名读配置项(0x11 减速比)\n"
            "  python devkit.py spin --rpm 30 --seconds 2 --run\n"
            "  python devkit.py jog --deg 15 --run            # 相对当前位置转 15 度\n"
            "  python devkit.py move --rad 1.5 --run          # 到绝对位置 1.5 rad(多圈)\n"
            "  python devkit.py torque --nm 0.05 --seconds 0.2 --run\n"
            "  python devkit.py stop                          # 任何时候都能发\n"
            "  python devkit.py clear --yes                   # 消除异常\n"
            "  python devkit.py config set 0x02 3000 --yes    # 改配置项\n"
            "  python devkit.py config reset --yes --confirm RESET\n"
            "  python devkit.py spin --rpm 30 --sim --run --countdown 0   # 不接硬件, 在模拟器上演练\n"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        parents=[common, option_group(hidden=True)],
    )
    parser.set_defaults(
        drive_id=DEFAULT_DRIVE_ID, host_id=None, bitrate=DEFAULT_BITRATE, channel=DEFAULT_CHANNEL,
        interface=DEFAULT_INTERFACE, timeout=DEFAULT_TIMEOUT_S, retries=DEFAULT_RETRIES,
        dry_run=False, sim=False, run=False, yes=False, confirm=None, countdown=3.0, hz=20.0,
        max_rpm=None, max_torque=None, max_seconds=None, max_move=None, max_temp=None,
        json=False, show_frames=False, verbose=False,
    )
    sub = parser.add_subparsers(dest="command", required=True)

    def add(name: str, func, help_text: str, *, parents=link_parents):
        p = sub.add_parser(name, parents=parents, help=help_text, description=help_text)
        p.set_defaults(func=func)
        return p

    add("ports", cmd_ports, "枚举可用 CAN 后端(不发帧)", parents=[common])
    p_list = add("list", cmd_list, "列出配置项/参数项/指标项/异常码/命令字", parents=[common])
    p_list.add_argument("what", choices=["config", "param", "indicator", "fault", "commands"])
    add("safety", cmd_safety, "显示风险分级, 解锁开关, 硬上限与确认口令", parents=[common])

    p_disc = add("discover", cmd_discover, "按 ID 段发零力矩探针帧, 定位电驱 CAN ID(设备发现)")
    p_disc.add_argument("--range", dest="id_range", default="1-127,128-1023",
                        help="ID 段, 如 1-100 / 0x01-0x64 / 1,3,5. 默认两段: 1-127 加 128-1023")
    p_disc.add_argument("--probe-ms", dest="probe_ms", type=float, default=4.0, help="每个 ID 等待应答的毫秒数")
    p_disc.add_argument("--max-hits", dest="max_hits", type=int, default=1, help="命中几个即停")
    p_disc.add_argument("--no-identify", dest="identify", action="store_false", help="命中后不回读关键配置项")

    p_dec = add("decode", cmd_decode, "离线解码一帧应答/反馈", parents=[common])
    p_dec.add_argument("--hex", type=_hex_bytes, required=True, help="8 字节十六进制帧")
    p_dec.add_argument("--kind", choices=["reply", "feedback"], default="reply")
    p_dec.add_argument("--cmd", type=_int_auto, default=None, help="命令字(默认取帧首字节)")
    p_dec.add_argument("--kt", type=float, default=None, help="转矩常数 N·m/A(力矩换算)")
    p_dec.add_argument("--gear", type=float, default=None, help="减速比(力矩换算)")

    p_plan = add("plan", cmd_plan, "离线编码控制帧(只打印, 不发送)", parents=[common])
    plan_sub = p_plan.add_subparsers(dest="plan_kind", required=True)
    for name, nm_arg, unit_arg, kind_help in (
        ("torque", "--nm", "--duration", "力矩控制帧(0x93)"),
        ("speed", "--rpm", "--duration", "速度控制帧(0x94)"),
        ("position", "--rad", "--duration", "位置控制帧(0x95)"),
    ):
        sp = plan_sub.add_parser(name, parents=[common], help=kind_help)
        sp.add_argument(nm_arg, type=float, required=True)
        sp.add_argument(unit_arg, type=int, required=True, help="24 位时长, ms")
        sp.set_defaults(func=cmd_plan)
    for name, kind_help in (("start", "启动帧(0x91)"), ("stop", "停止帧(0x92)"), ("abort", "中止帧(0x97)"),
                            ("clear", "消除异常帧(0xB3)"), ("upgrade", "升级模式帧(0xC1)")):
        sp = plan_sub.add_parser(name, parents=[common], help=kind_help)
        sp.set_defaults(func=cmd_plan)
    p_cali = plan_sub.add_parser("calibrate", parents=[common], help="校准帧(0xB5)")
    p_cali.add_argument("--cali-type", dest="cali_type", type=_int_auto, default=0, choices=(0, 1))
    p_cali.set_defaults(func=cmd_plan)

    # 只读
    p_status = add("status", cmd_status, "按联机顺序做一次只读体检(异常 -> 版本 -> 配置 -> 指标)")
    p_status.add_argument("--full", action="store_true", help="含全部配置项与参数项")
    add("version", cmd_read, "获取版本(B1)")
    add("fault", cmd_read, "获取异常(B2); 异常态下仍可用")
    p_ind = add("indicator", cmd_read, "获取指标项(B4), 默认 0x00/0x01/0x02/0x13/0x14")
    p_ind.add_argument("item", nargs="*", type=_int_auto, help="指标项 ID, 如 0x13 0x14")
    p_mon = add("monitor", cmd_monitor, "按频率连续读指标, 实时打印; Ctrl-C 结束")
    p_mon.add_argument("item", nargs="*", type=_int_auto, help="指标项 ID(默认 0x14 0x13 0x01 0x09)")
    p_mon.add_argument("--seconds", type=float, default=0.0, help="持续秒数, 0 为直到 Ctrl-C")

    # 配置项
    p_cfg = sub.add_parser("config", help="配置项: get / set / dump / refresh / reset", description="配置项(0x83/0x84/0x82/0x81)")
    cfg_sub = p_cfg.add_subparsers(dest="action", required=True)
    p = cfg_sub.add_parser("get", parents=link_parents, help="读配置项(0x84)")
    p.add_argument("item", help="编号 0x11 / 17 / 1/0x03, 或别名 gear, kt, protocol ...")
    p.add_argument("--type", type=_int_auto, default=None, choices=(0, 1), help="0=int32, 1=float32")
    p.set_defaults(func=cmd_config)
    p = cfg_sub.add_parser("set", parents=link_parents, help="写配置项(0x83), 需 --yes; ID/波特率/协议/零点另需口令")
    p.add_argument("item")
    p.add_argument("value")
    p.add_argument("--type", type=_int_auto, default=None, choices=(0, 1), help="0=int32, 1=float32")
    p.set_defaults(func=cmd_config)
    p = cfg_sub.add_parser("dump", parents=link_parents, help="读全部配置项")
    p.add_argument("--type", type=_int_auto, default=None, choices=(0, 1), help="只读某一段")
    p.set_defaults(func=cmd_config)
    p = cfg_sub.add_parser("refresh", parents=link_parents, help="刷新配置使生效(0x82), 需 --yes")
    p.set_defaults(func=cmd_config)
    p = cfg_sub.add_parser("reset", parents=link_parents, help="重置全部配置项(0x81), 需 --yes --confirm RESET")
    p.set_defaults(func=cmd_config)

    # 参数项
    p_par = sub.add_parser("param", help="参数项: get / set / dump", description="参数项(0xA1/0xA2): 控制环增益")
    par_sub = p_par.add_subparsers(dest="action", required=True)
    p = par_sub.add_parser("get", parents=link_parents, help="读参数项(0xA2)")
    p.add_argument("item", type=_int_auto)
    p.set_defaults(func=cmd_param)
    p = par_sub.add_parser("set", parents=link_parents, help="写参数项(0xA1), 需 --yes")
    p.add_argument("item", type=_int_auto)
    p.add_argument("value", type=_int_auto)
    p.set_defaults(func=cmd_param)
    p = par_sub.add_parser("dump", parents=link_parents, help="读全部参数项")
    p.set_defaults(func=cmd_param)

    # 安全帧与维护
    add("stop", cmd_stop, "停止电机(0x92), 任何时候都能发; 唯一能停车的帧")
    add("abort", cmd_abort, "中止当前控制指令(0x97), 保持使能; 实机测得不能停车, 停车请用 stop")
    add("clear", cmd_clear, "消除异常(0xB3), 需 --yes; 先定位根因")
    p_cali = add("calibrate", cmd_calibrate, "校准(0xB5), 电机自行转动, 需 --yes --confirm CALIBRATE")
    p_cali.add_argument("--cali-type", dest="cali_type", type=_int_auto, default=0, choices=(0, 1))
    add("upgrade", cmd_upgrade, "进入升级模式(0xC1), 需重新上电, 需 --yes --confirm UPGRADE")
    p_raw = add("raw", cmd_raw, "发送任意 8 字节帧, 按命令字的风险等级要求解锁")
    p_raw.add_argument("--hex", type=_hex_bytes, required=True, help="8 字节十六进制帧")

    # 运动
    p_spin = add("spin", cmd_motion, "速度模式运行(0x94), 需 --run")
    p_spin.add_argument("--rpm", type=float, required=True, help="目标输出轴转速, 负值为反转")
    p_spin.add_argument("--seconds", type=float, required=True, help="持续秒数")
    p_move = add("move", cmd_motion, "到绝对位置(0x95), 需 --run")
    _add_target_args(p_move)
    p_jog = add("jog", cmd_motion, "相对当前位置转动(0x95), 需 --run")
    _add_target_args(p_jog)
    p_torque = add("torque", cmd_motion, "力矩脉冲(0x93), 需 --run; 空载时轴会持续加速")
    p_torque.add_argument("--nm", type=float, required=True, help="目标力矩 N·m")
    p_torque.add_argument("--seconds", type=float, default=0.2, help="持续秒数(默认 0.2)")

    return parser


def _add_target_args(parser: argparse.ArgumentParser) -> None:
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--rad", type=float, help="目标位置/增量, rad")
    group.add_argument("--deg", type=float, help="目标位置/增量, 度")
    group.add_argument("--turns", type=float, help="目标位置/增量, 圈")
    parser.add_argument("--seconds", type=float, default=None, help="运动时长; 不给则按巡航转速推算")
    parser.add_argument("--rpm", type=float, default=None, help=f"巡航转速(默认 {DEFAULT_CRUISE_RPM:g} RPM)")


# --- 入口 --------------------------------------------------------------------
def main(argv: list[str] | None = None) -> int:
    _utf8_stdio()
    parser = build_parser()
    args = parser.parse_args(argv)
    args.json = getattr(args, "json", False)
    args.show_frames = getattr(args, "show_frames", False)
    args.verbose = getattr(args, "verbose", False)

    try:
        return int(args.func(args))
    except SafetyViolation as exc:
        _report("安全拒绝", str(exc), args, EXIT_SAFETY)
        return EXIT_SAFETY
    except LinkStateError as exc:
        _report("链路状态", str(exc), args, EXIT_PROTOCOL)
        return EXIT_PROTOCOL
    except FaultActiveError as exc:
        _report("电驱异常", str(exc), args, EXIT_PROTOCOL)
        return EXIT_PROTOCOL
    except ResponseError as exc:
        _report("应答失败", str(exc), args, EXIT_PROTOCOL)
        return EXIT_PROTOCOL
    except NoReplyError as exc:
        _report(
            "无应答",
            f"{exc}\n提示: GIM 为严格请求-应答协议, 无应答通常意味着 ID/波特率不符或电驱未上电; "
            "本工具不会改用其它 ID 重试. 电驱处于异常态时也不应答, 可用 `fault` 读取异常码.",
            args,
            EXIT_PROTOCOL,
        )
        return EXIT_PROTOCOL
    except TransportError as exc:
        _report("传输层失败", str(exc), args, EXIT_TRANSPORT)
        return EXIT_TRANSPORT
    except ProtocolError as exc:
        _report("协议错误", str(exc), args, EXIT_PROTOCOL)
        return EXIT_PROTOCOL
    except ConfigError as exc:
        _report("参数错误", str(exc), args, EXIT_USAGE)
        return EXIT_USAGE
    except DevkitError as exc:
        _report("错误", str(exc), args, EXIT_USAGE)
        return EXIT_USAGE
    except KeyboardInterrupt:
        _report("已中断", "若电机仍在使能, 立即执行 `python devkit.py stop`.", args, EXIT_INTERRUPTED)
        return EXIT_INTERRUPTED


def _report(title: str, message: str, args, code: int) -> None:
    if getattr(args, "json", False):
        print(json.dumps({"ok": False, "error": {"title": title, "message": message, "exit_code": code}},
                         ensure_ascii=False, indent=2))
    else:
        print(f"\n[{title}] {message}", file=sys.stderr)


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
