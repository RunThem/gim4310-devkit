"""命令行界面.

常用命令零参数可用: 连接参数默认取本机实测值(`defaults.py`). 所有命令直接发送,
没有授权开关, 没有模拟器, 也没有 dry-run.

运动类命令(spin/move/jog/torque)走 `motion.MotionRunner`: 启动前速度 0 覆盖残留指令,
`finally` 里无条件停止. 速度与力矩模式默认带缓启动/缓停止
(`--ramp`/`--accel-rpm-s`/`--decel-rpm-s` 调整), 避免自由放置的电机在起停时抽搐.
`raw` 直接发送任意 8 字节帧.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from contextlib import contextmanager

from . import frames
from .client import Ack, Exchange, GimClient, Reading
from .defaults import (
    DEFAULT_BITRATE,
    DEFAULT_CHANNEL,
    DEFAULT_DRIVE_ID,
    DEFAULT_INTERFACE,
    DEFAULT_RETRIES,
    DEFAULT_TIMEOUT_S,
)
from .errors import (
    ConfigError,
    DevkitError,
    NoReplyError,
    ProtocolError,
    ResponseError,
    TransportError,
)
from .models import (
    CONFIG_FLOAT,
    CONFIG_INT,
    CONFIG_SPECS,
    DEFAULT_INDICATOR_IDS,
    IND_OUTPUT_RPM,
    PARAM_SPECS,
    config_spec,
    param_spec,
)
from .motion import (
    DEFAULT_ACCEL_RPM_S,
    DEFAULT_CRUISE_RPM,
    DEFAULT_DECEL_RPM_S,
    DEFAULT_FLOAT_DECAY_RPM_S,
    DEFAULT_FLOAT_HZ,
    DEFAULT_HOLD_DECAY_RPM_S,
    DEFAULT_HOLD_HZ,
    DEFAULT_HOLD_PAUSE_IQ_A,
    DEFAULT_RAMP_S,
    MotionPlan,
    MotionReport,
    MotionRunner,
)
from .transport import CanTransport

EXIT_OK = 0
EXIT_PROTOCOL = 1
EXIT_USAGE = 2
EXIT_TRANSPORT = 3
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


def resolve_config_item(text: str, conf_type: int | None = None) -> tuple[int, int]:
    """把 `0x11` / `17` / `1/0x03` / `kt` 解析成 (ConfType, ConfID)."""
    raw = str(text).strip().lower()
    if raw in CONFIG_ALIASES:
        return CONFIG_ALIASES[raw]
    if "/" in raw:
        type_text, id_text = raw.split("/", 1)
        return _int_auto(type_text), _int_auto(id_text)
    conf_id = _int_auto(raw)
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
        "request": reading.exchange.request_hex,
        "reply": reading.exchange.reply_hex,
        "latency_ms": None
        if reading.exchange.latency_ms is None
        else round(reading.exchange.latency_ms, 2),
    }


def ack_payload(ack: Ack) -> dict:
    return {
        "ok": ack.ok,
        "command": f"0x{ack.command:02X}",
        "res": f"0x{ack.res_code:02X}",
        "res_text": frames.describe_res(ack.res_code),
        "request": ack.exchange.request_hex,
        "reply": ack.exchange.reply_hex,
    }


def print_ack(ack: Ack, *, show_frames: bool, verbose: bool) -> None:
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

        print(f"  · {reading.name} = {format_value(reading)}")
        if reading.note:
            print(f"      说明: {reading.note}")
        if show_frames or verbose:
            print(f"      请求帧: {reading.exchange.request_hex}")
            print(f"      应答帧: {reading.exchange.reply_hex}")
            if reading.exchange.latency_ms is not None:
                print(f"      往返: {reading.exchange.latency_ms:.2f} ms")


def summarize(readings: list[Reading]) -> tuple[int, int]:
    total = len(readings)
    failed = sum(1 for r in readings if not r.ok)
    return total, failed


def print_readings_result(args, readings: list[Reading]) -> int:
    if args.json:
        print(json.dumps(
            {"ok": all(r.ok for r in readings), "readings": [reading_payload(r) for r in readings]},
            ensure_ascii=False, indent=2,
        ))
    else:
        print_readings(readings, show_frames=args.show_frames, verbose=args.verbose)
        total, failed = summarize(readings)
        sent = sum(1 for r in readings if not r.key.startswith("derived."))
        derived = total - sent
        extra = f"(含推算 {derived} 项)" if derived else ""
        print(f"\n共 {total} 项{extra}: 已发送 {sent}, 失败 {failed}")
    return EXIT_OK if all(r.ok for r in readings) else EXIT_PROTOCOL


# --- 链路 --------------------------------------------------------------------
def build_client(args) -> GimClient:
    transport = CanTransport(args.channel, args.bitrate, args.interface).open()
    return GimClient(transport, args.drive_id, timeout_s=args.timeout, retries=args.retries)


def describe_link(args) -> str:
    return (
        f"[链路] CAN {args.channel}/{args.interface}  "
        f"ID=0x{args.drive_id:03X}  {args.bitrate / 1e6:g} Mbps"
    )


@contextmanager
def open_link(args):
    """打开总线 -> 执行 -> 关闭. 退出时无论如何都关闭总线."""
    client = build_client(args)
    print(describe_link(args), file=sys.stderr if args.json else sys.stdout)
    try:
        yield client
    finally:
        client.close()


# --- 子命令: 只读 --------------------------------------------------------------
def _torque_limit_reading(readings: list[Reading]) -> Reading | None:
    """由 `0x01` 额定电流, `01/0x03` 转矩常数与 `0x11` 减速比推出力矩指令上限.

    电驱按 `I = T / (Kt × GR)` 折算, 所需电流超过 `0x01` 的指令被静默拒绝: 电驱完全
    不动, `RES` 仍是 `0x00`, 见 docs/05 §1.
    """
    values = {r.key: r.value for r in readings if r.ok}
    rated_a = values.get("config.00.01")
    kt = values.get("config.01.03")
    ratio = values.get("config.00.11")
    numbers = (rated_a, kt, ratio)
    if not all(isinstance(v, (int, float)) for v in numbers) or float(kt) <= 0 or float(ratio) <= 0:
        return None
    return Reading(
        key="derived.torque_limit_nm",
        name="力矩指令上限",
        value=round(float(rated_a) * float(kt) * float(ratio), 3),
        unit="N·m",
        exchange=Exchange("derived", b""),
        note="0x01 × Kt × 0x11; 超过会被静默拒绝",
    )


def _output_limit_reading(readings: list[Reading]) -> Reading | None:
    """由 `0x02` 最大转速与 `0x11` 减速比推出输出轴转速上限.

    `0x02` 是电机侧 RPM 限幅, 输出上限 = `0x02` / `0x11`; 超过它的 `0x94` 命令会被
    电驱拒绝并置 `0x04`, 见 docs/05 §1 第 31 条.
    """
    values = {r.key: r.value for r in readings if r.ok}
    max_rpm, ratio = values.get("config.00.02"), values.get("config.00.11")
    if not isinstance(max_rpm, (int, float)) or not isinstance(ratio, (int, float)) or ratio <= 0:
        return None
    return Reading(
        key="derived.output_limit_rpm",
        name="输出轴转速上限",
        value=round(float(max_rpm) / float(ratio), 3),
        unit="RPM",
        exchange=Exchange("derived", b""),
        note="0x02 电机侧限幅 / 0x11; 超过的命令被拒并置 0x04",
    )


def cmd_status(args) -> int:
    with open_link(args) as client:
        readings = client.snapshot(full=args.full)
    for derive, anchor in (
        (_output_limit_reading, "config.00.11"),
        (_torque_limit_reading, "config.01.03"),
    ):
        extra = derive(readings)
        if extra is None:
            continue
        keys = [r.key for r in readings]
        at = keys.index(anchor) + 1 if anchor in keys else len(readings)
        readings = readings[:at] + [extra] + readings[at:]
    return print_readings_result(args, readings)


def cmd_read(args) -> int:
    """version / fault / indicator 共用."""
    with open_link(args) as client:
        if args.command == "fault":
            readings = [client.read_fault()]
        elif args.command == "version":
            readings = [client.read_version()]
        else:
            readings = [client.read_indicator(ind_id) for ind_id in args.item or DEFAULT_INDICATOR_IDS]
    return print_readings_result(args, readings)


# --- 子命令: 配置项与参数项 ----------------------------------------------------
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


def _print_write_result(args, ack: Ack, after: Reading | None, what: str, *, note: str = "") -> int:
    payload = ack_payload(ack)
    if after is not None:
        payload["readback"] = reading_payload(after)
    if note:
        payload["note"] = note
    if args.json:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return EXIT_OK if ack.ok else EXIT_PROTOCOL
    print(f"  {what}")
    print_ack(ack, show_frames=args.show_frames, verbose=args.verbose)
    if after is not None:
        print(f"  回读: {format_value(after)}")
    if note:
        print(f"  注意: {note}")
    if ack.ok:
        print("  提示: 部分配置项需 `config refresh`(0x82)或重新上电后生效.")
    return EXIT_OK if ack.ok else EXIT_PROTOCOL


def cmd_config(args) -> int:
    """config get/set/dump/refresh/reset."""
    action = args.action
    if action == "get":
        conf_type, conf_id = resolve_config_item(args.item, args.type)
        with open_link(args) as client:
            readings = [client.read_config(conf_type, conf_id)]
        return print_readings_result(args, readings)

    if action == "dump":
        with open_link(args) as client:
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
        what = f"配置项 {spec.name if spec else f'0x{conf_type:02X}/0x{conf_id:02X}'}"
        with open_link(args) as client:
            ack = client.write_config(conf_type, conf_id, value)
            after, note = _readback_after_write(client, ack, conf_type, conf_id, value)
        return _print_write_result(args, ack, after, what, note=note)

    if action == "refresh":
        with open_link(args) as client:
            ack = client.refresh_config()
        return _print_write_result(args, ack, None, "刷新配置")

    if action == "reset":
        with open_link(args) as client:
            ack = client.reset_config()
        return _print_write_result(args, ack, None, "重置配置")

    raise ConfigError(f"未知 config 动作: {action}")  # pragma: no cover


def cmd_param(args) -> int:
    """param get/set/dump."""
    action = args.action
    if action == "get":
        with open_link(args) as client:
            readings = [client.read_param(args.item)]
        return print_readings_result(args, readings)

    if action == "dump":
        with open_link(args) as client:
            readings = [client.read_param(spec.para_id) for spec in PARAM_SPECS]
        return print_readings_result(args, readings)

    if action == "set":
        spec = param_spec(args.item)
        what = f"参数项 0x{args.item:02X} {spec.name if spec else ''}".rstrip()
        with open_link(args) as client:
            ack = client.write_param(args.item, args.value)
            after = client.read_param(args.item) if ack.ok else None
        return _print_write_result(args, ack, after, what)

    raise ConfigError(f"未知 param 动作: {action}")  # pragma: no cover


# --- 子命令: 安全帧与 raw -----------------------------------------------------
def cmd_stop(args) -> int:
    with open_link(args) as client:
        ack = client.stop()
        rpm = client.indicator(IND_OUTPUT_RPM)
    if args.json:
        print(json.dumps({**ack_payload(ack), "rpm_after": rpm}, ensure_ascii=False, indent=2))
        return EXIT_OK if ack.ok else EXIT_PROTOCOL
    print(f"  0x92 停止: RES = 0x{ack.res_code:02X}({frames.describe_res(ack.res_code)})")
    if rpm is not None:
        print(f"  停止后输出轴转速: {rpm:.3f} RPM")
    return EXIT_OK if ack.ok else EXIT_PROTOCOL


def cmd_raw(args) -> int:
    frame = bytes(args.hex)
    if len(frame) != frames.FRAME_LEN:
        raise ConfigError(f"帧必须为 8 字节, 实际 {len(frame)} 字节")
    with open_link(args) as client:
        exchange = client.send_raw(frame)
    payload = {
        "ok": exchange.reply is not None,
        "request": exchange.request_hex,
        "reply": exchange.reply_hex,
        "latency_ms": exchange.latency_ms,
    }
    if args.json:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    else:
        print(f"  已发送 0x{frame[0]:02X}: {exchange.request_hex}")
        print(f"  应答帧: {exchange.reply_hex or '(无)'}")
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
    if args.command == "hold":
        return runner.plan_hold(
            decay_rpm_s=args.decay, seconds=args.seconds,
            ramp_s=args.ramp, decel_rpm_s=args.decel, max_rpm=args.max_rpm,
            pause_iq_a=args.pause_iq,
        )
    if args.command == "float":
        return runner.plan_float(
            decay_rpm_s=args.decay, seconds=args.seconds,
            ramp_s=args.ramp, decel_rpm_s=args.decel, max_rpm=args.max_rpm,
        )
    if args.command == "spin":
        return runner.plan_spin(
            args.rpm, args.seconds, ramp_s=args.ramp, accel_rpm_s=args.accel, decel_rpm_s=args.decel
        )
    if args.command == "torque":
        return runner.plan_torque(args.nm, args.seconds, ramp_s=args.ramp, decel_rpm_s=args.decel)
    return runner.plan_move(
        _target_rad(args),
        relative=args.command == "jog",
        seconds=args.seconds,
        cruise_rpm=args.rpm if args.rpm is not None else DEFAULT_CRUISE_RPM,
    )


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
        if kind == "neutralize":
            what = "0x93 力矩 0" if payload.get("mode") == "torque" else "0x94 速度 0"
            say(f"  {what} 覆盖残留指令: RES = 0x{payload['res']:02X}")
        elif kind == "enable_retry":
            say(f"  0x91 启动 RES = 0x{payload['res']:02X}, {payload['delay_s']:g} s 后重试({payload['attempt']})")
        elif kind == "enable":
            say(f"  0x91 启动: RES = 0x{payload['res']:02X}")
        elif kind == "hold":
            what = "0x93 力矩 0" if payload.get("mode") == "torque" else "0x94 速度 0"
            say(f"  {what} 保持: RES = 0x{payload['res']:02X}")
        elif kind == "command":
            fb = payload["feedback"]
            if fb.torque_nm is None:
                say(f"  指令应答: RES = 0x{fb.res_code:02X}  反馈 temp={fb.temp_c} C pos={fb.pos_rad:+.4f} rad "
                    f"speed={fb.speed_rad_s:+.3f} rad/s")
            else:
                say(f"  指令应答: RES = 0x{fb.res_code:02X}  反馈 temp={fb.temp_c} C pos={fb.pos_rad:+.4f} rad "
                    f"speed={fb.speed_rad_s:+.3f} rad/s torque={fb.torque_nm:+.4f} N·m")
        elif kind == "hold_mode":
            limit = payload.get("max_rpm")
            limit_text = "" if limit is None else f", 速度上限 {limit:.1f} RPM"
            decay = payload["decay_rpm_s"]
            decay_text = f"缓降 {decay:g} RPM/s" if decay > 0 else "纯速度保持"
            pause_iq = payload.get("pause_iq_a")
            pause_text = "" if not pause_iq else f", 对抗判定 {pause_iq:g} A"
            say(f"  稳速抗扰模式: 速度跟随 + {decay_text}{limit_text}{pause_text}; "
                "手拨时对抗外力, Ctrl-C 退出")
        elif kind == "float_mode":
            limit = payload.get("max_rpm")
            limit_text = "" if limit is None else f", 速度上限 {limit:.1f} RPM"
            say(f"  零重力漂浮模式: 待机 0x93 力矩 0, 检测到拨动后继续无力矩跟随; "
                f"松手后按 {payload['decay_rpm_s']:g} RPM/s 主动缓降{limit_text}, Ctrl-C 退出")
        elif kind == "float_state":
            mode_state = payload["state"]
            text = {
                "driven": "检测到拨动, 无力矩跟随",
                "decay": "检测到外力消失, 开始主动缓降",
                "free": "检测到手介入, 退回无力矩跟随",
                "idle": "停到低速, 回到无力矩待机",
            }.get(mode_state, mode_state)
            say(f"  零重力: {text} (rpm={payload['rpm']:+.2f})")
        elif kind == "interrupt":
            say("  收到中断, 按实际转速缓停后发 0x92")
        elif kind == "ramp":
            phase = payload["phase"]
            if phase == "ramp_up":
                say(f"  缓启动 {payload['seconds']:g} s: 0 -> {payload['target']:g}")
        elif kind == "decel":
            if payload["mode"] == "speed":
                say(f"  缓停止 {payload['seconds']:.2f} s: {payload['from_value']:+.1f} RPM -> 0 "
                    f"({payload['rate']:g} RPM/s)")
            else:
                say(f"  缓释放 {payload['seconds']:.2f} s: {payload['from_value']:g} -> 0 N·m(轴未转)")
        elif kind == "settle":
            fb = payload["feedback"]
            what = "0x93 力矩" if fb.command == frames.CMD_TORQUE else "0x94 速度"
            say(f"  {what} 回零: RES = 0x{fb.res_code:02X}")
        elif kind == "ease_down_aborted":
            say("  缓停止被二次中断, 直接发停止帧")
        elif kind == "sample":
            sample = payload["sample"]
            line = LIVE_FORMAT % (sample.t, sample.rpm or 0.0, sample.angle_rad or 0.0,
                                  sample.temp_c or 0.0, sample.iq_a or 0.0)
            if tty:
                print("\r" + line + "   ", end="", file=out, flush=True)
                state["live"] = True
            elif sample.t - state["row"] >= 0.5:
                state["row"] = sample.t
                say(line)
        elif kind == "error":
            say(f"  !! 异常: {payload['message']}")
        elif kind == "stop":
            res_text = ", ".join("无应答" if res < 0 else f"0x{res:02X}" for res in payload["stop_res"])
            fault = payload["fault_after"]
            fault_text = "未知" if fault is None else f"0x{fault:02X}"
            say(f"  0x92 停止: RES = {res_text}; 复检异常码 {fault_text}")

    return printer


def _print_report(args, report: MotionReport) -> int:
    code = EXIT_OK if report.ok else EXIT_PROTOCOL
    if args.json:
        print(json.dumps(report.to_dict(), ensure_ascii=False))
        return code
    print(f"\n[结果] {'正常' if report.ok else '需关注'}")
    zero = "" if report.res_zero is None else f" / 回零 {_res(report.res_zero)}"
    hold_label = "力矩 0 保持" if report.kind == "float" else "速度 0 保持"
    print(f"  响应码    启动 {_res(report.res_start)} / {hold_label} {_res(report.res_hold)} / "
          f"指令 {_res(report.res_command)}{zero}")
    if report.decay_rpm_s is not None:
        if report.kind == "float":
            detail = f"缓降 {report.decay_rpm_s:g} RPM/s"
            if report.max_rpm is not None:
                detail += f", 速度上限 {report.max_rpm:.1f} RPM"
            print(f"  零重力    {detail}")
        else:
            hold_text = (
                f"缓降 {report.decay_rpm_s:g} RPM/s" if report.decay_rpm_s > 0 else "纯速度保持(不缓降)"
            )
            if report.pause_iq_a:
                hold_text += f", 对抗判定 {report.pause_iq_a:g} A"
            if report.max_rpm is not None:
                hold_text += f", 速度上限 {report.max_rpm:.1f} RPM"
            print(f"  稳速抗扰  {hold_text}")
    if report.ramp_s is not None:
        applied = report.ramp_applied_s or 0.0
        wanted = report.ramp_target_s or 0.0
        if applied <= 0:
            text = "不缓"
        else:
            text = f"{applied:.2f} s"
            notes = []
            if report.accel_rpm_s and wanted > report.ramp_s + 1e-9:
                notes.append(f"{report.accel_rpm_s:g} RPM/s")
            if wanted > applied + 1e-9:
                notes.append(f"按此需 {wanted:.2f} s, 受运行时长限制")
            if notes:
                text += "(" + ", ".join(notes) + ")"
        print(f"  缓启动    {text}")
    if report.decel_s is not None:
        from_rpm = "-" if report.decel_from_rpm is None else f"{report.decel_from_rpm:.1f} RPM"
        print(f"  缓停止    {report.decel_s:.2f} s(起 {from_rpm})")
    stop_text = ", ".join("无应答" if res < 0 else f"0x{res:02X}" for res in report.stop_res) or "-"
    rpm_before = "-" if report.rpm_before_stop is None else f"{report.rpm_before_stop:.2f} RPM"
    rpm_after = "-" if report.rpm_after_stop is None else f"{report.rpm_after_stop:.2f} RPM"
    print(f"  停止      {stop_text}; 停止前 {rpm_before}, 停止后 {rpm_after}")
    print(f"  峰值转速  {report.peak_rpm:.2f} RPM")
    print(f"  总耗时    {report.total_s:.2f} s")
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
        label = "首拍反馈" if report.ramp_s else "指令反馈"
        print(f"  {label}  temp={fb.temp_c} C  pos={fb.pos_rad:+.5f} rad  speed={fb.speed_rad_s:+.4f} rad/s"
              f"(折算 {fb.speed_rpm:+.2f} RPM)  torque={torque}")
    rpm_seen = any(s.rpm is not None for s in report.samples)
    if report.kind == "torque" and report.executed and not report.error and rpm_seen and report.peak_rpm < 1.0:
        print("  提示: 轴几乎没动. 可能被外部负载挡住, 或力矩低于减速箱静摩擦/电流环死区; "
              "本机空载实测约 0.3 N·m 起转, 可用 0.2~0.3 s 短脉冲加大力矩再试.")
    if report.error:
        print(f"  !! {report.error}")
    if report.executed and not report.stopped_cleanly:
        print("  !! 停止帧未被电驱确认: 请现场确认轴已停止, 必要时切断动力电源.")
    return code


def _res(value: int | None) -> str:
    return "-" if value is None else f"0x{value:02X}"


def cmd_motion(args) -> int:
    if args.command == "hold":
        hz = args.hold_hz
    elif args.command == "float":
        hz = args.float_hz
    else:
        hz = args.hz
    with open_link(args) as client:
        runner = MotionRunner(client, hz=hz)
        plan = _build_plan(args, runner)
        info = sys.stderr if args.json else sys.stdout
        print(f"\n[运动] {plan.describe}", file=info, flush=True)
        runner.on_event = _make_printer(args)
        report = runner.run(plan)
    return _print_report(args, report)


# --- 参数结构 ----------------------------------------------------------------
# 每个解析器都要新建 parent 实例. argparse 的 parent action 是共享对象:
# 在主解析器上 set_defaults 会把子命令里的同款 action 默认值一起改掉, 子命令解析完后
# 再覆盖主解析器的结果, 导致写在子命令前的全局参数被默认值冲掉.
def _common_parent() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--json", action="store_true", default=argparse.SUPPRESS, help="以 JSON 输出(元信息走 stderr)")
    p.add_argument("--show-frames", action="store_true", default=argparse.SUPPRESS, help="显示原始请求/应答帧")
    p.add_argument("-v", "--verbose", action="store_true", default=argparse.SUPPRESS, help="显示耗时等细节")
    return p


def _link_parent() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--id", dest="drive_id", type=_int_auto, default=argparse.SUPPRESS,
                   help="电驱 CAN ID(出厂默认 1)")
    p.add_argument("--bitrate", type=_bitrate, default=argparse.SUPPRESS, help="波特率 500k / 1M / 1000000(默认 1M)")
    p.add_argument("--channel", default=argparse.SUPPRESS, help=f"适配器通道(默认 {DEFAULT_CHANNEL})")
    p.add_argument("--interface", default=argparse.SUPPRESS, help=f"python-can 后端(默认 {DEFAULT_INTERFACE})")
    p.add_argument("--timeout", type=float, default=argparse.SUPPRESS, help="单次应答超时秒数(默认 0.25)")
    p.add_argument("--retries", type=int, default=argparse.SUPPRESS, help="重试次数(默认 2)")
    return p


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="devkit.py",
        description="SteadyWin GIM4310 电驱通信与控制工具(GIM 协议 rev2.2).",
        epilog=(
            "示例: \n"
            f"  python devkit.py status                        # 只读体检(ID 1 / 1M / {DEFAULT_INTERFACE} / {DEFAULT_CHANNEL})\n"
            "  python devkit.py config get gear               # 别名读配置项(0x11 减速比)\n"
            "  python devkit.py config set 0x02 3000          # 改配置项\n"
            "  python devkit.py spin --rpm 30 --sec 2         # 速度模式(120 RPM/s 爬坡, 按转速缓停)\n"
            "  python devkit.py spin --rpm 120 --sec 2 --accel-rpm-s 60      # 更慢的爬坡\n"
            "  python devkit.py spin --rpm 30 --sec 2 --ramp 0       # 缓启动阶跃(缓停仍按斜率)\n"
            "  python devkit.py spin --rpm 300 --sec 2 --decel-rpm-s 60      # 更慢的缓停\n"
            "  python devkit.py jog --deg 15                  # 相对当前位置转 15 度\n"
            "  python devkit.py move --rad 1.5                # 到绝对位置 1.5 rad(多圈)\n"
            "  python devkit.py torque --nm 0.05 --sec 0.2\n"
            "  python devkit.py hold --decay-rpm-s 20         # 稳速抗扰: 手拨时对抗外力, Ctrl-C 退出\n"
            "  python devkit.py float                         # 零重力漂浮: 待机无力矩, 松手后主动缓降\n"
            "  python devkit.py stop                          # 唯一能停车的帧\n"
            "  python devkit.py raw --hex \"84 00 11 00 00 00 00 00\"\n"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        parents=[_common_parent(), _link_parent()],
    )
    parser.set_defaults(
        drive_id=DEFAULT_DRIVE_ID, bitrate=DEFAULT_BITRATE, channel=DEFAULT_CHANNEL,
        interface=DEFAULT_INTERFACE, timeout=DEFAULT_TIMEOUT_S, retries=DEFAULT_RETRIES,
        hz=20.0, json=False, show_frames=False, verbose=False,
    )
    sub = parser.add_subparsers(dest="command", required=True)

    def add(subparsers, name: str, func, help_text: str,
            description: str | None = None) -> argparse.ArgumentParser:
        p = subparsers.add_parser(
            name,
            parents=[_common_parent(), _link_parent()],
            help=help_text,
            description=description or help_text,
        )
        p.set_defaults(func=func)
        return p

    # 只读
    p_status = add(sub, "status", cmd_status, "按联机顺序做一次只读体检(异常 -> 版本 -> 配置 -> 指标)")
    p_status.add_argument("--full", action="store_true", help="含全部配置项与参数项")
    add(sub, "version", cmd_read, "获取版本(B1)")
    add(sub, "fault", cmd_read, "获取异常(B2); 异常态下仍可用")
    p_ind = add(sub, "indicator", cmd_read, "获取指标项(B4), 默认 0x00/0x01/0x02/0x13/0x14")
    p_ind.add_argument("item", nargs="*", type=_int_auto, help="指标项 ID, 如 0x13 0x14")

    # 配置项
    p_cfg = add(sub, "config", cmd_config, "配置项: get / set / dump / refresh / reset",
                "配置项(0x83/0x84/0x82/0x81)")
    cfg_sub = p_cfg.add_subparsers(dest="action", required=True)
    p = add(cfg_sub, "get", cmd_config, "读配置项(0x84)")
    p.add_argument("item", help="编号 0x11 / 17 / 1/0x03, 或别名 gear, kt, protocol ...")
    p.add_argument("--type", type=_int_auto, default=None, choices=(0, 1), help="0=int32, 1=float32")
    p = add(cfg_sub, "set", cmd_config, "写配置项(0x83)")
    p.add_argument("item")
    p.add_argument("value")
    p.add_argument("--type", type=_int_auto, default=None, choices=(0, 1), help="0=int32, 1=float32")
    p = add(cfg_sub, "dump", cmd_config, "读全部配置项")
    p.add_argument("--type", type=_int_auto, default=None, choices=(0, 1), help="只读某一段")
    add(cfg_sub, "refresh", cmd_config, "刷新配置使生效(0x82)")
    add(cfg_sub, "reset", cmd_config, "重置全部配置项(0x81)")

    # 参数项
    p_par = add(sub, "param", cmd_param, "参数项: get / set / dump",
                "参数项(0xA1/0xA2): 控制环增益")
    par_sub = p_par.add_subparsers(dest="action", required=True)
    p = add(par_sub, "get", cmd_param, "读参数项(0xA2)")
    p.add_argument("item", type=_int_auto)
    p = add(par_sub, "set", cmd_param, "写参数项(0xA1)")
    p.add_argument("item", type=_int_auto)
    p.add_argument("value", type=_int_auto)
    add(par_sub, "dump", cmd_param, "读全部参数项")

    # 停止与 raw
    add(sub, "stop", cmd_stop, "停止电机(0x92), 唯一能停车的帧")
    p_raw = add(sub, "raw", cmd_raw, "发送任意 8 字节帧")
    p_raw.add_argument("--hex", type=_hex_bytes, required=True, help="8 字节十六进制帧")

    # 运动
    p_spin = add(sub, "spin", cmd_motion, "速度模式运行(0x94); 默认按 120 RPM/s 爬坡, 缓停按实际转速")
    p_spin.add_argument("--rpm", type=float, required=True, help="目标输出轴转速, 负值为反转")
    p_spin.add_argument("--sec", dest="seconds", type=float, required=True, help="运行秒数(含缓启动)")
    p_spin.add_argument("--ramp", type=float, default=DEFAULT_RAMP_S,
                        help=f"缓启动时长下限, 也是缓停止下限(默认 {DEFAULT_RAMP_S:g}; 0 = 缓启动阶跃)")
    p_spin.add_argument("--accel-rpm-s", dest="accel", type=float, default=DEFAULT_ACCEL_RPM_S,
                        help=f"缓启动加速度 RPM/s(默认 {DEFAULT_ACCEL_RPM_S:g}; 120 RPM 需 1.0 s; 0 = 只用 --ramp)")
    p_spin.add_argument("--decel-rpm-s", dest="decel", type=float, default=DEFAULT_DECEL_RPM_S,
                        help=f"缓停止减速斜率 RPM/s(默认 {DEFAULT_DECEL_RPM_S:g}; 越大停得越快; 0 = 只用 --ramp)")
    p_spin.add_argument("--hz", type=float, default=argparse.SUPPRESS, help="监视频率(默认 20)")
    p_move = add(sub, "move", cmd_motion, "到绝对位置(0x95)")
    _add_target_args(p_move)
    p_jog = add(sub, "jog", cmd_motion, "相对当前位置转动(0x95)")
    _add_target_args(p_jog)
    p_torque = add(sub, "torque", cmd_motion, "力矩脉冲(0x93); 空载时轴会持续加速, 停止时按实际转速缓减速")
    p_torque.add_argument("--nm", type=float, required=True,
                          help="目标力矩 N·m; 0.1 N·m 量级常低于静摩擦只出力不转, 空载约 0.3 N·m 起转")
    p_torque.add_argument("--sec", dest="seconds", type=float, default=0.2, help="运行秒数(默认 0.2)")
    p_torque.add_argument("--ramp", type=float, default=DEFAULT_RAMP_S,
                          help=f"缓启动秒数, 也是缓停止时长下限(默认 {DEFAULT_RAMP_S:g}; 0 = 缓启动阶跃)")
    p_torque.add_argument("--decel-rpm-s", dest="decel", type=float, default=DEFAULT_DECEL_RPM_S,
                          help=f"缓停止减速斜率 RPM/s(默认 {DEFAULT_DECEL_RPM_S:g}; 越大停得越快; 0 = 只用 --ramp)")
    p_torque.add_argument("--hz", type=float, default=argparse.SUPPRESS, help="监视频率(默认 20)")
    p_hold = add(
        sub, "hold", cmd_motion,
        "稳速抗扰模式(0x94 速度跟随); 手拨时对抗外力, 松手后缓降, Ctrl-C 退出",
        "稳速抗扰模式: 电驱持续使能, 主机每拍读 0xB4/0x14 输出轴转速, 以实测转速"
        "向 0 偏移一小步作为 0x94 目标速度. 实测手拨时电驱速度环会加大电流对抗外力, "
        "输出轴近乎拨不动; 松手后按 --decay-rpm-s 缓降. 当 |Iq| 达到 --resist-iq-a 时"
        "暂停缓降偏置, 避免速度环固定误差让积分把电流持续顶高; --decay-rpm-s 0 为纯"
        "速度保持. 退出时按实际转速缓停再发 0x92. GIM rev2.2 没有内置无重力/阻尼"
        "寄存器, 这不是无重力模式.",
    )
    p_hold.add_argument("--decay-rpm-s", dest="decay", type=float, default=DEFAULT_HOLD_DECAY_RPM_S,
                        help=f"目标速度缓降斜率 RPM/s(默认 {DEFAULT_HOLD_DECAY_RPM_S:g}; 0 = 纯速度保持)")
    p_hold.add_argument("--resist-iq-a", dest="pause_iq", type=float, default=DEFAULT_HOLD_PAUSE_IQ_A,
                        help=f"手对抗判定电流 A; |Iq| 达到该值时暂停缓降偏置(默认 {DEFAULT_HOLD_PAUSE_IQ_A:g}; 0 = 不暂停)")
    p_hold.add_argument("--sec", dest="seconds", type=float, default=None,
                        help="最长运行秒数; 不给则直到 Ctrl-C")
    p_hold.add_argument("--ramp", type=float, default=DEFAULT_RAMP_S,
                        help=f"退出时缓停时长下限(默认 {DEFAULT_RAMP_S:g})")
    p_hold.add_argument("--decel-rpm-s", dest="decel", type=float, default=DEFAULT_DECEL_RPM_S,
                        help=f"退出时缓停减速斜率 RPM/s(默认 {DEFAULT_DECEL_RPM_S:g})")
    p_hold.add_argument("--max-rpm", dest="max_rpm", type=float, default=None,
                        help="速度指令上限 RPM; 不给则按 0x02/0x11 推算")
    p_hold.add_argument("--hz", dest="hold_hz", type=float, default=DEFAULT_HOLD_HZ,
                        help=f"控制/监视频率(默认 {DEFAULT_HOLD_HZ:g})")
    p_float = add(
        sub, "float", cmd_motion,
        "零重力漂浮模式: 待机 0x93 力矩 0, 手拨自由转动, 松手后力矩缓降",
        "零重力漂浮模式: 全程使用 0x93 力矩模式. 使能与手拨期间保持 0 N·m (零 Iq, "
        "无电磁阻力, 只有减速器摩擦), 手可以自由拨动; 检测到拨动后继续无力矩跟随, "
        "从转速峰值回落(判定手已松开) 后输出很小的缓降力矩(摩擦前馈 + 小 P 修正, "
        "斜率限制), 按 --decay-rpm-s 参考斜率主动缓降; 缓降中转速偏离参考超过阈值视为"
        "手重新介入, 立即把力矩缓释到 0 进入无力矩跟随; 停到低速后回到无力矩待机, "
        "可再次拨动. 退出时按实际转速缓停再发 0x92.",
    )
    p_float.add_argument("--decay-rpm-s", dest="decay", type=float, default=DEFAULT_FLOAT_DECAY_RPM_S,
                         help=f"松手后参考缓降斜率 RPM/s(默认 {DEFAULT_FLOAT_DECAY_RPM_S:g})")
    p_float.add_argument("--sec", dest="seconds", type=float, default=None,
                         help="最长运行秒数; 不给则直到 Ctrl-C")
    p_float.add_argument("--ramp", type=float, default=DEFAULT_RAMP_S,
                         help=f"退出时缓停时长下限(默认 {DEFAULT_RAMP_S:g})")
    p_float.add_argument("--decel-rpm-s", dest="decel", type=float, default=DEFAULT_DECEL_RPM_S,
                         help=f"退出时缓停减速斜率 RPM/s(默认 {DEFAULT_DECEL_RPM_S:g})")
    p_float.add_argument("--max-rpm", dest="max_rpm", type=float, default=None,
                         help="缓降参考转速上限 RPM; 不给则按 0x02/0x11 推算")
    p_float.add_argument("--hz", dest="float_hz", type=float, default=DEFAULT_FLOAT_HZ,
                         help=f"控制/监视频率(默认 {DEFAULT_FLOAT_HZ:g})")

    return parser


def _add_target_args(parser: argparse.ArgumentParser) -> None:
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--rad", type=float, help="目标位置/增量, rad")
    group.add_argument("--deg", type=float, help="目标位置/增量, 度")
    group.add_argument("--turns", type=float, help="目标位置/增量, 圈")
    parser.add_argument("--sec", dest="seconds", type=float, default=None, help="运动时长; 不给则按巡航转速推算")
    parser.add_argument("--rpm", type=float, default=None, help=f"巡航转速(默认 {DEFAULT_CRUISE_RPM:g} RPM)")
    parser.add_argument("--hz", type=float, default=argparse.SUPPRESS, help="监视频率(默认 20)")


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
