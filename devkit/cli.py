"""命令行界面.

设计要点:
- 任何涉及总线的子命令都默认 **dry-run**, 只打印计划帧, 不打开适配器;
- 只有显式加 `--send` 才会构造 CanTransport, 且发送前仍受只读白名单约束;
- `--id` / `--bitrate` 均为必填, 杜绝"盲扫 ID 段"(AGENTS §2.1);
- 控制类命令没有 CLI 入口, 只有离线编码子命令 `plan`, 其输出明确标注"不发送".
"""

from __future__ import annotations

import argparse
import json
import sys

from . import frames
from .client import GimClient, Reading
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
    NoReplyError,
    ProtocolError,
    ResponseError,
    SafetyViolation,
    TransportError,
)
from .models import (
    CONFIG_SPECS,
    DEFAULT_INDICATOR_IDS,
    FAULT_BITS,
    INDICATOR_SPECS,
    PARAM_SPECS,
    ModelParams,
    config_position_to_rad,
    config_spec,
    describe_fault,
    indicator_spec,
    param_spec,
)
from .safety import assert_read_only, non_read_listing as forbidden_listing
from .simulator import MockGimDrive, SimulatedTransport
from .transport import CanTransport, GuardedTransport, detect_interfaces

EXIT_OK = 0
EXIT_PROTOCOL = 1
EXIT_TRANSPORT = 3
EXIT_SAFETY = 4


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


def print_header(mode: str, *, drive_id: int | None = None, bitrate: int | None = None,
                 channel: str | None = None, interface: str | None = None,
                 file=None) -> None:
    file = file or sys.stdout
    labels = {"dry-run": "只读 / dry-run(不打开总线, 不发送任何帧)",
              "can": "只读 / 已发送(仅白名单查询帧)",
              "simulator": "模拟器(无硬件, 无总线)",
              "offline": "离线(不涉及总线)"}
    print(f"[模式] {labels.get(mode, mode)}", file=file)
    if drive_id is not None:
        print(
            f"[目标] ID=0x{drive_id:03X}  波特率={bitrate} bps  通道={channel}  后端={interface}",
            file=file,
        )


# --- 只读采集 ----------------------------------------------------------------
def collect(client: GimClient, args) -> list[Reading]:
    readings: list[Reading] = []
    gate_applied = client.exchange_enabled and args.command not in ("fault", "snapshot")
    if gate_applied:
        # AGENTS §2.1: 发任何查询前先读异常, 异常态一律停手
        readings.append(client.ensure_no_fault())

    if args.command == "version":
        readings.append(client.read_version())
    elif args.command == "fault":
        readings.append(client.read_fault())
    elif args.command == "config":
        if args.all:
            for spec in CONFIG_SPECS:
                if spec.conf_type == args.type:
                    readings.append(client.read_config(spec.conf_type, spec.conf_id))
        else:
            readings.append(client.read_config(args.type, args.item))
    elif args.command == "param":
        if args.all:
            for spec in PARAM_SPECS:
                readings.append(client.read_param(spec.para_id))
        else:
            readings.append(client.read_param(args.item))
    elif args.command == "indicator":
        for ind_id in args.item or DEFAULT_INDICATOR_IDS:
            readings.append(client.read_indicator(ind_id))
    elif args.command == "snapshot":
        readings = client.snapshot(full=args.full)
    return readings


def make_client(args, transport) -> GimClient:
    return GimClient(
        transport,
        args.drive_id,
        host_id=args.host_id,
        dry_run=not args.send,
        timeout_s=args.timeout,
        retries=args.retries,
    )


# --- 子命令实现 --------------------------------------------------------------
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
        rows = [("类型", "ID", "名称", "单位", "备注")]
        for spec in CONFIG_SPECS:
            rows.append(
                (
                    "int32" if spec.conf_type == 0x00 else "float32",
                    f"0x{spec.conf_id:02X}",
                    spec.name,
                    spec.unit,
                    spec.note,
                )
            )
    elif args.what == "param":
        rows = [("ID", "名称", "单位", "备注")]
        for spec in PARAM_SPECS:
            rows.append((f"0x{spec.para_id:02X}", spec.name, spec.unit, spec.note))
    elif args.what == "indicator":
        rows = [("ID", "名称", "单位", "备注")]
        for spec in INDICATOR_SPECS:
            rows.append((f"0x{spec.ind_id:02X}", spec.name, spec.unit, spec.note))
    elif args.what == "fault":
        rows = [("位", "含义")] + [(f"0x{mask:02X}", text) for mask, text in FAULT_BITS]
    else:
        rows = [("命令字", "含义")]
        rows += [(f"0x{cmd:02X}", name) for cmd, name in sorted(frames.READ_ONLY_COMMANDS.items())]

    if args.json:
        print(json.dumps({"ok": True, "what": args.what, "rows": rows}, ensure_ascii=False, indent=2))
        return EXIT_OK
    widths = [max(_display_width(row[i]) for row in rows) for i in range(len(rows[0]))]
    for row in rows:
        line = "  ".join(_pad(cell, width) for cell, width in zip(row, widths))
        print(line.rstrip())
    return EXIT_OK


def cmd_safety(args) -> int:
    allowed = [(f"0x{cmd:02X}", name) for cmd, name in sorted(frames.READ_ONLY_COMMANDS.items())]
    forbidden = forbidden_listing()
    if args.json:
        print(json.dumps({
            "ok": True,
            "allowed": [{"cmd": cmd, "name": name} for cmd, name in allowed],
            "forbidden": [{"cmd": f"0x{cmd:02X}", "name": name, "risk": risk} for cmd, name, risk in forbidden],
        }, ensure_ascii=False, indent=2))
        return EXIT_OK

    print("安全约束: 按风险分级授权")
    print("\n允许发送(白名单, 纯查询):")
    for cmd, name in allowed:
        print(f"  + {cmd}  {name}")
    print("\n硬拒绝(无发送通道, 命中即抛 SafetyViolation):")
    for cmd, name, risk in forbidden:
        print(f"  − 0x{cmd:02X}  {name}: {risk}")
    print("\n说明: 拒绝发生在传输层的 send() 入口, 帧不可能到达适配器; 没有解锁开关.")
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
        lines.append("说明: 版本号编码手册未定义, 待实测确认")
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
            unit = spec.unit if spec else ""
            lines.append(f"取值: {value:.6g} {unit}".rstrip())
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
    if kind == "torque":
        frame = frames.encode_torque_control(args.nm, args.duration)
        meaning = f"力矩控制 {args.nm} N·m, 时长 {args.duration} ms"
        risk = "电驱进入力控模式并立即输出力矩"
    elif kind == "speed":
        frame = frames.encode_speed_control(args.rpm, args.duration)
        meaning = f"速度控制 {args.rpm} RPM, 时长 {args.duration} ms"
        risk = "电驱闭环转动, 转速可能远超预期"
    elif kind == "position":
        frame = frames.encode_position_control(args.rad, args.duration)
        meaning = f"位置控制 {args.rad} rad(多圈), 时长 {args.duration} ms"
        risk = "电驱闭环运动到目标位置, 可能大幅转动"
    elif kind == "start":
        frame = frames.encode_start()
        meaning, risk = "启动电机", "电驱进入使能状态, 即刻可能输出力矩"
    elif kind == "calibrate":
        frame = frames.encode_calibrate(args.cali_type)
        meaning = f"校准 CaliType={args.cali_type}(0=相序, 1=编码器)"
        risk = "校准过程中电机自行转动, 带载时有机械冲击"
    elif kind == "upgrade":
        frame = frames.encode_upgrade_mode()
        meaning, risk = "进入升级模式", "电驱进入刷机态且不回复, 需重新上电"
    else:  # pragma: no cover - argparse 已限制
        raise ConfigError(f"未知 plan 类型: {kind}")

    verdict = "拒绝发送"
    try:
        assert_read_only(frame)
        verdict = "意外通过(不应发生)"
    except SafetyViolation:
        pass

    if args.json:
        print(json.dumps({
            "ok": True,
            "kind": kind,
            "frame": frames.hexdump(frame),
            "meaning": meaning,
            "risk": risk,
            "safety": verdict,
        }, ensure_ascii=False, indent=2))
        return EXIT_OK

    print_header("offline")
    print(f"帧        : {frames.hexdump(frame)}")
    print(f"含义      : {meaning}")
    print(f"风险      : {risk}")
    print(f"安全层结论: {verdict}(GuardedTransport 在 send 入口即抛出 SafetyViolation)")
    print("结论      : 本工具不为该帧提供发送通道; 此命令仅用于核对字节布局与量纲")
    return EXIT_OK


def cmd_sim(args) -> int:
    drive = MockGimDrive(fault_no=args.fault)
    transport = SimulatedTransport(drive, latency_s=args.latency)
    client = GimClient(transport, drive.drive_id, dry_run=False, model=drive.model_params())
    print_header("simulator", file=sys.stderr if args.json else sys.stdout)
    if not args.json:
        print("安全约束: 按风险分级授权")
        print()

    try:
        readings = client.snapshot(full=args.full)
    except FaultActiveError as exc:
        if args.json:
            print(json.dumps({"ok": False, "mode": "simulator",
                              "error": {"title": "电驱异常", "message": str(exc)}},
                             ensure_ascii=False, indent=2))
        else:
            print(f"\n[电驱异常] {exc}")
            print("已中止: 异常态下不发送其它帧(AGENTS §2.1 / §2.3-1).")
        return EXIT_PROTOCOL
    finally:
        client.close()

    if args.json:
        print(json.dumps({
            "ok": all(r.ok for r in readings),
            "mode": "simulator",
            "sent_frames": len(transport.sent),
            "readings": [reading_payload(r) for r in readings],
        }, ensure_ascii=False, indent=2))
    else:
        print_readings(readings, show_frames=args.show_frames, verbose=args.verbose)
        print_summary(readings)
        print(f"\n模拟器收到 {len(transport.sent)} 帧请求; 写入类命令调用 {len(drive.touch_write_commands)} 次(应为 0).")
    return EXIT_OK if all(r.ok for r in readings) else EXIT_PROTOCOL


def cmd_read(args) -> int:
    mode = "can" if args.send else "dry-run"
    transport = None
    if args.send:
        transport = CanTransport(args.channel, args.bitrate, args.interface).open()

    client = make_client(args, transport)
    info_stream = sys.stderr if args.json else sys.stdout
    print_header(mode, drive_id=args.drive_id, bitrate=args.bitrate,
                 channel=args.channel, interface=args.interface, file=info_stream)
    print("安全约束: 按风险分级授权", file=info_stream)
    if not args.send:
        print("本次不会打开适配器, 不会发送任何帧. 要真正查询, 加 --send.", file=info_stream)
    print(file=info_stream)

    try:
        readings = collect(client, args)
    finally:
        client.close()

    if args.json:
        print(json.dumps({
            "ok": all(r.ok for r in readings),
            "mode": mode,
            "target": {
                "drive_id": args.drive_id,
                "bitrate": args.bitrate,
                "channel": args.channel,
                "interface": args.interface,
                "host_id": args.host_id,
            },
            "readings": [reading_payload(r) for r in readings],
        }, ensure_ascii=False, indent=2))
    else:
        print_readings(readings, show_frames=args.show_frames, verbose=args.verbose)
        print_summary(readings)
    return EXIT_OK if all(r.ok for r in readings) else EXIT_PROTOCOL


def cmd_discover(args) -> int:
    """按 AGENTS §6-7 的鸡生蛋问题做实机定位: 只发零力矩探针帧(PROBES)."""
    try:
        scan_ids = parse_id_range(args.id_range)
    except ValueError as exc:
        raise ConfigError(str(exc)) from exc

    mode = "can" if args.send else "dry-run"
    info_stream = sys.stderr if args.json else sys.stdout
    print_header(mode, bitrate=args.bitrate, channel=args.channel,
                 interface=args.interface, file=info_stream)
    print("安全约束: 按风险分级授权", file=info_stream)
    print(
        f"设备发现: 仅发送 {len(PROBES)} 个探针帧, 它们在 MIT 解析下力矩为 0; "
        "不含控制, 写入, 标定, 升级命令.",
        file=info_stream,
    )

    estimate = len(scan_ids) * len(PROBES) * args.probe_ms / 1000.0
    if not args.json:
        print(file=info_stream)
        print(format_probe_table(), file=info_stream)
        print(
            f"\n扫描计划: {len(scan_ids)} 个 ID({args.id_range}), {len(PROBES)} 轮探针, "
            f"单点超时 {args.probe_ms:.1f} ms, 最坏耗时约 {estimate:.1f} s",
            file=info_stream,
        )

    if not args.send:
        print("\n本次不会打开适配器, 不会发送任何帧. 要真正扫描, 加 --send.", file=info_stream)
        if args.json:
            print(json.dumps({
                "ok": True, "mode": mode, "scan_ids": scan_ids,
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
            transport,
            scan_ids,
            per_id_timeout_s=args.probe_ms / 1000.0,
            max_hits=args.max_hits,
            progress=progress,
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
            "mode": mode,
            "scan_ids": scan_ids,
            "probes_sent": result.probes_sent,
            "elapsed_s": round(result.elapsed_s, 3),
            "aborted": result.aborted,
            "hits": [{"target_id": h.target_id, "reply_id": h.reply_id, "probe": h.probe_key,
                      "reply": h.reply_hex, "kind": h.kind, "latency_ms": round(h.latency_ms, 3)}
                     for h in result.hits],
            "identify": [{"item": h.probe_key, "reply": h.reply_hex, "kind": h.kind}
                         for h in ident_hits],
        }, ensure_ascii=False, indent=2))
        return EXIT_OK if result.found else EXIT_PROTOCOL

    if result.aborted:
        print(f"\n[中止] {result.aborted}", file=info_stream)
        return EXIT_TRANSPORT
    if not result.found:
        print(
            f"\n未命中. 已发 {result.probes_sent} 帧, 耗时 {result.elapsed_s:.2f} s, 未收到任何应答.",
            file=info_stream,
        )
        print(
            "判读: 无应答说明电驱未上电, 不在所扫 ID 段内, 拒绝这些探针(固件严格校验保留字节), "
            "或处于升级模式. 确认 --range 已覆盖 1-127 与 128-1023 两段; "
            "下一步查 docs/05 §6 的分支表.",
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
        print(f"  python devkit.py config --id 0x{best:02X} --item 0x1C --bitrate {args.bitrate}",
              file=info_stream)
        print(
            "  仅在回读 0x1C = 0(GIM 模式)时可去掉 --send 前的确认, 直接跑 snapshot; "
            "若 0x1C = 1(MIT 模式), 标准只读帧尾部为 0, 会被解析成满负力矩, 见 docs/05 §4.",
            file=info_stream,
        )
    return EXIT_OK


# --- 参数结构 ----------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    fmt = argparse.ArgumentParser(add_help=False)
    fmt.add_argument("--json", action="store_true", default=argparse.SUPPRESS, help="以 JSON 输出")
    fmt.add_argument("--show-frames", action="store_true", default=argparse.SUPPRESS, help="显示原始请求/应答帧")
    fmt.add_argument("--verbose", action="store_true", default=argparse.SUPPRESS, help="显示耗时等细节")

    link = argparse.ArgumentParser(add_help=False)
    link.add_argument("--id", dest="drive_id", type=_int_auto, required=True,
                      help="电驱 CAN ID(必填; 本机实测 0x201. ID 未知时用 discover 子命令)")
    link.add_argument("--bitrate", type=_bitrate, required=True,
                      help="总线波特率, 支持 1M / 500k / 1000000")
    link.add_argument("--channel", default="PCAN_USBBUS1", help="适配器通道(默认 PCAN_USBBUS1)")
    link.add_argument("--interface", default="pcan", help="python-can 后端(默认 pcan)")
    link.add_argument("--host-id", dest="host_id", type=_int_auto, default=None,
                      help="上位机 CAN ID(配置项 0x13), 电驱用它作应答仲裁 ID; 本机实测 0x202, 须与 --id 同给")
    link.add_argument("--timeout", type=float, default=0.25, help="单次应答超时秒数(默认 0.25)")
    link.add_argument("--retries", type=int, default=2, help="重试次数(默认 2)")
    link.add_argument("--send", action="store_true", help="真正发送只读查询帧(默认 dry-run)")

    parser = argparse.ArgumentParser(
        prog="devkit.py",
        description="SteadyWin GIM4310 只读通信工具(GIM 协议 rev2.2). 控制类命令无发送通道.",
        epilog=(
            "示例: \n"
            "  python devkit.py ports\n"
            "  python devkit.py version --id 0x201 --host-id 0x202 --bitrate 1M\n"
            "  python devkit.py snapshot --id 0x201 --host-id 0x202 --bitrate 1M --send\n"
            "  python devkit.py sim --full\n"
            "  python devkit.py plan torque --nm 0.1 --duration 200\n"
            "  python devkit.py decode --hex \"93 00 28 80 00 80 00 80\"\n"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--json", action="store_true", help="以 JSON 输出")
    parser.add_argument("--show-frames", action="store_true", help="显示原始请求/应答帧")
    parser.add_argument("--verbose", action="store_true", help="显示耗时等细节")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("ports", parents=[fmt], help="枚举可用 CAN 后端(不发帧)").set_defaults(func=cmd_ports)

    p_list = sub.add_parser("list", parents=[fmt], help="列出配置项/参数项/指标项/异常码/命令字")
    p_list.add_argument("what", choices=["config", "param", "indicator", "fault", "commands"])
    p_list.set_defaults(func=cmd_list)

    p_safe = sub.add_parser("safety", parents=[fmt], help="显示只读白名单与被禁命令")
    p_safe.set_defaults(func=cmd_safety)

    p_disc = sub.add_parser(
        "discover", parents=[fmt],
        help="按 ID 段发零力矩探针帧, 定位电驱 CAN ID(设备发现)",
    )
    p_disc.add_argument("--range", dest="id_range", default="1-127,128-1023",
                        help="ID 段, 如 1-100 / 0x01-0x64 / 1,3,5. 默认两段: 1-127 加 128-1023. "
                             "本机电驱实测 ID=0x201, 位于 128~1023 段(见 docs/05 §5)")
    p_disc.add_argument("--bitrate", type=_bitrate, required=True,
                        help="总线波特率, 支持 1M / 500k / 1000000")
    p_disc.add_argument("--channel", default="PCAN_USBBUS1", help="适配器通道(默认 PCAN_USBBUS1)")
    p_disc.add_argument("--interface", default="pcan", help="python-can 后端(默认 pcan)")
    p_disc.add_argument("--probe-ms", dest="probe_ms", type=float, default=4.0,
                        help="每个 ID 等待应答的毫秒数(默认 4.0)")
    p_disc.add_argument("--max-hits", dest="max_hits", type=int, default=1,
                        help="命中几个即停(默认 1)")
    p_disc.add_argument("--no-identify", dest="identify", action="store_false",
                        help="命中后不回读 0x12/0x1C/0x11/0x13")
    p_disc.set_defaults(func=cmd_discover)
    p_disc.add_argument("--send", action="store_true", help="真正发送探针帧(默认 dry-run)")

    p_version = sub.add_parser("version", parents=[fmt, link], help="获取版本(B1)")
    p_version.set_defaults(func=cmd_read)
    p_fault = sub.add_parser("fault", parents=[fmt, link], help="获取异常(B2)")
    p_fault.set_defaults(func=cmd_read)

    p_config = sub.add_parser("config", parents=[fmt, link], help="获取配置项(84)")
    p_config.add_argument("--type", type=_int_auto, default=0, choices=(0, 1),
                          help="0=int32(默认), 1=float32")
    group = p_config.add_mutually_exclusive_group(required=True)
    group.add_argument("--item", type=_int_auto, help="配置项 ID, 如 0x11")
    group.add_argument("--all", action="store_true", help="读取该 ConfType 下全部配置项")
    p_config.set_defaults(func=cmd_read)

    p_param = sub.add_parser("param", parents=[fmt, link], help="获取参数项(A2)")
    group = p_param.add_mutually_exclusive_group(required=True)
    group.add_argument("--item", type=_int_auto, help="参数项 ID, 如 0x04")
    group.add_argument("--all", action="store_true", help="读取全部参数项")
    p_param.set_defaults(func=cmd_read)

    p_ind = sub.add_parser("indicator", parents=[fmt, link], help="获取指标项(B4)")
    p_ind.add_argument("--item", type=_item_list, default=None,
                       help="指标项 ID 列表, 如 0x00,0x13,0x14(默认 0x00/0x01/0x02/0x13/0x14)")
    p_ind.set_defaults(func=cmd_read)

    p_snap = sub.add_parser("snapshot", parents=[fmt, link], help="按联机顺序做一次只读体检")
    p_snap.add_argument("--full", action="store_true", help="含全部配置项与参数项")
    p_snap.set_defaults(func=cmd_read)

    p_plan = sub.add_parser("plan", parents=[fmt], help="离线编码控制帧(只打印, 不发送)")
    plan_sub = p_plan.add_subparsers(dest="plan_kind", required=True)
    p_t = plan_sub.add_parser("torque", parents=[fmt], help="编码力矩控制帧(0x93)")
    p_t.add_argument("--nm", type=float, required=True)
    p_t.add_argument("--duration", type=int, required=True, help="24 位时长, ms")
    p_t.set_defaults(func=cmd_plan)
    p_s = plan_sub.add_parser("speed", parents=[fmt], help="编码速度控制帧(0x94)")
    p_s.add_argument("--rpm", type=float, required=True)
    p_s.add_argument("--duration", type=int, required=True)
    p_s.set_defaults(func=cmd_plan)
    p_p = plan_sub.add_parser("position", parents=[fmt], help="编码位置控制帧(0x95)")
    p_p.add_argument("--rad", type=float, required=True)
    p_p.add_argument("--duration", type=int, required=True)
    p_p.set_defaults(func=cmd_plan)
    for name, help_text in (("start", "启动帧(0x91)"), ("upgrade", "升级模式帧(0xC1)")):
        sp = plan_sub.add_parser(name, parents=[fmt], help=help_text)
        sp.set_defaults(func=cmd_plan)
    p_cali = plan_sub.add_parser("calibrate", parents=[fmt], help="校准帧(0xB5)")
    p_cali.add_argument("--cali-type", dest="cali_type", type=_int_auto, default=0, choices=(0, 1))
    p_cali.set_defaults(func=cmd_plan)

    p_decode = sub.add_parser("decode", parents=[fmt], help="离线解码一帧应答/反馈")
    p_decode.add_argument("--hex", type=_hex_bytes, required=True, help="8 字节十六进制帧")
    p_decode.add_argument("--kind", choices=["reply", "feedback"], default="reply")
    p_decode.add_argument("--cmd", type=_int_auto, default=None, help="命令字(默认取帧首字节)")
    p_decode.add_argument("--kt", type=float, default=None, help="转矩常数 N·m/A(力矩换算)")
    p_decode.add_argument("--gear", type=float, default=None, help="减速比(力矩换算)")
    p_decode.set_defaults(func=cmd_decode)

    p_sim = sub.add_parser("sim", parents=[fmt], help="对模拟电驱跑一次只读体检")
    p_sim.add_argument("--fault", type=_int_auto, default=0, help="模拟异常码, 如 0x02")
    p_sim.add_argument("--full", action="store_true", help="含全部配置项与参数项")
    p_sim.add_argument("--latency", type=float, default=0.0, help="模拟往返时延, 秒")
    p_sim.set_defaults(func=cmd_sim)

    return parser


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
            "本工具不会改用其它 ID 重试.",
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
        _report("参数错误", str(exc), args, 2)
        return 2
    except DevkitError as exc:
        _report("错误", str(exc), args, 2)
        return 2


def _report(title: str, message: str, args, code: int) -> None:
    if getattr(args, "json", False):
        print(json.dumps({"ok": False, "error": {"title": title, "message": message, "exit_code": code}},
                         ensure_ascii=False, indent=2))
    else:
        print(f"\n[{title}] {message}", file=sys.stderr)


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
