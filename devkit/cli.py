"""命令行入口: 解析参数, 打开链路, 交给操作与渲染适配器.

常用命令零参数可用: 连接参数默认取本机实测值(`defaults.py`). 所有命令直接发送,
没有授权开关, 没有模拟器, 也没有 dry-run.

运动类命令(spin/move/jog/torque/hold/float)走 `motion.MotionRunner`: 启动前速度 0
覆盖残留指令, `finally` 里无条件停止. 速度与力矩模式默认带缓启动/缓停止
(`--ramp`/`--accel-rpm-s`/`--decel-rpm-s` 调整), 避免自由放置的电机在起停时抽搐.
`raw` 直接发送任意 8 字节帧.
"""

from __future__ import annotations

import argparse
import json
import sys

from . import operations
from .client import GimClient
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
from .motion import MOTION_MODES
from .operations import (
    CONFIG_ALIASES,
    EXIT_INTERRUPTED,
    EXIT_OK,
    EXIT_PROTOCOL,
    EXIT_TRANSPORT,
    EXIT_USAGE,
    parse_bitrate,
    parse_hex_bytes,
    parse_int_auto,
    resolve_config_item,
)
from .render import (
    LIVE_FORMAT,
    JsonRenderer,
    TextRenderer,
    ack_payload,
    format_value,
    reading_payload,
)
from .transport import CanTransport

# 保留旧导入名, 供外部脚本沿用
_int_auto = parse_int_auto
_bitrate = parse_bitrate
_hex_bytes = parse_hex_bytes


def _utf8_stdio() -> None:
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, "reconfigure", None)
        if callable(reconfigure):
            try:
                reconfigure(encoding="utf-8")
            except Exception:
                pass


# --- 链路 --------------------------------------------------------------------
def build_client(args) -> GimClient:
    transport = CanTransport(args.channel, args.bitrate, args.interface).open()
    return GimClient(transport, args.drive_id, timeout_s=args.timeout, retries=args.retries)


def describe_link(args) -> str:
    return (
        f"[链路] CAN {args.channel}/{args.interface}  "
        f"ID=0x{args.drive_id:03X}  {args.bitrate / 1e6:g} Mbps"
    )


def _make_renderer(args):
    if args.json:
        return JsonRenderer()
    return TextRenderer(show_frames=args.show_frames, verbose=args.verbose)


def _run(args, renderer) -> int:
    client = build_client(args)
    try:
        renderer.meta(describe_link(args))
        result = args.operation(client, args, renderer.event_presenter())
        renderer.render(result)
        return int(result.status)
    finally:
        client.close()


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
    p.add_argument("--id", dest="drive_id", type=parse_int_auto, default=argparse.SUPPRESS,
                   help="电驱 CAN ID(出厂默认 1)")
    p.add_argument("--bitrate", type=parse_bitrate, default=argparse.SUPPRESS, help="波特率 500k / 1M / 1000000(默认 1M)")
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
            "  python devkit.py hold                         # 静止保持: 目标速度 0, 顶得住外力, Ctrl-C 退出\n"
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

    def add(subparsers, name: str, operation, help_text: str,
            description: str | None = None) -> argparse.ArgumentParser:
        p = subparsers.add_parser(
            name,
            parents=[_common_parent(), _link_parent()],
            help=help_text,
            description=description or help_text,
        )
        p.set_defaults(operation=operation)
        return p

    # 只读
    p_status = add(sub, "status", operations.status, "按联机顺序做一次只读体检(异常 -> 版本 -> 配置 -> 指标)")
    p_status.add_argument("--full", action="store_true", help="含全部配置项与参数项")
    add(sub, "version", operations.read, "获取版本(B1)")
    add(sub, "fault", operations.read, "获取异常(B2); 异常态下仍可用")
    p_ind = add(sub, "indicator", operations.read, "获取指标项(B4), 默认 0x00/0x01/0x02/0x13/0x14")
    p_ind.add_argument("item", nargs="*", type=parse_int_auto, help="指标项 ID, 如 0x13 0x14")

    # 配置项
    p_cfg = add(sub, "config", operations.config, "配置项: get / set / dump / refresh / reset",
                "配置项(0x83/0x84/0x82/0x81)")
    cfg_sub = p_cfg.add_subparsers(dest="action", required=True)
    p = add(cfg_sub, "get", operations.config, "读配置项(0x84)")
    p.add_argument("item", help="编号 0x11 / 17 / 1/0x03, 或别名 gear, kt, protocol ...")
    p.add_argument("--type", type=parse_int_auto, default=None, choices=(0, 1), help="0=int32, 1=float32")
    p = add(cfg_sub, "set", operations.config, "写配置项(0x83)")
    p.add_argument("item")
    p.add_argument("value")
    p.add_argument("--type", type=parse_int_auto, default=None, choices=(0, 1), help="0=int32, 1=float32")
    p = add(cfg_sub, "dump", operations.config, "读全部配置项")
    p.add_argument("--type", type=parse_int_auto, default=None, choices=(0, 1), help="只读某一段")
    add(cfg_sub, "refresh", operations.config, "刷新配置使生效(0x82)")
    add(cfg_sub, "reset", operations.config, "重置全部配置项(0x81)")

    # 参数项
    p_par = add(sub, "param", operations.param, "参数项: get / set / dump",
                "参数项(0xA1/0xA2): 控制环增益")
    par_sub = p_par.add_subparsers(dest="action", required=True)
    p = add(par_sub, "get", operations.param, "读参数项(0xA2)")
    p.add_argument("item", type=parse_int_auto)
    p = add(par_sub, "set", operations.param, "写参数项(0xA1)")
    p.add_argument("item", type=parse_int_auto)
    p.add_argument("value", type=parse_int_auto)
    add(par_sub, "dump", operations.param, "读全部参数项")

    # 停止与 raw
    add(sub, "stop", operations.stop, "停止电机(0x92), 唯一能停车的帧")
    p_raw = add(sub, "raw", operations.raw, "发送任意 8 字节帧")
    p_raw.add_argument("--hex", type=parse_hex_bytes, required=True, help="8 字节十六进制帧")

    # 运动: 每个模式模块自己注册子命令与参数
    def add_motion(name: str, help_text: str, description: str | None = None) -> argparse.ArgumentParser:
        return add(sub, name, operations.motion, help_text, description)

    for mode in MOTION_MODES:
        mode.add_cli(add_motion)

    return parser


# --- 入口 --------------------------------------------------------------------
def main(argv: list[str] | None = None) -> int:
    _utf8_stdio()
    parser = build_parser()
    args = parser.parse_args(argv)
    args.json = getattr(args, "json", False)
    args.show_frames = getattr(args, "show_frames", False)
    args.verbose = getattr(args, "verbose", False)
    renderer = _make_renderer(args)

    try:
        return int(_run(args, renderer))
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
