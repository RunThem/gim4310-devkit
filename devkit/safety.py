"""只读红线的唯一裁决点.

依据 AGENTS §2.1 / §2.2 / §2.3:
- 默认只读, 白名单内的纯查询命令才允许上总线;
- 一切写入, 控制, 标定, 升级命令在**传输层之前**被拒绝, 帧不可能到达适配器;
- 本工具不提供任何"解锁"开关, 控制路径在代码层面就不存在.

设计取舍: 拒绝发生在 `GuardedTransport.send()`, 而不是只发生在 CLI 或 Client.
这样即使有人 import 了 client 并手工构造帧, 也无法把红线命令发出去.
"""

from __future__ import annotations

from .errors import SafetyViolation
from .frames import (
    CMD_ABORT,
    CMD_CALIBRATE,
    CMD_CLEAR_FAULT,
    CMD_COMBINED,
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
    READ_ONLY_COMMANDS,
)

#: 允许在无额外授权下发送的命令(全部为纯查询, 不改变电驱状态与存储器)
ALLOWED_COMMANDS: frozenset[int] = frozenset(READ_ONLY_COMMANDS)

#: 高危/写入命令 → (名称, 风险说明). 命中即拒绝, 无例外.
FORBIDDEN_COMMANDS: dict[int, tuple[str, str]] = {
    CMD_RESET_CONFIG: ("重置配置", "全部配置项回默认值, CAN ID/波特率/减速比/限值丢失, 可能直接失联"),
    CMD_REFRESH_CONFIG: ("刷新配置", "使已修改的配置项即时生效, 改变电驱行为"),
    CMD_WRITE_CONFIG: ("修改配置项", "可改写 CAN ID/波特率/协议/零点/限值, 直接改变电驱行为"),
    CMD_START: ("启动电机", "电驱进入使能状态, 即刻可能输出力矩"),
    CMD_STOP: ("停止电机", "改变电驱运行状态, 属于控制面"),
    CMD_TORQUE: ("力矩控制", "电驱进入力控模式并输出力矩"),
    CMD_SPEED: ("速度控制", "电驱闭环转动, 转速可能远超预期"),
    CMD_POSITION: ("位置控制", "电驱闭环运动到目标位置, 可能大幅转动"),
    CMD_COMBINED: ("综合控制", "手册标注暂不支持, 语义未知"),
    CMD_ABORT: ("中止控制", "改变电驱运行状态, 属于控制面"),
    CMD_WRITE_PARAM: ("修改参数项", "改写控制环增益, 可能导致振荡或失稳"),
    CMD_CLEAR_FAULT: ("消除异常", "清除异常标志, 掩盖真实故障(AGENTS §7 第 4 步)"),
    CMD_CALIBRATE: ("校准", "校准过程中电机自行转动, 带载时有机械冲击"),
    CMD_UPGRADE: ("进入升级模式", "电驱进入刷机态且不回复, 需重新上电才能恢复"),
}

SAFETY_BANNER = (
    "安全约束: 本工具为只读工具. 允许发送的帧仅限 B1/B2/84/A2/B4 五类纯查询; "
    "控制, 写入, 标定, 升级命令无发送通道(AGENTS §2.1/§2.2)."
)


def assert_read_only(frame: bytes, *, context: str = "") -> int:
    """校验一帧是否可以上总线. 通过则返回命令字, 否则抛 SafetyViolation.

    `context` 仅用于错误信息(例如 "GimClient.read_version").
    """
    data = bytes(frame)
    if len(data) != FRAME_LEN:
        raise SafetyViolation(f"帧长必须为 {FRAME_LEN} 字节, 实际 {len(data)} 字节(拒绝发送)")
    cmd = data[0]
    if cmd in ALLOWED_COMMANDS:
        return cmd

    prefix = f"{context}: " if context else ""
    if cmd in FORBIDDEN_COMMANDS:
        name, risk = FORBIDDEN_COMMANDS[cmd]
        raise SafetyViolation(f"{prefix}命令 0x{cmd:02X}({name})被只读红线拒绝--{risk}; 帧未发送")
    raise SafetyViolation(f"{prefix}未知命令 0x{cmd:02X}, 不在只读白名单内; 帧未发送")


def is_read_only(frame: bytes) -> bool:
    try:
        assert_read_only(frame)
    except SafetyViolation:
        return False
    return True


def forbidden_listing() -> list[tuple[int, str, str]]:
    """按命令字升序列出被禁命令, 供 CLI 的 `safety` 子命令展示."""
    return [(cmd, *FORBIDDEN_COMMANDS[cmd]) for cmd in sorted(FORBIDDEN_COMMANDS)]
