"""风险分级与安全限值: devkit 的唯一裁决点.

devkit 具备完整的控制与写入能力, 因此安全边界不再靠"没有发送通道", 而是靠
**按风险分级授权**: 每一帧在到达适配器之前都被归入一个等级, 高于当前授权等级的帧
被拒绝. 依据 AGENTS §2.1 / §2.2 / §2.3.

等级(Risk)与解锁方式:
    READ        B1 / B2 / 84 / A2 / B4 与发现探针        默认
    SAFETY      0x92 停止 / 0x97 中止                     默认(这是刹车, 任何时刻都必须可用)
    MOTION      0x91 启动 / 0x93 力矩 / 0x94 速度 / 0x95 位置   `--run`
    WRITE       0x82 刷新 / 0x83 改配置 / 0xA1 改参数 / 0xB3 消异常   `--yes`
    DESTRUCTIVE 0x81 重置 / 0xB5 校准 / 0xC1 升级 / 0x96 综合        `--yes --confirm <口令>`

设计取舍: 裁决发生在 `GuardedTransport.send()`, 而不是只发生在 CLI 或 Client.
这样即使有人 import 了 client 并手工构造帧, 也发不出高于授权等级的帧.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from enum import IntEnum
from math import isfinite, pi

from .errors import ConfigError, SafetyViolation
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
)


class Risk(IntEnum):
    """帧的风险等级, 数值越大越危险.

    `SAFETY` 排在 `READ` 之下: 默认授权(READ)永远包含停止/中止, 任何等级都不必为急停解锁.
    """

    SAFETY = 0
    READ = 1
    MOTION = 2
    WRITE = 3
    DESTRUCTIVE = 4


RISK_NAMES: dict[int, str] = {
    Risk.READ: "只读",
    Risk.SAFETY: "安全",
    Risk.MOTION: "运动",
    Risk.WRITE: "写入",
    Risk.DESTRUCTIVE: "破坏性",
}

RISK_ARMS: dict[int, str] = {
    Risk.READ: "默认已授权",
    Risk.SAFETY: "默认已授权",
    Risk.MOTION: "--run",
    Risk.WRITE: "--yes",
    Risk.DESTRUCTIVE: "--yes --confirm <口令>",
}


#: 命令字 → 风险等级(表 4; 0xB5 仅见于 §3.2.18)
COMMAND_RISK: dict[int, Risk] = {
    CMD_VERSION: Risk.READ,
    CMD_FAULT: Risk.READ,
    CMD_READ_CONFIG: Risk.READ,
    CMD_READ_PARAM: Risk.READ,
    CMD_INDICATOR: Risk.READ,
    CMD_STOP: Risk.SAFETY,
    CMD_ABORT: Risk.SAFETY,
    CMD_START: Risk.MOTION,
    CMD_TORQUE: Risk.MOTION,
    CMD_SPEED: Risk.MOTION,
    CMD_POSITION: Risk.MOTION,
    CMD_REFRESH_CONFIG: Risk.WRITE,
    CMD_WRITE_CONFIG: Risk.WRITE,
    CMD_WRITE_PARAM: Risk.WRITE,
    CMD_CLEAR_FAULT: Risk.WRITE,
    CMD_RESET_CONFIG: Risk.DESTRUCTIVE,
    CMD_CALIBRATE: Risk.DESTRUCTIVE,
    CMD_UPGRADE: Risk.DESTRUCTIVE,
    CMD_COMBINED: Risk.DESTRUCTIVE,
}

#: 命令字 → (名称, 后果说明). 供拒绝信息, `safety` 子命令与 `list commands` 使用.
COMMAND_INFO: dict[int, tuple[str, str]] = {
    CMD_VERSION: ("获取版本", "纯查询"),
    CMD_FAULT: ("获取异常", "纯查询; 异常态下仍应答"),
    CMD_READ_CONFIG: ("获取配置项", "纯查询"),
    CMD_READ_PARAM: ("获取参数项", "纯查询"),
    CMD_INDICATOR: ("获取指标项", "纯查询"),
    CMD_RESET_CONFIG: ("重置配置", "全部配置项回默认值, CAN ID/波特率/减速比/限值丢失, 可能直接失联"),
    CMD_REFRESH_CONFIG: ("刷新配置", "使已修改的配置项即时生效, 改变电驱行为"),
    CMD_WRITE_CONFIG: ("修改配置项", "可改写 CAN ID/波特率/协议/零点/限值, 直接改变电驱行为"),
    CMD_START: ("启动电机", "电驱进入使能状态, 即刻可能输出力矩"),
    CMD_STOP: ("停止电机", "终止运行状态; 安全帧, 任何授权等级下都可发送"),
    CMD_TORQUE: ("力矩控制", "电驱进入力控模式并输出力矩; 空载时轴会持续加速"),
    CMD_SPEED: ("速度控制", "电驱闭环转动, 转速可能超过目标(空载低速跟踪差)"),
    CMD_POSITION: ("位置控制", "电驱闭环运动到目标位置, 步长大时可能大幅转动"),
    CMD_COMBINED: ("综合控制", "手册标注暂不支持, 语义未知"),
    CMD_ABORT: ("中止控制", "中止当前控制指令但保持使能; 实机测得不能停车, 停车用 0x92"),
    CMD_WRITE_PARAM: ("修改参数项", "改写控制环增益, 可能导致振荡或失稳"),
    CMD_CLEAR_FAULT: ("消除异常", "清除异常标志; 未定位根因就清除会掩盖真实故障"),
    CMD_CALIBRATE: ("校准", "校准过程中电机自行转动, 带载时有机械冲击"),
    CMD_UPGRADE: ("进入升级模式", "电驱进入刷机态且不再回复, 需重新上电才能恢复"),
}

#: 改动后会导致失联或位置基准偏移的配置项: 由 WRITE 提升为 DESTRUCTIVE, 各配一个口令
CONFIG_CONFIRM_PHRASES: dict[int, str] = {
    0x12: "RELINK",   # 电驱 CAN ID
    0x18: "RELINK",   # CAN 波特率
    0x1C: "RELINK",   # CAN 协议
    0x14: "ZERO",     # 零点位置
}

#: 破坏性命令的确认口令
COMMAND_CONFIRM_PHRASES: dict[int, str] = {
    CMD_RESET_CONFIG: "RESET",
    CMD_CALIBRATE: "CALIBRATE",
    CMD_UPGRADE: "UPGRADE",
}


#: 设备发现专用: **整帧字节级**白名单. 见 docs/04 §3.
#:
#: 为什么需要: 协议模式在扫描前未知, 配置项 `0x1C` 可能是 GIM(0) 也可能是 MIT(1). 标准只读帧
#: 尾部为 0, 在 MIT 解析下 12 位力矩码 `t_int = ((B6 & 0x0F) << 8) | B7 = 0`, 即
#: `t = -A`(满负偏); 电驱若已使能会立刻输出满负力矩(docs/05 §5). 故"ID 未知 +
#: 协议未知"时, 不能拿 B1/B2 去扫 ID.
#:
#: 下列帧把 BYTE6 低 4 位置为 `0x8`, 使 `t_int = 0x800 = 2048`, 恰为 12 位量程中点,
#: 对应 `t ≈ 0`; 同时 KP = KD = 0, 位置项与速度项都不产生力矩. 在 GIM 解析下它们
#: 仍落在只读命令字上, 只多了一个非零的保留字节.
DISCOVERY_PROBES: frozenset[bytes] = frozenset(
    {
        # GIM: 读极对数(0x00/0x00); MIT: pos=+0.39 rad, KP=KD=0, t=0
        bytes([0x84, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00]),
        # GIM: 读未知配置项 -> 回 0x05; MIT: pos=+0.39 rad, KP=KD=0, t=0
        bytes([0x84, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00]),
        # GIM: 未知命令 0x80 -> 回 0x02; MIT: pos=0, vel=0, KP=KD=0, t=0(全零帧)
        bytes([0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00]),
        # MIT: 查询异常(F_CMD != 0xFF 时退化为只读查询, 不进控制通道, 见 [MIT §5.2]);
        # GIM: 0xFF 为未知命令 -> 回 0x02. 用于 MIT 已使能但未使能时不回状态帧的情形.
        bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFB]),
    }
)

#: 协议闸门用的两条探针(两种协议下都不产生力矩):
#: 读配置项 `0x1C`(CAN 协议), 以及 MIT 查询异常.
PROBE_READ_PROTOCOL: bytes = bytes([0x84, 0x00, 0x1C, 0x00, 0x00, 0x00, 0x08, 0x00])
MIT_FAULT_QUERY: bytes = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFB])

#: 协议未确认时仍允许发送的命令(停止/中止/消异常/查异常). 它们的标准帧尾部全零, 在 MIT 解析下
#: 是满负力矩; 只有换成 `MIT_ZERO_TAIL` 后才是 MIT 零力矩, 才可在协议未确认时上总线.
MIT_ZERO_TAIL: bytes = bytes([0x08, 0x00])
SAFETY_COMMANDS: frozenset[int] = frozenset({CMD_STOP, CMD_ABORT, CMD_FAULT, CMD_CLEAR_FAULT})
#: 协议未确认时的查异常探针: `B2` + MIT 零力矩尾(GIM 下尾部无参数, 是否被忽略待实机确认)
PROBE_READ_FAULT: bytes = bytes([0xB2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00])


def with_mit_zero_tail(frame: bytes) -> bytes:
    """把安全帧(无参数命令)的尾部换成 MIT 零力矩编码 `08 00`. 其它帧原样返回."""
    data = bytes(frame)
    if data[0] in SAFETY_COMMANDS:
        return data[:6] + MIT_ZERO_TAIL
    return data


def is_mit_safe(frame: bytes) -> bool:
    """该帧在 MIT 解析下是否不产生力矩(即协议未确认时也可发送).

    只有两类: 设备发现/协议闸门的整帧探针, 以及带 MIT 零力矩尾的安全命令. 注意这只回答
    "两种协议下都无副作用", 不改变帧本身的风险等级(消异常仍需 WRITE 级授权).
    """
    data = bytes(frame)
    if data in DISCOVERY_PROBES or data == PROBE_READ_PROTOCOL:
        return True
    return data[0] in SAFETY_COMMANDS and data[6:8] == MIT_ZERO_TAIL


def classify(frame: bytes) -> Risk:
    """归入风险等级. 整帧探针按只读处理(它们在 MIT 解析下力矩为零), 其余按命令字.

    未知命令字抛 SafetyViolation: 语义未知的帧一律不发.
    """
    data = bytes(frame)
    if len(data) != FRAME_LEN:
        raise SafetyViolation(f"帧长必须为 {FRAME_LEN} 字节, 实际 {len(data)} 字节(拒绝发送)")
    if data in DISCOVERY_PROBES or data == PROBE_READ_PROTOCOL:
        return Risk.READ
    cmd = data[0]
    risk = COMMAND_RISK.get(cmd)
    if risk is None:
        raise SafetyViolation(f"未知命令 0x{cmd:02X}, 不在命令表内; 帧未发送")
    return risk


def check_permission(frame: bytes, permission: Risk, *, context: str = "") -> Risk:
    """校验一帧是否在授权等级内. 通过返回其等级, 否则抛 SafetyViolation(帧未上总线)."""
    try:
        risk = classify(frame)
    except SafetyViolation:
        raise
    if risk > Risk(permission):
        prefix = f"{context}: " if context else ""
        cmd = bytes(frame)[0]
        name = COMMAND_INFO.get(cmd, ("", ""))[0]
        raise SafetyViolation(
            f"{prefix}命令 0x{cmd:02X}({name})属{RISK_NAMES[risk]}级, 超出当前授权等级 "
            f"{RISK_NAMES[Risk(permission)]}; 解锁需 {RISK_ARMS[risk]}; 帧未发送"
        )
    return risk


def assert_read_only(frame: bytes, *, context: str = "") -> int:
    """只读校验: 通过返回命令字, 否则抛 SafetyViolation. 供设备发现与自检使用."""
    check_permission(frame, Risk.READ, context=context)
    return bytes(frame)[0]


def is_read_only(frame: bytes) -> bool:
    try:
        assert_read_only(frame)
    except SafetyViolation:
        return False
    return True


def command_risk(frame_or_cmd: int | bytes) -> Risk:
    """按命令字查等级(不校验整帧)."""
    cmd = int(frame_or_cmd if isinstance(frame_or_cmd, int) else bytes(frame_or_cmd)[0])
    return COMMAND_RISK.get(cmd, Risk.DESTRUCTIVE)


def config_item_risk(conf_type: int, conf_id: int) -> Risk:
    """写配置项的等级: 失联类(ID/波特率/协议)与零点为 DESTRUCTIVE, 其余 WRITE."""
    if int(conf_type) == 0x00 and int(conf_id) in CONFIG_CONFIRM_PHRASES:
        return Risk.DESTRUCTIVE
    return Risk.WRITE


def confirm_phrase_for_config(conf_type: int, conf_id: int) -> str | None:
    if int(conf_type) == 0x00 and int(conf_id) in CONFIG_CONFIRM_PHRASES:
        return CONFIG_CONFIRM_PHRASES[int(conf_id)]
    return None


def risk_listing() -> list[tuple[int, Risk, str, str]]:
    """按等级再按命令字排序列出全部命令, 供 `safety` / `list commands` 展示."""
    rows = [(cmd, risk, *COMMAND_INFO[cmd]) for cmd, risk in COMMAND_RISK.items() if cmd in COMMAND_INFO]
    rows.sort(key=lambda row: (row[1], row[0]))
    return rows


def non_read_listing() -> list[tuple[int, str, str]]:
    """列出全部非只读命令 (命令字, 名称, 后果), 按命令字升序."""
    return [
        (cmd, COMMAND_INFO[cmd][0], COMMAND_INFO[cmd][1])
        for cmd in sorted(COMMAND_RISK)
        if COMMAND_RISK[cmd] > Risk.READ
    ]


# --- 安全限值 -----------------------------------------------------------------
@dataclass(frozen=True)
class Limits:
    """运动类命令的限值, 由 `motion.MotionRunner` 与客户端在编码前强制执行.

    超限直接拒绝(ConfigError), 不做静默限幅: 操作者应当知道目标被改过.
    """

    max_rpm: float = 300.0            # 输出轴转速上限
    max_torque_nm: float = 1.0        # 力矩上限(样本额定 1.91 N·m)
    max_duration_s: float = 30.0      # 单次指令时长上限
    max_move_rad: float = 4.0 * pi    # 单次位置步长上限(输出轴, 2 圈)
    max_temp_c: float = 60.0          # 运行中温度跳闸点
    overspeed_factor: float = 1.5     # 超速跳闸 = max(目标 x factor, 目标 + margin)
    overspeed_margin_rpm: float = 15.0
    torque_trip_rpm: float = 30.0     # 力矩模式没有速度目标, 用固定阈值跳闸


#: 绝对上限: 命令行的 `--max-*` 只能在上限以内调整, 任何参数都突破不了
CEILING = Limits(
    max_rpm=500.0,          # 样本输出轴最大 482.6 rpm
    max_torque_nm=2.0,      # 额定 1.91 N·m
    max_duration_s=120.0,
    max_move_rad=100.0 * pi,
    max_temp_c=70.0,        # 过温告警阈值配置项 0x20 实测 80 ℃
)

_MAX_FIELDS = ("max_rpm", "max_torque_nm", "max_duration_s", "max_move_rad", "max_temp_c")


def sanitize_limits(base: Limits | None = None, **overrides: float) -> Limits:
    """在 `base` 上应用覆盖值, 并夹到绝对上限以内. 非正数或非有限值视为参数错误."""
    values = asdict(base or Limits())
    for key, value in overrides.items():
        if key not in _MAX_FIELDS:
            raise ConfigError(f"未知的限值项: {key}")
        value = float(value)
        if not isfinite(value) or value <= 0:
            raise ConfigError(f"限值 {key} 必须为正数, 实际 {value}")
        values[key] = min(value, float(getattr(CEILING, key)))
    return replace(Limits(), **values)


def overspeed_trip_rpm(target_rpm: float, limits: Limits) -> float:
    """速度/位置模式的超速跳闸阈值.

    空载低速下速度环会越过目标(docs/05 §1 实测 5 RPM 目标峰值 11.1), 故阈值取
    "目标 x factor" 与 "目标 + margin" 中较大者, 再受绝对转速上限约束.
    """
    target = abs(float(target_rpm))
    return min(max(target * limits.overspeed_factor, target + limits.overspeed_margin_rpm), CEILING.max_rpm)
