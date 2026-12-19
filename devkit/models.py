"""协议数据模型与编号注册表.

所有编号, 名称, 单位, 量程常数均取自 `docs/03-GIM协议参考.md`:
表 6(ConfType), 表 7(配置项), 表 8(参数项), 表 9(异常), 表 10(指标项).
量化公式只出现在 `frames.py`, 本模块仅存放常数与数据类(AGENTS §9).
"""

from __future__ import annotations

from dataclasses import dataclass
from math import pi

# --- 量化常数([GIM §3.2.7])------------------------------------------------
POSITION_SPAN_RAD = 25.0        # 16 位位置的跨度: ±12.5 rad
POSITION_MIN_RAD = -12.5
SPEED_SPAN_RAD_S = 130.0        # 12 位速度的跨度: ±65(手册标注 rad/s)
SPEED_MIN_RAD_S = -65.0
TORQUE_SCALE_NM_PER_UNIT = 225.0  # 力矩量程系数 A = 225 * Kt * GR

CONFIG_INT = 0x00    # 32 位有符号整数
CONFIG_FLOAT = 0x01  # 32 位 IEEE 单精度浮点


# --- 数据类 -----------------------------------------------------------------
@dataclass(frozen=True)
class ConfigSpec:
    conf_type: int
    conf_id: int
    name: str
    unit: str = ""
    position_16bit: bool = False
    note: str = ""

    @property
    def key(self) -> str:
        return f"0x{self.conf_type:02X}/0x{self.conf_id:02X}"

    @property
    def readonly(self) -> bool:
        return self.conf_id == 0x15 and self.conf_type == CONFIG_INT


@dataclass(frozen=True)
class ParamSpec:
    para_id: int
    name: str
    unit: str = ""
    note: str = ""


@dataclass(frozen=True)
class IndicatorSpec:
    ind_id: int
    name: str
    unit: str = ""
    note: str = ""


@dataclass(frozen=True)
class ModelParams:
    """力矩换算所需的机型参数(AGENTS §2.3-4: 缺这两项不得解释力矩反馈)."""

    gear_ratio: float
    torque_constant_nm_per_a: float

    @property
    def torque_full_scale_nm(self) -> float:
        """12 位力矩码的量程 A = 225 * Kt * GR([MIT §1.1])."""
        return TORQUE_SCALE_NM_PER_UNIT * self.torque_constant_nm_per_a * self.gear_ratio

    @property
    def torque_lsb_nm(self) -> float:
        return 2.0 * self.torque_full_scale_nm / 4095.0

    def torque_nm_from_raw(self, torque_int: int) -> float:
        """把 12 位力矩码换算为 N·m(唯一换算公式)."""
        return int(torque_int) * self.torque_lsb_nm - self.torque_full_scale_nm


@dataclass
class Feedback:
    """控制帧应答中的 7 字节状态([GIM §3.2.7])."""

    command: int
    res_code: int
    temp_c: int
    pos_int: int
    pos_rad: float
    speed_int: int
    speed_rad_s: float
    torque_int: int
    torque_nm: float | None = None
    note: str = ""

    @property
    def speed_rpm(self) -> float:
        """把手册标注的 rad/s 折算成 RPM, 仅用于对照([AGENTS §6-4] 单位存疑)."""
        return self.speed_rad_s * 60.0 / (2.0 * pi)


# --- 表 7 配置项 -------------------------------------------------------------
CONFIG_SPECS: tuple[ConfigSpec, ...] = (
    # ConfType = 0x00: 32 位有符号整数
    ConfigSpec(CONFIG_INT, 0x00, "极对数"),
    ConfigSpec(CONFIG_INT, 0x01, "额定电流", "A"),
    ConfigSpec(CONFIG_INT, 0x02, "最大转速", "RPM"),
    ConfigSpec(CONFIG_INT, 0x06, "额定电压", "V"),
    ConfigSpec(CONFIG_INT, 0x07, "PWM 频率", "Hz", note="重启后生效"),
    ConfigSpec(CONFIG_INT, 0x08, "电流环默认 KP"),
    ConfigSpec(CONFIG_INT, 0x09, "电流环默认 KI"),
    ConfigSpec(CONFIG_INT, 0x0C, "速度环默认 KP"),
    ConfigSpec(CONFIG_INT, 0x0D, "速度环默认 KI"),
    ConfigSpec(CONFIG_INT, 0x0E, "位置环默认 KP"),
    ConfigSpec(CONFIG_INT, 0x0F, "位置环默认 KI"),
    ConfigSpec(CONFIG_INT, 0x10, "位置环默认 KD"),
    ConfigSpec(CONFIG_INT, 0x11, "减速比", note="力矩换算前提"),
    ConfigSpec(CONFIG_INT, 0x12, "电驱 CAN ID", note="修改后需按新 ID 重连"),
    ConfigSpec(CONFIG_INT, 0x13, "上位机 CAN ID"),
    ConfigSpec(
        CONFIG_INT, 0x14, "零点位置(输出轴)", "int",
        position_16bit=True,
        note="16 位; 全周映射 pos*2π/65536, 与运行反馈的 25 rad 映射不是同一坐标系",
    ),
    ConfigSpec(
        CONFIG_INT, 0x15, "断电位置(输出轴)", "int",
        position_16bit=True,
        note="16 位只读; 换算同 0x14",
    ),
    ConfigSpec(CONFIG_INT, 0x16, "过压门限", "V"),
    ConfigSpec(CONFIG_INT, 0x17, "低压门限", "V"),
    ConfigSpec(CONFIG_INT, 0x18, "CAN 波特率(档位)", note="默认 1000000, 实测对应 1 Mbps; 编码含义见 docs/03"),
    ConfigSpec(CONFIG_INT, 0x19, "弱磁默认 KP"),
    ConfigSpec(CONFIG_INT, 0x1A, "弱磁默认 KI"),
    ConfigSpec(CONFIG_INT, 0x1C, "CAN 协议", note="0=GIM(默认), 1=MIT"),
    ConfigSpec(CONFIG_INT, 0x20, "过温告警阈值", "℃"),
    # ConfType = 0x01: 32 位浮点
    ConfigSpec(CONFIG_FLOAT, 0x00, "相间电阻", "Ω"),
    ConfigSpec(CONFIG_FLOAT, 0x01, "相间电感", "H"),
    ConfigSpec(CONFIG_FLOAT, 0x02, "反电动势常数", "Vrms/kRPM"),
    ConfigSpec(CONFIG_FLOAT, 0x03, "转矩常数", "N·m/A", note="力矩换算前提"),
    ConfigSpec(CONFIG_FLOAT, 0x04, "采样电阻阻值", "Ω"),
    ConfigSpec(CONFIG_FLOAT, 0x05, "采样放大增益"),
)

CONFIG_INDEX: dict[tuple[int, int], ConfigSpec] = {(s.conf_type, s.conf_id): s for s in CONFIG_SPECS}

# 开机自检/安全相关的最小配置集合(AGENTS §7 第 5, 6 步)
SAFETY_CONFIG_IDS: tuple[int, ...] = (0x16, 0x17, 0x20, 0x01, 0x02)
MODEL_CONFIG_IDS: tuple[int, ...] = (0x11, 0x00)

# --- 表 8 参数项 -------------------------------------------------------------
PARAM_SPECS: tuple[ParamSpec, ...] = (
    ParamSpec(0x00, "电流环 KP"),
    ParamSpec(0x01, "电流环 KI"),
    ParamSpec(0x02, "速度环 KP"),
    ParamSpec(0x03, "速度环 KI"),
    ParamSpec(0x04, "位置环 KP"),
    ParamSpec(0x05, "位置环 KI"),
    ParamSpec(0x06, "位置环 KD"),
    ParamSpec(0x07, "弱磁 KP"),
    ParamSpec(0x08, "弱磁 KI"),
)

PARAM_INDEX: dict[int, ParamSpec] = {p.para_id: p for p in PARAM_SPECS}

# --- 表 10 指标项 ------------------------------------------------------------
INDICATOR_SPECS: tuple[IndicatorSpec, ...] = (
    IndicatorSpec(
        0x00, "母线电压", "V",
        note="固件 0x21 不更新, 恒读 2.552772 V; 不可用于保护或功率计算",
    ),
    IndicatorSpec(0x01, "板载温度", "℃"),
    IndicatorSpec(0x02, "电机温度", "℃"),
    IndicatorSpec(
        0x03, "功率", "W",
        note="固件 0x21 不更新, 恒读 0 W; 不可用于功率计算",
    ),
    IndicatorSpec(0x04, "Ia 电流", "A"),
    IndicatorSpec(0x05, "Ib 电流", "A"),
    IndicatorSpec(0x06, "Ic 电流", "A"),
    IndicatorSpec(0x07, "Ialpha 电流", "A"),
    IndicatorSpec(0x08, "Ibeta 电流", "A"),
    IndicatorSpec(0x09, "Iq 电流", "A"),
    IndicatorSpec(0x0A, "Id 电流", "A"),
    IndicatorSpec(0x0B, "Iq 目标电流", "A"),
    IndicatorSpec(0x0C, "Id 目标电流", "A"),
    IndicatorSpec(0x0D, "Vq 电压", "V"),
    IndicatorSpec(0x0E, "Vd 电压", "V"),
    IndicatorSpec(0x0F, "Valpha 电压", "V"),
    IndicatorSpec(0x10, "Vbeta 电压", "V"),
    IndicatorSpec(0x11, "转子电角", "rad"),
    IndicatorSpec(0x12, "转子机械角", "rad"),
    IndicatorSpec(0x13, "输出轴机械角", "rad"),
    IndicatorSpec(
        0x14, "输出轴转速", "RPM",
        note="float32, 量程不受 12 位反馈限制, 高速闭环应优先用它",
    ),
    IndicatorSpec(0x15, "输出功率", "W"),
)

INDICATOR_INDEX: dict[int, IndicatorSpec] = {i.ind_id: i for i in INDICATOR_SPECS}

# 默认快照读取的指标(AGENTS §7 第 7 步)
DEFAULT_INDICATOR_IDS: tuple[int, ...] = (0x00, 0x01, 0x02, 0x13, 0x14)

# 运动监视与协议闸门直接引用的编号
IND_VBUS = 0x00
IND_BOARD_TEMP = 0x01
IND_MOTOR_TEMP = 0x02
IND_IQ = 0x09
IND_VQ = 0x0D
IND_OUTPUT_ANGLE = 0x13   # 输出轴机械角, rad, 多圈
IND_OUTPUT_RPM = 0x14     # 输出轴转速, RPM, float32

CONF_INT = CONFIG_INT
CONF_FLOAT = CONFIG_FLOAT
CONF_POLE_PAIRS = 0x00
CONF_RATED_CURRENT = 0x01
CONF_MAX_MOTOR_RPM = 0x02
CONF_GEAR_RATIO = 0x11
CONF_DRIVE_ID = 0x12
CONF_HOST_ID = 0x13
CONF_ZERO_POS = 0x14
CONF_BITRATE = 0x18
CONF_PROTOCOL = 0x1C
CONF_TORQUE_CONSTANT = 0x03   # ConfType = 0x01


def config_key(conf_type: int, conf_id: int) -> str:
    """配置项在 Reading / JSON 中的稳定键名."""
    return f"config.{int(conf_type):02X}.{int(conf_id):02X}"

# --- 表 9 异常码 -------------------------------------------------------------
FAULT_BITS: tuple[tuple[int, str], ...] = (
    (0x01, "FOC 频率过高"),
    (0x02, "过压"),
    (0x04, "欠压"),
    (0x08, "过温"),
    (0x10, "启动失败"),
    (0x40, "过流"),
    (0x80, "软件异常"),
)


def config_position_to_rad(position_int: int) -> float:
    """配置项零点/断电位置的 16 位值 → rad([GIM §3.2.3], 全周映射)."""
    return (int(position_int) & 0xFFFF) * 2.0 * pi / 65536.0


def describe_fault(fault_no: int) -> str:
    """异常码 → 人类可读文本(按位或组合)."""
    fault_no = int(fault_no) & 0xFF
    if fault_no == 0:
        return "无异常"
    return " + ".join(text for mask, text in FAULT_BITS if fault_no & mask) or f"未定义异常 0x{fault_no:02X}"


def config_spec(conf_type: int, conf_id: int) -> ConfigSpec | None:
    return CONFIG_INDEX.get((int(conf_type), int(conf_id)))


def param_spec(para_id: int) -> ParamSpec | None:
    return PARAM_INDEX.get(int(para_id))


def indicator_spec(ind_id: int) -> IndicatorSpec | None:
    return INDICATOR_INDEX.get(int(ind_id))
