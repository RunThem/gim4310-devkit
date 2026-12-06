"""GIM 协议帧编解码([GIM §3.2], 表 4/5, §3.2.7).

本模块是**纯函数层**: 负责把数值变成 8 字节帧, 把应答帧变回数值.
它不知道总线的存在, 也不判断该不该发.
字节序: LSB(DATA0 为最低字节)[GIM 表 2].
帧长: DLC = 8, 标准数据帧 [GIM 表 1].
"""

from __future__ import annotations

import struct

from .errors import ConfigError, ProtocolError
from .models import (
    CONFIG_FLOAT,
    POSITION_MIN_RAD,
    POSITION_SPAN_RAD,
    SPEED_MIN_RAD_S,
    SPEED_SPAN_RAD_S,
    TORQUE_SCALE_NM_PER_UNIT,
    Feedback,
    ModelParams,
)

FRAME_LEN = 8
MAX_CAN_ID = 0x7FF  # 标准帧 11 位
MAX_DURATION_MS = 0xFFFFFF  # 24 位


# --- 命令字(表 4; 0xB5 仅见于 §3.2.18)-------------------------------------
CMD_RESET_CONFIG = 0x81
CMD_REFRESH_CONFIG = 0x82
CMD_WRITE_CONFIG = 0x83
CMD_READ_CONFIG = 0x84
CMD_START = 0x91
CMD_STOP = 0x92
CMD_TORQUE = 0x93
CMD_SPEED = 0x94
CMD_POSITION = 0x95
CMD_COMBINED = 0x96  # 手册标注暂不支持 [GIM §3.2.10]
CMD_ABORT = 0x97
CMD_WRITE_PARAM = 0xA1
CMD_READ_PARAM = 0xA2
CMD_VERSION = 0xB1
CMD_FAULT = 0xB2
CMD_CLEAR_FAULT = 0xB3
CMD_INDICATOR = 0xB4
CMD_CALIBRATE = 0xB5
CMD_UPGRADE = 0xC1

# 应答中 RES 字节的位置--各命令不同, 取错位置会把载荷当响应码
RES_INDEX: dict[int, int] = {
    CMD_RESET_CONFIG: 1,
    CMD_REFRESH_CONFIG: 1,
    CMD_WRITE_CONFIG: 3,
    CMD_READ_CONFIG: 3,
    CMD_START: 1,
    CMD_STOP: 1,
    CMD_TORQUE: 1,
    CMD_SPEED: 1,
    CMD_POSITION: 1,
    CMD_ABORT: 1,
    CMD_WRITE_PARAM: 2,
    CMD_READ_PARAM: 2,
    CMD_VERSION: 1,
    CMD_FAULT: 1,
    CMD_CLEAR_FAULT: 1,
    CMD_INDICATOR: 2,
    CMD_CALIBRATE: 2,
    CMD_UPGRADE: 1,
}

# [GIM §3.2.18] 电驱应答首字节印为 0xB4, 与获取指标项冲突, 两值都容忍
RESPONSE_ALIASES: dict[int, tuple[int, ...]] = {
    CMD_CALIBRATE: (CMD_CALIBRATE, CMD_INDICATOR),
}

RESPONSE_CODES: dict[int, str] = {
    0x00: "成功",
    0x01: "失败",
    0x02: "失败: 未知命令",
    0x03: "失败: 未知 ID",
    0x04: "失败: 只读寄存器",
    0x05: "失败: 未知寄存器",
    0x06: "失败: 字符串格式",
    0x07: "失败: 数据类型错误",
    0x0B: "失败: 只写寄存器",
}


def describe_res(code: int) -> str:
    return RESPONSE_CODES.get(int(code), f"未定义响应码 0x{int(code):02X}")


def response_commands(cmd: int) -> tuple[int, ...]:
    """某请求命令可接受的应答首字节集合."""
    return RESPONSE_ALIASES.get(int(cmd), (int(cmd),))


# --- 帧构造工具 --------------------------------------------------------------
def make_frame(*values: int) -> bytes:
    """按 BYTE0..BYTE7 构造 8 字节帧, 逐字节做范围检查."""
    if len(values) != FRAME_LEN:
        raise ConfigError(f"帧必须为 {FRAME_LEN} 字节, 实际 {len(values)} 字节")
    out = bytearray(FRAME_LEN)
    for index, value in enumerate(values):
        v = int(value)
        if not 0 <= v <= 0xFF:
            raise ConfigError(f"BYTE{index} 越界: 0x{v:X}")
        out[index] = v
    return bytes(out)


def check_frame(frame: bytes) -> bytes:
    data = bytes(frame)
    if len(data) != FRAME_LEN:
        raise ProtocolError(f"帧长必须为 {FRAME_LEN} 字节, 实际 {len(data)} 字节")
    return data


def check_can_id(can_id: int) -> int:
    can_id = int(can_id)
    if not 0 <= can_id <= MAX_CAN_ID:
        raise ConfigError(f"CAN ID 越界: 0x{can_id:X}(标准帧 11 位, 上限 0x7FF)")
    return can_id


def hexdump(data: bytes | None) -> str:
    """`B1 00 00 00 00 00 00 00` 形式, 便于日志比对."""
    if not data:
        return ""
    return " ".join(f"{byte:02X}" for byte in bytes(data))


def _u32_le(value: int) -> bytes:
    return struct.pack("<I", int(value) & 0xFFFFFFFF)


def _f32_le(value: float) -> bytes:
    return struct.pack("<f", float(value))


def _duration_bytes(duration_ms: int) -> tuple[int, int, int]:
    duration_ms = int(duration_ms)
    if not 0 <= duration_ms <= MAX_DURATION_MS:
        raise ConfigError(f"Duration 必须是 0..{MAX_DURATION_MS} ms 的 24 位整数")
    return duration_ms & 0xFF, (duration_ms >> 8) & 0xFF, (duration_ms >> 16) & 0xFF


# --- 只读请求帧(白名单内, 全部可在无写副作用的前提下发送)--------------------
def encode_get_version() -> bytes:
    """`B1 00 00 00 00 00 00 00` [GIM §3.2.14]."""
    return make_frame(CMD_VERSION, 0, 0, 0, 0, 0, 0, 0)


def encode_get_fault() -> bytes:
    """`B2 00 00 00 00 00 00 00` [GIM §3.2.15]."""
    return make_frame(CMD_FAULT, 0, 0, 0, 0, 0, 0, 0)


def encode_read_config(conf_type: int, conf_id: int) -> bytes:
    """`84 <ConfType> <ConfID> 00 00 00 00 00` [GIM §3.2.4]."""
    if conf_type not in (0x00, 0x01):
        raise ConfigError(f"ConfType 只能为 0x00/0x01, 实际 0x{conf_type:02X}")
    return make_frame(CMD_READ_CONFIG, conf_type, conf_id, 0, 0, 0, 0, 0)


def encode_read_param(para_id: int) -> bytes:
    """`A2 <ParaID> 00 00 00 00 00 00` [GIM §3.2.13]."""
    return make_frame(CMD_READ_PARAM, para_id, 0, 0, 0, 0, 0, 0)


def encode_read_indicator(ind_id: int) -> bytes:
    """`B4 <IndID> 00 00 00 00 00 00` [GIM §3.2.17]."""
    return make_frame(CMD_INDICATOR, ind_id, 0, 0, 0, 0, 0, 0)


# --- 写入/控制帧编码 ---------------------------------------------------------
def encode_write_config(conf_type: int, conf_id: int, value: int | float) -> bytes:
    """修改配置项 [GIM §3.2.3]. 应答 RES 在 BYTE3."""
    if conf_type == CONFIG_FLOAT:
        payload = _f32_le(float(value))
    elif conf_type == 0x00:
        payload = struct.pack("<i", int(value))
    else:
        raise ConfigError(f"ConfType 只能为 0x00/0x01, 实际 0x{conf_type:02X}")
    return make_frame(CMD_WRITE_CONFIG, conf_type, conf_id, 0, *payload)


def encode_write_param(para_id: int, value: int) -> bytes:
    """修改参数项, 32 位无符号整数 [GIM §3.2.12]. 应答 RES 在 BYTE2."""
    value = int(value)
    if not 0 <= value <= 0xFFFFFFFF:
        raise ConfigError("参数值必须是 32 位无符号整数")
    return make_frame(CMD_WRITE_PARAM, para_id, 0, 0, *struct.pack("<I", value))


def encode_refresh_config() -> bytes:
    """刷新配置, 使已修改的配置项生效 [GIM §3.2.2]."""
    return make_frame(CMD_REFRESH_CONFIG, 0, 0, 0, 0, 0, 0, 0)


def encode_reset_config() -> bytes:
    """重置配置: 全部配置项回默认值 [GIM §3.2.1]. 破坏性."""
    return make_frame(CMD_RESET_CONFIG, 0, 0, 0, 0, 0, 0, 0)


def encode_start() -> bytes:
    """启动电机 [GIM §3.2.5]."""
    return make_frame(CMD_START, 0, 0, 0, 0, 0, 0, 0)


def encode_stop() -> bytes:
    """停止电机 [GIM §3.2.6]. 安全帧."""
    return make_frame(CMD_STOP, 0, 0, 0, 0, 0, 0, 0)


def encode_abort() -> bytes:
    """中止当前控制指令 [GIM §3.2.11]. 安全帧."""
    return make_frame(CMD_ABORT, 0, 0, 0, 0, 0, 0, 0)


def encode_clear_fault() -> bytes:
    """消除异常 [GIM §3.2.16]. 异常态下电驱拒绝响应一切指令, 只有它能恢复."""
    return make_frame(CMD_CLEAR_FAULT, 0, 0, 0, 0, 0, 0, 0)


def encode_torque_control(torque_nm: float, duration_ms: int) -> bytes:
    """力矩控制, float32 N·m + 24 位时长 ms [GIM §3.2.7]."""
    return make_frame(CMD_TORQUE, *_f32_le(torque_nm), *_duration_bytes(duration_ms))


def encode_speed_control(speed_rpm: float, duration_ms: int) -> bytes:
    """速度控制, float32 输出轴 RPM + 24 位时长 ms [GIM §3.2.8].

    入参是输出轴 RPM, 与反馈和指标同口径; 电驱内部按 `0x11` 折算成电机侧转速再与
    `0x02` 比较, 超过 `0x02`/`0x11` 的命令会被拒绝并置 `0x04`, 见 docs/05 §1.
    """
    return make_frame(CMD_SPEED, *_f32_le(speed_rpm), *_duration_bytes(duration_ms))


def encode_position_control(pos_rad: float, duration_ms: int) -> bytes:
    """位置控制, float32 rad(多圈)+ 24 位时长 ms [GIM §3.2.9]."""
    return make_frame(CMD_POSITION, *_f32_le(pos_rad), *_duration_bytes(duration_ms))


def encode_calibrate(cali_type: int) -> bytes:
    """校准, 0=相序 / 1=编码器 [GIM §3.2.18]. 校准中电机自行转动."""
    if cali_type not in (0, 1):
        raise ConfigError("CaliType 只能为 0(相序)或 1(编码器)")
    return make_frame(CMD_CALIBRATE, cali_type, 0, 0, 0, 0, 0, 0)


def encode_upgrade_mode() -> bytes:
    """进入升级模式, 电驱不回复 [GIM §3.2.19]."""
    return make_frame(CMD_UPGRADE, 0, 0, 0, 0, 0, 0, 0)


# --- 应答解码 ----------------------------------------------------------------
def res_code(frame: bytes) -> int:
    """取应答帧中的 RES 字节(位置随命令而异)."""
    data = check_frame(frame)
    index = RES_INDEX.get(data[0], 1)
    return data[index]


def decode_version_reply(frame: bytes) -> int:
    """BYTE4..BYTE7 为 32 位无符号版本号 [GIM §3.2.14]."""
    data = check_frame(frame)
    if data[0] != CMD_VERSION:
        raise ProtocolError(f"期望 0xB1 应答, 实际首字节 0x{data[0]:02X}")
    return struct.unpack("<I", data[4:8])[0]


def decode_fault_reply(frame: bytes) -> int:
    """BYTE2 为 FaultNo [GIM §3.2.15].

    实测(2026-12-06): 该应答**只有前 3 字节有效**, BYTE4..7 是上一条应答残留的
    缓冲内容 -- 4 组交叉实验(前帧分别为 B1 版本 / A2 参数 / B4 温度 / B4 角度)
    中, B2 的尾 4 字节每次都逐字节等于前帧的尾 4 字节. 故此处只取 BYTE2,
    **不得**把尾 4 字节当数据解析.
    """
    data = check_frame(frame)
    if data[0] != CMD_FAULT:
        raise ProtocolError(f"期望 0xB2 应答, 实际首字节 0x{data[0]:02X}")
    return data[2]


def decode_config_value(frame: bytes, conf_type: int) -> int | float:
    """取配置项值: ConfType=0x00 → int32, 0x01 → float32 [GIM §3.2.3/3.2.4]."""
    data = check_frame(frame)
    payload = data[4:8]
    if conf_type == CONFIG_FLOAT:
        return struct.unpack("<f", payload)[0]
    return struct.unpack("<i", payload)[0]


def decode_param_value(frame: bytes) -> int:
    """参数项为 32 位无符号整数 [GIM §3.2.12]."""
    return struct.unpack("<I", check_frame(frame)[4:8])[0]


def decode_indicator_value(frame: bytes, ind_id: int | None = None) -> float:
    """指标项为 IEEE 单精度浮点 [GIM §3.2.17].

    应答 BYTE1 回显 IndID. 给出 `ind_id` 时校验回显, 避免把迟到的上一条指标
    应答当成本条解析(超时后电驱可能补发上一条应答).
    """
    data = check_frame(frame)
    if data[0] != CMD_INDICATOR:
        raise ProtocolError(f"期望 0xB4 应答, 实际首字节 0x{data[0]:02X}")
    if ind_id is not None and data[1] != int(ind_id) & 0xFF:
        raise ProtocolError(
            f"指标应答回显不符: 请求 0x{int(ind_id):02X}, 应答 0x{data[1]:02X}"
        )
    return struct.unpack("<f", data[4:8])[0]


def decode_feedback(frame: bytes, model: ModelParams | None = None) -> Feedback:
    """解包 0x93/0x94/0x95 应答: RES, Temp, Pos0, Pos1, ST0, ST1, ST2.

    位域拼装(速度/力矩见 [GIM §3.2.7]; 位置按实机):
        pos_int    = Pos1 << 8 | Pos0        (BYTE3 低字节在前)
        speed_int  = ST0 << 4 | ST1[7:4]
        torque_int = ST1[3:0] << 8 | ST2

    位置字节序与手册公式相反, 已实机定案(docs/05 §2): 静止与运动两处采样, 按"低字节在前"
    解出的位置与同一时刻指标 `0x13` 相差不超过 9 个 LSB(0.003 rad, 读数间隔内轴仍在转动),
    按手册公式则分别相差 11.97 rad 与 0.78 rad.
    速度与力矩位域按手册公式与指标 `0x14` 一致(运动中 18.04 对 18.28 RPM), 高低位对调则不符.
    """
    data = check_frame(frame)
    if data[0] not in (CMD_TORQUE, CMD_SPEED, CMD_POSITION):
        raise ProtocolError(f"0x{data[0]:02X} 不是控制帧应答, 无法按反馈解包")

    res = data[1]
    temp_c = data[2]
    pos_int = (data[4] << 8) | data[3]
    st0, st1, st2 = data[5], data[6], data[7]
    speed_int = (st0 << 4) | (st1 >> 4)
    torque_int = ((st1 & 0x0F) << 8) | st2

    pos_rad = pos_int * POSITION_SPAN_RAD / 65535.0 + POSITION_MIN_RAD
    speed_rad_s = speed_int * SPEED_SPAN_RAD_S / 4095.0 + SPEED_MIN_RAD_S

    torque_nm: float | None = None
    note = ""
    if model is None:
        note = "未提供减速比/转矩常数, 力矩码值不换算为 N·m(AGENTS §2.3-4)"
    else:
        full_scale = TORQUE_SCALE_NM_PER_UNIT * model.torque_constant_nm_per_a * model.gear_ratio
        torque_nm = torque_int * (2.0 * full_scale) / 4095.0 - full_scale
        note = f"力矩量程 A = 225×Kt×GR = {full_scale:.3f} N·m, LSB = {2 * full_scale / 4095:.4f} N·m"

    return Feedback(
        command=data[0],
        res_code=res,
        temp_c=temp_c,
        pos_int=pos_int,
        pos_rad=pos_rad,
        speed_int=speed_int,
        speed_rad_s=speed_rad_s,
        torque_int=torque_int,
        torque_nm=torque_nm,
        note=note,
    )
