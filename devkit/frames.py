"""GIM 协议帧编解码([GIM §3.2], 表 4/5, §3.2.7).

本模块是**纯函数层**: 负责把数值变成 8 字节帧, 把应答帧变回数值.
它不知道总线的存在, 也不判断该不该发.
字节序: LSB(DATA0 为最低字节)[GIM 表 2].
帧长: DLC = 8, 标准数据帧 [GIM 表 1].
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, replace
from typing import Callable

from .errors import ConfigError, ProtocolError
from .models import (
    CONFIG_FLOAT,
    POSITION_MIN_RAD,
    POSITION_SPAN_RAD,
    SPEED_MIN_RAD_S,
    SPEED_SPAN_RAD_S,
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

#: 协议里已定义的全部命令字(含手册标注暂不支持的 0x96).
KNOWN_COMMANDS: frozenset[int] = frozenset({
    CMD_RESET_CONFIG,
    CMD_REFRESH_CONFIG,
    CMD_WRITE_CONFIG,
    CMD_READ_CONFIG,
    CMD_START,
    CMD_STOP,
    CMD_TORQUE,
    CMD_SPEED,
    CMD_POSITION,
    CMD_COMBINED,
    CMD_ABORT,
    CMD_WRITE_PARAM,
    CMD_READ_PARAM,
    CMD_VERSION,
    CMD_FAULT,
    CMD_CLEAR_FAULT,
    CMD_INDICATOR,
    CMD_CALIBRATE,
    CMD_UPGRADE,
})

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


# --- 应答契约与解码 ----------------------------------------------------------
@dataclass(frozen=True)
class ReplyContext:
    """解码某条应答时需要的请求参数上下文."""

    conf_type: int | None = None
    conf_id: int | None = None
    para_id: int | None = None
    ind_id: int | None = None
    model: ModelParams | None = None
    res_code: int = 0


ReplyDecoder = Callable[[bytes, ReplyContext], object]


@dataclass(frozen=True)
class ReplySpec:
    """一条命令的完整应答契约: 可接受首字节, RES 位置与载荷解码器."""

    command: int
    headers: tuple[int, ...]
    res_index: int
    decode: ReplyDecoder


@dataclass(frozen=True)
class DecodedReply:
    """按命令契约校验并解码后的应答."""

    command: int
    header: int
    res_code: int
    frame: bytes
    value: object = None


def _decode_ack(data: bytes, ctx: ReplyContext) -> None:
    return None


def _decode_version(data: bytes, ctx: ReplyContext) -> int:
    """BYTE4..BYTE7 为 32 位无符号版本号 [GIM §3.2.14]."""
    return struct.unpack("<I", data[4:8])[0]


def _decode_fault(data: bytes, ctx: ReplyContext) -> int:
    """BYTE2 为 FaultNo [GIM §3.2.15].

    实测(2026-12-06): 该应答**只有前 3 字节有效**, BYTE4..7 是上一条应答残留的
    缓冲内容 -- 4 组交叉实验(前帧分别为 B1 版本 / A2 参数 / B4 温度 / B4 角度)
    中, B2 的尾 4 字节每次都逐字节等于前帧的尾 4 字节. 故此处只取 BYTE2,
    **不得**把尾 4 字节当数据解析.
    """
    return data[2]


def _decode_config(data: bytes, ctx: ReplyContext) -> int | float:
    """取配置项值: ConfType=0x00 → int32, 0x01 → float32 [GIM §3.2.3/3.2.4]."""
    if ctx.conf_type is None:
        raise ProtocolError("配置项应答解码需要 ConfType")
    if data[1] != int(ctx.conf_type) & 0xFF:
        raise ProtocolError(
            f"配置项应答 ConfType 回显不符: 请求 0x{int(ctx.conf_type):02X}, 应答 0x{data[1]:02X}"
        )
    if ctx.conf_id is not None and data[2] != int(ctx.conf_id) & 0xFF:
        raise ProtocolError(
            f"配置项应答 ConfID 回显不符: 请求 0x{int(ctx.conf_id):02X}, 应答 0x{data[2]:02X}"
        )
    payload = data[4:8]
    if ctx.conf_type == CONFIG_FLOAT:
        return struct.unpack("<f", payload)[0]
    return struct.unpack("<i", payload)[0]


def _decode_param(data: bytes, ctx: ReplyContext) -> int:
    """参数项为 32 位无符号整数 [GIM §3.2.12]."""
    if ctx.para_id is not None and data[1] != int(ctx.para_id) & 0xFF:
        raise ProtocolError(
            f"参数应答回显不符: 请求 0x{int(ctx.para_id):02X}, 应答 0x{data[1]:02X}"
        )
    return struct.unpack("<I", data[4:8])[0]


def _decode_indicator(data: bytes, ctx: ReplyContext) -> float:
    """指标项为 IEEE 单精度浮点 [GIM §3.2.17].

    应答 BYTE1 回显 IndID. 给出 `ind_id` 时校验回显, 避免把迟到的上一条指标
    应答当成本条解析(超时后电驱可能补发上一条应答).
    """
    if ctx.ind_id is not None and data[1] != int(ctx.ind_id) & 0xFF:
        raise ProtocolError(
            f"指标应答回显不符: 请求 0x{int(ctx.ind_id):02X}, 应答 0x{data[1]:02X}"
        )
    return struct.unpack("<f", data[4:8])[0]


def _decode_feedback(data: bytes, ctx: ReplyContext) -> Feedback:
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
    temp_c = data[2]
    pos_int = (data[4] << 8) | data[3]
    st0, st1, st2 = data[5], data[6], data[7]
    speed_int = (st0 << 4) | (st1 >> 4)
    torque_int = ((st1 & 0x0F) << 8) | st2

    pos_rad = pos_int * POSITION_SPAN_RAD / 65535.0 + POSITION_MIN_RAD
    speed_rad_s = speed_int * SPEED_SPAN_RAD_S / 4095.0 + SPEED_MIN_RAD_S

    torque_nm: float | None = None
    note = ""
    if ctx.model is None:
        note = "未提供减速比/转矩常数, 力矩码值不换算为 N·m(AGENTS §2.3-4)"
    else:
        full_scale_nm = ctx.model.torque_full_scale_nm
        torque_nm = torque_int * ctx.model.torque_lsb_nm - full_scale_nm
        note = (
            f"力矩量程 A = 225×Kt×GR = {full_scale_nm:.3f} N·m, "
            f"LSB = {ctx.model.torque_lsb_nm:.4f} N·m"
        )

    return Feedback(
        command=data[0],
        res_code=ctx.res_code,
        temp_c=temp_c,
        pos_int=pos_int,
        pos_rad=pos_rad,
        speed_int=speed_int,
        speed_rad_s=speed_rad_s,
        torque_int=torque_int,
        torque_nm=torque_nm,
        note=note,
    )


#: 每条命令唯一的应答契约. 新增命令只改这一张表.
REPLY_SPECS: dict[int, ReplySpec] = {
    CMD_RESET_CONFIG: ReplySpec(CMD_RESET_CONFIG, (CMD_RESET_CONFIG,), 1, _decode_ack),
    CMD_REFRESH_CONFIG: ReplySpec(CMD_REFRESH_CONFIG, (CMD_REFRESH_CONFIG,), 1, _decode_ack),
    CMD_WRITE_CONFIG: ReplySpec(CMD_WRITE_CONFIG, (CMD_WRITE_CONFIG,), 3, _decode_ack),
    CMD_READ_CONFIG: ReplySpec(CMD_READ_CONFIG, (CMD_READ_CONFIG,), 3, _decode_config),
    CMD_START: ReplySpec(CMD_START, (CMD_START,), 1, _decode_ack),
    CMD_STOP: ReplySpec(CMD_STOP, (CMD_STOP,), 1, _decode_ack),
    CMD_TORQUE: ReplySpec(CMD_TORQUE, (CMD_TORQUE,), 1, _decode_feedback),
    CMD_SPEED: ReplySpec(CMD_SPEED, (CMD_SPEED,), 1, _decode_feedback),
    CMD_POSITION: ReplySpec(CMD_POSITION, (CMD_POSITION,), 1, _decode_feedback),
    CMD_ABORT: ReplySpec(CMD_ABORT, (CMD_ABORT,), 1, _decode_ack),
    CMD_WRITE_PARAM: ReplySpec(CMD_WRITE_PARAM, (CMD_WRITE_PARAM,), 2, _decode_ack),
    CMD_READ_PARAM: ReplySpec(CMD_READ_PARAM, (CMD_READ_PARAM,), 2, _decode_param),
    CMD_VERSION: ReplySpec(CMD_VERSION, (CMD_VERSION,), 1, _decode_version),
    CMD_FAULT: ReplySpec(CMD_FAULT, (CMD_FAULT,), 1, _decode_fault),
    CMD_CLEAR_FAULT: ReplySpec(CMD_CLEAR_FAULT, (CMD_CLEAR_FAULT,), 1, _decode_ack),
    # [GIM §3.2.18] 电驱应答首字节印为 0xB4, 与获取指标项冲突, 两值都容忍
    CMD_CALIBRATE: ReplySpec(CMD_CALIBRATE, (CMD_CALIBRATE, CMD_INDICATOR), 2, _decode_ack),
    CMD_INDICATOR: ReplySpec(CMD_INDICATOR, (CMD_INDICATOR,), 2, _decode_indicator),
    CMD_UPGRADE: ReplySpec(CMD_UPGRADE, (CMD_UPGRADE,), 1, _decode_ack),
}


def reply_spec(cmd: int) -> ReplySpec:
    """取某请求命令的应答契约; 未登记的命令显式报错."""
    spec = REPLY_SPECS.get(int(cmd))
    if spec is None:
        raise ProtocolError(f"命令 0x{int(cmd):02X} 没有应答契约")
    return spec


def response_commands(cmd: int) -> tuple[int, ...]:
    """某请求命令可接受的应答首字节集合."""
    return reply_spec(cmd).headers


def _check_reply_header(spec: ReplySpec, data: bytes) -> None:
    if data[0] not in spec.headers:
        accepted = "/".join(f"0x{header:02X}" for header in spec.headers)
        raise ProtocolError(
            f"期望 0x{spec.command:02X} 应答({accepted}), 实际首字节 0x{data[0]:02X}"
        )


def res_code(frame: bytes, cmd: int | None = None) -> int:
    """取应答帧中的 RES 字节; 拒绝未登记首字节与歧义契约."""
    data = check_frame(frame)
    if cmd is not None:
        spec = reply_spec(cmd)
        _check_reply_header(spec, data)
        return data[spec.res_index]
    matches = [spec for spec in REPLY_SPECS.values() if data[0] in spec.headers]
    if not matches:
        raise ProtocolError(f"应答首字节 0x{data[0]:02X} 不在任何命令的应答契约中")
    indices = {spec.res_index for spec in matches}
    if len(indices) != 1:
        raise ProtocolError(f"应答首字节 0x{data[0]:02X} 对应多个契约, 需指定请求命令")
    return data[indices.pop()]


def decode_reply(
    cmd: int,
    frame: bytes,
    ctx: ReplyContext | None = None,
) -> DecodedReply:
    """单一应答解码入口: 查契约, 校验首字节, 按契约解码载荷."""
    spec = reply_spec(cmd)
    data = check_frame(frame)
    _check_reply_header(spec, data)
    res = data[spec.res_index]
    context = ReplyContext() if ctx is None else replace(ctx, res_code=res)
    value = spec.decode(data, context)
    return DecodedReply(spec.command, data[0], res, data, value)


def decode_version_reply(frame: bytes) -> int:
    """按 0xB1 契约解码版本号."""
    return decode_reply(CMD_VERSION, frame).value  # type: ignore[return-value]


def decode_fault_reply(frame: bytes) -> int:
    """按 0xB2 契约解码异常码."""
    return decode_reply(CMD_FAULT, frame).value  # type: ignore[return-value]


def decode_config_value(frame: bytes, conf_type: int) -> int | float:
    """按 0x84 契约解码配置项值."""
    return decode_reply(CMD_READ_CONFIG, frame, ReplyContext(conf_type=conf_type)).value  # type: ignore[return-value]


def decode_param_value(frame: bytes) -> int:
    """按 0xA2 契约解码参数项值."""
    return decode_reply(CMD_READ_PARAM, frame).value  # type: ignore[return-value]


def decode_indicator_value(frame: bytes, ind_id: int | None = None) -> float:
    """按 0xB4 契约解码指标项值."""
    return decode_reply(CMD_INDICATOR, frame, ReplyContext(ind_id=ind_id)).value  # type: ignore[return-value]


def decode_feedback(frame: bytes, model: ModelParams | None = None) -> Feedback:
    """按 0x93/0x94/0x95 契约解码控制反馈."""
    data = check_frame(frame)
    if data[0] not in (CMD_TORQUE, CMD_SPEED, CMD_POSITION):
        raise ProtocolError(f"0x{data[0]:02X} 不是控制帧应答, 无法按反馈解包")
    return decode_reply(data[0], data, ReplyContext(model=model)).value  # type: ignore[return-value]
