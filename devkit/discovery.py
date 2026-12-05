"""电驱 CAN ID 定位: 没有厂商上位机时的设备发现.

问题(AGENTS §6-7): GIM 严格请求-应答, 电驱不广播, 应答报文 ID 也未定义. 不知道
ID 就连第一帧都发不出去, 形成鸡生蛋. 被动监听永久无效(§1 实测 0 帧).

已知(AGENTS §10): 1 Mbps 下连发 20 帧, `CAN_GetStatus = 0x0` 且总线 ACTIVE,
说明**链路层有 ACK**--电驱在线且波特率正确, 无应答只可能指向 ID 或协议模式.

约束: 不能驱动电机. 而 AGENTS §8 Q3 未确认 `0x1C` 是 GIM 还是 MIT, 标准只读帧
尾部全 0, 在 MIT 解析下等于 `t = -A`(满负力矩, docs/03 §4). 所以**不能用 B1/B2
扫描**--见 `safety.DISCOVERY_PROBES` 里对探针帧的推导.

本模块只做两件事: 按给定 ID 段发探针帧, 收应答并判读; **不含任何控制/写入路径**.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

from . import frames
from .errors import TransportError
from .transport import Transport

#: 12 位力矩量的中点 = 2048 = 0x800, 由 BYTE6[3:0] = 0x8 与 BYTE7 = 0x00 拼出
TORQUE_NEUTRAL_INT = 0x800

#: 标准帧 11 位 ID 上限
MAX_CAN_ID = 0x7FF

#: 单轮连续发送失败达到该次数即中止: 说明总线无 ACK 或适配器掉线
MAX_CONSECUTIVE_SEND_ERRORS = 3


@dataclass(frozen=True)
class Probe:
    """一个探测帧及其在两种协议下的等效语义.

    `family` 决定安全判据:
    - `gim`: BYTE0 是只读命令字, 与 MIT 无关;
    - `mit_dynamic`: 纯位域动态帧, 必须 KP=KD=0 且力矩码为量程中点;
    - `mit_command`: MIT 特殊命令帧(如查询异常), 只读, 不进控制通道.
    """

    key: str
    frame: bytes
    family: str
    gim_meaning: str
    mit_meaning: str

    @property
    def hex(self) -> str:
        return frames.hexdump(self.frame)

    @property
    def mit_fields(self) -> tuple[int, int, int, int, int]:
        """MIT 位域展开: (pos, vel, kp, kd, t), 均为 12/16 位原始码值."""
        f = self.frame
        pos = (f[0] << 8) | f[1]
        vel = (f[2] << 4) | (f[3] >> 4)
        kp = ((f[3] & 0x0F) << 8) | f[4]
        kd = (f[5] << 4) | (f[6] >> 4)
        tau = ((f[6] & 0x0F) << 8) | f[7]
        return pos, vel, kp, kd, tau

    @property
    def torque_neutral(self) -> bool:
        """MIT 解析下是否为零力矩(KP=KD=0 且力矩码为中点)."""
        _, _, kp, kd, tau = self.mit_fields
        return kp == 0 and kd == 0 and tau == TORQUE_NEUTRAL_INT

    @property
    def safe(self) -> bool:
        """该探针是否可上总线: 动态帧必须零力矩, 其余为只读查询."""
        if self.family == "mit_dynamic":
            return self.torque_neutral
        return self.family in ("gim", "mit_command")


def _probe(frame: bytes) -> bytes:
    return frames.make_frame(*frame)


#: 探针顺序即优先级: 先发 GIM 语义下最可能被有效应答的, 再补 MIT 形态的两种.
#:
#: 第 4 个探针是为 GIM43/CyberBeast 驱动的 MIT 形态准备的: 该形态上位机统一发到
#: 仲裁 ID 0x00, 且未使能时可能不回动态帧状态, 但查询异常一定回.
PROBES: tuple[Probe, ...] = (
    Probe(
        "pole_pairs",
        _probe((0x84, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00)),
        "gim",
        "读配置项 0x00/0x00(极对数), 正常回 4 字节 int32",
        "pos=+0.39 rad, KP=KD=0, tau=0(无力矩)",
    ),
    Probe(
        "unknown_item",
        _probe((0x84, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00)),
        "gim",
        "读未知配置项 0x00/0x80, 正常回响应码 0x05",
        "pos=+0.39 rad, vel=0, KP=KD=0, tau=0(无力矩)",
    ),
    Probe(
        "zero_frame",
        _probe((0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00)),
        "mit_dynamic",
        "未知命令 0x80, 正常回响应码 0x02",
        "pos=0, vel=0, KP=KD=0, tau=0(全零帧)",
    ),
    Probe(
        "mit_fault_query",
        _probe((0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0xFB)),
        "mit_command",
        "未知命令 0xFF, 正常回响应码 0x02",
        "查询异常(F_CMD=0x00 != 0xFF, 只读), 异常号在应答 BYTE1",
    ),
)


@dataclass
class Hit:
    """一次命中的完整现场, 供离线复核."""

    probe_key: str
    target_id: int
    reply_id: int
    data: bytes
    latency_ms: float

    @property
    def reply_hex(self) -> str:
        return frames.hexdump(self.data)

    @property
    def kind(self) -> str:
        """应答形态判读."""
        data = self.data
        if len(data) == 6:
            return "MIT 状态帧(6 字节)"
        if len(data) == frames.FRAME_LEN:
            cmd = data[0]
            if cmd == 0x84:
                res = data[3]
                return f"GIM 配置应答(RES=0x{res:02X} {frames.describe_res(res)})"
            if cmd == 0x80:
                res = data[1]
                return f"GIM 未知命令应答(RES=0x{res:02X} {frames.describe_res(res)})"
            if cmd == 0xFF:
                return f"MIT 异常应答(异常号 0x{data[1]:02X})"
            if cmd < 0x80:
                # GIM43/CyberBeast 形态: 电驱用 0x00 + Driver ID 回 8 字节状态帧
                return f"疑似 MIT 状态帧(8 字节, BYTE0=0x{cmd:02X} 疑为 Driver ID)"
            return f"GIM 应答(命令字 0x{cmd:02X})"
        return f"未知长度 {len(data)} 字节"


@dataclass
class ScanResult:
    """一次扫描的统计与命中."""

    hits: list[Hit] = field(default_factory=list)
    probes_sent: int = 0
    scan_ids: list[int] = field(default_factory=list)
    elapsed_s: float = 0.0
    aborted: str = ""

    @property
    def found(self) -> bool:
        return bool(self.hits)

    @property
    def best_id(self) -> int | None:
        """优先取应答仲裁 ID 与目标 ID 一致的那次命中."""
        for hit in self.hits:
            if hit.reply_id == hit.target_id:
                return hit.target_id
        return self.hits[0].target_id if self.hits else None


def parse_id_range(text: str) -> list[int]:
    """解析 `1-100` / `0x01-0x64` / `1,3,5` / `1` 形式的 ID 列表."""
    raw = str(text).strip()
    ids: list[int] = []
    for part in raw.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part[1:]:  # 允许负号不参与切分, 但 ID 本就非负
            lo_text, hi_text = part.split("-", 1)
            lo, hi = _parse_int(lo_text), _parse_int(hi_text)
            if lo > hi:
                lo, hi = hi, lo
            ids.extend(range(lo, hi + 1))
        else:
            ids.append(_parse_int(part))
    unique: list[int] = []
    seen: set[int] = set()
    for value in ids:
        if not 0 <= value <= MAX_CAN_ID:
            raise ValueError(f"CAN ID 越界: {value}(标准帧上限 0x{MAX_CAN_ID:03X})")
        if value not in seen:
            seen.add(value)
            unique.append(value)
    if not unique:
        raise ValueError(f"空 ID 段: {text}")
    return unique


def _parse_int(text: str) -> int:
    raw = str(text).strip()
    return int(raw, 0) if raw.lower().startswith("0x") else int(raw)


def _drain(transport: Transport, max_frames: int = 32) -> int:
    """清空接收队列, 避免把上一轮迟到的应答算作本轮命中."""
    dropped = 0
    for _ in range(max_frames):
        if transport.recv(0) is None:
            break
        dropped += 1
    return dropped


def scan(
    transport: Transport,
    scan_ids: list[int],
    *,
    probes: tuple[Probe, ...] = PROBES,
    per_id_timeout_s: float = 0.004,
    max_hits: int = 1,
    progress=None,
) -> ScanResult:
    """按 `probes` 轮次遍历 `scan_ids`, 命中即停.

    每帧只发一次, 不重试: 扫描的目的是"找出应答者", 不是"确保应答". 重试会把
    单帧的错失概率叠成整段扫描的时长, 也会让日志难以对账.

    发送抛 `TransportError` 时累计计数, 连续 `MAX_CONSECUTIVE_SEND_ERRORS` 次即中止
    (典型原因: 总线无 ACK / 适配器拔出 / 波特率不符导致帧根本不上线).
    """
    result = ScanResult(scan_ids=list(scan_ids))
    started = time.monotonic()
    consecutive_errors = 0

    for probe in probes:
        if not probe.safe:  # 自检: 任何不满足安全判据的探针都不许上总线
            raise AssertionError(f"探针 {probe.key} 不满足安全判据({probe.family}), 拒绝扫描")
        for target in scan_ids:
            _drain(transport)
            sent_at = time.monotonic()
            try:
                transport.send(target, probe.frame)
                consecutive_errors = 0
            except TransportError as exc:
                consecutive_errors += 1
                if consecutive_errors >= MAX_CONSECUTIVE_SEND_ERRORS:
                    result.aborted = f"连续 {consecutive_errors} 次发送失败, 疑似无 ACK: {exc}"
                    result.elapsed_s = time.monotonic() - started
                    return result
                continue

            result.probes_sent += 1
            deadline = sent_at + per_id_timeout_s
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                incoming = transport.recv(remaining)
                if incoming is None:
                    break
                if incoming.timestamp and incoming.timestamp < sent_at - 1e-3:
                    continue  # 时间戳早于本次发送, 属残留
                result.hits.append(
                    Hit(
                        probe_key=probe.key,
                        target_id=target,
                        reply_id=incoming.arbitration_id,
                        data=incoming.data,
                        latency_ms=(time.monotonic() - sent_at) * 1000.0,
                    )
                )
                if len(result.hits) >= max_hits:
                    result.elapsed_s = time.monotonic() - started
                    return result
            if progress is not None:
                progress(probe, target)

    result.elapsed_s = time.monotonic() - started
    return result


def format_probe_table(probes: tuple[Probe, ...] = PROBES) -> str:
    """供 CLI 展示探针帧的双协议语义."""
    lines = ["探针帧(整帧白名单; MIT 动态帧均为零力矩):"]
    for probe in probes:
        pos, vel, kp, kd, tau = probe.mit_fields
        lines.append(f"  {probe.key}  [{probe.family}]")
        lines.append(f"    帧      {probe.hex}")
        lines.append(f"    GIM     {probe.gim_meaning}")
        lines.append(
            f"    MIT     pos={pos} vel={vel} KP={kp} KD={kd} tau={tau}"
            f" -> {probe.mit_meaning}"
        )
    return "\n".join(lines)


#: 命中后要回读的配置项: 决定后续能不能用标准帧, 以及力矩换算的前提
IDENTIFY_ITEMS: tuple[tuple[int, str], ...] = (
    (0x12, "电驱 CAN ID"),
    (0x1C, "CAN 协议(0=GIM, 1=MIT)"),
    (0x11, "减速比"),
    (0x13, "上位机 CAN ID"),
)


def identify(
    transport: Transport,
    can_id: int,
    *,
    timeout_s: float = 0.06,
    items: tuple[tuple[int, str], ...] = IDENTIFY_ITEMS,
) -> list[Hit]:
    """对已命中的 ID 回读关键配置项, 帧尾部同样带 `08 00`.

    为什么不用 `client.read_config`: 它的帧尾部为 0, 在 MIT 解析下等于满负力矩
    (docs/03 §4). 这里多花的代价只是 BYTE6 的保留位置 1, 换来两种协议下都安全.
    若固件严格校验保留字节, 应答会是 0x07(数据类型错误), 属于"安全地失败".
    """
    hits: list[Hit] = []
    for conf_id, _name in items:
        frame = frames.make_frame(0x84, 0x00, conf_id, 0x00, 0x00, 0x00, 0x08, 0x00)
        _drain(transport)
        sent_at = time.monotonic()
        transport.send(can_id, frame)
        deadline = sent_at + timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            incoming = transport.recv(remaining)
            if incoming is None:
                break
            hits.append(
                Hit(
                    probe_key=f"read_{conf_id:02X}",
                    target_id=can_id,
                    reply_id=incoming.arbitration_id,
                    data=incoming.data,
                    latency_ms=(time.monotonic() - sent_at) * 1000.0,
                )
            )
            break
    return hits


def decode_config_reply(hit: Hit) -> tuple[int | None, int | str | None]:
    """解析 GIM 配置应答 -> (响应码, 值). 非配置应答返回 (None, None)."""
    data = hit.data
    if len(data) != frames.FRAME_LEN or data[0] != 0x84:
        return None, None
    res = data[3]
    if res != 0:
        return res, None
    value = int.from_bytes(data[4:8], "little", signed=True)
    return res, value

