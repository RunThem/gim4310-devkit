#!/usr/bin/env python3
"""一次性使能试探: 判定母线电压读数 2.5528 V 是否与真实供电一致.

背景
----
`docs/06` §6 记录: `B4/00` 恒读 2.552772 V, 而用户陈述 36 V 电池已接入,
低压门限 12 V. 两种互斥解释长期未定案:
  H1 功率级母线实际未带电, 2.55 V 是浮空节点偏置;
  H2 母线实际带电, 固件对该指标的缩放/口径与手册不符(例如只报了 ADC 引脚电压).

判据
----
使能后读 `B4/0D`(Vq) 与 `B4/13`(输出轴机械角):
  - 若 Vq 明显超过 2.55 V(SVPWM 线性区上限约 Vbus/√3), 母线必然高于该值, H2 成立;
  - 若角度按 10 RPM 稳定变化而 Vq 被压在 2.5 V 以内, 母线实际很低, H1 成立;
  - 若启动即回 RES != 0 或异常码 0x04/0x10, 固件自身认为母线欠压, H1 亦成立.

红线
----
本脚本**不属于 devkit 只读工具链**. `devkit.transport.CanTransport.send()` 在
第 122 行用 `assert_read_only` 拦截一切控制帧, 该拦截保持不变; 本脚本直接使用
python-can 的 Bus, 因而只能在操作员显式给出 `--execute` 时进入控制通道.
帧编码复用 `devkit.frames` 的纯函数(该模块不持有总线, 无发送能力).

安全设计
--------
1. 默认 dry-run, 只打印计划帧, 不打开总线.
2. 前置四条: 异常码为 0, 温度 < 60 C, 转速为 0, 母线读数不参与放行判断(否则循环论证).
3. 三段式: 启动 -> 速度 0 确认使能成功 -> 10 RPM 短脉冲. 目标转速只作用于 0.8 s.
4. 每一个控制帧都带 Duration, 电驱侧到时会自行停止, 属硬件级兜底.
5. try/finally 无条件补发两次 `0x92`, 覆盖脚本崩溃与 Ctrl-C.
6. 只用于空载轴. 带载或未固定的电驱不得运行本脚本.

用法
----
    python tools/spin_probe.py                      # dry-run, 打印计划
    python tools/spin_probe.py --execute            # 实际执行
    python tools/spin_probe.py --execute --rpm 5    # 更低转速
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from devkit import frames  # noqa: E402  纯编码层, 无发送通道

CMD_START = frames.CMD_START
CMD_STOP = frames.CMD_STOP
CMD_SPEED = frames.CMD_SPEED
CMD_INDICATOR = frames.CMD_INDICATOR
CMD_FAULT = frames.CMD_FAULT

IND_VBUS = 0x00
IND_IQ = 0x09
IND_VQ = 0x0D
IND_ANGLE = 0x13
IND_RPM = 0x14

MAX_TEMP_C = 60
TEMP_LIMIT_FAULT = 0x08


class Probe:
    """极小的 GIM 收发器, 只覆盖本试探需要的帧."""

    def __init__(self, drive_id: int, host_id: int, bitrate: int, channel: str) -> None:
        self.drive_id = drive_id
        self.host_id = host_id
        self.bitrate = bitrate
        self.channel = channel
        self.bus = None
        self._can = None
        self.log: list[str] = []

    # --- 基础设施 -------------------------------------------------------
    def open(self) -> None:
        import can

        self._can = can
        self.bus = can.Bus(interface="pcan", channel=self.channel, bitrate=self.bitrate)

    def close(self) -> None:
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception:
                pass
            self.bus = None

    def _drain(self) -> None:
        """丢弃接收队列里的陈旧帧, 避免把上一条应答当成这一条的."""
        while self.bus.recv(0.0) is not None:
            pass

    def exchange(self, payload: bytes, expect: int, timeout_s: float = 0.15) -> bytes | None:
        assert self.bus is not None
        self._drain()
        msg = self._can.Message(
            arbitration_id=self.drive_id, is_extended_id=False, data=bytes(payload), dlc=8
        )
        self.bus.send(msg)
        deadline = time.monotonic() + timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            incoming = self.bus.recv(remaining)
            if incoming is None:
                continue
            if incoming.arbitration_id != self.host_id:
                continue
            data = bytes(incoming.data)
            if len(data) != 8 or data[0] != expect:
                continue
            return data

    # --- 只读 -----------------------------------------------------------
    def fault(self) -> int | None:
        """`B2` 应答只有前 3 字节有效, 异常码在 BYTE2(`docs/06` §5 注)."""
        reply = self.exchange(frames.encode_get_fault(), CMD_FAULT)
        return None if reply is None else reply[2]

    def indicator(self, ind_id: int) -> float | None:
        reply = self.exchange(frames.encode_read_indicator(ind_id), CMD_INDICATOR)
        if reply is None:
            return None
        return struct.unpack("<f", reply[4:8])[0]

    # --- 控制 -----------------------------------------------------------
    def start(self) -> int | None:
        reply = self.exchange(frames.encode_start(), CMD_START)
        return None if reply is None else reply[1]

    def stop(self) -> int | None:
        reply = self.exchange(frames.encode_stop(), CMD_STOP)
        return None if reply is None else reply[1]

    def speed(self, rpm: float, duration_ms: int) -> tuple[int, float, float] | None:
        """返回 (RES, 应答中的 12 位速度 rad/s, 12 位力矩码)."""
        reply = self.exchange(frames.encode_speed_control(rpm, duration_ms), CMD_SPEED)
        if reply is None:
            return None
        speed_int = (reply[5] << 4) | (reply[6] >> 4)
        torque_int = ((reply[6] & 0x0F) << 8) | reply[7]
        speed_rad_s = speed_int * 130.0 / 4095.0 - 65.0
        return reply[1], speed_rad_s, torque_int

    def sample(self, tag: str) -> dict:
        vbus = self.indicator(IND_VBUS)
        vq = self.indicator(IND_VQ)
        iq = self.indicator(IND_IQ)
        angle = self.indicator(IND_ANGLE)
        rpm = self.indicator(IND_RPM)
        row = {
            "t": time.monotonic(),
            "tag": tag,
            "vbus": vbus,
            "vq": vq,
            "iq": iq,
            "angle": angle,
            "rpm": rpm,
        }
        self.log.append(
            "  %-10s Vbus=%7.4f  Vq=%8.4f  Iq=%7.3f  angle=%9.5f  rpm=%8.3f"
            % (tag, vbus or 0.0, vq or 0.0, iq or 0.0, angle or 0.0, rpm or 0.0)
        )
        return row


def dump_frames(drive_id: int, rpm: float, dur_hold_ms: int, dur_spin_ms: int) -> None:
    plan = [
        ("前置-读异常", frames.encode_get_fault()),
        ("前置-读电压", frames.encode_read_indicator(IND_VBUS)),
        ("前置-读温度", frames.encode_read_indicator(0x01)),
        ("启动", frames.encode_start()),
        ("速度 0", frames.encode_speed_control(0.0, dur_hold_ms)),
        ("速度 %g RPM" % rpm, frames.encode_speed_control(rpm, dur_spin_ms)),
        ("停止", frames.encode_stop()),
    ]
    print("计划帧(目标 ID 0x%03X, 应答 ID 0x%03X):" % (drive_id, drive_id + 1))
    for label, frame in plan:
        print("  %-16s %s" % (label, frames.hexdump(frame)))


def main() -> int:
    ap = argparse.ArgumentParser(description="一次性能源/母线电压判据试探")
    ap.add_argument("--id", default="0x201", help="电驱 CAN ID")
    ap.add_argument("--host-id", default="0x202", help="上位机 CAN ID(应答仲裁 ID)")
    ap.add_argument("--bitrate", default="1M", choices=["1M", "500k", "250k"])
    ap.add_argument("--channel", default="PCAN_USBBUS1")
    ap.add_argument("--rpm", type=float, default=10.0, help="目标输出轴转速")
    ap.add_argument("--hold-ms", type=int, default=400, help="速度 0 确认段时长")
    ap.add_argument("--spin-ms", type=int, default=800, help="转动段 Duration")
    ap.add_argument("--execute", action="store_true", help="真正发送控制帧")
    args = ap.parse_args()

    drive_id = int(args.id, 0)
    host_id = int(args.host_id, 0)
    bitrate = {"1M": 1_000_000, "500k": 500_000, "250k": 250_000}[args.bitrate]

    if not args.execute:
        dump_frames(drive_id, args.rpm, args.hold_ms, args.spin_ms)
        print("\n[dry-run] 未打开总线. 加 --execute 才会实际发送.")
        return 0

    probe = Probe(drive_id, host_id, bitrate, args.channel)
    rows: list[dict] = []
    verdict_notes: list[str] = []
    fault_after: int | None = None

    print("打开 %s @ %d bps ..." % (args.channel, bitrate))
    probe.open()
    started = False
    try:
        # --- 阶段 0: 前置检查 -------------------------------------------
        print("\n[0] 前置检查")
        fault = probe.fault()
        if fault is None:
            print("  异常码读取超时, 中止(不改动电驱状态).")
            return 2
        print("  异常码 = 0x%02X" % fault)
        if fault != 0:
            print("  电驱处于异常态, 中止. 先定位根因, 不在此清异常.")
            return 2

        vbus0 = probe.indicator(IND_VBUS)
        temp = probe.indicator(0x01)
        rpm0 = probe.indicator(IND_RPM)
        angle0 = probe.indicator(IND_ANGLE)
        print("  母线读数 = %.4f V" % (vbus0 or 0.0))
        print("  板载温度 = %.1f C" % (temp or 0.0))
        print("  输出轴转速 = %.3f RPM, 角度 = %.5f rad" % (rpm0 or 0.0, angle0 or 0.0))
        if temp is not None and temp >= MAX_TEMP_C:
            print("  温度 >= %d C, 中止." % MAX_TEMP_C)
            return 2
        if rpm0 is not None and abs(rpm0) > 1.0:
            print("  上电即非零转速, 状态不明, 中止.")
            return 2

        # --- 阶段 1: 启动 -----------------------------------------------
        print("\n[1] 0x91 启动")
        res = probe.start()
        started = True
        print("  RES = %s" % ("超时" if res is None else "0x%02X" % res))
        if res != 0:
            print("  启动被拒. 读一次异常码确认原因:")
            print("  异常码 = 0x%02X" % (probe.fault() or 0))
            return 3

        # --- 阶段 2: 速度 0, 确认使能成功且不转 -------------------------
        print("\n[2] 0x94 速度 0 (Duration %d ms)" % args.hold_ms)
        out = probe.speed(0.0, args.hold_ms)
        print("  RES = %s" % ("超时" if out is None else "0x%02X" % out[0]))
        t_end = time.monotonic() + args.hold_ms / 1000.0 * 0.7
        while time.monotonic() < t_end:
            rows.append(probe.sample("hold"))
            time.sleep(0.02)

        # --- 阶段 3: 目标转速短脉冲 -------------------------------------
        print("\n[3] 0x94 速度 %g RPM (Duration %d ms)" % (args.rpm, args.spin_ms))
        out = probe.speed(args.rpm, args.spin_ms)
        print("  RES = %s" % ("超时" if out is None else "0x%02X" % out[0]))
        t_spin0 = time.monotonic()
        t_end = t_spin0 + args.spin_ms / 1000.0 * 0.9
        n = 0
        temp_now = temp
        while time.monotonic() < t_end:
            row = probe.sample("spin")
            rows.append(row)
            n += 1
            if n % 5 == 0:
                print(
                    "    t=%5.2fs  angle=%9.5f  rpm=%7.3f  vq=%6.3f  iq=%6.3f"
                    % (
                        time.monotonic() - t_spin0,
                        row["angle"] or 0.0,
                        row["rpm"] or 0.0,
                        row["vq"] or 0.0,
                        row["iq"] or 0.0,
                    ),
                    flush=True,
                )
            # 长时间转动: 每约 1 s 复查温度, 超限即提前退出(由 finally 发停止帧)
            if n % 40 == 0:
                t_probe = probe.indicator(0x01)
                if t_probe is not None:
                    temp_now = t_probe
                    if t_probe >= MAX_TEMP_C:
                        print("    温度 %.1f C 达到上限 %d C, 提前停止." % (t_probe, MAX_TEMP_C), flush=True)
                        break
            time.sleep(0.02)
        if temp_now is not None:
            print("    转动段结束时温度 %.1f C" % temp_now)

    except KeyboardInterrupt:
        print("\n  收到中断, 立即停止.")
    finally:
        if started:
            print("\n[4] 0x92 停止 x2")
            for _ in range(2):
                try:
                    print("  RES = 0x%02X" % (probe.stop() or 0))
                except Exception as exc:
                    print("  停止帧发送失败: %s" % exc)
                time.sleep(0.03)
            for _ in range(15):
                try:
                    rows.append(probe.sample("settle"))
                except Exception:
                    break
                time.sleep(0.02)
            try:
                fault_after = probe.fault()
            except Exception:
                fault_after = None
        else:
            fault_after = None
        probe.close()

    # --- 汇总 -----------------------------------------------------------
    print("\n[5] 采样明细")
    if len(probe.log) <= 40:
        for line in probe.log:
            print(line)
    else:
        for line in probe.log[:6]:
            print(line)
        print("  ... 共 %d 行, 中间 %d 行已省略 ..." % (len(probe.log), len(probe.log) - 12))
        for line in probe.log[-6:]:
            print(line)

    if rows:
        vb = [r["vbus"] for r in rows if r["vbus"] is not None]
        vq = [r["vq"] for r in rows if r["vq"] is not None]
        iq = [r["iq"] for r in rows if r["iq"] is not None]
        ang = [r["angle"] for r in rows if r["angle"] is not None]
        rpms = [r["rpm"] for r in rows if r["rpm"] is not None]
        spin = [r for r in rows if r["tag"] == "spin"]
        print("\n[6] 判据")
        print("  Vbus  区间 %.4f .. %.4f V" % (min(vb), max(vb)))
        print("  Vq    峰值 %.4f V" % max(abs(x) for x in vq))
        print("  Iq    峰值 %.4f A" % max(abs(x) for x in iq))
        print("  转速  峰值 %.3f RPM" % max(abs(x) for x in rpms))
        if ang:
            span = max(ang) - min(ang)
            print("  角度  行程 %.5f rad (%.2f deg)" % (span, span * 180.0 / 3.141592653589793))
        if spin and len(spin) >= 2:
            a0 = [r for r in spin if r["angle"] is not None]
            if len(a0) >= 2:
                moved = a0[-1]["angle"] - a0[0]["angle"]
                print("  转动段角度净变化 %.5f rad (%.2f deg)" % (moved, moved * 180.0 / 3.141592653589793))

        vq_peak = max(abs(x) for x in vq) if vq else 0.0
        rpm_peak = max(abs(x) for x in rpms) if rpms else 0.0
        if vq_peak > 5.0:
            verdict_notes.append(
                "Vq 峰值 %.2f V 远超 2.55 V: 母线实际电压必然高于该值, "
                "B4/00 的读数口径与手册定义不符." % vq_peak
            )
        if rpm_peak > 2.0:
            verdict_notes.append("输出轴实测转速 %.2f RPM, 电驱可驱动, 功率级带电." % rpm_peak)
        if vq_peak <= 5.0 and rpm_peak <= 2.0:
            verdict_notes.append(
                "Vq 与转速均接近 0: 功率级无有效母线电压, 读数 2.55 V 与真实欠压一致."
            )

        print("\n[7] 结论")
        if verdict_notes:
            for note in verdict_notes:
                print("  - " + note)
        else:
            print("  - 数据不足以判定, 见上方明细.")

    print("\n[8] 复检异常码 = %s" % ("读取失败" if fault_after is None else "0x%02X" % fault_after))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
