"""运动执行器: 把"启动 -> 指令 -> 监视 -> 停止"做成不可跳过的流程.

真实世界里电机运转是危险动作, 所以 devkit 不提供"只发一帧 0x94"的捷径, 而是让每一条
运动命令都走同一条路径(AGENTS §2.3):

    倒计时 -> 前置检查 -> 0x94 速度 0(覆盖残留指令) -> 0x91 启动 -> 0x94 速度 0 保持
            -> 主指令 -> 监视 -> 0x92 停止 x2 -> 复检异常

其中:
- 前置检查: 异常码为 0, 温度低于跳闸点, 输出轴静止, 目标在限值以内. 任一不满足则
  **根本不使能**, 异常直接上抛;
- 电驱会保存最后一条控制指令并在使能瞬间执行, 未使能时控制帧同样被接受并保存, 所以
  启动**之前**先发速度 0 把残留指令覆盖掉(实机定案, docs/06 §6.2);
- 停止后约 0.3~0.4 s 内启动帧回 RES=1, 启动带固定间隔的重试;
- 主指令自带 Duration, 但实机到期**不会**停车; `0x97` 中止也不能停车. 唯一能停的是 `0x92`,
  所以监视循环与 finally 里的停止帧是仅有的兜底(docs/06 §6.2). 上位机进程被强杀时没有
  人发停止帧; 总线断开时电驱是否自停尚未实测, 不得假设会停;
- 监视: 按固定频率读 `0x14` 转速 / `0x13` 角度 / 温度 / `0x09` Iq, 超速, 过温或电驱报
  异常即跳闸;
- 停止写在 `finally`: 无论正常结束, 跳闸, 异常还是 Ctrl-C, 只要尝试过使能就一定补发
  停止帧; 停止后核对轴确实静止, 仍在转动则再补发停止帧并提示现场处置.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable

from . import frames
from .client import GimClient
from .errors import ConfigError, DevkitError, NoReplyError, ResponseError
from .models import (
    IND_BOARD_TEMP,
    IND_IQ,
    IND_MOTOR_TEMP,
    IND_OUTPUT_ANGLE,
    IND_OUTPUT_RPM,
)
from .safety import Limits, Risk, overspeed_trip_rpm

TWO_PI = 2.0 * math.pi
RAD_S_TO_RPM = 60.0 / TWO_PI

#: 前置检查: 输出轴转速高于此值视为"已在转动", 拒绝使能
STANDSTILL_RPM = 5.0
#: 位置模式默认巡航转速与最短时长
DEFAULT_CRUISE_RPM = 30.0
MIN_MOVE_S = 0.2
#: 失联/无应答时, 停止帧重试次数与间隔
STOP_ATTEMPTS = 2
STOP_GAP_S = 0.03

Event = Callable[[str, dict], None]


@dataclass
class MotionPlan:
    """一条运动命令的完整计划. 可在 dry-run 下打印, 交给 `MotionRunner.run()` 执行."""

    kind: str                     # "spin" / "move" / "jog" / "torque"
    describe: str                 # 人读描述
    mode: str                     # "speed" / "position" / "torque"
    value: float                  # RPM / rad / N·m
    duration_ms: int | None       # None 表示运行时按步长与巡航转速推算(jog, 未给时长的 move)
    trip_rpm: float
    relative: bool = False        # True: 目标是相对当前角的增量(jog)
    settle: bool = False          # True: 位置模式等到稳定即提前结束
    preview: bytes | None = None  # dry-run 展示用的主指令帧
    cruise_rpm: float = DEFAULT_CRUISE_RPM  # 位置模式未给时长时的巡航转速
    hold_ms: int = 250            # 启动后"速度 0"保持段, 用于确认使能成功

    @property
    def command_hex(self) -> str:
        return frames.hexdump(self.preview) if self.preview else "(运行时按当前角解算)"

    def frame_list(self) -> list[tuple[str, bytes]]:
        """按发送顺序列出计划帧(停止帧在 finally, 必发)."""
        hold = frames.encode_speed_control(0.0, self.hold_ms)
        out = [("前置-读异常", frames.encode_get_fault()), ("启动前覆盖残留指令", hold), ("启动", frames.encode_start()),
               ("速度 0 保持", hold)]
        if self.preview:
            out.append(("主指令", self.preview))
        out += [("停止 x2", frames.encode_stop()), ("停止 x2", frames.encode_stop())]
        return out


@dataclass
class Sample:
    t: float                      # 距主指令发出的秒数
    rpm: float | None
    angle_rad: float | None
    temp_c: float | None
    iq_a: float | None


@dataclass
class MotionReport:
    kind: str
    describe: str
    executed: bool = False
    duration_s: float = 0.0
    trip_rpm: float = 0.0
    target: float | None = None
    res_neutral: int | None = None
    res_start: int | None = None
    res_hold: int | None = None
    res_command: int | None = None
    feedback: frames.Feedback | None = None
    samples: list[Sample] = field(default_factory=list)
    trips: list[str] = field(default_factory=list)
    stop_res: list[int] = field(default_factory=list)
    fault_before: int | None = None
    fault_after: int | None = None
    rpm_before_stop: float | None = None
    peak_rpm: float = 0.0
    angle_start: float | None = None
    angle_end: float | None = None
    temp_max: float | None = None
    iq_peak: float = 0.0
    error: str = ""

    @property
    def travel_rad(self) -> float | None:
        if self.angle_start is None or self.angle_end is None:
            return None
        return self.angle_end - self.angle_start

    @property
    def travel_deg(self) -> float | None:
        return None if self.travel_rad is None else math.degrees(self.travel_rad)

    @property
    def stopped_cleanly(self) -> bool:
        return bool(self.stop_res) and all(res == 0 for res in self.stop_res)

    @property
    def ok(self) -> bool:
        """执行完成且没有任何需要人关注的事情."""
        return (
            self.executed
            and not self.trips
            and not self.error
            and self.fault_after == 0
            and self.res_start == 0
            and self.res_hold == 0
            and self.res_command == 0
            and self.stopped_cleanly
        )

    def to_dict(self) -> dict:
        return {
            "kind": self.kind,
            "describe": self.describe,
            "executed": self.executed,
            "ok": self.ok,
            "duration_s": round(self.duration_s, 3),
            "trip_rpm": round(self.trip_rpm, 2),
            "target": self.target,
            "res": {"start": self.res_start, "hold": self.res_hold, "command": self.res_command},
            "stop_res": self.stop_res,
            "fault_before": self.fault_before,
            "fault_after": self.fault_after,
            "trips": self.trips,
            "error": self.error,
            "peak_rpm": round(self.peak_rpm, 3),
            "rpm_before_stop": None if self.rpm_before_stop is None else round(self.rpm_before_stop, 3),
            "angle_start": self.angle_start,
            "angle_end": self.angle_end,
            "travel_rad": None if self.travel_rad is None else round(self.travel_rad, 5),
            "travel_deg": None if self.travel_deg is None else round(self.travel_deg, 3),
            "temp_max": self.temp_max,
            "iq_peak": round(self.iq_peak, 4),
            "feedback": None if self.feedback is None else {
                "pos_rad": round(self.feedback.pos_rad, 5),
                "speed_rad_s": round(self.feedback.speed_rad_s, 4),
                "speed_rpm": round(self.feedback.speed_rpm, 3),
                "torque_nm": self.feedback.torque_nm,
                "temp_c": self.feedback.temp_c,
            },
            "samples": [
                {
                    "t": round(s.t, 3),
                    "rpm": None if s.rpm is None else round(s.rpm, 3),
                    "angle_rad": s.angle_rad,
                    "temp_c": s.temp_c,
                    "iq_a": s.iq_a,
                }
                for s in self.samples
            ],
        }


class MotionRunner:
    """规划并执行运动命令. 所有命令共用一条带兜底的路径."""

    def __init__(
        self,
        client: GimClient,
        *,
        limits: Limits | None = None,
        hz: float = 20.0,
        countdown_s: float = 3.0,
        on_event: Event | None = None,
        grace_s: float = 0.4,
        settle_s: float = 0.35,
        start_retries: int = 3,
        restart_delay_s: float = 0.5,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        if not 0 < hz <= 200:
            raise ConfigError(f"监视频率 {hz} Hz 超出范围 (0, 200]")
        self.client = client
        self.limits = limits or client.limits
        self.period_s = 1.0 / float(hz)
        self.countdown_s = max(0.0, float(countdown_s))
        self.grace_s = float(grace_s)
        self.settle_s = float(settle_s)
        self.start_retries = max(0, int(start_retries))
        self.restart_delay_s = float(restart_delay_s)
        self.clock = clock
        self.sleep = sleep
        self.on_event = on_event

    def emit(self, kind: str, **payload: object) -> None:
        if self.on_event is not None:
            self.on_event(kind, payload)

    # --- 规划 ---------------------------------------------------------------
    @staticmethod
    def _finite(value: float, name: str) -> float:
        value = float(value)
        if not math.isfinite(value):
            raise ConfigError(f"{name} 必须是有限数, 实际 {value}")
        return value

    def _check_seconds(self, seconds: float) -> float:
        seconds = self._finite(seconds, "时长")
        if not 0 < seconds <= self.limits.max_duration_s:
            raise ConfigError(
                f"时长 {seconds:g} s 超出允许范围 (0, {self.limits.max_duration_s:g}] s"
                "(--max-seconds 可调, 硬上限 120)"
            )
        return seconds

    def plan_spin(self, rpm: float, seconds: float) -> MotionPlan:
        rpm = self._finite(rpm, "转速")
        if abs(rpm) > self.limits.max_rpm:
            raise ConfigError(
                f"目标转速 {rpm:g} RPM 超过上限 {self.limits.max_rpm:g} RPM"
                "(--max-rpm 可调, 硬上限 500)"
            )
        seconds = self._check_seconds(seconds)
        duration_ms = int(round(seconds * 1000))
        return MotionPlan(
            "spin", f"速度模式: 目标 {rpm:g} RPM, 时长 {seconds:g} s", "speed", rpm,
            duration_ms, overspeed_trip_rpm(rpm, self.limits),
            preview=frames.encode_speed_control(rpm, duration_ms),
        )

    def plan_torque(self, torque_nm: float, seconds: float) -> MotionPlan:
        torque_nm = self._finite(torque_nm, "力矩")
        if abs(torque_nm) > self.limits.max_torque_nm:
            raise ConfigError(
                f"目标力矩 {torque_nm:g} N·m 超过上限 {self.limits.max_torque_nm:g} N·m"
                "(--max-torque 可调, 硬上限 2)"
            )
        seconds = self._check_seconds(seconds)
        duration_ms = int(round(seconds * 1000))
        return MotionPlan(
            "torque", f"力矩模式: 目标 {torque_nm:g} N·m, 时长 {seconds:g} s", "torque", torque_nm,
            duration_ms, self.limits.torque_trip_rpm,
            preview=frames.encode_torque_control(torque_nm, duration_ms),
        )

    def plan_move(
        self,
        target_rad: float,
        *,
        relative: bool = False,
        seconds: float | None = None,
        cruise_rpm: float = DEFAULT_CRUISE_RPM,
    ) -> MotionPlan:
        target_rad = self._finite(target_rad, "目标位置")
        cruise_rpm = self._finite(cruise_rpm, "巡航转速")
        if not 0 < cruise_rpm <= self.limits.max_rpm:
            raise ConfigError(
                f"巡航转速 {cruise_rpm:g} RPM 超出范围 (0, {self.limits.max_rpm:g}] RPM"
            )
        duration_ms = None if seconds is None else int(round(self._check_seconds(seconds) * 1000))
        what = "增量" if relative else "目标"
        timing = f", 时长 {seconds:g} s" if seconds is not None else f", 巡航 {cruise_rpm:g} RPM"
        preview = None if relative else frames.encode_position_control(target_rad, duration_ms or 0)
        return MotionPlan(
            "jog" if relative else "move",
            f"位置模式: {what} {target_rad:+g} rad{timing}",
            "position", target_rad, duration_ms, 0.0,
            relative=relative, settle=True, preview=preview, cruise_rpm=cruise_rpm,
        )

    def _resolve_move(self, plan: MotionPlan, angle_now: float, cruise_rpm: float) -> tuple[float, float]:
        """解算位置指令: 返回 (目标角 rad, 时长 s), 并校验步长与隐含转速."""
        target = plan.value + angle_now if plan.relative else plan.value
        delta = target - angle_now
        if abs(delta) > self.limits.max_move_rad:
            raise ConfigError(
                f"位置步长 {abs(delta):.4f} rad 超过上限 {self.limits.max_move_rad:.4f} rad"
                "(输出轴; --max-move 可调)"
            )
        if plan.duration_ms is None:
            cruise_rad_s = cruise_rpm / RAD_S_TO_RPM
            seconds = min(max(abs(delta) / cruise_rad_s, MIN_MOVE_S), self.limits.max_duration_s)
        else:
            seconds = plan.duration_ms / 1000.0
        implied_rpm = abs(delta) / max(seconds, 1e-6) * RAD_S_TO_RPM
        if implied_rpm > self.limits.max_rpm:
            raise ConfigError(
                f"该步长在 {seconds:g} s 内完成需要 {implied_rpm:.1f} RPM, 超过上限 "
                f"{self.limits.max_rpm:g} RPM; 请加长时长或减小步长"
            )
        return target, seconds

    # --- 执行 ---------------------------------------------------------------
    def run(self, plan: MotionPlan) -> MotionReport:
        client = self.client
        client.require(Risk.MOTION)
        report = MotionReport(plan.kind, plan.describe, trip_rpm=plan.trip_rpm)
        armed = False
        try:
            self._countdown()
            # 先读异常再过协议闸门: 异常态下电驱不应答探针, 直接报异常码比报"闸门无应答"有用
            report.fault_before = int(client.ensure_no_fault().value or 0)
            client.require_gim()
            first = self._sample(0.0)
            self._precheck(first)
            report.angle_start = first.angle_rad
            report.temp_max = first.temp_c

            target_rad, duration_s, trip_rpm, duration_ms = plan.value, 0.0, plan.trip_rpm, plan.duration_ms
            if plan.mode == "position":
                assert first.angle_rad is not None
                target_rad, duration_s = self._resolve_move(plan, first.angle_rad, plan.cruise_rpm)
                duration_ms = int(round(duration_s * 1000))
                trip_rpm = overspeed_trip_rpm(
                    abs(target_rad - first.angle_rad) / max(duration_s, 1e-6) * RAD_S_TO_RPM, self.limits
                )
            elif plan.duration_ms is not None:
                duration_s = plan.duration_ms / 1000.0
            report.target, report.duration_s, report.trip_rpm = target_rad, duration_s, trip_rpm

            # 电驱会保存最后一条控制指令, 并在使能瞬间执行它; 未使能时控制帧同样被接受并保存
            # (实机定案, docs/06 §6.2). 故启动前先把残留指令覆盖为速度 0, 否则上一轮的
            # 目标会在启动帧与速度 0 保持帧之间的空档被执行.
            report.res_neutral = client.speed(0.0, plan.hold_ms).res_code
            self.emit("neutralize", res=report.res_neutral)

            armed = True  # 先置位再使能: 即使使能帧之后立刻被中断, finally 也会补发停止
            report.res_start = self._start()
            self.emit("enable", res=report.res_start)
            if report.res_start != 0:
                # 未使能让开主指令: 未使能时控制帧照样回 RES=0, 不能拿它判断是否在动
                raise ResponseError(
                    f"0x91 启动被拒绝: RES = 0x{report.res_start:02X}(已重试 {self.start_retries} 次). "
                    "电驱可能仍在停止后的启动闭锁期(实机约 0.3~0.4 s), 或处于异常态",
                    report.res_start,
                    frames.encode_start(),
                )
            report.res_hold = client.speed(0.0, plan.hold_ms).res_code
            self.emit("hold", res=report.res_hold)

            t0 = self.clock()
            if plan.mode == "speed":
                report.feedback = client.speed(plan.value, plan.duration_ms or 0)
            elif plan.mode == "torque":
                report.feedback = client.torque(plan.value, plan.duration_ms or 0)
            else:
                report.feedback = client.position(target_rad, duration_ms)
            report.res_command = report.feedback.res_code
            self.emit("command", feedback=report.feedback, t0=t0)
            self._monitor(plan, report, t0, duration_s, trip_rpm)
        except KeyboardInterrupt:
            report.trips.append("用户中断(Ctrl-C)")
            self.emit("trip", reason=report.trips[-1])
        except (ConfigError, DevkitError) as exc:
            report.error = f"{type(exc).__name__}: {exc}"
            self.emit("error", message=report.error)
            if not armed:
                raise
        finally:
            if armed:
                report.executed = True
                self._safe_stop(report)
        return report

    def _start(self) -> int:
        """`0x91` 启动, RES=1 时按固定间隔重试.

        实机在停止后约 0.3~0.4 s 内拒绝再次启动(RES=1, docs/06 §6.2); 连续两次运行之间
        没有间隔时第一个启动帧会失败. 重试耗尽仍失败则原样返回 RES, 由调用方按失败处理.
        """
        client = self.client
        res = client.start().res_code
        attempt = 0
        while res != 0 and attempt < self.start_retries:
            attempt += 1
            self.emit("enable_retry", res=res, attempt=attempt, delay_s=self.restart_delay_s)
            self.sleep(self.restart_delay_s)
            res = client.start().res_code
        return res

    def _countdown(self) -> None:
        remaining = self.countdown_s
        while remaining > 0:
            self.emit("countdown", seconds=math.ceil(remaining))
            step = min(1.0, remaining)
            self.sleep(step)
            remaining -= step

    def _sample(self, t: float) -> Sample:
        temps = [v for v in (self.client.indicator(IND_BOARD_TEMP), self.client.indicator(IND_MOTOR_TEMP)) if v is not None]
        return Sample(
            t,
            self.client.indicator(IND_OUTPUT_RPM),
            self.client.indicator(IND_OUTPUT_ANGLE),
            max(temps) if temps else None,
            self.client.indicator(IND_IQ),
        )

    def _precheck(self, sample: Sample) -> None:
        if sample.rpm is None or sample.angle_rad is None:
            raise ConfigError("读不到输出轴转速/角度指标(0x14/0x13), 状态不明, 拒绝使能")
        if sample.temp_c is not None and sample.temp_c >= self.limits.max_temp_c:
            raise ConfigError(
                f"温度 {sample.temp_c:.1f} °C 达到上限 {self.limits.max_temp_c:g} °C, 拒绝使能"
            )
        if abs(sample.rpm) > STANDSTILL_RPM:
            raise ConfigError(
                f"输出轴已在转动({sample.rpm:.1f} RPM), 状态不明, 拒绝使能"
            )

    def _monitor(self, plan: MotionPlan, report: MotionReport, t0: float, duration_s: float, trip_rpm: float) -> None:
        deadline = t0 + duration_s + (self.settle_s if plan.settle else self.grace_s)
        next_t = t0 + self.period_s
        next_fault_check = t0 + 0.5
        still_count = 0
        while True:
            now = self.clock()
            if now >= deadline:
                break
            self.sleep(max(0.0, next_t - now))
            now = self.clock()
            next_t += self.period_s
            try:
                sample = self._sample(now - t0)
            except NoReplyError:
                # 运行中电驱停止应答: 多半是它自己报了异常并停机, 记录后走兜底停止
                report.trips.append("指标读取失败: 电驱停止应答, 可能已报异常")
                self.emit("trip", reason=report.trips[-1])
                break
            report.samples.append(sample)
            if sample.rpm is not None:
                report.peak_rpm = max(report.peak_rpm, abs(sample.rpm))
                report.rpm_before_stop = sample.rpm
            if sample.angle_rad is not None:
                report.angle_end = sample.angle_rad
            if sample.temp_c is not None:
                report.temp_max = sample.temp_c if report.temp_max is None else max(report.temp_max, sample.temp_c)
            if sample.iq_a is not None:
                report.iq_peak = max(report.iq_peak, abs(sample.iq_a))
            self.emit("sample", sample=sample, duration_s=duration_s)
            self._trip(report, sample, trip_rpm)
            if report.trips:
                break
            if now >= next_fault_check:
                next_fault_check = now + 0.5
                fault = self.client.read_fault().value
                if fault:
                    report.trips.append(f"电驱报异常 0x{int(fault):02X}")
                    self.emit("trip", reason=report.trips[-1])
                    break
            if plan.settle and now - t0 >= duration_s * 0.5:
                still_count = still_count + 1 if sample.rpm is not None and abs(sample.rpm) < 1.0 else 0
                if still_count >= 3:
                    break

    def _trip(self, report: MotionReport, sample: Sample, trip_rpm: float) -> None:
        if sample.rpm is not None and abs(sample.rpm) > trip_rpm:
            report.trips.append(f"超速跳闸: {sample.rpm:.1f} RPM 超过阈值 {trip_rpm:.1f} RPM")
        elif sample.temp_c is not None and sample.temp_c >= self.limits.max_temp_c:
            report.trips.append(f"过温跳闸: {sample.temp_c:.1f} °C 达到上限 {self.limits.max_temp_c:g} °C")
        if report.trips:
            self.emit("trip", reason=report.trips[-1])

    def _safe_stop(self, report: MotionReport) -> None:
        """兜底停止: 不抛异常, 结果记入报告.

        实机定案(docs/06 §6.2): 只有 `0x92` 能停车. Duration 到期不停, `0x97` 中止也不停
        (RES=0 但轴继续转). 所以这里只反复发 `0x92`; 全部无应答时再补一帧 `0x97`(不指望它
        停车), 并明确提示现场处置. 停止后还要核对轴确实静止.
        """
        for _ in range(STOP_ATTEMPTS):
            try:
                res = self.client.stop().res_code
            except (DevkitError, OSError) as exc:
                res = -1
                report.error = report.error or f"停止帧发送失败: {exc}"
            report.stop_res.append(res)
            if res == 0:
                break
            self.sleep(STOP_GAP_S)
        if report.stop_res and report.stop_res[-1] != 0:
            try:
                self.client.abort()
            except (DevkitError, OSError):
                pass
            report.trips.append(
                f"停止帧无应答(0x92 已发 {len(report.stop_res)} 次, 另补 0x97): "
                "只有 0x92 能停车, 请立即现场确认轴已停止, 必要时切断电驱供电"
            )
            self.emit("trip", reason=report.trips[-1])
        # 停止后的收敛采样: 看轴是否真的停了
        settle_end = self.clock() + self.settle_s
        while self.clock() < settle_end:
            self.sleep(self.period_s)
            try:
                sample = self._sample(self.clock())
            except (DevkitError, OSError):
                break
            report.samples.append(sample)
            if sample.rpm is not None:
                report.rpm_before_stop = sample.rpm
                report.peak_rpm = max(report.peak_rpm, abs(sample.rpm))
            if sample.angle_rad is not None:
                report.angle_end = sample.angle_rad
        still_moving = report.rpm_before_stop is not None and abs(report.rpm_before_stop) > STANDSTILL_RPM
        if still_moving:
            try:
                report.stop_res.append(self.client.stop().res_code)
            except (DevkitError, OSError):
                report.stop_res.append(-1)
            report.trips.append(
                f"停止 {self.settle_s:g} s 后轴仍在转动: {report.rpm_before_stop:+.1f} RPM, 已补发停止帧; "
                "请现场确认轴已停止"
            )
            self.emit("trip", reason=report.trips[-1])
        try:
            fault = self.client.read_fault().value
            report.fault_after = None if fault is None else int(fault)
        except (DevkitError, OSError) as exc:
            report.error = report.error or f"复检异常码失败: {exc}"
        self.emit("stop", stop_res=list(report.stop_res), fault_after=report.fault_after)
