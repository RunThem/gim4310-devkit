"""运动执行器: 把"启动 -> 指令 -> 监视 -> 停止"串成一条流程.

    速度 0 覆盖残留指令 -> 0x91 启动 -> 速度 0 保持
    -> 缓启动 -> 目标保持 -> 缓停止 -> 0 -> 等轴停住
    -> 0x92 停止 x2

电驱会保存最后一条控制指令并在使能瞬间执行, 未使能时控制帧同样被接受并保存
(docs/05 §1), 所以启动之前先发速度 0 把残留指令覆盖掉. 停止只发 `0x92`:
Duration 到期不停车, `0x97` 中止也不停车.

速度与力矩模式默认带缓启动/缓停止. 这两类模式的电机往往没有固定(放在桌上或拿在
手上), 目标值阶跃会让反作用力矩瞬间跳变, 表现为抽搐. 斜坡用 smoothstep 在
`ramp_s` 内把指令从 0 拉到目标值, 结束时再缓降到 0; 速度模式随后保持 0 直到输出轴
停住(最多 SETTLE_MAX_S), 之后才发 `0x92`. 斜坡包含在总时长内, 两端各取
min(ramp_s, duration/2), 中间是保持段. 位置模式由电驱自己生成运动曲线, 不再叠加
斜坡.

力矩模式的缓停止只把力矩指令缓降到 0, 轴会按惯性继续转; 需要主动减速请用速度或
位置模式.

运动执行器不做授权, 不做限值校验, 也不做前置检查; 这些由调用者决定.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable

from . import frames
from .client import GimClient
from .errors import ConfigError, DevkitError, ProtocolError, ResponseError
from .models import (
    IND_BOARD_TEMP,
    IND_IQ,
    IND_MOTOR_TEMP,
    IND_OUTPUT_ANGLE,
    IND_OUTPUT_RPM,
)

TWO_PI = 2.0 * math.pi
RAD_S_TO_RPM = 60.0 / TWO_PI

#: 位置模式默认巡航转速与最短时长
DEFAULT_CRUISE_RPM = 30.0
MIN_MOVE_S = 0.2
#: 速度/力矩模式默认的缓启动/缓停止时长(秒); 0 表示不缓, 直接给目标值
DEFAULT_RAMP_S = 0.5
#: 缓降到 0 后等输出轴真正停住的上限与判定阈值(速度模式)
SETTLE_MAX_S = 0.5
SETTLE_RPM = 1.0
#: 无应答时, 停止帧重试次数与间隔
STOP_ATTEMPTS = 2
STOP_GAP_S = 0.03

Event = Callable[[str, dict], None]


def smoothstep(x: float) -> float:
    """S 形 0->1 曲线: 两端斜率为 0, 起停处没有加速度阶跃."""
    x = min(1.0, max(0.0, float(x)))
    return x * x * (3.0 - 2.0 * x)


def ramp_setpoint(target: float, elapsed: float, duration: float, ramp_s: float) -> tuple[float, str]:
    """把目标值夹成 缓启动 -> 保持 -> 缓停止 三段, 返回 (本拍目标值, 阶段).

    斜坡包含在总时长内: 两端各取 min(ramp_s, duration/2), 其余为保持段.
    `ramp_s` = 0 或 `duration` <= 0 时不缓, 全程给目标值(阶跃).
    阶段为 "ramp_up" / "cruise" / "ramp_down".
    """
    if ramp_s <= 0 or duration <= 0:
        return target, "cruise"
    edge = min(float(ramp_s), float(duration) / 2.0)
    if edge <= 0:
        return target, "cruise"
    if elapsed < edge:
        return target * smoothstep(elapsed / edge), "ramp_up"
    if elapsed < duration - edge:
        return target, "cruise"
    return target * (1.0 - smoothstep((elapsed - (duration - edge)) / edge)), "ramp_down"


@dataclass
class MotionPlan:
    """一条运动命令的完整计划."""

    kind: str                     # "spin" / "move" / "jog" / "torque"
    describe: str                 # 人读描述
    mode: str                     # "speed" / "position" / "torque"
    value: float                  # RPM / rad / N·m
    duration_ms: int | None       # None 表示运行时按步长与巡航转速推算
    relative: bool = False        # True: 目标是相对当前角的增量(jog)
    cruise_rpm: float = DEFAULT_CRUISE_RPM
    hold_ms: int = 250            # 启动后"速度 0"保持段
    ramp_s: float = 0.0           # 速度/力矩模式的缓启动/缓停止时长; 0 = 阶跃


@dataclass
class Sample:
    t: float                      # 距主指令发出的秒数
    rpm: float | None
    angle_rad: float | None
    temp_c: float | None
    iq_a: float | None
    command: float | None = None  # 本拍下发的目标值(RPM 或 N·m)


@dataclass
class MotionReport:
    kind: str
    describe: str
    executed: bool = False
    duration_s: float = 0.0
    target: float | None = None
    res_neutral: int | None = None
    res_start: int | None = None
    res_hold: int | None = None
    res_command: int | None = None
    res_zero: int | None = None
    feedback: frames.Feedback | None = None
    samples: list[Sample] = field(default_factory=list)
    stop_res: list[int] = field(default_factory=list)
    ramp_s: float | None = None         # 规划的缓启动/缓停止时长
    ramp_applied_s: float | None = None  # 受总时长限制后实际使用的时长
    last_command: float | None = None    # 最近一次下发的目标值(RPM 或 N·m)
    fault_before: int | None = None
    fault_after: int | None = None
    rpm_before_stop: float | None = None
    rpm_after_stop: float | None = None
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
            and not self.error
            and self.fault_after == 0
            and self.res_start == 0
            and self.res_hold == 0
            and self.res_command == 0
            and self.res_zero in (None, 0)
            and self.stopped_cleanly
        )

    def to_dict(self) -> dict:
        return {
            "kind": self.kind,
            "describe": self.describe,
            "executed": self.executed,
            "ok": self.ok,
            "duration_s": round(self.duration_s, 3),
            "target": self.target,
            "ramp_s": self.ramp_s,
            "ramp_applied_s": None if self.ramp_applied_s is None else round(self.ramp_applied_s, 3),
            "res": {
                "start": self.res_start,
                "hold": self.res_hold,
                "command": self.res_command,
                "zero": self.res_zero,
            },
            "stop_res": self.stop_res,
            "fault_before": self.fault_before,
            "fault_after": self.fault_after,
            "error": self.error,
            "peak_rpm": round(self.peak_rpm, 3),
            "rpm_before_stop": None if self.rpm_before_stop is None else round(self.rpm_before_stop, 3),
            "rpm_after_stop": None if self.rpm_after_stop is None else round(self.rpm_after_stop, 3),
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
                    "cmd": None if s.command is None else round(s.command, 4),
                }
                for s in self.samples
            ],
        }


class MotionRunner:
    """规划并执行运动命令."""

    def __init__(
        self,
        client: GimClient,
        *,
        hz: float = 20.0,
        on_event: Event | None = None,
        start_retries: int = 3,
        restart_delay_s: float = 0.5,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        if not 0 < hz <= 200:
            raise ConfigError(f"监视频率 {hz} Hz 超出范围 (0, 200]")
        self.client = client
        self.period_s = 1.0 / float(hz)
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
        if seconds <= 0:
            raise ConfigError(f"时长必须大于 0, 实际 {seconds:g} s")
        return seconds

    def _check_ramp(self, seconds: float) -> float:
        seconds = self._finite(seconds, "缓启动/缓停止时长")
        if seconds < 0:
            raise ConfigError(f"缓启动/缓停止时长不能为负, 实际 {seconds:g} s")
        return seconds

    def plan_spin(self, rpm: float, seconds: float, *, ramp_s: float = DEFAULT_RAMP_S) -> MotionPlan:
        rpm = self._finite(rpm, "转速")
        seconds = self._check_seconds(seconds)
        ramp_s = self._check_ramp(ramp_s)
        duration_ms = int(round(seconds * 1000))
        timing = f", 缓起停 {ramp_s:g} s(含在时长内)" if ramp_s > 0 else ", 无缓起停"
        return MotionPlan(
            "spin", f"速度模式: 目标 {rpm:g} RPM, 时长 {seconds:g} s{timing}", "speed", rpm,
            duration_ms, ramp_s=ramp_s,
        )

    def plan_torque(self, torque_nm: float, seconds: float, *, ramp_s: float = DEFAULT_RAMP_S) -> MotionPlan:
        """力矩模式: 空载时轴会持续加速; 0.1 N·m 量级常低于本机空载静摩擦, 只出力不转."""
        torque_nm = self._finite(torque_nm, "力矩")
        seconds = self._check_seconds(seconds)
        ramp_s = self._check_ramp(ramp_s)
        duration_ms = int(round(seconds * 1000))
        timing = f", 缓起停 {ramp_s:g} s(含在时长内)" if ramp_s > 0 else ", 无缓起停"
        return MotionPlan(
            "torque", f"力矩模式: 目标 {torque_nm:g} N·m, 时长 {seconds:g} s{timing}", "torque",
            torque_nm, duration_ms, ramp_s=ramp_s,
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
        if cruise_rpm <= 0:
            raise ConfigError(f"巡航转速必须大于 0, 实际 {cruise_rpm:g} RPM")
        duration_ms = None if seconds is None else int(round(self._check_seconds(seconds) * 1000))
        what = "增量" if relative else "目标"
        timing = f", 时长 {seconds:g} s" if seconds is not None else f", 巡航 {cruise_rpm:g} RPM"
        return MotionPlan(
            "jog" if relative else "move",
            f"位置模式: {what} {target_rad:+g} rad{timing}",
            "position", target_rad, duration_ms,
            relative=relative, cruise_rpm=cruise_rpm,
        )

    def _resolve_move(self, plan: MotionPlan, angle_now: float) -> tuple[float, float]:
        """解算位置指令: 返回 (目标角 rad, 时长 s)."""
        target = plan.value + angle_now if plan.relative else plan.value
        delta = target - angle_now
        if plan.duration_ms is None:
            cruise_rad_s = plan.cruise_rpm / RAD_S_TO_RPM
            seconds = max(abs(delta) / cruise_rad_s, MIN_MOVE_S)
        else:
            seconds = plan.duration_ms / 1000.0
        return target, seconds

    # --- 执行 ---------------------------------------------------------------
    def run(self, plan: MotionPlan) -> MotionReport:
        client = self.client
        report = MotionReport(plan.kind, plan.describe)
        armed = False
        try:
            report.fault_before = self._fault_value()
            first = self._sample(0.0)
            report.angle_start = first.angle_rad
            report.temp_max = first.temp_c
            report.samples.append(first)

            target_rad = plan.value
            if plan.mode == "position":
                assert first.angle_rad is not None
                target_rad, duration_s = self._resolve_move(plan, first.angle_rad)
                duration_ms = int(round(duration_s * 1000))
            else:
                duration_s = (plan.duration_ms or 0) / 1000.0
                duration_ms = plan.duration_ms or 0
            report.target, report.duration_s = target_rad, duration_s

            report.res_neutral = client.speed(0.0, plan.hold_ms).res_code
            self.emit("neutralize", res=report.res_neutral)

            armed = True
            report.res_start = self._start()
            self.emit("enable", res=report.res_start)
            if report.res_start != 0:
                raise ResponseError(
                    f"0x91 启动被拒绝: RES = 0x{report.res_start:02X}(已重试 {self.start_retries} 次)",
                    report.res_start,
                    frames.encode_start(),
                )
            report.res_hold = client.speed(0.0, plan.hold_ms).res_code
            self.emit("hold", res=report.res_hold)

            t0 = self.clock()
            if plan.mode == "position":
                report.feedback = client.position(target_rad, duration_ms)
                report.res_command = report.feedback.res_code
                self.emit("command", feedback=report.feedback, t0=t0)
                self._monitor(report, t0, duration_s)
            else:
                report.ramp_s = plan.ramp_s
                report.ramp_applied_s = min(plan.ramp_s, duration_s / 2.0)
                self._run_ramped(report, plan, t0, duration_s)
        except KeyboardInterrupt:
            report.error = "用户中断(Ctrl-C)"
            self.emit("error", message=report.error)
            if armed and plan.mode in ("speed", "torque"):
                self._ease_down(report, plan)
        except DevkitError as exc:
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
        """`0x91` 启动, RES=1 时按固定间隔重试(停止后约 0.3~0.4 s 内拒绝再次启动)."""
        client = self.client
        res = client.start().res_code
        attempt = 0
        while res != 0 and attempt < self.start_retries:
            attempt += 1
            self.emit("enable_retry", res=res, attempt=attempt, delay_s=self.restart_delay_s)
            self.sleep(self.restart_delay_s)
            res = client.start().res_code
        return res

    def _fault_value(self) -> int | None:
        try:
            value = self.client.read_fault().value
        except ProtocolError:
            return None
        return None if value is None else int(value)

    def _sample(self, t: float) -> Sample:
        temps = [
            v for v in (self.client.indicator(IND_BOARD_TEMP), self.client.indicator(IND_MOTOR_TEMP))
            if v is not None
        ]
        return Sample(
            t,
            self.client.indicator(IND_OUTPUT_RPM),
            self.client.indicator(IND_OUTPUT_ANGLE),
            max(temps) if temps else None,
            self.client.indicator(IND_IQ),
        )

    def _send_setpoint(self, plan: MotionPlan, value: float, duration_ms: int) -> frames.Feedback:
        """按命令类型下发一拍速度/力矩目标."""
        if plan.mode == "torque":
            return self.client.torque(value, duration_ms)
        return self.client.speed(value, duration_ms)

    def _run_ramped(self, report: MotionReport, plan: MotionPlan, t0: float, duration_s: float) -> None:
        """速度/力矩模式: 每拍按斜坡下发目标值, 结束时先把目标缓降到 0."""
        deadline = t0 + duration_s
        applied = report.ramp_applied_s or 0.0
        first = True
        phase_prev = ""
        next_t = t0
        while True:
            now = self.clock()
            if now >= deadline:
                break
            if next_t > now:
                self.sleep(next_t - now)
                now = self.clock()
                if now >= deadline:
                    break
            next_t += self.period_s
            value, phase = ramp_setpoint(plan.value, now - t0, duration_s, applied)
            if phase != phase_prev:
                phase_prev = phase
                self.emit("ramp", phase=phase, target=plan.value, seconds=applied)
            remaining_ms = max(1, int(round((deadline - now) * 1000.0)))
            feedback = self._send_setpoint(plan, value, remaining_ms)
            report.last_command = value
            if first:
                report.feedback = feedback
                report.res_command = feedback.res_code
                self.emit("command", feedback=feedback, t0=t0)
                first = False
            sample = self._sample(self.clock() - t0)
            sample.command = value
            self._record(report, sample)

        zero = self._send_setpoint(plan, 0.0, 1)
        report.res_zero = zero.res_code
        report.last_command = 0.0
        self.emit("settle", feedback=zero)

        if plan.mode == "speed":
            self._settle(report, plan, t0)

    def _settle(self, report: MotionReport, plan: MotionPlan, t0: float) -> None:
        """速度模式缓降到 0 后, 等输出轴真正停住再交回 finally 发 0x92.

        速度环跟随斜坡有滞后, 斜坡归零时轴可能还有几 RPM; 立刻断使能等于在残余
        转速下撤掉力矩, 正是要规避的抽搐. 最多等 SETTLE_MAX_S, 读不到转速不等.
        """
        settle_until = self.clock() + SETTLE_MAX_S
        while self.clock() < settle_until:
            self.sleep(self.period_s)
            self._send_setpoint(plan, 0.0, 1)
            sample = self._sample(self.clock() - t0)
            sample.command = 0.0
            self._record(report, sample)
            if sample.rpm is None or abs(sample.rpm) <= SETTLE_RPM:
                break

    def _ease_down(self, report: MotionReport, plan: MotionPlan) -> None:
        """中断时在 0x92 之前把当前目标缓降到 0; 尽力而为, 不覆盖原错误."""
        seconds = report.ramp_applied_s or 0.0
        start = report.last_command or 0.0
        if seconds <= 0 or start == 0.0:
            return
        t0 = self.clock()
        try:
            while True:
                elapsed = self.clock() - t0
                if elapsed >= seconds:
                    break
                value = start * (1.0 - smoothstep(elapsed / seconds))
                remaining_ms = max(1, int(round((seconds - elapsed) * 1000.0)))
                self._send_setpoint(plan, value, remaining_ms)
                report.last_command = value
                self.sleep(self.period_s)
            zero = self._send_setpoint(plan, 0.0, 1)
            report.res_zero = zero.res_code
            report.last_command = 0.0
            self.emit("settle", feedback=zero)
        except KeyboardInterrupt:
            self.emit("ease_down_aborted")
        except DevkitError as exc:
            report.error = f"{report.error} / 缓停止中断: {type(exc).__name__}: {exc}"
            self.emit("error", message=report.error)

    def _monitor(self, report: MotionReport, t0: float, duration_s: float) -> None:
        deadline = t0 + duration_s
        next_t = t0
        while True:
            now = self.clock()
            if now >= deadline:
                break
            self.sleep(max(0.0, next_t - now))
            now = self.clock()
            next_t += self.period_s
            self._record(report, self._sample(now - t0))

    def _record(self, report: MotionReport, sample: Sample) -> None:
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
        self.emit("sample", sample=sample)

    def _safe_stop(self, report: MotionReport) -> None:
        """停止: 不抛异常, 结果记入报告. 实机只有 0x92 能停车."""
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
        report.rpm_after_stop = self.client.indicator(IND_OUTPUT_RPM)
        report.fault_after = self._fault_value()
        self.emit("stop", stop_res=list(report.stop_res), fault_after=report.fault_after)