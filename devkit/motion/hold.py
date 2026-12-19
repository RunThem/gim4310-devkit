"""静止保持模式: 0x94 目标速度 0, 外力未超限时保持停止, 超限才允许被拨动.

每拍读 |Iq| 作为外力大小, 达到软件上限时该拍目标改为实测转速, 不再继续加力对抗,
轴可以被拨动; 外力撤掉后目标回到 0, 速度环把轴刹停并继续保持.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

from ..errors import ConfigError
from ..models import IND_IQ, IND_OUTPUT_ANGLE
from .base import (
    DecelReport,
    MotionMode,
    MotionPlan,
    RunWindow,
    Sample,
    TickResult,
)
from .common import (
    DEFAULT_DECEL_RPM_S,
    DEFAULT_RAMP_S,
    check_optional_max_rpm,
    check_rate,
    check_ramp,
    finite,
    optional_duration_ms,
)

#: 静止保持模式: 控制频率(Hz)与可选的软件外力上限判定电流(A);
#: 0 表示不设软件上限, 始终目标速度 0, 保持力上限由电驱 0x01 电流上限决定
DEFAULT_HOLD_HZ = 50.0
DEFAULT_HOLD_LIMIT_IQ_A = 0.0


def hold_target(
    measured_rpm: float,
    *,
    limit_iq_a: float | None = None,
    iq_a: float | None = None,
    max_rpm: float | None = None,
) -> float:
    """静止保持模式的下一拍速度目标.

    正常情况下目标速度为 0, 让速度环把轴刹停并保持不动. 当给出 `limit_iq_a` > 0
    且 `|iq_a|` 达到该值时, 视为施加的力超过了极限, 目标改为实测转速, 不再继续
    加力对抗, 允许轴被外力拨动. `limit_iq_a` 为 0 或 None 时不设软件上限.
    目标可用 `max_rpm` 钳制, 防止跟随实测转速时超过 `0x02`/`0x11` 的输出上限.
    """
    measured = float(measured_rpm)
    if not math.isfinite(measured):
        measured = 0.0
    if (
        limit_iq_a is not None
        and limit_iq_a > 0
        and iq_a is not None
        and math.isfinite(float(iq_a))
        and abs(float(iq_a)) >= float(limit_iq_a)
    ):
        target = measured
    else:
        target = 0.0
    if max_rpm is not None:
        limit = abs(float(max_rpm))
        target = max(-limit, min(limit, target))
    return target


@dataclass(frozen=True)
class HoldPlan(MotionPlan):
    ramp_s: float
    decel_rpm_s: float
    max_rpm: float | None
    limit_iq_a: float | None

    @property
    def mode(self) -> type[MotionMode]:
        return HoldMode


@dataclass
class HoldReport(DecelReport):
    max_rpm: float | None = None       # hold/float 模式使用的速度上限
    limit_iq_a: float | None = None    # hold 模式的外力上限判定电流

    def detail_fields(self) -> dict:
        return {
            **super().detail_fields(),
            "max_rpm": None if self.max_rpm is None else round(self.max_rpm, 3),
            "limit_iq_a": self.limit_iq_a,
        }

    def detail_lines(self) -> list[str]:
        hold_text = (
            f"软件力极限 {self.limit_iq_a:g} A"
            if self.limit_iq_a else "不设软件力极限(受电驱 0x01 电流上限约束)"
        )
        if self.max_rpm is not None:
            hold_text += f", 速度上限 {self.max_rpm:.1f} RPM"
        return [f"  静止保持  {hold_text}, 超限前保持停止"] + super().detail_lines()


class HoldMode(MotionMode):
    kind = "hold"
    report_type = HoldReport

    @classmethod
    def plan(
        cls,
        *,
        limit_iq_a: float | None = DEFAULT_HOLD_LIMIT_IQ_A,
        seconds: float | None = None,
        ramp_s: float = DEFAULT_RAMP_S,
        decel_rpm_s: float = DEFAULT_DECEL_RPM_S,
        max_rpm: float | None = None,
    ) -> HoldPlan:
        """静止保持模式: 0x94 目标速度 0, |Iq| 达到力极限时允许轴被拨动."""
        ramp_s = check_ramp(ramp_s)
        decel_rpm_s = check_rate(decel_rpm_s, "减速斜率")
        duration_ms = optional_duration_ms(seconds)
        max_rpm = check_optional_max_rpm(max_rpm)
        if limit_iq_a is not None:
            limit_iq_a = finite(limit_iq_a, "力极限电流")
            if limit_iq_a < 0:
                raise ConfigError(f"力极限电流不能为负, 实际 {limit_iq_a:g} A")
        timing = f"最长 {seconds:g} s" if seconds is not None else "Ctrl-C 退出"
        limit_text = (
            f"|Iq| 超过 {limit_iq_a:g} A 才允许被拨动"
            if limit_iq_a else "受电驱 0x01 电流上限约束"
        )
        return HoldPlan(
            kind=cls.kind,
            describe=f"静止保持模式: 目标速度 0, {limit_text}, {timing}",
            duration_ms=duration_ms,
            ramp_s=ramp_s,
            decel_rpm_s=decel_rpm_s,
            max_rpm=max_rpm,
            limit_iq_a=limit_iq_a,
        )

    @classmethod
    def add_cli(cls, add_subcommand) -> None:
        p = add_subcommand(
            "hold",
            "静止保持模式(0x94 目标速度 0); 外力未超限时保持停止, 超限才允许被拨动",
            "静止保持模式: 电驱持续使能, 主机每拍把 0x94 目标速度设为 0, 速度环把输出轴"
            "刹停并保持不动; 施加的力超过电驱 0x01 电流上限对应的力矩时轴才会被拨动. "
            "默认不设软件上限(--limit-iq-a 0), 始终目标 0. 可选 --limit-iq-a 给出更低的"
            "软件力极限: 每拍读 0xB4/0x09 |Iq|, 达到该值时该拍目标改为实测转速, 不再加力"
            "对抗, 允许轴被拨动; 外力撤掉后目标回到 0 重新刹停. 退出时按实际转速缓停再发 "
            "0x92. GIM rev2.2 没有内置无重力/阻尼寄存器.",
        )
        p.add_argument(
            "--limit-iq-a", dest="limit_iq", type=float,
            default=DEFAULT_HOLD_LIMIT_IQ_A,
            help=f"可选的软件力极限判定电流 A; |Iq| 达到该值时才允许轴被拨动(默认 {DEFAULT_HOLD_LIMIT_IQ_A:g} = 不设软件上限, 由电驱 0x01 上限决定)",
        )
        p.add_argument("--sec", dest="seconds", type=float, default=None,
                       help="最长运行秒数; 不给则直到 Ctrl-C")
        p.add_argument("--ramp", type=float, default=DEFAULT_RAMP_S,
                       help=f"退出时缓停时长下限(默认 {DEFAULT_RAMP_S:g})")
        p.add_argument("--decel-rpm-s", dest="decel", type=float, default=DEFAULT_DECEL_RPM_S,
                       help=f"退出时缓停减速斜率 RPM/s(默认 {DEFAULT_DECEL_RPM_S:g})")
        p.add_argument("--max-rpm", dest="max_rpm", type=float, default=None,
                       help="速度指令上限 RPM; 不给则按 0x02/0x11 推算")
        p.add_argument("--hz", type=float, default=DEFAULT_HOLD_HZ,
                       help=f"控制/监视频率(默认 {DEFAULT_HOLD_HZ:g})")
        p.set_defaults(motion_mode=cls)

    @classmethod
    def plan_from_args(cls, args: argparse.Namespace) -> HoldPlan:
        return cls.plan(
            limit_iq_a=args.limit_iq,
            seconds=args.seconds,
            ramp_s=args.ramp,
            decel_rpm_s=args.decel,
            max_rpm=args.max_rpm,
        )

    @classmethod
    def resolve(cls, plan: HoldPlan, first: Sample) -> RunWindow:
        duration_s = None if plan.duration_ms is None else plan.duration_ms / 1000.0
        return RunWindow(target=0.0, duration_s=duration_s)

    @classmethod
    def execute(cls, rt, plan: HoldPlan, report: HoldReport, window: RunWindow, t0: float) -> None:
        limit = plan.max_rpm if plan.max_rpm is not None else rt.output_limit_rpm()
        report.max_rpm = limit
        report.limit_iq_a = plan.limit_iq_a
        rt.emit(
            "hold_mode",
            limit_iq_a=plan.limit_iq_a,
            max_rpm=limit,
            hz=1.0 / rt.period_s,
        )

        last_feedback = None

        def step(ctx, send):
            nonlocal last_feedback
            measured = rt.measured_rpm(last_feedback)
            iq_a = rt.indicator(IND_IQ)
            target = hold_target(
                measured,
                limit_iq_a=plan.limit_iq_a,
                iq_a=iq_a,
                max_rpm=limit,
            )
            feedback = send("speed", target)
            last_feedback = feedback
            sample = Sample(
                rt.clock.now() - t0,
                measured,
                rt.indicator(IND_OUTPUT_ANGLE),
                float(feedback.temp_c),
                iq_a,
                command=target,
                command_mode="speed",
            )
            return TickResult(sample)

        deadline = None if window.duration_s is None else t0 + window.duration_s
        rt.run_ticks(report, start_s=t0, deadline_s=deadline, step=step)
        if window.duration_s is None:
            report.duration_s = rt.clock.now() - t0

    @classmethod
    def stop(cls, rt, plan: HoldPlan, report: HoldReport, t0: float) -> None:
        rpm = rt.current_rpm()
        if rpm is None:
            rpm = report.rpm_before_stop
        start_rpm = rpm if rpm is not None else (report.last_command or 0.0)
        # 静止保持时转速可能被手拨到输出上限以上; 超限的速度帧会被电驱拒绝并置异常,
        # 所以退出缓停的首拍目标也钳到上限.
        rt.speed_stop(
            report,
            t0,
            start_rpm,
            ramp_s=plan.ramp_s,
            decel_rpm_s=plan.decel_rpm_s,
            clamp_rpm=report.max_rpm,
        )

    @classmethod
    def on_interrupt(cls, rt, report: HoldReport) -> None:
        rt.emit("interrupt")

    @classmethod
    def format_event(cls, kind: str, payload: dict) -> str | None:
        if kind != "hold_mode":
            return None
        limit = payload.get("max_rpm")
        limit_text = "" if limit is None else f", 速度上限 {limit:.1f} RPM"
        force_limit = payload.get("limit_iq_a")
        force_text = (
            f"|Iq| 超过 {force_limit:g} A 才允许被拨动"
            if force_limit else "受电驱 0x01 电流上限约束"
        )
        return (
            f"  静止保持模式: 目标速度 0, {force_text}{limit_text}; "
            "外力未超限时保持停止, Ctrl-C 退出"
        )
