"""位置模式: 0x95 位置指令由电驱自己生成运动曲线, 不再叠加斜坡."""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

from ..errors import ConfigError
from .base import MotionMode, MotionPlan, MotionReport, RunWindow, Sample, TickResult
from .common import RAD_S_TO_RPM, check_seconds, finite
from .events import CommandSent


@dataclass
class MoveReport(MotionReport):
    """位置模式报告: 记录解算后的绝对目标位置."""

    target_rad: float | None = None

    def detail_fields(self) -> dict:
        target = None if self.target_rad is None else round(self.target_rad, 5)
        return {**super().detail_fields(), "target_rad": target}

#: 位置模式默认巡航转速与最短时长
DEFAULT_CRUISE_RPM = 30.0
MIN_MOVE_S = 0.2


@dataclass(frozen=True)
class MovePlan(MotionPlan):
    target_rad: float
    relative: bool
    cruise_rpm: float

    @property
    def mode(self) -> type[MotionMode]:
        return MoveMode


class MoveMode(MotionMode):
    kind = "move"
    report_type = MoveReport

    @classmethod
    def plan(
        cls,
        target_rad: float,
        *,
        relative: bool = False,
        seconds: float | None = None,
        cruise_rpm: float = DEFAULT_CRUISE_RPM,
    ) -> MovePlan:
        target_rad = finite(target_rad, "目标位置")
        cruise_rpm = finite(cruise_rpm, "巡航转速")
        if cruise_rpm <= 0:
            raise ConfigError(f"巡航转速必须大于 0, 实际 {cruise_rpm:g} RPM")
        duration_ms = None if seconds is None else int(round(check_seconds(seconds) * 1000))
        what = "增量" if relative else "目标"
        timing = f", 时长 {seconds:g} s" if seconds is not None else f", 巡航 {cruise_rpm:g} RPM"
        return MovePlan(
            kind="jog" if relative else "move",
            describe=f"位置模式: {what} {target_rad:+g} rad{timing}",
            duration_ms=duration_ms,
            target_rad=target_rad,
            relative=relative,
            cruise_rpm=cruise_rpm,
        )

    @classmethod
    def add_cli(cls, add_subcommand) -> None:
        for name, relative, help_text in (
            ("move", False, "到绝对位置(0x95)"),
            ("jog", True, "相对当前位置转动(0x95)"),
        ):
            p = add_subcommand(name, help_text)
            p.set_defaults(motion_mode=cls, relative=relative)
            cls._add_target_args(p)

    @staticmethod
    def _add_target_args(parser: argparse.ArgumentParser) -> None:
        group = parser.add_mutually_exclusive_group(required=True)
        group.add_argument("--rad", type=float, help="目标位置/增量, rad")
        group.add_argument("--deg", type=float, help="目标位置/增量, 度")
        group.add_argument("--turns", type=float, help="目标位置/增量, 圈")
        parser.add_argument("--sec", dest="seconds", type=float, default=None, help="运动时长; 不给则按巡航转速推算")
        parser.add_argument("--rpm", type=float, default=None, help=f"巡航转速(默认 {DEFAULT_CRUISE_RPM:g} RPM)")
        parser.add_argument("--hz", type=float, default=argparse.SUPPRESS, help="监视频率(默认 20)")

    @classmethod
    def plan_from_args(cls, args: argparse.Namespace) -> MovePlan:
        return cls.plan(
            _target_rad(args),
            relative=args.relative,
            seconds=args.seconds,
            cruise_rpm=args.rpm if args.rpm is not None else DEFAULT_CRUISE_RPM,
        )

    @classmethod
    def resolve(cls, plan: MovePlan, first: Sample, report: MoveReport) -> RunWindow:
        assert first.angle_rad is not None
        angle_now = first.angle_rad
        target_rad = plan.target_rad + angle_now if plan.relative else plan.target_rad
        delta = target_rad - angle_now
        if plan.duration_ms is None:
            cruise_rad_s = plan.cruise_rpm / RAD_S_TO_RPM
            seconds_s = max(abs(delta) / cruise_rad_s, MIN_MOVE_S)
        else:
            seconds_s = plan.duration_ms / 1000.0
        report.target_rad = target_rad
        return RunWindow(duration_s=seconds_s)

    @classmethod
    def execute(cls, rt, plan: MovePlan, report: MoveReport, window: RunWindow, t0: float) -> None:
        assert window.duration_s is not None
        assert report.target_rad is not None
        duration_s = window.duration_s
        duration_ms = int(round(duration_s * 1000))
        report.feedback = rt.position(report.target_rad, duration_ms)
        report.res_command = report.feedback.res_code
        rt.emit(CommandSent(feedback=report.feedback, t0=t0))

        def step(ctx, send):
            return TickResult(rt.sample(ctx.now_s - t0))

        rt.run_ticks(
            report,
            start_s=t0,
            deadline_s=t0 + duration_s,
            step=step,
            book_first=False,
            include_deadline_tick=True,
        )


def _target_rad(args: argparse.Namespace) -> float:
    if args.rad is not None:
        return args.rad
    if args.deg is not None:
        return math.radians(args.deg)
    return args.turns * 2.0 * math.pi
