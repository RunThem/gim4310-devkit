"""速度模式: 0x94 速度环, 默认按加速度爬坡, 停止按实际转速缓停."""

from __future__ import annotations

import argparse
from dataclasses import dataclass

from .base import (
    MotionMode,
    MotionPlan,
    RampedReport,
    RunWindow,
    Sample,
)
from .common import (
    DEFAULT_ACCEL_RPM_S,
    DEFAULT_DECEL_RPM_S,
    DEFAULT_RAMP_S,
    check_rate,
    check_ramp,
    check_seconds,
    finite,
    ramp_seconds,
)


@dataclass(frozen=True)
class SpinPlan(MotionPlan):
    rpm: float
    ramp_s: float
    accel_rpm_s: float
    decel_rpm_s: float

    @property
    def mode(self) -> type[MotionMode]:
        return SpinMode


@dataclass
class SpinReport(RampedReport):
    target_rpm: float | None = None   # 目标输出轴转速
    accel_rpm_s: float | None = None  # 速度模式使用的缓启动加速度

    def _accel_note(self) -> str | None:
        if self.accel_rpm_s and (self.ramp_target_s or 0.0) > (self.ramp_s or 0.0) + 1e-9:
            return f"{self.accel_rpm_s:g} RPM/s"
        return None

    def detail_fields(self) -> dict:
        return {
            **super().detail_fields(),
            "target_rpm": self.target_rpm,
            "accel_rpm_s": self.accel_rpm_s,
        }


class SpinMode(MotionMode):
    kind = "spin"
    report_type = SpinReport

    @classmethod
    def plan(
        cls,
        rpm: float,
        seconds: float,
        *,
        ramp_s: float = DEFAULT_RAMP_S,
        accel_rpm_s: float = DEFAULT_ACCEL_RPM_S,
        decel_rpm_s: float = DEFAULT_DECEL_RPM_S,
    ) -> SpinPlan:
        rpm = finite(rpm, "转速")
        seconds = check_seconds(seconds)
        ramp_s = check_ramp(ramp_s)
        accel_rpm_s = check_rate(accel_rpm_s, "缓启动加速度")
        decel_rpm_s = check_rate(decel_rpm_s, "减速斜率")
        duration_ms = int(round(seconds * 1000))
        ramp_est = ramp_seconds(rpm, ramp_s, accel_rpm_s)
        timing = f", 缓启动 {ramp_est:g} s(含在运行内)" if ramp_est > 0 else ""
        return SpinPlan(
            kind=cls.kind,
            describe=f"速度模式: 目标 {rpm:g} RPM, 运行 {seconds:g} s{timing}, 缓停止另计",
            duration_ms=duration_ms,
            rpm=rpm,
            ramp_s=ramp_s,
            accel_rpm_s=accel_rpm_s,
            decel_rpm_s=decel_rpm_s,
        )

    @classmethod
    def add_cli(cls, add_subcommand) -> None:
        p = add_subcommand("spin", "速度模式运行(0x94); 默认按 120 RPM/s 爬坡, 缓停按实际转速")
        p.add_argument("--rpm", type=float, required=True, help="目标输出轴转速, 负值为反转")
        p.add_argument("--sec", dest="seconds", type=float, required=True, help="运行秒数(含缓启动)")
        p.add_argument(
            "--ramp", type=float, default=DEFAULT_RAMP_S,
            help=f"缓启动时长下限, 也是缓停止下限(默认 {DEFAULT_RAMP_S:g}; 必须大于 0)",
        )
        p.add_argument(
            "--accel-rpm-s", dest="accel", type=float, default=DEFAULT_ACCEL_RPM_S,
            help=f"缓启动加速度 RPM/s(默认 {DEFAULT_ACCEL_RPM_S:g}; 120 RPM 需 1.0 s; 0 = 只用 --ramp)",
        )
        p.add_argument(
            "--decel-rpm-s", dest="decel", type=float, default=DEFAULT_DECEL_RPM_S,
            help=f"缓停止减速斜率 RPM/s(默认 {DEFAULT_DECEL_RPM_S:g}; 越大停得越快; 0 = 只用 --ramp)",
        )
        p.add_argument("--hz", type=float, default=argparse.SUPPRESS, help="监视频率(默认 20)")
        p.set_defaults(motion_mode=cls)

    @classmethod
    def plan_from_args(cls, args: argparse.Namespace) -> SpinPlan:
        return cls.plan(
            args.rpm,
            args.seconds,
            ramp_s=args.ramp,
            accel_rpm_s=args.accel,
            decel_rpm_s=args.decel,
        )

    @classmethod
    def resolve(cls, plan: SpinPlan, first: Sample, report: SpinReport) -> RunWindow:
        report.target_rpm = plan.rpm
        return RunWindow(duration_s=(plan.duration_ms or 0) / 1000.0)

    @classmethod
    def execute(
        cls,
        rt,
        plan: SpinPlan,
        report: SpinReport,
        window: RunWindow,
        t0: float,
    ) -> None:
        assert window.duration_s is not None
        duration_s = window.duration_s
        wanted = ramp_seconds(plan.rpm, plan.ramp_s, plan.accel_rpm_s)
        applied = min(wanted, duration_s)
        report.ramp_s = plan.ramp_s
        report.ramp_target_s = wanted
        report.ramp_applied_s = applied
        report.accel_rpm_s = plan.accel_rpm_s
        rt.run_ramped_speed(
            report,
            target_rpm=plan.rpm,
            duration_s=duration_s,
            applied_s=applied,
            t0=t0,
        )

    @classmethod
    def stop(cls, rt, plan: SpinPlan, report: SpinReport, t0: float) -> None:
        start_rpm = rt.stop_start_rpm(
            report, default_rpm=report.last_command_rpm or 0.0
        )
        rt.speed_stop(
            report,
            t0,
            start_rpm,
            ramp_s=plan.ramp_s,
            decel_rpm_s=plan.decel_rpm_s,
        )
