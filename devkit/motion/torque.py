"""力矩模式: 0x93 力矩, 默认缓启动; 停止时轴已转则切速度环刹车, 未转则缓释放力矩."""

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
    BRAKE_MIN_RPM,
    DEFAULT_DECEL_RPM_S,
    DEFAULT_RAMP_S,
    check_rate,
    check_ramp,
    check_seconds,
    finite,
)
from .events import CommandMode, Decel


@dataclass(frozen=True)
class TorquePlan(MotionPlan):
    torque_nm: float
    ramp_s: float
    decel_rpm_s: float

    @property
    def mode(self) -> type[MotionMode]:
        return TorqueMode


@dataclass
class TorqueReport(RampedReport):
    target_nm: float | None = None  # 目标输出轴力矩

    def detail_fields(self) -> dict:
        return {**super().detail_fields(), "target_nm": self.target_nm}

    def hint_lines(self) -> list[str]:
        rpm_seen = any(s.rpm is not None for s in self.samples)
        if self.executed and not self.error and rpm_seen and self.peak_rpm < 1.0:
            return [
                "  提示: 轴几乎没动. 可能被外部负载挡住, 或力矩低于减速箱静摩擦/电流环死区; "
                "本机空载实测约 0.3 N·m 起转, 可用 0.2~0.3 s 短脉冲加大力矩再试."
            ]
        return []


class TorqueMode(MotionMode):
    kind = "torque"
    report_type = TorqueReport

    @classmethod
    def plan(
        cls,
        torque_nm: float,
        seconds: float,
        *,
        ramp_s: float = DEFAULT_RAMP_S,
        decel_rpm_s: float = DEFAULT_DECEL_RPM_S,
    ) -> TorquePlan:
        """力矩模式: 空载时轴会持续加速; 0.1 N·m 量级常低于本机空载静摩擦, 只出力不转."""
        torque_nm = finite(torque_nm, "力矩")
        seconds = check_seconds(seconds)
        ramp_s = check_ramp(ramp_s)
        decel_rpm_s = check_rate(decel_rpm_s, "减速斜率")
        duration_ms = int(round(seconds * 1000))
        timing = f", 缓启动 {ramp_s:g} s(含在运行内)" if ramp_s > 0 else ""
        return TorquePlan(
            kind=cls.kind,
            describe=f"力矩模式: 目标 {torque_nm:g} N·m, 运行 {seconds:g} s{timing}, 停止时缓减速",
            duration_ms=duration_ms,
            torque_nm=torque_nm,
            ramp_s=ramp_s,
            decel_rpm_s=decel_rpm_s,
        )

    @classmethod
    def add_cli(cls, add_subcommand) -> None:
        p = add_subcommand(
            "torque", "力矩脉冲(0x93); 空载时轴会持续加速, 停止时按实际转速缓减速"
        )
        p.add_argument(
            "--nm", type=float, required=True,
            help="目标力矩 N·m; 0.1 N·m 量级常低于静摩擦只出力不转, 空载约 0.3 N·m 起转",
        )
        p.add_argument("--sec", dest="seconds", type=float, default=0.2, help="运行秒数(默认 0.2)")
        p.add_argument(
            "--ramp", type=float, default=DEFAULT_RAMP_S,
            help=f"缓启动秒数, 也是缓停止时长下限(默认 {DEFAULT_RAMP_S:g}; 必须大于 0)",
        )
        p.add_argument(
            "--decel-rpm-s", dest="decel", type=float, default=DEFAULT_DECEL_RPM_S,
            help=f"缓停止减速斜率 RPM/s(默认 {DEFAULT_DECEL_RPM_S:g}; 越大停得越快; 0 = 只用 --ramp)",
        )
        p.add_argument("--hz", type=float, default=argparse.SUPPRESS, help="监视频率(默认 20)")
        p.set_defaults(motion_mode=cls)

    @classmethod
    def plan_from_args(cls, args: argparse.Namespace) -> TorquePlan:
        return cls.plan(
            args.nm,
            args.seconds,
            ramp_s=args.ramp,
            decel_rpm_s=args.decel,
        )

    @classmethod
    def resolve(cls, plan: TorquePlan, first: Sample, report: TorqueReport) -> RunWindow:
        report.target_nm = plan.torque_nm
        return RunWindow(duration_s=(plan.duration_ms or 0) / 1000.0)

    @classmethod
    def execute(
        cls,
        rt,
        plan: TorquePlan,
        report: TorqueReport,
        window: RunWindow,
        t0: float,
    ) -> None:
        assert window.duration_s is not None
        duration_s = window.duration_s
        applied = min(plan.ramp_s, duration_s)
        report.ramp_s = plan.ramp_s
        report.ramp_target_s = plan.ramp_s
        report.ramp_applied_s = applied
        rt.run_ramped_torque(
            report,
            target_nm=plan.torque_nm,
            duration_s=duration_s,
            applied_s=applied,
            t0=t0,
        )

    @classmethod
    def stop(cls, rt, plan: TorquePlan, report: TorqueReport, t0: float) -> None:
        rpm = rt.stop_rpm(report)
        if rpm is not None and abs(rpm) >= BRAKE_MIN_RPM:
            rt.decelerate_speed(
                report,
                t0,
                rpm,
                ramp_s=plan.ramp_s,
                decel_rpm_s=plan.decel_rpm_s,
            )
            rt.settle(report, t0)
            return

        start_torque_nm = report.last_command_nm or 0.0
        report.decel_from_rpm = 0.0 if rpm is None else abs(rpm)
        report.decel_s = max(0.0, plan.ramp_s)
        rt.emit(
            Decel(
                mode=CommandMode.TORQUE,
                seconds=report.decel_s,
                from_rpm=report.decel_from_rpm,
                rate_rpm_s=0.0,
                from_torque_nm=start_torque_nm,
            )
        )
        rt.release_torque(report, t0, start_torque_nm, report.decel_s)
