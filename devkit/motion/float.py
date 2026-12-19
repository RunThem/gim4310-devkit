"""零重力漂浮模式: 全程 0x93 力矩, 待机/手拨无力矩, 松手后力矩缓降.

状态机与参数由 `FloatController` 持有, 详见类说明.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

from ..errors import ConfigError
from ..models import IND_IQ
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
    ENABLE_HOLD_MS,
    add_duration_and_stop_args,
    check_optional_max_rpm,
    check_rate,
    check_ramp,
    finite,
    optional_duration_ms,
)
from .events import CommandMode, FloatModeStarted, FloatStateChanged, Neutralize

#: 零重力漂浮模式: 待机/手拨时 0x93 保持 0 N·m, 松手后主动缓降的默认斜率与控制频率
DEFAULT_FLOAT_DECAY_RPM_S = 5.0
DEFAULT_FLOAT_HZ = 100.0
#: 时间差上限, 防止调度卡顿后单拍步长过大
FLOAT_DT_MAX_S = 0.25
#: 兼容旧名
HOLD_DT_MAX_S = FLOAT_DT_MAX_S
#: 零重力漂浮模式状态机阈值(RPM): 3 点中值滤波后的起拨, 停住, 松手回落, 手介入偏差
FLOAT_START_RPM = 1.0
FLOAT_STOP_RPM = 0.5
FLOAT_RELEASE_DROP_RPM = 2.5
FLOAT_RELEASE_EPS_RPM = 0.2
FLOAT_RELEASE_DECLINE_SAMPLES = 2
FLOAT_RELEASE_ERROR_RPM = 4.0
FLOAT_INTERFERE_SAMPLES = 2
FLOAT_ERROR_MIN_REF_RPM = 5.0
#: 进入缓降后的建立拍数(100 Hz 下 8 拍 = 80 ms)
FLOAT_DECAY_GRACE_SAMPLES = 8
#: 手介入后回到无力矩, 速度从最低点回升该值或稳定该拍数后才重新允许松手判定
FLOAT_REARM_RISE_RPM = 2.0
FLOAT_PLATEAU_EPS_RPM = 0.25
FLOAT_PLATEAU_SAMPLES = 3
#: 0x93 力矩缓降: 摩擦前馈(N·m), 速度误差修正(N·m/RPM), 力矩上限与斜率(N·m/s)
#: 实测 50 RPM 附近零斜率约 0.08 N·m, 0.02 N·m 约对应 30 RPM/s, 纹波约 0.5 RPM
FLOAT_DECAY_FF_NM = 0.068
FLOAT_DECAY_KP_NM_PER_RPM = 0.005
FLOAT_DECAY_MAX_TORQUE_NM = 0.15
FLOAT_TORQUE_SLEW_NM_PER_S = 4.0


class FloatController:
    """零重力漂浮状态机: 全程 0x93 力矩模式, 待机/手拨无力矩, 松手后力矩缓降.

    `0xB4/0x14` 静止时有偶发单点尖峰(实测约 +-1.4 RPM), 所以状态判断使用 3 点
    中值滤波后的转速; 原始转速只用于报告.

    - idle: 输出 0x93 力矩 0; 滤波后 |rpm| 达到 FLOAT_START_RPM 进入 driven.
    - driven: 仍输出力矩 0, 跟踪滤波转速幅值峰值; 从峰值回落 FLOAT_RELEASE_DROP_RPM
      且连续下降 FLOAT_RELEASE_DECLINE_SAMPLES 拍, 视为手已松开, 以当前转速
      (外推半拍补偿滤波与总线延迟) 为起点进入 decay.
    - decay: 以 ref_rpm 按 decay_rpm_s 递减作为速度参考, 输出 `0x93` 力矩:
      `方向 * (FLOAT_DECAY_FF_NM + KP * (ref - rpm))`, 并做幅值与斜率限制.
      力矩很小, 手可以轻松盖过; 过了建立期后速度偏离参考超过阈值连续两拍视为手
      介入, 进入 free 并把力矩斜率释放到 0; 滤波转速低于 FLOAT_STOP_RPM 回 idle.
    - free: 手介入后的无力矩跟随; 速度从最低点回升 FLOAT_REARM_RISE_RPM 或稳定
      FLOAT_PLATEAU_SAMPLES 拍后重新进入 driven, 否则回到 idle 前一直保持力矩 0,
      避免手还在拖着减速时被误判为松手而反复进入缓降.
    """

    def __init__(self) -> None:
        self.state = "idle"
        self.ref_rpm = 0.0
        self.peak_mag_rpm = 0.0
        self.peak_sign = 0
        self.filtered_rpm = 0.0
        self.min_mag_rpm = 0.0
        self.torque_cmd_nm = 0.0
        self._hist: list[float] = []
        self._prev_raw_rpm: float | None = None
        self._prev_mag_rpm: float | None = None
        self._decline_count = 0
        self._interfere_count = 0
        self._decay_ticks = 0
        self._plateau_count = 0
        self._prev_post_mag_rpm: float | None = None

    def _set_driven(self, rpm: float) -> None:
        self.state = "driven"
        self.peak_mag_rpm = abs(rpm)
        self.peak_sign = 1 if rpm > 0 else (-1 if rpm < 0 else 0)
        self._decline_count = 0
        self._interfere_count = 0
        self._plateau_count = 0
        self._prev_post_mag_rpm = None

    def _set_free(self, mag: float) -> None:
        self.state = "free"
        self.min_mag_rpm = mag
        self._plateau_count = 0
        self._prev_post_mag_rpm = mag
        self._decline_count = 0
        self._interfere_count = 0
        self.ref_rpm = 0.0

    def _median3(self) -> float:
        values = sorted(self._hist)
        return values[len(values) // 2]

    def step(
        self,
        measured_rpm: float,
        dt_s: float,
        decay_rpm_s: float,
        max_rpm: float | None = None,
    ) -> float:
        """推进一拍, 返回目标力矩 N·m(本模式始终使用 0x93 力矩模式)."""
        measured_rpm_value = float(measured_rpm)
        if not math.isfinite(measured_rpm_value):
            measured_rpm_value = 0.0
        dt_s = max(0.0, float(dt_s))
        prev_raw_rpm = self._prev_raw_rpm
        self._prev_raw_rpm = measured_rpm_value
        self._hist.append(measured_rpm_value)
        if len(self._hist) > 3:
            self._hist.pop(0)
        if len(self._hist) < 3:
            return 0.0

        filtered_rpm = self._median3()
        self.filtered_rpm = filtered_rpm
        mag_rpm = abs(filtered_rpm)
        sign = 1 if filtered_rpm > 0 else (-1 if filtered_rpm < 0 else 0)
        decay_step_rpm = max(0.0, float(decay_rpm_s) * dt_s)

        if self.state == "idle":
            if mag_rpm >= FLOAT_START_RPM:
                self._set_driven(filtered_rpm)
        elif self.state == "driven":
            if mag_rpm <= FLOAT_STOP_RPM:
                self.state = "idle"
                self.peak_mag_rpm = 0.0
                self.peak_sign = 0
                self._decline_count = 0
            elif sign and sign != self.peak_sign:
                self._set_driven(filtered_rpm)
            else:
                if mag_rpm > self.peak_mag_rpm:
                    self.peak_mag_rpm = mag_rpm
                    self.peak_sign = sign or self.peak_sign
                if self._prev_mag_rpm is not None:
                    if mag_rpm <= self._prev_mag_rpm - FLOAT_RELEASE_EPS_RPM:
                        self._decline_count += 1
                    elif mag_rpm >= self._prev_mag_rpm + FLOAT_RELEASE_EPS_RPM:
                        self._decline_count = 0
                if (
                    self.peak_mag_rpm - mag_rpm >= FLOAT_RELEASE_DROP_RPM
                    and self._decline_count >= FLOAT_RELEASE_DECLINE_SAMPLES
                ):
                    self.state = "decay"
                    ref_rpm = measured_rpm_value
                    if prev_raw_rpm is not None:
                        ref_rpm = measured_rpm_value + 0.5 * (
                            measured_rpm_value - prev_raw_rpm
                        )
                    self.ref_rpm = ref_rpm
                    self._interfere_count = 0
                    self._decay_ticks = 0
        elif self.state == "decay":
            self._decay_ticks += 1
            if mag_rpm <= FLOAT_STOP_RPM:
                self.state = "idle"
                self.ref_rpm = 0.0
                self._interfere_count = 0
            else:
                tolerance_rpm = max(
                    FLOAT_RELEASE_ERROR_RPM, 3.0 * decay_step_rpm
                )
                speed_far = (
                    self._decay_ticks > FLOAT_DECAY_GRACE_SAMPLES
                    and abs(self.ref_rpm) >= FLOAT_ERROR_MIN_REF_RPM
                    and abs(measured_rpm_value - self.ref_rpm) > tolerance_rpm
                )
                if speed_far:
                    self._interfere_count += 1
                    if self._interfere_count >= FLOAT_INTERFERE_SAMPLES:
                        self._set_free(mag_rpm)
                else:
                    self._interfere_count = 0
        elif self.state == "free":
            if mag_rpm <= FLOAT_STOP_RPM:
                self.state = "idle"
                self.min_mag_rpm = 0.0
                self._plateau_count = 0
                self._prev_post_mag_rpm = None
            else:
                if mag_rpm < self.min_mag_rpm:
                    self.min_mag_rpm = mag_rpm
                if (
                    self._prev_post_mag_rpm is not None
                    and abs(mag_rpm - self._prev_post_mag_rpm)
                    <= FLOAT_PLATEAU_EPS_RPM
                ):
                    self._plateau_count += 1
                else:
                    self._plateau_count = 0
                self._prev_post_mag_rpm = mag_rpm
                if (
                    mag_rpm >= self.min_mag_rpm + FLOAT_REARM_RISE_RPM
                    or self._plateau_count >= FLOAT_PLATEAU_SAMPLES
                ):
                    self._set_driven(filtered_rpm)

        self._prev_mag_rpm = mag_rpm
        desired_nm = 0.0
        if self.state == "decay":
            if self.ref_rpm > decay_step_rpm:
                self.ref_rpm -= decay_step_rpm
            elif self.ref_rpm < -decay_step_rpm:
                self.ref_rpm += decay_step_rpm
            else:
                self.ref_rpm = 0.0
            if max_rpm is not None:
                limit = abs(float(max_rpm))
                self.ref_rpm = max(-limit, min(limit, self.ref_rpm))
            if self.ref_rpm != 0:
                direction = 1.0 if self.ref_rpm > 0 else -1.0
                error_rpm = direction * (self.ref_rpm - filtered_rpm)
                mag_nm = (
                    FLOAT_DECAY_FF_NM + FLOAT_DECAY_KP_NM_PER_RPM * error_rpm
                )
                mag_nm = max(
                    -FLOAT_DECAY_MAX_TORQUE_NM,
                    min(FLOAT_DECAY_MAX_TORQUE_NM, mag_nm),
                )
                desired_nm = direction * mag_nm

        max_delta_nm = FLOAT_TORQUE_SLEW_NM_PER_S * dt_s
        if max_delta_nm > 0:
            delta_nm = max(
                -max_delta_nm,
                min(max_delta_nm, desired_nm - self.torque_cmd_nm),
            )
            self.torque_cmd_nm += delta_nm
        elif desired_nm == 0:
            self.torque_cmd_nm = 0.0
        return self.torque_cmd_nm


@dataclass(frozen=True)
class FloatPlan(MotionPlan):
    decay_rpm_s: float
    ramp_s: float
    decel_rpm_s: float
    max_rpm: float | None

    @property
    def mode(self) -> type[MotionMode]:
        return FloatMode


@dataclass
class FloatReport(DecelReport):
    decay_rpm_s: float | None = None  # float 模式的缓降斜率
    max_rpm: float | None = None      # hold/float 模式使用的速度上限

    hold_label = "力矩 0 保持"

    def detail_fields(self) -> dict:
        return {
            **super().detail_fields(),
            "decay_rpm_s": self.decay_rpm_s,
            "max_rpm": None if self.max_rpm is None else round(self.max_rpm, 3),
        }

    def detail_lines(self) -> list[str]:
        lines = []
        if self.decay_rpm_s is not None:
            detail = f"缓降 {self.decay_rpm_s:g} RPM/s"
            if self.max_rpm is not None:
                detail += f", 速度上限 {self.max_rpm:.1f} RPM"
            lines.append(f"  零重力    {detail}")
        return lines + super().detail_lines()


class FloatMode(MotionMode):
    kind = "float"
    report_type = FloatReport
    interrupt_is_normal_exit = True

    @classmethod
    def plan(
        cls,
        *,
        decay_rpm_s: float = DEFAULT_FLOAT_DECAY_RPM_S,
        seconds: float | None = None,
        ramp_s: float = DEFAULT_RAMP_S,
        decel_rpm_s: float = DEFAULT_DECEL_RPM_S,
        max_rpm: float | None = None,
    ) -> FloatPlan:
        """零重力漂浮模式: 待机无力矩, 松手后输出小力矩按 `decay_rpm_s` 主动缓降."""
        decay_rpm_s = finite(decay_rpm_s, "缓降斜率")
        if decay_rpm_s <= 0:
            raise ConfigError(f"缓降斜率必须大于 0, 实际 {decay_rpm_s:g} RPM/s")
        ramp_s = check_ramp(ramp_s)
        decel_rpm_s = check_rate(decel_rpm_s, "减速斜率")
        duration_ms = optional_duration_ms(seconds)
        max_rpm = check_optional_max_rpm(max_rpm)
        timing = f"最长 {seconds:g} s" if seconds is not None else "Ctrl-C 退出"
        return FloatPlan(
            kind=cls.kind,
            describe=f"零重力漂浮模式: 待机 0 N·m, 松手按 {decay_rpm_s:g} RPM/s 主动缓降, {timing}",
            duration_ms=duration_ms,
            decay_rpm_s=decay_rpm_s,
            ramp_s=ramp_s,
            decel_rpm_s=decel_rpm_s,
            max_rpm=max_rpm,
        )

    @classmethod
    def add_cli(cls, add_subcommand) -> None:
        p = add_subcommand(
            "float",
            "零重力漂浮模式: 待机 0x93 力矩 0, 手拨自由转动, 松手后力矩缓降",
            "零重力漂浮模式: 全程使用 0x93 力矩模式. 使能与手拨期间保持 0 N·m (零 Iq, "
            "无电磁阻力, 只有减速器摩擦), 手可以自由拨动; 检测到拨动后继续无力矩跟随, "
            "从转速峰值回落(判定手已松开) 后输出很小的缓降力矩(摩擦前馈 + 小 P 修正, "
            "斜率限制), 按 --decay-rpm-s 参考斜率主动缓降; 缓降中转速偏离参考超过阈值视为"
            "手重新介入, 立即把力矩缓释到 0 进入无力矩跟随; 停到低速后回到无力矩待机, "
            "可再次拨动. 退出时按实际转速缓停再发 0x92.",
        )
        p.add_argument(
            "--decay-rpm-s", dest="decay", type=float, default=DEFAULT_FLOAT_DECAY_RPM_S,
            help=f"松手后参考缓降斜率 RPM/s(默认 {DEFAULT_FLOAT_DECAY_RPM_S:g})",
        )
        add_duration_and_stop_args(
            p,
            hz_default=DEFAULT_FLOAT_HZ,
            max_rpm_help="缓降参考转速上限 RPM; 不给则按 0x02/0x11 推算",
        )
        p.set_defaults(motion_mode=cls)

    @classmethod
    def plan_from_args(cls, args: argparse.Namespace) -> FloatPlan:
        return cls.plan(
            decay_rpm_s=args.decay,
            seconds=args.seconds,
            ramp_s=args.ramp,
            decel_rpm_s=args.decel,
            max_rpm=args.max_rpm,
        )

    @classmethod
    def resolve(cls, plan: FloatPlan, first: Sample, report: FloatReport) -> RunWindow:
        duration_s = None if plan.duration_ms is None else plan.duration_ms / 1000.0
        return RunWindow(duration_s=duration_s)

    @classmethod
    def idle_mode(cls) -> CommandMode:
        return CommandMode.TORQUE

    @classmethod
    def neutralize(cls, rt, plan: FloatPlan, report: FloatReport) -> None:
        # 先按规则发速度 0 覆盖残留, 再用 0x93 力矩 0 作为最后一条指令:
        # 0x91 使能瞬间即进入无力矩状态.
        rt.send_speed(0.0, ENABLE_HOLD_MS)
        neutral = rt.send_torque(0.0, ENABLE_HOLD_MS)
        report.res_neutral = neutral.res_code
        rt.emit(Neutralize(res=report.res_neutral, mode=CommandMode.TORQUE))

    @classmethod
    def execute(cls, rt, plan: FloatPlan, report: FloatReport, window: RunWindow, t0: float) -> None:
        limit = plan.max_rpm if plan.max_rpm is not None else rt.output_limit_rpm()
        report.decay_rpm_s = plan.decay_rpm_s
        report.max_rpm = limit
        rt.emit(
            FloatModeStarted(
                decay_rpm_s=plan.decay_rpm_s,
                max_rpm=limit,
                hz=1.0 / rt.period_s,
            )
        )

        controller = FloatController()
        last_feedback = None

        def step(ctx, send):
            nonlocal last_feedback
            dt_s = min(FLOAT_DT_MAX_S, max(0.0, ctx.dt_s))
            measured_rpm = rt.measured_rpm(last_feedback)
            prev_state = controller.state
            # controller 内部做 3 点中值滤波, 状态判断用滤波值, 记录保留原始转速.
            torque_nm = controller.step(measured_rpm, dt_s, plan.decay_rpm_s, limit)
            if controller.state != prev_state:
                rt.emit(FloatStateChanged(state=controller.state, rpm=measured_rpm))
            feedback = send.torque(torque_nm)
            last_feedback = feedback
            sample = Sample(
                rt.clock.now() - t0,
                measured_rpm,
                feedback.pos_rad,
                float(feedback.temp_c),
                rt.indicator(IND_IQ),
            )
            sample.record_torque_command(torque_nm)
            return TickResult(sample)

        deadline = None if window.duration_s is None else t0 + window.duration_s
        rt.run_ticks(report, start_s=t0, deadline_s=deadline, step=step)
        if window.duration_s is None:
            report.duration_s = rt.clock.now() - t0

    @classmethod
    def stop(cls, rt, plan: FloatPlan, report: FloatReport, t0: float) -> None:
        start_rpm = rt.stop_start_rpm(report)
        rt.speed_stop(
            report,
            t0,
            start_rpm,
            ramp_s=plan.ramp_s,
            decel_rpm_s=plan.decel_rpm_s,
            clamp_rpm=report.max_rpm,
            first_duration_ms=0,
        )
