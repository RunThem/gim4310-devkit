"""运动执行期的共享服务: 节拍循环, 采样, 控制帧下发与停止原语.

各模式模块只通过这些原语读写电机与时钟, 不直接实现排程或重试逻辑.
"""

from __future__ import annotations

from typing import Callable

from .. import frames
from ..client import GimClient
from ..clock import Clock
from ..errors import DevkitError, ProtocolError
from ..machine import MachineParams
from ..models import (
    IND_BOARD_TEMP,
    IND_IQ,
    IND_MOTOR_TEMP,
    IND_OUTPUT_ANGLE,
    IND_OUTPUT_RPM,
)
from .base import (
    DecelReport,
    MotionReport,
    Sample,
    SendCommand,
    SetpointChannel,
    TickContext,
    TickResult,
    TickStep,
)
from .common import (
    SETTLE_MAX_S,
    SETTLE_RPM,
    STOP_ATTEMPTS,
    STOP_GAP_S,
    decel_seconds,
    ramp_in_setpoint,
    smoothstep,
)
from .events import (
    CommandMode,
    Decel,
    MotionEvent,
    Ramp,
    SampleTaken,
    Settled,
    Stopped,
)

_NOTIFY = Callable[[MotionEvent], None]


class MotionRuntime:
    """执行期共享服务: 时钟与节拍, 采样, 控制帧下发, 缓停与停止帧."""

    def __init__(
        self,
        client: GimClient,
        *,
        period_s: float,
        setpoint_ms: int,
        clock: Clock,
        emit: _NOTIFY,
    ) -> None:
        self.client = client
        self.period_s = period_s
        self.setpoint_ms = setpoint_ms
        self.clock = clock
        self._emit = emit

    def emit(self, event: MotionEvent) -> None:
        self._emit(event)

    def indicator(self, ind_id: int) -> float | None:
        return self.client.indicator(ind_id)

    def fault_value(self) -> int | None:
        try:
            value = self.client.read_fault().value
        except ProtocolError:
            return None
        return None if value is None else int(value)

    def sample(self, t_s: float) -> Sample:
        temps = [
            v for v in (self.indicator(IND_BOARD_TEMP), self.indicator(IND_MOTOR_TEMP))
            if v is not None
        ]
        return Sample(
            t_s,
            self.indicator(IND_OUTPUT_RPM),
            self.indicator(IND_OUTPUT_ANGLE),
            max(temps) if temps else None,
            self.indicator(IND_IQ),
        )

    def current_rpm(self) -> float | None:
        try:
            return self.client.indicator(IND_OUTPUT_RPM)
        except DevkitError:
            return None

    def measured_rpm(self, last_feedback: frames.Feedback | None) -> float:
        """读当前输出轴转速; 读不到时退回上一帧控制应答, 仍不可知则按 0."""
        measured = self.current_rpm()
        if measured is None and last_feedback is not None:
            measured = last_feedback.speed_rpm
        return 0.0 if measured is None else measured

    def stop_rpm(self, report: MotionReport) -> float | None:
        """当前输出轴转速; 读不到时退回报告里最后一个样本的转速."""
        rpm = self.current_rpm()
        if rpm is None:
            rpm = report.rpm_before_stop
        return rpm

    def stop_start_rpm(
        self, report: MotionReport, *, default_rpm: float = 0.0
    ) -> float:
        """停止段起始转速; 当前转速与报告样本都不可知时用 `default_rpm`."""
        rpm = self.stop_rpm(report)
        return default_rpm if rpm is None else rpm

    def machine_params(self) -> MachineParams | None:
        """取客户端缓存的机型参数; 读取失败返回 None."""
        try:
            return self.client.machine_params()
        except DevkitError:
            return None

    def output_limit_rpm(self) -> float | None:
        """按 `0x02` / `0x11` 推算输出轴转速上限; 读取失败返回 None."""
        machine = self.machine_params()
        return None if machine is None else machine.output_limit_rpm

    @staticmethod
    def _duration_ms(duration_ms: int | None, default_ms: int) -> int:
        return default_ms if duration_ms is None else max(0, int(duration_ms))

    def send_speed(self, target_rpm: float, duration_ms: int | None = None) -> frames.Feedback:
        duration = self._duration_ms(duration_ms, self.setpoint_ms)
        return self.client.speed(target_rpm, duration)

    def send_torque(self, torque_nm: float, duration_ms: int | None = None) -> frames.Feedback:
        duration = self._duration_ms(duration_ms, self.setpoint_ms)
        return self.client.torque(torque_nm, duration)

    def send_zero(
        self, command_mode: CommandMode, duration_ms: int | None = None
    ) -> frames.Feedback:
        """下发该模式下的 0 目标帧(0 RPM 或 0 N·m)."""
        if command_mode is CommandMode.TORQUE:
            return self.send_torque(0.0, duration_ms)
        return self.send_speed(0.0, duration_ms)

    def position(self, angle_rad: float, duration_ms: int) -> frames.Feedback:
        return self.client.position(angle_rad, duration_ms)

    def run_ticks(
        self,
        report: MotionReport,
        *,
        start_s: float,
        deadline_s: float | None,
        step: TickStep,
        book_first: bool = True,
        start_delay_s: float = 0.0,
        include_deadline_tick: bool = False,
        relative_schedule: bool = False,
    ) -> None:
        """统一的节拍循环: 排程, sleep, deadline, 发送记账与样本记录.

        每拍回调只负责本模式的读取, 状态推进, 模式事件与采样构造; 控制帧通过循环传入的
        `SetpointChannel` 下发. `book_first` 为 True 时把首拍应答记入报告并发出 command
        事件; 停止段与位置监视不重复记账. `start_delay_s` 是首拍前的额外等待(用于
        settle). `include_deadline_tick` 为 True 时, sleep 跨过 deadline 仍执行该拍(位置
        监视与 settle 需要边界采样). `relative_schedule` 为 True 时下一拍从本拍处理结束
        时起算一个周期, 保持 settle 原先的固定等待语义.
        """
        next_t_s = start_s + start_delay_s
        previous_t_s = next_t_s
        index = 0
        channel = SetpointChannel(
            self, report, start_s=start_s, book_first=book_first
        )

        while True:
            now_s = self.clock.now()
            if deadline_s is not None and now_s >= deadline_s:
                break
            if next_t_s > now_s:
                self.clock.sleep(next_t_s - now_s)
                now_s = self.clock.now()
                if (
                    not include_deadline_tick
                    and deadline_s is not None
                    and now_s >= deadline_s
                ):
                    break
            if not relative_schedule:
                next_t_s += self.period_s
            ctx = TickContext(
                now_s=now_s,
                elapsed_s=now_s - start_s,
                dt_s=max(0.0, now_s - previous_t_s),
                index=index,
            )
            previous_t_s = now_s
            index += 1
            result = step(ctx, channel)
            self.record(report, result.sample)
            if relative_schedule:
                next_t_s = self.clock.now() + self.period_s
            if result.done:
                break

    def _run_ramped(
        self,
        report: MotionReport,
        *,
        duration_s: float,
        applied_s: float,
        t0: float,
        speed_target_rpm: float | None = None,
        torque_target_nm: float | None = None,
    ) -> None:
        deadline = t0 + duration_s
        phase_prev = ""

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            nonlocal phase_prev
            if speed_target_rpm is not None:
                value_rpm, phase = ramp_in_setpoint(
                    speed_target_rpm, ctx.elapsed_s, duration_s, applied_s
                )
                if phase != phase_prev:
                    phase_prev = phase
                    self.emit(
                        Ramp(
                            phase=phase,
                            target_rpm=speed_target_rpm,
                            seconds=applied_s,
                        )
                    )
                send.speed(value_rpm, self.setpoint_ms)
                sample = self.sample(self.clock.now() - t0)
                sample.record_speed_command(value_rpm)
                return TickResult(sample)
            assert torque_target_nm is not None
            value_nm, phase = ramp_in_setpoint(
                torque_target_nm, ctx.elapsed_s, duration_s, applied_s
            )
            if phase != phase_prev:
                phase_prev = phase
                self.emit(
                    Ramp(
                        phase=phase,
                        target_nm=torque_target_nm,
                        seconds=applied_s,
                    )
                )
            send.torque(value_nm, self.setpoint_ms)
            sample = self.sample(self.clock.now() - t0)
            sample.record_torque_command(value_nm)
            return TickResult(sample)

        self.run_ticks(report, start_s=t0, deadline_s=deadline, step=step)

    def run_ramped_speed(
        self,
        report: MotionReport,
        *,
        target_rpm: float,
        duration_s: float,
        applied_s: float,
        t0: float,
    ) -> None:
        """速度模式运行段: 按斜坡下发目标, 每拍 Duration 只写一个控制周期."""
        self._run_ramped(
            report,
            duration_s=duration_s,
            applied_s=applied_s,
            t0=t0,
            speed_target_rpm=target_rpm,
        )

    def run_ramped_torque(
        self,
        report: MotionReport,
        *,
        target_nm: float,
        duration_s: float,
        applied_s: float,
        t0: float,
    ) -> None:
        """力矩模式运行段: 按斜坡下发目标, 每拍 Duration 只写一个控制周期."""
        self._run_ramped(
            report,
            duration_s=duration_s,
            applied_s=applied_s,
            t0=t0,
            torque_target_nm=target_nm,
        )

    def record(self, report: MotionReport, sample: Sample) -> None:
        report.record(sample)
        self.emit(SampleTaken(sample=sample))

    def _ramp_speed_to_zero(
        self,
        report: MotionReport,
        t0: float,
        start_rpm: float,
        seconds_s: float,
        *,
        first_duration_ms: int | None = None,
    ) -> None:
        """把速度指令按 S 形从起始转速降到 0, 最后补一帧 0 并记账."""
        start_rpm = float(start_rpm)
        t_start_s = self.clock.now()

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            value_rpm = start_rpm * (1.0 - smoothstep(ctx.elapsed_s / seconds_s))
            duration_ms = first_duration_ms if ctx.index == 0 else None
            send.speed(value_rpm, duration_ms)
            sample = self.sample(self.clock.now() - t0)
            sample.record_speed_command(value_rpm)
            return TickResult(sample)

        self.run_ticks(
            report,
            start_s=t_start_s,
            deadline_s=t_start_s + seconds_s,
            step=step,
            book_first=False,
        )
        zero = self.send_speed(0.0)
        report.last_command_rpm = 0.0
        report.res_zero = zero.res_code
        self.emit(Settled(feedback=zero))

    def _ramp_torque_to_zero(
        self,
        report: MotionReport,
        t0: float,
        start_torque_nm: float,
        seconds_s: float,
    ) -> None:
        """轴未转时只把力矩指令按 S 形缓释放到 0, 最后补一帧 0 并记账."""
        start_torque_nm = float(start_torque_nm)
        t_start_s = self.clock.now()

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            value_nm = start_torque_nm * (1.0 - smoothstep(ctx.elapsed_s / seconds_s))
            send.torque(value_nm)
            sample = self.sample(self.clock.now() - t0)
            sample.record_torque_command(value_nm)
            return TickResult(sample)

        self.run_ticks(
            report,
            start_s=t_start_s,
            deadline_s=t_start_s + seconds_s,
            step=step,
            book_first=False,
        )
        zero = self.send_torque(0.0)
        report.last_command_nm = 0.0
        report.res_zero = zero.res_code
        self.emit(Settled(feedback=zero))

    def decelerate_speed(
        self,
        report: DecelReport,
        t0: float,
        start_rpm: float,
        *,
        ramp_s: float,
        decel_rpm_s: float,
        first_duration_ms: int | None = None,
    ) -> None:
        """把速度环目标从实际转速按 S 形降到 0; 转速越高耗时越长."""
        start_rpm = float(start_rpm)
        report.decel_from_rpm = abs(start_rpm)
        report.decel_s = decel_seconds(start_rpm, ramp_s, decel_rpm_s)
        self.emit(
            Decel(
                mode=CommandMode.SPEED,
                seconds=report.decel_s,
                from_rpm=start_rpm,
                rate_rpm_s=decel_rpm_s,
            )
        )
        self._ramp_speed_to_zero(
            report,
            t0,
            start_rpm,
            report.decel_s,
            first_duration_ms=first_duration_ms,
        )

    def speed_stop(
        self,
        report: DecelReport,
        t0: float,
        start_rpm: float,
        *,
        ramp_s: float,
        decel_rpm_s: float,
        clamp_rpm: float | None = None,
        first_duration_ms: int | None = None,
    ) -> None:
        """速度模式的完整停车: 可选钳制, 缓停到 0, 等轴停住."""
        if clamp_rpm is not None:
            limit = float(clamp_rpm)
            start_rpm = max(-limit, min(limit, start_rpm))
        self.decelerate_speed(
            report,
            t0,
            start_rpm,
            ramp_s=ramp_s,
            decel_rpm_s=decel_rpm_s,
            first_duration_ms=first_duration_ms,
        )
        self.settle(report, t0)

    def release_torque(
        self,
        report: MotionReport,
        t0: float,
        start_torque_nm: float,
        seconds_s: float,
    ) -> None:
        """轴未转时只把力矩指令缓释放到 0."""
        self._ramp_torque_to_zero(report, t0, start_torque_nm, seconds_s)

    def settle(self, report: MotionReport, t0: float) -> None:
        """速度模式缓降到 0 后, 等输出轴真正停住再交回 finally 发 0x92.

        速度环跟随斜坡有滞后, 斜坡归零时轴可能还有几 RPM; 立刻断使能等于在残余
        转速下撤掉力矩, 正是要规避的抽搐. 最多等 SETTLE_MAX_S, 读不到转速不等.
        """
        t_start_s = self.clock.now()
        settle_until_s = t_start_s + SETTLE_MAX_S

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            send.speed(0.0)
            sample = self.sample(self.clock.now() - t0)
            sample.record_speed_command(0.0)
            done = sample.rpm is None or abs(sample.rpm) <= SETTLE_RPM
            return TickResult(sample, done=done)

        self.run_ticks(
            report,
            start_s=t_start_s,
            deadline_s=settle_until_s,
            step=step,
            book_first=False,
            start_delay_s=self.period_s,
            include_deadline_tick=True,
            relative_schedule=True,
        )

    def safe_stop(self, report: MotionReport) -> None:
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
            self.clock.sleep(STOP_GAP_S)
        report.rpm_after_stop = self.client.indicator(IND_OUTPUT_RPM)
        report.fault_after = self.fault_value()
        self.emit(Stopped(stop_res=tuple(report.stop_res), fault_after=report.fault_after))
