"""运动执行器: 把"启动 -> 指令 -> 监视 -> 停止"串成一条流程.

    异常检查 -> 速度/力矩 0 覆盖残留指令 -> 0x91 启动 -> 空闲指令保持
    -> 缓启动 -> 目标保持 -> 缓停止 -> 0 -> 等轴停住
    -> 0x92 停止 x2

电驱会保存最后一条控制指令并在使能瞬间执行, 未使能时控制帧同样被接受并保存
(docs/05 §1), 所以启动之前先发空闲指令把残留覆盖掉. 停止只发 `0x92`:
Duration 到期不停车, `0x97` 中止也不停车.

执行器只负责公共流程与安全停止; 各模式由 `plan.mode` 指向的模式类提供计划解算,
每拍控制, 停止策略和报告. 运动执行器不做授权, 不做限值校验; 异常码非 0 或无法
读取异常码时拒绝运动.
"""

from __future__ import annotations

import inspect
from typing import Callable

from .. import frames
from ..client import GimClient
from ..clock import Clock
from ..errors import ConfigError, DevkitError, ProtocolError, ResponseError
from ..models import describe_fault
from .base import MotionMode, MotionPlan, MotionReport
from .events import (
    EaseDownAborted,
    Enable,
    EnableRetry,
    ErrorOccurred,
    Event,
    MotionEvent,
    MotionEventCallback,
    PlanStarted,
    legacy_event,
)
from .runtime import MotionRuntime


def _is_legacy_callback(callback: Callable) -> bool:
    try:
        signature = inspect.signature(callback)
    except (TypeError, ValueError):
        return False
    positional = [
        parameter
        for parameter in signature.parameters.values()
        if parameter.kind
        in (
            inspect.Parameter.POSITIONAL_ONLY,
            inspect.Parameter.POSITIONAL_OR_KEYWORD,
        )
    ]
    has_varargs = any(
        parameter.kind is inspect.Parameter.VAR_POSITIONAL
        for parameter in signature.parameters.values()
    )
    return not has_varargs and len(positional) == 2


def _adapt_callback(
    callback: Event | MotionEventCallback | None,
) -> MotionEventCallback | None:
    if callback is None:
        return None
    if not _is_legacy_callback(callback):
        return callback

    def adapted(event: MotionEvent) -> None:
        legacy = legacy_event(event)
        if legacy is not None:
            callback(*legacy)

    return adapted


class MotionRunner:
    """执行运动计划: 公共使能流程 + `finally` 停止帧."""

    def __init__(
        self,
        client: GimClient,
        *,
        hz: float = 20.0,
        on_event: Event | MotionEventCallback | None = None,
        start_retries: int = 3,
        restart_delay_s: float = 0.5,
        clock: Clock | None = None,
    ) -> None:
        if not 0 < hz <= 200:
            raise ConfigError(f"监视频率 {hz} Hz 超出范围 (0, 200]")
        self.client = client
        self.period_s = 1.0 / float(hz)
        #: 每拍速度/力矩目标写入的 Duration(ms): 一个控制周期
        self.setpoint_ms = max(1, int(round(self.period_s * 1000.0)))
        self.start_retries = max(0, int(start_retries))
        self.restart_delay_s = float(restart_delay_s)
        self.clock = client.clock if clock is None else clock
        self._on_event: MotionEventCallback | None = None
        self.on_event = on_event
        self.runtime = MotionRuntime(
            client,
            period_s=self.period_s,
            setpoint_ms=self.setpoint_ms,
            clock=self.clock,
            emit=self.emit,
        )

    @property
    def on_event(self) -> MotionEventCallback | None:
        return self._on_event

    @on_event.setter
    def on_event(self, callback: Event | MotionEventCallback | None) -> None:
        self._on_event = _adapt_callback(callback)

    def emit(self, event: MotionEvent) -> None:
        if self._on_event is not None:
            self._on_event(event)

    @staticmethod
    def _require_clear_fault(fault_no: int | None) -> None:
        if fault_no is None:
            raise ProtocolError("读取异常码失败, 无法确认 FaultNo = 0, 拒绝运动")
        if fault_no != 0:
            raise ResponseError(
                f"电驱异常码 0x{fault_no:02X}({describe_fault(fault_no)}), "
                "先定位根因再运动",
                fault_no,
                frames.encode_get_fault(),
            )

    def run(self, plan: MotionPlan) -> MotionReport:
        mode = plan.mode
        rt = self.runtime
        report = mode.new_report(plan)
        armed = False
        t0: float | None = None
        try:
            self.emit(PlanStarted(describe=plan.describe))
            report.fault_before = rt.fault_value()
            self._require_clear_fault(report.fault_before)
            mode.neutralize(rt, plan, report)

            first = rt.sample(0.0)
            report.angle_start = first.angle_rad
            report.temp_max = first.temp_c
            report.samples.append(first)

            window = mode.resolve(plan, first, report)
            report.duration_s = 0.0 if window.duration_s is None else window.duration_s
            rt.machine_params()

            armed = True
            report.res_start = self._start()
            self.emit(Enable(res=report.res_start))
            if report.res_start != 0:
                raise ResponseError(
                    f"0x91 启动被拒绝: RES = 0x{report.res_start:02X}(已重试 {self.start_retries} 次)",
                    report.res_start,
                    frames.encode_start(),
                )
            mode.hold(rt, plan, report)

            t0 = self.clock.now()
            mode.execute(rt, plan, report, window, t0)
            mode.stop(rt, plan, report, t0)
        except KeyboardInterrupt:
            if armed and t0 is not None:
                mode.on_interrupt(rt, report)
                self._ease_down(rt, mode, plan, report, t0)
            else:
                report.error = "用户中断(Ctrl-C)"
                self.emit(ErrorOccurred(message=report.error))
        except DevkitError as exc:
            report.error = f"{type(exc).__name__}: {exc}"
            self.emit(ErrorOccurred(message=report.error))
            if not armed:
                raise
        finally:
            if armed:
                report.executed = True
                if t0 is not None:
                    report.total_s = self.clock.now() - t0
                rt.safe_stop(report)
        return report

    def _start(self) -> int:
        """`0x91` 启动, RES=1 时按固定间隔重试(停止后约 0.3~0.4 s 内拒绝再次启动)."""
        res = self.client.start().res_code
        attempt = 0
        while res != 0 and attempt < self.start_retries:
            attempt += 1
            self.emit(EnableRetry(res=res, attempt=attempt, delay_s=self.restart_delay_s))
            self.clock.sleep(self.restart_delay_s)
            res = self.client.start().res_code
        return res

    def _ease_down(
        self,
        rt: MotionRuntime,
        mode: type[MotionMode],
        plan: MotionPlan,
        report: MotionReport,
        t0: float,
    ) -> None:
        """中断时在 0x92 之前按模式停止策略缓停; 尽力而为, 不覆盖原错误."""
        try:
            mode.stop(rt, plan, report, t0)
        except KeyboardInterrupt:
            self.emit(EaseDownAborted())
        except DevkitError as exc:
            report.error = f"{report.error} / 缓停止中断: {type(exc).__name__}: {exc}"
            self.emit(ErrorOccurred(message=report.error))
