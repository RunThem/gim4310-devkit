"""运动模式的公共类型与接口.

一个运动模式是一个深模块: 模式类通过这组接口同时提供计划校验与构造, CLI 参数与
展示, 每拍控制, 停止策略和报告字段; 执行器与 CLI 只通过这些接口协作, 不按模式名的
字符串分支.
"""

from __future__ import annotations

import argparse
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Callable, ClassVar

from ..models import Feedback
from .common import ENABLE_HOLD_MS
from .events import (
    CommandMode,
    CommandSent,
    ErrorOccurred,
    Hold,
    Interrupt,
    Neutralize,
)

if TYPE_CHECKING:
    from .runtime import MotionRuntime

SubcommandAdder = Callable[..., argparse.ArgumentParser]


@dataclass
class Sample:
    t: float                      # 距主指令发出的秒数
    rpm: float | None
    angle_rad: float | None
    temp_c: float | None
    iq_a: float | None
    command_rpm: float | None = None      # 本拍下发的速度目标(RPM)
    command_nm: float | None = None       # 本拍下发的力矩目标(N·m)
    command_mode: CommandMode | None = None

    def record_speed_command(self, command_rpm: float) -> None:
        self.command_mode = CommandMode.SPEED
        self.command_rpm = command_rpm

    def record_torque_command(self, command_nm: float) -> None:
        self.command_mode = CommandMode.TORQUE
        self.command_nm = command_nm


@dataclass
class TickContext:
    """一拍节拍的上下文."""

    now_s: float          # 本拍开始时刻(秒)
    elapsed_s: float      # 距节拍起点时长(秒)
    dt_s: float           # 与上一拍的间隔(秒), 首拍为 0
    index: int            # 拍号, 从 0 开始


@dataclass
class TickResult:
    """节拍回调的返回值: 本拍样本; done 为 True 时结束循环."""

    sample: Sample
    done: bool = False


@dataclass(frozen=True)
class RunWindow:
    """模式解算出的运行窗口."""

    duration_s: float | None      # 运行时长(秒); None 表示直到 Ctrl-C


@dataclass(frozen=True)
class MotionPlan(ABC):
    """一条运动命令的计划; 子类携带各模式自己的参数."""

    kind: str
    describe: str
    duration_ms: int | None

    @property
    @abstractmethod
    def mode(self) -> type[MotionMode]:
        """执行该计划的模式类."""


def _res(value: int | None) -> str:
    return "-" if value is None else f"0x{value:02X}"


def _sample_command(sample: Sample) -> float | None:
    if sample.command_mode is CommandMode.TORQUE:
        return sample.command_nm
    return sample.command_rpm


@dataclass
class MotionReport:
    """所有模式共享的执行报告."""

    kind: str
    describe: str
    executed: bool = False
    duration_s: float = 0.0
    res_neutral: int | None = None
    res_start: int | None = None
    res_hold: int | None = None
    res_command: int | None = None
    res_zero: int | None = None
    feedback: Feedback | None = None
    samples: list[Sample] = field(default_factory=list)
    stop_res: list[int] = field(default_factory=list)
    total_s: float = 0.0                # 从主指令发出到停止的总耗时
    last_command_rpm: float | None = None  # 最近一次速度目标(RPM)
    last_command_nm: float | None = None   # 最近一次力矩目标(N·m)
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

    hold_label: ClassVar[str] = "速度 0 保持"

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

    def record(self, sample: Sample) -> None:
        """记录一拍样本, 并更新峰值与行程统计."""
        self.samples.append(sample)
        if sample.rpm is not None:
            self.peak_rpm = max(self.peak_rpm, abs(sample.rpm))
            self.rpm_before_stop = sample.rpm
        if sample.angle_rad is not None:
            self.angle_end = sample.angle_rad
        if sample.temp_c is not None:
            self.temp_max = sample.temp_c if self.temp_max is None else max(self.temp_max, sample.temp_c)
        if sample.iq_a is not None:
            self.iq_peak = max(self.iq_peak, abs(sample.iq_a))

    # --- 报告字段: 子类追加自己的字段 -----------------------------------------
    def detail_fields(self) -> dict:
        return {}

    # --- 文本展示: 子类追加自己的行 -------------------------------------------
    def detail_lines(self) -> list[str]:
        return []

    def feedback_label(self) -> str:
        return "指令反馈"

    def hint_lines(self) -> list[str]:
        return []

    def to_dict(self) -> dict:
        payload = {
            "kind": self.kind,
            "describe": self.describe,
            "executed": self.executed,
            "ok": self.ok,
            "duration_s": round(self.duration_s, 3),
        }
        payload.update(self.detail_fields())
        payload.update({
            "total_s": round(self.total_s, 3),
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
                    "cmd": None
                    if _sample_command(s) is None
                    else round(_sample_command(s), 4),
                    "cmd_mode": None if s.command_mode is None else s.command_mode.value,
                }
                for s in self.samples
            ],
        })
        return payload

    def text_lines(self) -> list[str]:
        lines = [f"\n[结果] {'正常' if self.ok else '需关注'}"]
        zero = "" if self.res_zero is None else f" / 回零 {_res(self.res_zero)}"
        lines.append(
            f"  响应码    启动 {_res(self.res_start)} / {self.hold_label} {_res(self.res_hold)} / "
            f"指令 {_res(self.res_command)}{zero}"
        )
        lines.extend(self.detail_lines())
        stop_text = ", ".join("无应答" if res < 0 else f"0x{res:02X}" for res in self.stop_res) or "-"
        rpm_before = "-" if self.rpm_before_stop is None else f"{self.rpm_before_stop:.2f} RPM"
        rpm_after = "-" if self.rpm_after_stop is None else f"{self.rpm_after_stop:.2f} RPM"
        lines.append(f"  停止      {stop_text}; 停止前 {rpm_before}, 停止后 {rpm_after}")
        lines.append(f"  峰值转速  {self.peak_rpm:.2f} RPM")
        lines.append(f"  总耗时    {self.total_s:.2f} s")
        travel = "-" if self.travel_deg is None else f"{self.travel_deg:+.2f}°({self.travel_rad:+.5f} rad)"
        start = "-" if self.angle_start is None else f"{self.angle_start:+.5f}"
        end = "-" if self.angle_end is None else f"{self.angle_end:+.5f}"
        lines.append(f"  角度行程  {travel}; 起 {start} rad, 止 {end} rad")
        temp = "-" if self.temp_max is None else f"{self.temp_max:.1f} C"
        lines.append(f"  最高温度  {temp}; Iq 峰值 {self.iq_peak:.3f} A")
        lines.append(f"  异常码    运行前 {_res(self.fault_before)}, 运行后 {_res(self.fault_after)}")
        fb = self.feedback
        if fb is not None and self.res_command == 0:
            torque = "不换算" if fb.torque_nm is None else f"{fb.torque_nm:+.4f} N·m"
            lines.append(
                f"  {self.feedback_label()}  temp={fb.temp_c} C  pos={fb.pos_rad:+.5f} rad  "
                f"speed={fb.speed_rad_s:+.4f} rad/s(折算 {fb.speed_rpm:+.2f} RPM)  torque={torque}"
            )
        lines.extend(self.hint_lines())
        if self.error:
            lines.append(f"  !! {self.error}")
        if self.executed and not self.stopped_cleanly:
            lines.append("  !! 停止帧未被电驱确认: 请现场确认轴已停止, 必要时切断动力电源.")
        return lines


@dataclass
class DecelReport(MotionReport):
    """有缓停段的模式: 速度模式与力矩模式共享缓停字段."""

    decel_s: float | None = None        # 实际缓停止时长
    decel_from_rpm: float | None = None  # 缓停止起始转速

    def detail_fields(self) -> dict:
        return {
            **super().detail_fields(),
            "decel_s": None if self.decel_s is None else round(self.decel_s, 3),
            "decel_from_rpm": None if self.decel_from_rpm is None else round(self.decel_from_rpm, 3),
        }

    def detail_lines(self) -> list[str]:
        lines = super().detail_lines()
        if self.decel_s is not None:
            from_rpm = "-" if self.decel_from_rpm is None else f"{self.decel_from_rpm:.1f} RPM"
            lines.append(f"  缓停止    {self.decel_s:.2f} s(起 {from_rpm})")
        return lines


@dataclass
class RampedReport(DecelReport):
    """带缓启动段的模式: spin / torque 共享."""

    ramp_s: float | None = None         # 规划的缓启动时长下限
    ramp_target_s: float | None = None  # 按加速度折算的目标缓启动时长(未受运行时长截断)
    ramp_applied_s: float | None = None  # 受运行时长限制后实际使用的缓启动时长

    def _accel_note(self) -> str | None:
        return None

    def detail_fields(self) -> dict:
        return {
            **super().detail_fields(),
            "ramp_s": self.ramp_s,
            "ramp_target_s": None if self.ramp_target_s is None else round(self.ramp_target_s, 3),
            "ramp_applied_s": None if self.ramp_applied_s is None else round(self.ramp_applied_s, 3),
        }

    def detail_lines(self) -> list[str]:
        lines = super().detail_lines()
        if self.ramp_s is not None:
            applied = self.ramp_applied_s or 0.0
            wanted = self.ramp_target_s or 0.0
            if applied <= 0:
                text = "不缓"
            else:
                text = f"{applied:.2f} s"
                notes = []
                accel = self._accel_note()
                if accel:
                    notes.append(accel)
                if wanted > applied + 1e-9:
                    notes.append(f"按此需 {wanted:.2f} s, 受运行时长限制")
                if notes:
                    text += "(" + ", ".join(notes) + ")"
            lines.insert(0, f"  缓启动    {text}")
        return lines

    def feedback_label(self) -> str:
        return "首拍反馈" if self.ramp_s else "指令反馈"


class SetpointChannel:
    """一拍节拍内的控制帧下发通道: 按模式更新 typed 目标并做首拍记账."""

    def __init__(
        self,
        rt: MotionRuntime,
        report: MotionReport,
        *,
        start_s: float,
        book_first: bool,
    ) -> None:
        self._rt = rt
        self._report = report
        self._start_s = start_s
        self._first = book_first

    def speed(self, target_rpm: float, duration_ms: int | None = None) -> Feedback:
        feedback = self._rt.send_speed(target_rpm, duration_ms)
        self._report.last_command_rpm = target_rpm
        self._book(feedback)
        return feedback

    def torque(self, torque_nm: float, duration_ms: int | None = None) -> Feedback:
        feedback = self._rt.send_torque(torque_nm, duration_ms)
        self._report.last_command_nm = torque_nm
        self._book(feedback)
        return feedback

    def _book(self, feedback: Feedback) -> None:
        if self._first:
            self._report.feedback = feedback
            self._report.res_command = feedback.res_code
            self._rt.emit(CommandSent(feedback=feedback, t0=self._start_s))
            self._first = False


SendCommand = SetpointChannel
TickStep = Callable[[TickContext, SendCommand], TickResult]


class MotionMode(ABC):
    """一个运动模式的接口: 计划, CLI 参数与展示, 控制, 停止, 报告."""

    kind: ClassVar[str] = ""
    report_type: ClassVar[type[MotionReport]] = MotionReport
    interrupt_is_normal_exit: ClassVar[bool] = False

    # --- CLI: 子命令, 参数与计划 ---------------------------------------------
    @classmethod
    @abstractmethod
    def add_cli(cls, add_subcommand: SubcommandAdder) -> None:
        """注册本模式的子命令与参数."""

    @classmethod
    @abstractmethod
    def plan_from_args(cls, args: argparse.Namespace) -> MotionPlan:
        """把解析后的命令行参数校验并构造成计划."""

    # --- 报告 ----------------------------------------------------------------
    @classmethod
    def new_report(cls, plan: MotionPlan) -> MotionReport:
        return cls.report_type(kind=plan.kind, describe=plan.describe)

    # --- 执行: 运行窗口, 覆盖与保持, 每拍控制, 停止策略 -----------------------
    @classmethod
    @abstractmethod
    def resolve(
        cls, plan: MotionPlan, first: Sample, report: MotionReport
    ) -> RunWindow:
        """按首拍样本解算运行窗口, 并把本模式的目标写入报告."""

    @classmethod
    def idle_mode(cls) -> CommandMode:
        """启动前后保持/覆盖用的空闲指令模式(目标恒为 0)."""
        return CommandMode.SPEED

    @classmethod
    def neutralize(cls, rt: MotionRuntime, plan: MotionPlan, report: MotionReport) -> None:
        """启动前覆盖残留指令."""
        command_mode = cls.idle_mode()
        feedback = rt.send_zero(command_mode, ENABLE_HOLD_MS)
        report.res_neutral = feedback.res_code
        rt.emit(Neutralize(res=report.res_neutral, mode=command_mode))

    @classmethod
    def hold(cls, rt: MotionRuntime, plan: MotionPlan, report: MotionReport) -> None:
        """启动后按空闲指令保持."""
        command_mode = cls.idle_mode()
        feedback = rt.send_zero(command_mode, ENABLE_HOLD_MS)
        report.res_hold = feedback.res_code
        rt.emit(Hold(res=report.res_hold, mode=command_mode))

    @classmethod
    @abstractmethod
    def execute(
        cls,
        rt: MotionRuntime,
        plan: MotionPlan,
        report: MotionReport,
        window: RunWindow,
        t0: float,
    ) -> None:
        """运行段每拍控制."""

    @classmethod
    def stop(
        cls,
        rt: MotionRuntime,
        plan: MotionPlan,
        report: MotionReport,
        t0: float,
    ) -> None:
        """停止策略: 正常结束与中断缓停都走这里; 位置模式由电驱自己结束, 无需缓停."""

    @classmethod
    def on_interrupt(cls, rt: MotionRuntime, report: MotionReport) -> None:
        if cls.interrupt_is_normal_exit:
            rt.emit(Interrupt())
            return
        report.error = "用户中断(Ctrl-C)"
        rt.emit(ErrorOccurred(message=report.error))
