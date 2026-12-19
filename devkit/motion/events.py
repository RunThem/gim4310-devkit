"""运动过程中的类型化事件.

运动层只产出这些数据类, 不关心终端或 JSON 如何呈现; CLI 的 presenter 适配器
按事件类型渲染, 测试可以直接收集并断言字段. 旧版 `(kind, payload)` 回调通过
`Event` 与 `legacy_event` 继续兼容.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING, Callable, Literal, Union

from ..models import Feedback

if TYPE_CHECKING:
    from .base import Sample


class CommandMode(str, Enum):
    """控制帧指令模式: 0x94 速度 / 0x93 力矩."""

    SPEED = "speed"
    TORQUE = "torque"

    def __str__(self) -> str:
        return self.value


RampPhase = Literal["ramp_up", "cruise"]
FloatState = Literal["idle", "driven", "decay", "free"]


@dataclass(frozen=True)
class PlanStarted:
    describe: str


@dataclass(frozen=True)
class Neutralize:
    res: int
    mode: CommandMode


@dataclass(frozen=True)
class Enable:
    res: int


@dataclass(frozen=True)
class EnableRetry:
    res: int
    attempt: int
    delay_s: float


@dataclass(frozen=True)
class Hold:
    res: int
    mode: CommandMode


@dataclass(frozen=True)
class CommandSent:
    feedback: Feedback
    t0: float


@dataclass(frozen=True)
class Interrupt:
    pass


@dataclass(frozen=True)
class Ramp:
    phase: RampPhase
    target_rpm: float | None = None
    target_nm: float | None = None
    seconds: float = 0.0


@dataclass(frozen=True)
class Decel:
    mode: CommandMode
    seconds: float
    from_rpm: float
    rate_rpm_s: float
    from_torque_nm: float | None = None


@dataclass(frozen=True)
class Settled:
    feedback: Feedback


@dataclass(frozen=True)
class EaseDownAborted:
    pass


@dataclass(frozen=True)
class SampleTaken:
    sample: Sample


@dataclass(frozen=True)
class ErrorOccurred:
    message: str


@dataclass(frozen=True)
class Stopped:
    stop_res: tuple[int, ...]
    fault_after: int | None


@dataclass(frozen=True)
class HoldModeStarted:
    limit_iq_a: float | None
    max_rpm: float | None
    hz: float


@dataclass(frozen=True)
class FloatModeStarted:
    decay_rpm_s: float
    max_rpm: float | None
    hz: float


@dataclass(frozen=True)
class FloatStateChanged:
    state: FloatState
    rpm: float


MotionEvent = Union[
    PlanStarted,
    Neutralize,
    Enable,
    EnableRetry,
    Hold,
    CommandSent,
    Interrupt,
    Ramp,
    Decel,
    Settled,
    EaseDownAborted,
    SampleTaken,
    ErrorOccurred,
    Stopped,
    HoldModeStarted,
    FloatModeStarted,
    FloatStateChanged,
]

MotionEventCallback = Callable[[MotionEvent], None]
#: 旧版回调签名: (kind, payload), 兼容保留.
Event = Callable[[str, dict], None]


def legacy_event(event: MotionEvent) -> tuple[str, dict] | None:
    """把类型化事件转换为旧版 `(kind, payload)`; PlanStarted 为新增事件, 旧版无对应项."""
    if isinstance(event, PlanStarted):
        return None
    if isinstance(event, Neutralize):
        return "neutralize", {"res": event.res, "mode": event.mode.value}
    if isinstance(event, Enable):
        return "enable", {"res": event.res}
    if isinstance(event, EnableRetry):
        return (
            "enable_retry",
            {"res": event.res, "attempt": event.attempt, "delay_s": event.delay_s},
        )
    if isinstance(event, Hold):
        return "hold", {"res": event.res, "mode": event.mode.value}
    if isinstance(event, CommandSent):
        return "command", {"feedback": event.feedback, "t0": event.t0}
    if isinstance(event, Interrupt):
        return "interrupt", {}
    if isinstance(event, Ramp):
        target = event.target_rpm if event.target_rpm is not None else event.target_nm
        return (
            "ramp",
            {"phase": event.phase, "target": target, "seconds": event.seconds},
        )
    if isinstance(event, Decel):
        if event.mode is CommandMode.SPEED:
            from_value = event.from_rpm
            from_rpm = abs(event.from_rpm)
        else:
            from_value = 0.0 if event.from_torque_nm is None else event.from_torque_nm
            from_rpm = abs(event.from_rpm)
        return (
            "decel",
            {
                "mode": event.mode.value,
                "seconds": event.seconds,
                "from_value": from_value,
                "from_rpm": from_rpm,
                "rate": event.rate_rpm_s,
            },
        )
    if isinstance(event, Settled):
        return "settle", {"feedback": event.feedback}
    if isinstance(event, EaseDownAborted):
        return "ease_down_aborted", {}
    if isinstance(event, SampleTaken):
        return "sample", {"sample": event.sample}
    if isinstance(event, ErrorOccurred):
        return "error", {"message": event.message}
    if isinstance(event, Stopped):
        return (
            "stop",
            {"stop_res": list(event.stop_res), "fault_after": event.fault_after},
        )
    if isinstance(event, HoldModeStarted):
        return (
            "hold_mode",
            {"limit_iq_a": event.limit_iq_a, "max_rpm": event.max_rpm, "hz": event.hz},
        )
    if isinstance(event, FloatModeStarted):
        return (
            "float_mode",
            {
                "decay_rpm_s": event.decay_rpm_s,
                "max_rpm": event.max_rpm,
                "hz": event.hz,
            },
        )
    if isinstance(event, FloatStateChanged):
        return "float_state", {"state": event.state, "rpm": event.rpm}
    raise TypeError(f"未知运动事件: {event!r}")
