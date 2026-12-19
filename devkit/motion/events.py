"""运动过程中的类型化事件.

运动层只产出这些数据类, 不关心终端或 JSON 如何呈现; CLI 的 presenter 适配器
按事件类型渲染, 测试可以直接收集并断言字段.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Callable, Literal, Union

from ..models import Feedback

if TYPE_CHECKING:
    from .base import Sample

CommandMode = Literal["speed", "torque"]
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

Event = Callable[[MotionEvent], None]
