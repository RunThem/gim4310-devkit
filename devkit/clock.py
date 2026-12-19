"""时间源抽象: 运动节拍, 请求超时与假电驱共用同一时钟.

生产默认使用 `SystemClock` (time.monotonic / time.sleep). 测试注入虚拟时钟,
sleep 立即推进虚拟时间, 离线测试套件不真实等待.
"""

from __future__ import annotations

import time
from abc import ABC, abstractmethod


class Clock(ABC):
    """可注入的时间源: 单调时间与等待."""

    @abstractmethod
    def now(self) -> float:
        """返回当前单调时间(秒)."""

    @abstractmethod
    def sleep(self, seconds: float) -> None:
        """等待指定秒数; 非正数时不等待."""


class SystemClock(Clock):
    """默认时间源: 包装 time.monotonic 与 time.sleep."""

    def now(self) -> float:
        return time.monotonic()

    def sleep(self, seconds: float) -> None:
        if seconds > 0:
            time.sleep(seconds)
