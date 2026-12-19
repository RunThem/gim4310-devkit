"""机型参数与派生上限: 从配置值一次推导 ModelParams 与时序/力矩上限.

配置来源:
- `0x00/0x01` 额定电流 (A), 电流硬上限
- `0x00/0x02` 最大转速 (电机侧 RPM)
- `0x00/0x11` 减速比
- `0x01/0x03` 转矩常数 (N·m/A)

client, motion 与 CLI 共用同一份 `MachineParams`, 避免重复换算或按字符串键查找配置.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Iterable, Mapping

from .models import (
    CONFIG_FLOAT,
    CONFIG_INT,
    CONF_GEAR_RATIO,
    CONF_MAX_MOTOR_RPM,
    CONF_RATED_CURRENT,
    CONF_TORQUE_CONSTANT,
    ModelParams,
)

if TYPE_CHECKING:
    from .client import Reading

#: 推导机型参数与上限所需的配置项.
MACHINE_CONFIG_ITEMS: tuple[tuple[int, int], ...] = (
    (CONFIG_INT, CONF_RATED_CURRENT),
    (CONFIG_INT, CONF_MAX_MOTOR_RPM),
    (CONFIG_INT, CONF_GEAR_RATIO),
    (CONFIG_FLOAT, CONF_TORQUE_CONSTANT),
)


@dataclass(frozen=True)
class MachineParams:
    """一台电驱的固定换算参数与由配置推导出的指令上限."""

    model: ModelParams
    rated_current_a: float | None = None
    max_motor_rpm: float | None = None

    @property
    def gear_ratio(self) -> float:
        return self.model.gear_ratio

    @property
    def torque_constant_nm_per_a(self) -> float:
        return self.model.torque_constant_nm_per_a

    @property
    def torque_full_scale_nm(self) -> float:
        return self.model.torque_full_scale_nm

    @property
    def torque_lsb_nm(self) -> float:
        return self.model.torque_lsb_nm

    def torque_nm_from_raw(self, torque_int: int) -> float:
        return self.model.torque_nm_from_raw(torque_int)

    @property
    def torque_limit_nm(self) -> float | None:
        """由 `0x01` 额定电流与 `Kt × 0x11` 推出的力矩指令上限.

        电驱按 `I = T / (Kt × GR)` 折算, 所需电流超过 `0x01` 的指令被静默拒绝:
        电驱完全不动, `RES` 仍是 `0x00`, 见 docs/05 §1.
        """
        if self.rated_current_a is None or not self._is_positive(self.rated_current_a):
            return None
        return self.rated_current_a * self.torque_constant_nm_per_a * self.gear_ratio

    @property
    def output_limit_rpm(self) -> float | None:
        """由 `0x02` 电机侧 RPM 限幅 / `0x11` 推出的输出轴转速上限.

        超过它的 `0x94` 命令会被电驱拒绝并置 `0x04`, 见 docs/05 §1 第 31 条.
        """
        if self.max_motor_rpm is None or not self._is_positive(self.max_motor_rpm):
            return None
        if not self._is_positive(self.gear_ratio):
            return None
        return self.max_motor_rpm / self.gear_ratio

    @classmethod
    def from_config_values(
        cls, values: Mapping[tuple[int, int], object]
    ) -> MachineParams | None:
        """从 `(ConfType, ConfID) -> 值` 构造; 缺少减速比或转矩常数时返回 None."""
        gear_ratio = cls._number(values.get((CONFIG_INT, CONF_GEAR_RATIO)))
        kt = cls._number(values.get((CONFIG_FLOAT, CONF_TORQUE_CONSTANT)))
        if gear_ratio is None or kt is None or gear_ratio <= 0 or kt <= 0:
            return None
        rated_current = cls._number(values.get((CONFIG_INT, CONF_RATED_CURRENT)))
        max_motor_rpm = cls._number(values.get((CONFIG_INT, CONF_MAX_MOTOR_RPM)))
        return cls(
            model=ModelParams(gear_ratio, kt),
            rated_current_a=rated_current,
            max_motor_rpm=max_motor_rpm,
        )

    @classmethod
    def from_readings(cls, readings: Iterable[Reading]) -> MachineParams | None:
        """从只读体检结果中提取配置项值, 不依赖格式化后的键名字符串."""
        values: dict[tuple[int, int], object] = {}
        for reading in readings:
            config = reading.config
            if config is None or not reading.ok or reading.value is None:
                continue
            values[config] = reading.value
        return cls.from_config_values(values)

    @staticmethod
    def _number(value: object) -> float | None:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        number = float(value)
        return number if math.isfinite(number) else None

    @staticmethod
    def _is_positive(value: float) -> bool:
        return math.isfinite(value) and value > 0
