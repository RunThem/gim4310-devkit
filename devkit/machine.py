"""机型参数与派生上限: 从配置值一次推导 ModelParams 与时序/力矩上限.

配置来源:
- `0x00/0x01` 额定电流 (A), 电流硬上限
- `0x00/0x02` 最大转速 (电机侧 RPM)
- `0x00/0x11` 减速比
- `0x01/0x03` 转矩常数 (N·m/A)

client, motion 与 CLI 共用同一份 `MachineParams`, 避免重复换算或按字符串键查找配置.
输出转速上限只依赖 `0x02` 与 `0x11`, 因此缺少转矩常数时仍可推导; 力矩换算与力矩上限
需要 `0x01/0x03`, 缺失时 `model` 为 None.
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

    gear_ratio: float | None = None
    torque_constant_nm_per_a: float | None = None
    rated_current_a: float | None = None
    max_motor_rpm: float | None = None

    @property
    def model(self) -> ModelParams | None:
        """减速比与转矩常数都有效时的力矩换算参数; 缺任一项返回 None."""
        if (
            self.gear_ratio is None
            or self.torque_constant_nm_per_a is None
            or not self._is_positive(self.gear_ratio)
            or not self._is_positive(self.torque_constant_nm_per_a)
        ):
            return None
        return ModelParams(self.gear_ratio, self.torque_constant_nm_per_a)

    @property
    def complete(self) -> bool:
        """四项配置都读到有效值时才算完整, 不完整的结果不应长期缓存."""
        return all(
            value is not None and self._is_positive(value)
            for value in (
                self.gear_ratio,
                self.torque_constant_nm_per_a,
                self.rated_current_a,
                self.max_motor_rpm,
            )
        )

    @property
    def torque_limit_nm(self) -> float | None:
        """由 `0x01` 额定电流与 `Kt × 0x11` 推出的力矩指令上限.

        电驱按 `I = T / (Kt × GR)` 折算, 所需电流超过 `0x01` 的指令被静默拒绝:
        电驱完全不动, `RES` 仍是 `0x00`, 见 docs/05 §1.
        """
        if (
            self.rated_current_a is None
            or self.torque_constant_nm_per_a is None
            or self.gear_ratio is None
            or not all(
                self._is_positive(value)
                for value in (
                    self.rated_current_a,
                    self.torque_constant_nm_per_a,
                    self.gear_ratio,
                )
            )
        ):
            return None
        return (
            self.rated_current_a
            * self.torque_constant_nm_per_a
            * self.gear_ratio
        )

    @property
    def output_limit_rpm(self) -> float | None:
        """由 `0x02` 电机侧 RPM 限幅 / `0x11` 推出的输出轴转速上限.

        超过它的 `0x94` 命令会被电驱拒绝并置 `0x04`, 见 docs/05 §1 第 31 条.
        """
        if (
            self.max_motor_rpm is None
            or self.gear_ratio is None
            or not self._is_positive(self.max_motor_rpm)
            or not self._is_positive(self.gear_ratio)
        ):
            return None
        return self.max_motor_rpm / self.gear_ratio

    @classmethod
    def from_config_values(
        cls, values: Mapping[tuple[int, int], object]
    ) -> MachineParams | None:
        """从 `(ConfType, ConfID) -> 值` 构造.

        缺少有效减速比时返回 None; 缺少转矩常数时仍返回对象, 但 `model` 为 None,
        输出转速上限仍可由 `0x02`/`0x11` 推导.
        """
        gear_ratio = cls._positive(values.get((CONFIG_INT, CONF_GEAR_RATIO)))
        if gear_ratio is None:
            return None
        return cls(
            gear_ratio=gear_ratio,
            torque_constant_nm_per_a=cls._positive(
                values.get((CONFIG_FLOAT, CONF_TORQUE_CONSTANT))
            ),
            rated_current_a=cls._positive(values.get((CONFIG_INT, CONF_RATED_CURRENT))),
            max_motor_rpm=cls._positive(values.get((CONFIG_INT, CONF_MAX_MOTOR_RPM))),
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

    @classmethod
    def _positive(cls, value: object) -> float | None:
        number = cls._number(value)
        return number if number is not None and number > 0 else None

    @staticmethod
    def _is_positive(value: float) -> bool:
        return math.isfinite(value) and value > 0
