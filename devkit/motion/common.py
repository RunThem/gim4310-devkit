"""运动模式共享的换算, 参数校验与常量."""

from __future__ import annotations

import argparse
import math

from ..errors import ConfigError

TWO_PI = 2.0 * math.pi
RAD_S_TO_RPM = 60.0 / TWO_PI

#: 速度/力矩模式默认的缓启动时长(秒), 也是缓启动/缓停止时长的下限
DEFAULT_RAMP_S = 0.5
#: 速度模式默认的缓启动加速度(RPM/s): 120 RPM 用 1.0 s 爬到, 0 表示只用 ramp 固定时长
DEFAULT_ACCEL_RPM_S = 120.0
#: 默认减速斜率(RPM/s): 缓停止时长 >= 实际转速 / 该值; 0 表示只用 ramp 固定时长
DEFAULT_DECEL_RPM_S = 120.0
#: 使能前后速度 0 覆盖/保持段的 Duration(ms)
ENABLE_HOLD_MS = 250
#: 力矩模式下转速高于该值才切到速度环刹车, 否则只缓释放力矩
BRAKE_MIN_RPM = 5.0
#: 缓降到 0 后等输出轴真正停住的上限与判定阈值(速度模式)
SETTLE_MAX_S = 0.5
SETTLE_RPM = 1.0
#: 无应答时, 停止帧重试次数与间隔
STOP_ATTEMPTS = 2
STOP_GAP_S = 0.03


def smoothstep(x: float) -> float:
    """S 形 0->1 曲线: 两端斜率为 0, 起停处没有加速度阶跃."""
    x = min(1.0, max(0.0, float(x)))
    return x * x * (3.0 - 2.0 * x)


def ramp_in_setpoint(target: float, elapsed: float, duration: float, ramp_s: float) -> tuple[float, str]:
    """运行段的目标值: 缓启动 -> 保持, 返回 (本拍目标值, 阶段).

    缓启动包含在运行时长内, 取 `min(ramp_s, duration)`; 缓停止不在本函数里,
    由调用者在运行时长结束后按实际转速单独执行. `ramp_s` 必须大于 0:
    速度与力矩目标不得阶跃(AGENTS §2.3-4).
    阶段为 "ramp_up" / "cruise".
    """
    if ramp_s <= 0:
        raise ConfigError(f"缓启动时长必须大于 0, 实际 {ramp_s:g} s")
    if duration <= 0:
        raise ConfigError(f"运行时长必须大于 0, 实际 {duration:g} s")
    edge = min(float(ramp_s), float(duration))
    if elapsed < edge:
        return target * smoothstep(elapsed / edge), "ramp_up"
    return target, "cruise"


def ramp_seconds(target_rpm: float, ramp_s: float, accel_rpm_s: float) -> float:
    """速度模式的缓启动时长: 目标转速越高越长, 下限为 ramp_s.

    `ramp_s` 必须大于 0; `accel_rpm_s` <= 0 时不按加速度缩放, 直接用 ramp_s.
    120 RPM 在默认 120 RPM/s 下需要 1.0 s.
    """
    if ramp_s <= 0:
        raise ConfigError(f"缓启动时长必须大于 0, 实际 {ramp_s:g} s")
    if accel_rpm_s <= 0:
        return float(ramp_s)
    return max(float(ramp_s), abs(float(target_rpm)) / float(accel_rpm_s))


def decel_seconds(speed_rpm: float, ramp_s: float, decel_rpm_s: float) -> float:
    """缓停止时长: 转速越高越长, 下限为 ramp_s.

    `decel_rpm_s` <= 0 时不按斜率缩放, 直接用 ramp_s(旧行为).
    """
    if ramp_s <= 0:
        raise ConfigError(f"缓启动时长必须大于 0, 实际 {ramp_s:g} s")
    if decel_rpm_s <= 0:
        return max(0.0, float(ramp_s))
    return max(float(ramp_s), abs(float(speed_rpm)) / float(decel_rpm_s))


def finite(value: float, name: str) -> float:
    value = float(value)
    if not math.isfinite(value):
        raise ConfigError(f"{name} 必须是有限数, 实际 {value}")
    return value


def check_seconds(seconds: float) -> float:
    seconds = finite(seconds, "时长")
    if seconds <= 0:
        raise ConfigError(f"时长必须大于 0, 实际 {seconds:g} s")
    return seconds


def check_ramp(seconds: float) -> float:
    seconds = finite(seconds, "缓启动时长")
    if seconds <= 0:
        raise ConfigError(f"缓启动时长必须大于 0, 实际 {seconds:g} s")
    return seconds


def check_rate(rpm_s: float, name: str) -> float:
    rpm_s = finite(rpm_s, name)
    if rpm_s < 0:
        raise ConfigError(f"{name}不能为负, 实际 {rpm_s:g} RPM/s")
    return rpm_s


def check_optional_max_rpm(max_rpm: float | None) -> float | None:
    if max_rpm is None:
        return None
    max_rpm = finite(max_rpm, "转速上限")
    if max_rpm <= 0:
        raise ConfigError(f"转速上限必须大于 0, 实际 {max_rpm:g} RPM")
    return max_rpm


def optional_duration_ms(seconds: float | None) -> int | None:
    if seconds is None:
        return None
    return int(round(check_seconds(seconds) * 1000))


def add_duration_and_stop_args(
    parser: argparse.ArgumentParser,
    *,
    hz_default: float,
    max_rpm_help: str,
) -> None:
    """hold/float 共用的时长, 缓停, 速度上限与控制频率命令行参数."""
    parser.add_argument(
        "--sec", dest="seconds", type=float, default=None,
        help="最长运行秒数; 不给则直到 Ctrl-C",
    )
    parser.add_argument(
        "--ramp", type=float, default=DEFAULT_RAMP_S,
        help=f"退出时缓停时长下限(默认 {DEFAULT_RAMP_S:g}; 必须大于 0)",
    )
    parser.add_argument(
        "--decel-rpm-s", dest="decel", type=float, default=DEFAULT_DECEL_RPM_S,
        help=f"退出时缓停减速斜率 RPM/s(默认 {DEFAULT_DECEL_RPM_S:g})",
    )
    parser.add_argument(
        "--max-rpm", dest="max_rpm", type=float, default=None,
        help=max_rpm_help,
    )
    parser.add_argument(
        "--hz", type=float, default=hz_default,
        help=f"控制/监视频率(默认 {hz_default:g})",
    )
