"""运动执行器: 把"启动 -> 指令 -> 监视 -> 停止"串成一条流程.

    速度 0 覆盖残留指令 -> 0x91 启动 -> 速度 0 保持
    -> 缓启动 -> 目标保持 -> 缓停止 -> 0 -> 等轴停住
    -> 0x92 停止 x2

电驱会保存最后一条控制指令并在使能瞬间执行, 未使能时控制帧同样被接受并保存
(docs/05 §1), 所以启动之前先发速度 0 把残留指令覆盖掉. 停止只发 `0x92`:
Duration 到期不停车, `0x97` 中止也不停车.

速度与力矩模式默认带缓启动/缓停止. 这两类模式的电机往往没有固定(放在桌上或拿在
手上), 目标值阶跃会让反作用力矩瞬间跳变, 表现为抽搐.

- 缓启动: 速度模式按 max(ramp_s, |目标转速| / `accel_rpm_s`) 的时长把速度环目标从 0
  爬到目标值(默认 120 RPM/s, 120 RPM 需 1.0 s); 力矩模式把力矩指令在 ramp_s 内爬坡.
  缓启动都包含在运行时长内, 时长不够时按时长截断.
- 缓停止: 运行时长结束后单独执行, 时长 = max(ramp_s, 实际转速 / `decel_rpm_s`),
  转速越高越久. 速度模式把速度环目标按 S 形降到 0; 力矩模式在轴已转起来时切到
  速度环按同样的曲线刹车, 轴没转则只把力矩缓释放到 0.
- 速度模式最后保持 0 直到输出轴停住(最多 SETTLE_MAX_S), 之后才发 `0x92`.

零重力漂浮模式 (`float`) 是主机侧实现的自由转动: 待机和手拨期间只发
`0x93` 力矩 0 (零 Iq, 无电磁阻力, 只剩减速器摩擦); 检测到拨动后继续无力矩跟随,
等检测到拨动力消失 (转速从峰值回落) 后, 继续在 `0x93` 力矩模式下输出很小的
缓降力矩 (摩擦前馈 + 小 P 修正, 斜率限制), 按 `--decay-rpm-s` 参考斜率主动缓降,
停到低速后回到无力矩待机, 可以再次拨动. 手在缓降中途重新介入时, 转速偏离缓降
参考超过阈值就把力矩缓释到 0 并退回无力矩, 不跟手对抗. 全程不切 `0x94` 速度模式,
避免模式切换时的插值与速度环积分顿挫.

静止保持模式 (`hold`) 让电驱速度环把输出轴刹停并保持在 0 转速: 每拍 `0x94`
目标速度恒为 0, 外力未超过电驱 `0x01` 电流上限对应的力矩时速度环顶住外力, 轴不转;
超过时电流饱和, 轴才会被拨动. 默认不设软件上限(`--limit-iq-a 0`). 可选给出正的
`--limit-iq-a`: 每拍读 `|Iq|` 作为外力大小, 达到该值时视为施加的力超过了设定的
软件极限, 该拍目标改为实测转速, 不再继续加力对抗, 轴可以被拨动; 外力撤掉后目标
回到 0, 速度环把轴刹停并继续保持.

两种模式退出时 (时长到或 Ctrl-C) 都按普通速度模式缓停到 0 再发 `0x92`.

位置模式由电驱自己生成运动曲线, 不再叠加斜坡.

每拍速度/力矩目标的 `Duration` 只写一个控制周期, 不写整段剩余时长. 电驱把
`Duration` 当作到达该目标所用的时间(插值窗口): 若把整段剩余时长写进去, 电驱会把
目标摊到整段运行时长上缓慢逼近, 上位机的斜坡完全被压过去 -- `spin --rpm 400
--sec 40` 会一直线性加速到最后一刻才接近目标. 写一个周期后, 插值窗口不跨拍,
起停曲线由本模块的斜坡决定 (实测, 见 docs/03 §8).

运动执行器不做授权, 不做限值校验, 也不做前置检查; 这些由调用者决定.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

from . import frames
from .client import GimClient
from .clock import Clock
from .errors import ConfigError, DevkitError, ProtocolError, ResponseError
from .models import (
    IND_BOARD_TEMP,
    IND_IQ,
    IND_MOTOR_TEMP,
    IND_OUTPUT_ANGLE,
    IND_OUTPUT_RPM,
)

TWO_PI = 2.0 * math.pi
RAD_S_TO_RPM = 60.0 / TWO_PI

#: 位置模式默认巡航转速与最短时长
DEFAULT_CRUISE_RPM = 30.0
MIN_MOVE_S = 0.2
#: 速度/力矩模式默认的缓启动时长(秒), 也是缓启动/缓停止时长的下限; 0 表示阶跃
DEFAULT_RAMP_S = 0.5
#: 速度模式默认的缓启动加速度(RPM/s): 120 RPM 用 1.0 s 爬到, 0 表示只用 ramp 固定时长
DEFAULT_ACCEL_RPM_S = 120.0
#: 默认减速斜率(RPM/s): 缓停止时长 >= 实际转速 / 该值; 0 表示只用 ramp 固定时长
DEFAULT_DECEL_RPM_S = 120.0
#: 静止保持模式: 控制频率(Hz)与可选的软件外力上限判定电流(A);
#: 0 表示不设软件上限, 始终目标速度 0, 保持力上限由电驱 0x01 电流上限决定
DEFAULT_HOLD_HZ = 50.0
DEFAULT_HOLD_LIMIT_IQ_A = 0.0
#: 时间差上限, 防止调度卡顿后单拍步长过大 (float 模式用)
HOLD_DT_MAX_S = 0.25
#: 零重力漂浮模式: 待机/手拨时 0x93 保持 0 N·m, 松手后主动缓降的默认斜率与控制频率
DEFAULT_FLOAT_DECAY_RPM_S = 5.0
DEFAULT_FLOAT_HZ = 100.0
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
#: 力矩模式下转速高于该值才切到速度环刹车, 否则只缓释放力矩
BRAKE_MIN_RPM = 5.0
#: 缓降到 0 后等输出轴真正停住的上限与判定阈值(速度模式)
SETTLE_MAX_S = 0.5
SETTLE_RPM = 1.0
#: 无应答时, 停止帧重试次数与间隔
STOP_ATTEMPTS = 2
STOP_GAP_S = 0.03

Event = Callable[[str, dict], None]


def smoothstep(x: float) -> float:
    """S 形 0->1 曲线: 两端斜率为 0, 起停处没有加速度阶跃."""
    x = min(1.0, max(0.0, float(x)))
    return x * x * (3.0 - 2.0 * x)


def ramp_in_setpoint(target: float, elapsed: float, duration: float, ramp_s: float) -> tuple[float, str]:
    """运行段的目标值: 缓启动 -> 保持, 返回 (本拍目标值, 阶段).

    缓启动包含在运行时长内, 取 `min(ramp_s, duration)`; 缓停止不在本函数里,
    由调用者在运行时长结束后按实际转速单独执行.
    `ramp_s` = 0 或 `duration` <= 0 时不缓, 全程给目标值(阶跃).
    阶段为 "ramp_up" / "cruise".
    """
    if ramp_s <= 0 or duration <= 0:
        return target, "cruise"
    edge = min(float(ramp_s), float(duration))
    if edge <= 0:
        return target, "cruise"
    if elapsed < edge:
        return target * smoothstep(elapsed / edge), "ramp_up"
    return target, "cruise"


def ramp_seconds(target_rpm: float, ramp_s: float, accel_rpm_s: float) -> float:
    """速度模式的缓启动时长: 目标转速越高越长, 下限为 ramp_s.

    `ramp_s` <= 0 时返回 0(阶跃); `accel_rpm_s` <= 0 时不按加速度缩放, 直接用 ramp_s.
    120 RPM 在默认 120 RPM/s 下需要 1.0 s.
    """
    if ramp_s <= 0:
        return 0.0
    if accel_rpm_s <= 0:
        return float(ramp_s)
    return max(float(ramp_s), abs(float(target_rpm)) / float(accel_rpm_s))


def decel_seconds(speed_rpm: float, ramp_s: float, decel_rpm_s: float) -> float:
    """缓停止时长: 转速越高越长, 下限为 ramp_s.

    `decel_rpm_s` <= 0 时不按斜率缩放, 直接用 ramp_s(旧行为).
    """
    if decel_rpm_s <= 0:
        return max(0.0, float(ramp_s))
    return max(float(ramp_s), abs(float(speed_rpm)) / float(decel_rpm_s))


def hold_target(
    measured_rpm: float,
    *,
    limit_iq_a: float | None = None,
    iq_a: float | None = None,
    max_rpm: float | None = None,
) -> float:
    """静止保持模式的下一拍速度目标.

    正常情况下目标速度为 0, 让速度环把轴刹停并保持不动. 当给出 `limit_iq_a` > 0
    且 `|iq_a|` 达到该值时, 视为施加的力超过了极限, 目标改为实测转速, 不再继续
    加力对抗, 允许轴被外力拨动. `limit_iq_a` 为 0 或 None 时不设软件上限.
    目标可用 `max_rpm` 钳制, 防止跟随实测转速时超过 `0x02`/`0x11` 的输出上限.
    """
    measured = float(measured_rpm)
    if not math.isfinite(measured):
        measured = 0.0
    if (
        limit_iq_a is not None
        and limit_iq_a > 0
        and iq_a is not None
        and math.isfinite(float(iq_a))
        and abs(float(iq_a)) >= float(limit_iq_a)
    ):
        target = measured
    else:
        target = 0.0
    if max_rpm is not None:
        limit = abs(float(max_rpm))
        target = max(-limit, min(limit, target))
    return target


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
        self.peak_mag = 0.0
        self.peak_sign = 0
        self.filtered_rpm = 0.0
        self.min_mag = 0.0
        self.torque_cmd = 0.0
        self._hist: list[float] = []
        self._prev_raw: float | None = None
        self._prev_mag: float | None = None
        self._decline_count = 0
        self._interfere_count = 0
        self._decay_ticks = 0
        self._plateau_count = 0
        self._prev_post_mag: float | None = None

    def _set_driven(self, rpm: float) -> None:
        self.state = "driven"
        self.peak_mag = abs(rpm)
        self.peak_sign = 1 if rpm > 0 else (-1 if rpm < 0 else 0)
        self._decline_count = 0
        self._interfere_count = 0
        self._plateau_count = 0
        self._prev_post_mag = None

    def _set_free(self, mag: float) -> None:
        self.state = "free"
        self.min_mag = mag
        self._plateau_count = 0
        self._prev_post_mag = mag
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
    ) -> tuple[str, float]:
        """推进一拍, 返回 (控制模式 "torque", 目标力矩 N·m)."""
        measured = float(measured_rpm)
        if not math.isfinite(measured):
            measured = 0.0
        dt = max(0.0, float(dt_s))
        prev_raw = self._prev_raw
        self._prev_raw = measured
        self._hist.append(measured)
        if len(self._hist) > 3:
            self._hist.pop(0)
        if len(self._hist) < 3:
            return "torque", 0.0

        filtered = self._median3()
        self.filtered_rpm = filtered
        mag = abs(filtered)
        sign = 1 if filtered > 0 else (-1 if filtered < 0 else 0)
        decay_step = max(0.0, float(decay_rpm_s) * dt)

        if self.state == "idle":
            if mag >= FLOAT_START_RPM:
                self._set_driven(filtered)
        elif self.state == "driven":
            if mag <= FLOAT_STOP_RPM:
                self.state = "idle"
                self.peak_mag = 0.0
                self.peak_sign = 0
                self._decline_count = 0
            elif sign and sign != self.peak_sign:
                self._set_driven(filtered)
            else:
                if mag > self.peak_mag:
                    self.peak_mag = mag
                    self.peak_sign = sign or self.peak_sign
                if self._prev_mag is not None:
                    if mag <= self._prev_mag - FLOAT_RELEASE_EPS_RPM:
                        self._decline_count += 1
                    elif mag >= self._prev_mag + FLOAT_RELEASE_EPS_RPM:
                        self._decline_count = 0
                if (
                    self.peak_mag - mag >= FLOAT_RELEASE_DROP_RPM
                    and self._decline_count >= FLOAT_RELEASE_DECLINE_SAMPLES
                ):
                    self.state = "decay"
                    ref = measured
                    if prev_raw is not None:
                        ref = measured + 0.5 * (measured - prev_raw)
                    self.ref_rpm = ref
                    self._interfere_count = 0
                    self._decay_ticks = 0
        elif self.state == "decay":
            self._decay_ticks += 1
            if mag <= FLOAT_STOP_RPM:
                self.state = "idle"
                self.ref_rpm = 0.0
                self._interfere_count = 0
            else:
                tolerance = max(FLOAT_RELEASE_ERROR_RPM, 3.0 * decay_step)
                speed_far = (
                    self._decay_ticks > FLOAT_DECAY_GRACE_SAMPLES
                    and abs(self.ref_rpm) >= FLOAT_ERROR_MIN_REF_RPM
                    and abs(measured - self.ref_rpm) > tolerance
                )
                if speed_far:
                    self._interfere_count += 1
                    if self._interfere_count >= FLOAT_INTERFERE_SAMPLES:
                        self._set_free(mag)
                else:
                    self._interfere_count = 0
        elif self.state == "free":
            if mag <= FLOAT_STOP_RPM:
                self.state = "idle"
                self.min_mag = 0.0
                self._plateau_count = 0
                self._prev_post_mag = None
            else:
                if mag < self.min_mag:
                    self.min_mag = mag
                if (
                    self._prev_post_mag is not None
                    and abs(mag - self._prev_post_mag) <= FLOAT_PLATEAU_EPS_RPM
                ):
                    self._plateau_count += 1
                else:
                    self._plateau_count = 0
                self._prev_post_mag = mag
                if (
                    mag >= self.min_mag + FLOAT_REARM_RISE_RPM
                    or self._plateau_count >= FLOAT_PLATEAU_SAMPLES
                ):
                    self._set_driven(filtered)

        self._prev_mag = mag
        desired = 0.0
        if self.state == "decay":
            if self.ref_rpm > decay_step:
                self.ref_rpm -= decay_step
            elif self.ref_rpm < -decay_step:
                self.ref_rpm += decay_step
            else:
                self.ref_rpm = 0.0
            if max_rpm is not None:
                limit = abs(float(max_rpm))
                self.ref_rpm = max(-limit, min(limit, self.ref_rpm))
            if self.ref_rpm != 0:
                direction = 1.0 if self.ref_rpm > 0 else -1.0
                error = direction * (self.ref_rpm - filtered)
                mag_t = (
                    FLOAT_DECAY_FF_NM + FLOAT_DECAY_KP_NM_PER_RPM * error
                )
                mag_t = max(
                    -FLOAT_DECAY_MAX_TORQUE_NM,
                    min(FLOAT_DECAY_MAX_TORQUE_NM, mag_t),
                )
                desired = direction * mag_t

        max_delta = FLOAT_TORQUE_SLEW_NM_PER_S * dt
        if max_delta > 0:
            delta = max(-max_delta, min(max_delta, desired - self.torque_cmd))
            self.torque_cmd += delta
        elif desired == 0:
            self.torque_cmd = 0.0
        return "torque", self.torque_cmd


@dataclass
class MotionPlan:
    """一条运动命令的完整计划."""

    kind: str                     # "spin" / "move" / "jog" / "torque" / "hold" / "float"
    describe: str                 # 人读描述
    mode: str                     # "speed" / "position" / "torque"
    value: float                  # RPM / rad / N·m
    duration_ms: int | None       # None 表示运行时按步长与巡航转速推算
    relative: bool = False        # True: 目标是相对当前角的增量(jog)
    cruise_rpm: float = DEFAULT_CRUISE_RPM
    hold_ms: int = 250            # 启动后"速度 0"保持段
    ramp_s: float = 0.0           # 缓启动时长下限, 也是缓停止时长下限; 0 = 阶跃
    accel_rpm_s: float = DEFAULT_ACCEL_RPM_S  # 速度模式缓启动加速度; 0 = 只用 ramp_s
    decel_rpm_s: float = DEFAULT_DECEL_RPM_S  # 缓停止减速斜率; 0 = 只用 ramp_s
    decay_rpm_s: float = 0.0      # float 模式: 松手后参考缓降斜率(RPM/s)
    max_rpm: float | None = None  # hold/float 模式: 速度指令上限(RPM); None 表示按配置推算
    limit_iq_a: float | None = None  # hold 模式: 外力上限判定电流(A); 0/None 不设软件上限


@dataclass
class Sample:
    t: float                      # 距主指令发出的秒数
    rpm: float | None
    angle_rad: float | None
    temp_c: float | None
    iq_a: float | None
    command: float | None = None  # 本拍下发的目标值(RPM 或 N·m)
    command_mode: str | None = None  # "speed" / "torque"


@dataclass
class TickContext:
    """一拍节拍的上下文."""

    now: float          # 本拍开始时刻(秒)
    elapsed: float      # 距节拍起点时长(秒)
    dt: float           # 与上一拍的间隔(秒), 首拍为 0
    index: int          # 拍号, 从 0 开始


@dataclass
class TickResult:
    """节拍回调的返回值: 本拍样本; done 为 True 时结束循环."""

    sample: Sample
    done: bool = False


SendCommand = Callable[[str, float, int | None], frames.Feedback]
TickStep = Callable[[TickContext, SendCommand], TickResult]


@dataclass
class MotionReport:
    kind: str
    describe: str
    executed: bool = False
    duration_s: float = 0.0
    target: float | None = None
    res_neutral: int | None = None
    res_start: int | None = None
    res_hold: int | None = None
    res_command: int | None = None
    res_zero: int | None = None
    feedback: frames.Feedback | None = None
    samples: list[Sample] = field(default_factory=list)
    stop_res: list[int] = field(default_factory=list)
    ramp_s: float | None = None         # 规划的缓启动时长下限
    ramp_target_s: float | None = None  # 按加速度折算的目标缓启动时长(未受运行时长截断)
    ramp_applied_s: float | None = None  # 受运行时长限制后实际使用的缓启动时长
    accel_rpm_s: float | None = None    # 速度模式使用的缓启动加速度
    decel_s: float | None = None        # 实际缓停止时长
    decel_from_rpm: float | None = None  # 缓停止起始转速
    decay_rpm_s: float | None = None     # float 模式的缓降斜率
    max_rpm: float | None = None         # hold/float 模式使用的速度上限
    limit_iq_a: float | None = None      # hold 模式的外力上限判定电流
    total_s: float = 0.0                # 从主指令发出到停止的总耗时
    last_command: float | None = None    # 最近一次下发的目标值(RPM 或 N·m)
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

    def to_dict(self) -> dict:
        return {
            "kind": self.kind,
            "describe": self.describe,
            "executed": self.executed,
            "ok": self.ok,
            "duration_s": round(self.duration_s, 3),
            "target": self.target,
            "ramp_s": self.ramp_s,
            "ramp_target_s": None if self.ramp_target_s is None else round(self.ramp_target_s, 3),
            "ramp_applied_s": None if self.ramp_applied_s is None else round(self.ramp_applied_s, 3),
            "accel_rpm_s": self.accel_rpm_s,
            "decel_s": None if self.decel_s is None else round(self.decel_s, 3),
            "decel_from_rpm": None if self.decel_from_rpm is None else round(self.decel_from_rpm, 3),
            "decay_rpm_s": self.decay_rpm_s,
            "max_rpm": None if self.max_rpm is None else round(self.max_rpm, 3),
            "limit_iq_a": self.limit_iq_a,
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
                    "cmd": None if s.command is None else round(s.command, 4),
                    "cmd_mode": s.command_mode,
                }
                for s in self.samples
            ],
        }


class MotionRunner:
    """规划并执行运动命令."""

    def __init__(
        self,
        client: GimClient,
        *,
        hz: float = 20.0,
        on_event: Event | None = None,
        start_retries: int = 3,
        restart_delay_s: float = 0.5,
        clock: Clock | None = None,
    ) -> None:
        if not 0 < hz <= 200:
            raise ConfigError(f"监视频率 {hz} Hz 超出范围 (0, 200]")
        self.client = client
        self.period_s = 1.0 / float(hz)
        #: 每拍速度/力矩目标写入的 Duration(ms): 一个控制周期, 见模块说明
        self.setpoint_ms = max(1, int(round(self.period_s * 1000.0)))
        self.start_retries = max(0, int(start_retries))
        self.restart_delay_s = float(restart_delay_s)
        self.clock = client.clock if clock is None else clock
        self.on_event = on_event

    def emit(self, kind: str, **payload: object) -> None:
        if self.on_event is not None:
            self.on_event(kind, payload)

    # --- 规划 ---------------------------------------------------------------
    @staticmethod
    def _finite(value: float, name: str) -> float:
        value = float(value)
        if not math.isfinite(value):
            raise ConfigError(f"{name} 必须是有限数, 实际 {value}")
        return value

    def _check_seconds(self, seconds: float) -> float:
        seconds = self._finite(seconds, "时长")
        if seconds <= 0:
            raise ConfigError(f"时长必须大于 0, 实际 {seconds:g} s")
        return seconds

    def _check_ramp(self, seconds: float) -> float:
        seconds = self._finite(seconds, "缓启动时长")
        if seconds < 0:
            raise ConfigError(f"缓启动时长不能为负, 实际 {seconds:g} s")
        return seconds

    def _check_accel_rate(self, rpm_s: float) -> float:
        rpm_s = self._finite(rpm_s, "缓启动加速度")
        if rpm_s < 0:
            raise ConfigError(f"缓启动加速度不能为负, 实际 {rpm_s:g} RPM/s")
        return rpm_s

    def _check_decel_rate(self, rpm_s: float) -> float:
        rpm_s = self._finite(rpm_s, "减速斜率")
        if rpm_s < 0:
            raise ConfigError(f"减速斜率不能为负, 实际 {rpm_s:g} RPM/s")
        return rpm_s

    def plan_spin(
        self,
        rpm: float,
        seconds: float,
        *,
        ramp_s: float = DEFAULT_RAMP_S,
        accel_rpm_s: float = DEFAULT_ACCEL_RPM_S,
        decel_rpm_s: float = DEFAULT_DECEL_RPM_S,
    ) -> MotionPlan:
        rpm = self._finite(rpm, "转速")
        seconds = self._check_seconds(seconds)
        ramp_s = self._check_ramp(ramp_s)
        accel_rpm_s = self._check_accel_rate(accel_rpm_s)
        decel_rpm_s = self._check_decel_rate(decel_rpm_s)
        duration_ms = int(round(seconds * 1000))
        ramp_est = ramp_seconds(rpm, ramp_s, accel_rpm_s)
        timing = f", 缓启动 {ramp_est:g} s(含在运行内)" if ramp_est > 0 else ""
        return MotionPlan(
            "spin", f"速度模式: 目标 {rpm:g} RPM, 运行 {seconds:g} s{timing}, 缓停止另计", "speed",
            rpm, duration_ms, ramp_s=ramp_s, accel_rpm_s=accel_rpm_s, decel_rpm_s=decel_rpm_s,
        )

    def plan_torque(
        self,
        torque_nm: float,
        seconds: float,
        *,
        ramp_s: float = DEFAULT_RAMP_S,
        decel_rpm_s: float = DEFAULT_DECEL_RPM_S,
    ) -> MotionPlan:
        """力矩模式: 空载时轴会持续加速; 0.1 N·m 量级常低于本机空载静摩擦, 只出力不转."""
        torque_nm = self._finite(torque_nm, "力矩")
        seconds = self._check_seconds(seconds)
        ramp_s = self._check_ramp(ramp_s)
        decel_rpm_s = self._check_decel_rate(decel_rpm_s)
        duration_ms = int(round(seconds * 1000))
        timing = f", 缓启动 {ramp_s:g} s(含在运行内)" if ramp_s > 0 else ""
        return MotionPlan(
            "torque", f"力矩模式: 目标 {torque_nm:g} N·m, 运行 {seconds:g} s{timing}, 停止时缓减速",
            "torque", torque_nm, duration_ms, ramp_s=ramp_s, decel_rpm_s=decel_rpm_s,
        )

    def plan_hold(
        self,
        *,
        limit_iq_a: float | None = DEFAULT_HOLD_LIMIT_IQ_A,
        seconds: float | None = None,
        ramp_s: float = DEFAULT_RAMP_S,
        decel_rpm_s: float = DEFAULT_DECEL_RPM_S,
        max_rpm: float | None = None,
    ) -> MotionPlan:
        """静止保持模式: 0x94 目标速度 0, |Iq| 达到力极限时允许轴被拨动."""
        ramp_s = self._check_ramp(ramp_s)
        decel_rpm_s = self._check_decel_rate(decel_rpm_s)
        duration_ms: int | None = None
        if seconds is not None:
            seconds = self._check_seconds(seconds)
            duration_ms = int(round(seconds * 1000))
        if max_rpm is not None:
            max_rpm = self._finite(max_rpm, "转速上限")
            if max_rpm <= 0:
                raise ConfigError(f"转速上限必须大于 0, 实际 {max_rpm:g} RPM")
        if limit_iq_a is not None:
            limit_iq_a = self._finite(limit_iq_a, "力极限电流")
            if limit_iq_a < 0:
                raise ConfigError(f"力极限电流不能为负, 实际 {limit_iq_a:g} A")
        timing = f"最长 {seconds:g} s" if seconds is not None else "Ctrl-C 退出"
        limit_text = (
            f"|Iq| 超过 {limit_iq_a:g} A 才允许被拨动"
            if limit_iq_a else "受电驱 0x01 电流上限约束"
        )
        return MotionPlan(
            "hold",
            f"静止保持模式: 目标速度 0, {limit_text}, {timing}",
            "speed", 0.0, duration_ms,
            ramp_s=ramp_s, decel_rpm_s=decel_rpm_s,
            max_rpm=max_rpm, limit_iq_a=limit_iq_a,
        )

    def plan_float(
        self,
        *,
        decay_rpm_s: float = DEFAULT_FLOAT_DECAY_RPM_S,
        seconds: float | None = None,
        ramp_s: float = DEFAULT_RAMP_S,
        decel_rpm_s: float = DEFAULT_DECEL_RPM_S,
        max_rpm: float | None = None,
    ) -> MotionPlan:
        """零重力漂浮模式: 待机无力矩, 松手后切速度环按 `decay_rpm_s` 主动缓降."""
        decay_rpm_s = self._finite(decay_rpm_s, "缓降斜率")
        if decay_rpm_s <= 0:
            raise ConfigError(f"缓降斜率必须大于 0, 实际 {decay_rpm_s:g} RPM/s")
        ramp_s = self._check_ramp(ramp_s)
        decel_rpm_s = self._check_decel_rate(decel_rpm_s)
        duration_ms: int | None = None
        if seconds is not None:
            seconds = self._check_seconds(seconds)
            duration_ms = int(round(seconds * 1000))
        if max_rpm is not None:
            max_rpm = self._finite(max_rpm, "转速上限")
            if max_rpm <= 0:
                raise ConfigError(f"转速上限必须大于 0, 实际 {max_rpm:g} RPM")
        timing = f"最长 {seconds:g} s" if seconds is not None else "Ctrl-C 退出"
        return MotionPlan(
            "float",
            f"零重力漂浮模式: 待机 0 N·m, 松手按 {decay_rpm_s:g} RPM/s 主动缓降, {timing}",
            "speed", 0.0, duration_ms,
            ramp_s=ramp_s, decel_rpm_s=decel_rpm_s,
            decay_rpm_s=decay_rpm_s, max_rpm=max_rpm,
        )

    def plan_move(
        self,
        target_rad: float,
        *,
        relative: bool = False,
        seconds: float | None = None,
        cruise_rpm: float = DEFAULT_CRUISE_RPM,
    ) -> MotionPlan:
        target_rad = self._finite(target_rad, "目标位置")
        cruise_rpm = self._finite(cruise_rpm, "巡航转速")
        if cruise_rpm <= 0:
            raise ConfigError(f"巡航转速必须大于 0, 实际 {cruise_rpm:g} RPM")
        duration_ms = None if seconds is None else int(round(self._check_seconds(seconds) * 1000))
        what = "增量" if relative else "目标"
        timing = f", 时长 {seconds:g} s" if seconds is not None else f", 巡航 {cruise_rpm:g} RPM"
        return MotionPlan(
            "jog" if relative else "move",
            f"位置模式: {what} {target_rad:+g} rad{timing}",
            "position", target_rad, duration_ms,
            relative=relative, cruise_rpm=cruise_rpm,
        )

    def _resolve_move(self, plan: MotionPlan, angle_now: float) -> tuple[float, float]:
        """解算位置指令: 返回 (目标角 rad, 时长 s)."""
        target = plan.value + angle_now if plan.relative else plan.value
        delta = target - angle_now
        if plan.duration_ms is None:
            cruise_rad_s = plan.cruise_rpm / RAD_S_TO_RPM
            seconds = max(abs(delta) / cruise_rad_s, MIN_MOVE_S)
        else:
            seconds = plan.duration_ms / 1000.0
        return target, seconds

    # --- 执行 ---------------------------------------------------------------
    def run(self, plan: MotionPlan) -> MotionReport:
        client = self.client
        report = MotionReport(plan.kind, plan.describe)
        armed = False
        t0: float | None = None
        try:
            report.fault_before = self._fault_value()
            first = self._sample(0.0)
            report.angle_start = first.angle_rad
            report.temp_max = first.temp_c
            report.samples.append(first)

            target_rad = plan.value
            if plan.mode == "position":
                assert first.angle_rad is not None
                target_rad, duration_s = self._resolve_move(plan, first.angle_rad)
                duration_ms = int(round(duration_s * 1000))
            else:
                duration_s = (plan.duration_ms or 0) / 1000.0
                duration_ms = plan.duration_ms or 0
            report.target, report.duration_s = target_rad, duration_s

            if plan.kind == "float":
                # 先按规则发速度 0 覆盖残留, 再用 0x93 力矩 0 作为最后一条指令:
                # 0x91 使能瞬间即进入无力矩状态.
                client.speed(0.0, plan.hold_ms)
                neutral = self._send_command("torque", 0.0, plan.hold_ms)
                report.res_neutral = neutral.res_code
                self.emit("neutralize", res=report.res_neutral, mode="torque")
            else:
                report.res_neutral = client.speed(0.0, plan.hold_ms).res_code
                self.emit("neutralize", res=report.res_neutral, mode="speed")

            armed = True
            report.res_start = self._start()
            self.emit("enable", res=report.res_start)
            if report.res_start != 0:
                raise ResponseError(
                    f"0x91 启动被拒绝: RES = 0x{report.res_start:02X}(已重试 {self.start_retries} 次)",
                    report.res_start,
                    frames.encode_start(),
                )
            if plan.kind == "float":
                hold = self._send_command("torque", 0.0, plan.hold_ms)
                report.res_hold = hold.res_code
                self.emit("hold", res=report.res_hold, mode="torque")
            else:
                report.res_hold = client.speed(0.0, plan.hold_ms).res_code
                self.emit("hold", res=report.res_hold, mode="speed")

            t0 = self.clock.now()
            if plan.mode == "position":
                report.feedback = client.position(target_rad, duration_ms)
                report.res_command = report.feedback.res_code
                self.emit("command", feedback=report.feedback, t0=t0)
                self._monitor(report, t0, duration_s)
            elif plan.kind == "hold":
                deadline_s = None if plan.duration_ms is None else duration_s
                self._run_hold(report, plan, t0, deadline_s)
            elif plan.kind == "float":
                deadline_s = None if plan.duration_ms is None else duration_s
                self._run_float(report, plan, t0, deadline_s)
            else:
                wanted = (
                    ramp_seconds(plan.value, plan.ramp_s, plan.accel_rpm_s)
                    if plan.mode == "speed" else plan.ramp_s
                )
                report.ramp_s = plan.ramp_s
                report.ramp_target_s = wanted
                report.ramp_applied_s = min(wanted, duration_s)
                report.accel_rpm_s = plan.accel_rpm_s if plan.mode == "speed" else None
                self._run_ramped(report, plan, t0, duration_s)
        except KeyboardInterrupt:
            if plan.kind in ("hold", "float") and armed and t0 is not None:
                self.emit("interrupt")
            else:
                report.error = "用户中断(Ctrl-C)"
                self.emit("error", message=report.error)
            if armed and t0 is not None and plan.mode in ("speed", "torque"):
                self._ease_down(report, plan, t0)
        except DevkitError as exc:
            report.error = f"{type(exc).__name__}: {exc}"
            self.emit("error", message=report.error)
            if not armed:
                raise
        finally:
            if armed:
                report.executed = True
                if t0 is not None:
                    report.total_s = self.clock.now() - t0
                self._safe_stop(report)
        return report

    def _start(self) -> int:
        """`0x91` 启动, RES=1 时按固定间隔重试(停止后约 0.3~0.4 s 内拒绝再次启动)."""
        client = self.client
        res = client.start().res_code
        attempt = 0
        while res != 0 and attempt < self.start_retries:
            attempt += 1
            self.emit("enable_retry", res=res, attempt=attempt, delay_s=self.restart_delay_s)
            self.clock.sleep(self.restart_delay_s)
            res = client.start().res_code
        return res

    def _fault_value(self) -> int | None:
        try:
            value = self.client.read_fault().value
        except ProtocolError:
            return None
        return None if value is None else int(value)

    def _sample(self, t: float) -> Sample:
        temps = [
            v for v in (self.client.indicator(IND_BOARD_TEMP), self.client.indicator(IND_MOTOR_TEMP))
            if v is not None
        ]
        return Sample(
            t,
            self.client.indicator(IND_OUTPUT_RPM),
            self.client.indicator(IND_OUTPUT_ANGLE),
            max(temps) if temps else None,
            self.client.indicator(IND_IQ),
        )

    def _send_command(self, mode: str, value: float, duration_ms: int | None = None) -> frames.Feedback:
        duration = self.setpoint_ms if duration_ms is None else max(0, int(duration_ms))
        if mode == "torque":
            return self.client.torque(value, duration)
        return self.client.speed(value, duration)

    def _current_rpm(self) -> float | None:
        try:
            return self.client.indicator(IND_OUTPUT_RPM)
        except DevkitError:
            return None

    def _output_limit_rpm(self) -> float | None:
        """按 `0x02` / `0x11` 推算输出轴转速上限; 读取失败返回 None."""
        try:
            max_motor_rpm = self.client.read_config(0x00, 0x02).value
            ratio = self.client.read_config(0x00, 0x11).value
        except DevkitError:
            return None
        if not isinstance(max_motor_rpm, (int, float)) or not isinstance(ratio, (int, float)):
            return None
        if float(ratio) <= 0 or float(max_motor_rpm) <= 0:
            return None
        return float(max_motor_rpm) / float(ratio)

    def _run_ticks(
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
        `send` 下发. `book_first` 为 True 时把首拍应答记入报告并发出 command 事件;
        停止段与位置监视不重复记账. `start_delay_s` 是首拍前的额外等待(用于 settle).
        `include_deadline_tick` 为 True 时, sleep 跨过 deadline 仍执行该拍(位置监视
        与 settle 需要边界采样). `relative_schedule` 为 True 时下一拍从本拍处理结束时
        起算一个周期, 保持 settle 原先的固定等待语义.
        """
        first = book_first
        next_t = start_s + start_delay_s
        previous_t = next_t
        index = 0

        def send(mode: str, value: float, duration_ms: int | None = None) -> frames.Feedback:
            nonlocal first
            feedback = self._send_command(mode, value, duration_ms)
            report.last_command = value
            if first:
                report.feedback = feedback
                report.res_command = feedback.res_code
                self.emit("command", feedback=feedback, t0=start_s)
                first = False
            return feedback

        while True:
            now = self.clock.now()
            if deadline_s is not None and now >= deadline_s:
                break
            if next_t > now:
                self.clock.sleep(next_t - now)
                now = self.clock.now()
                if (
                    not include_deadline_tick
                    and deadline_s is not None
                    and now >= deadline_s
                ):
                    break
            if not relative_schedule:
                next_t += self.period_s
            ctx = TickContext(
                now=now,
                elapsed=now - start_s,
                dt=max(0.0, now - previous_t),
                index=index,
            )
            previous_t = now
            index += 1
            result = step(ctx, send)
            self._record(report, result.sample)
            if relative_schedule:
                next_t = self.clock.now() + self.period_s
            if result.done:
                break

    def _run_hold(self, report: MotionReport, plan: MotionPlan, t0: float, duration_s: float | None) -> None:
        """静止保持模式: 0x94 目标速度 0, 力超限时改为跟随实测转速让出.

        正常拍目标速度为 0, 速度环刹停并顶住外力; 当 |Iq| 达到 `limit_iq_a`
        (施加的力超过极限) 时, 本拍目标改为实测转速, 不再加力对抗, 允许轴被拨动;
        外力撤掉后目标回到 0, 重新刹停. 退出后按速度模式缓停.
        """
        limit = plan.max_rpm if plan.max_rpm is not None else self._output_limit_rpm()
        report.max_rpm = limit
        report.limit_iq_a = plan.limit_iq_a
        self.emit(
            "hold_mode",
            limit_iq_a=plan.limit_iq_a,
            max_rpm=limit,
            hz=1.0 / self.period_s,
        )

        last_feedback: frames.Feedback | None = None

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            nonlocal last_feedback
            measured = self._current_rpm()
            if measured is None and last_feedback is not None:
                measured = last_feedback.speed_rpm
            if measured is None:
                measured = 0.0
            iq_a = self.client.indicator(IND_IQ)
            target = hold_target(
                measured,
                limit_iq_a=plan.limit_iq_a,
                iq_a=iq_a,
                max_rpm=limit,
            )
            feedback = send("speed", target)
            last_feedback = feedback
            sample = Sample(
                self.clock.now() - t0,
                measured,
                self.client.indicator(IND_OUTPUT_ANGLE),
                float(feedback.temp_c),
                iq_a,
                command=target,
                command_mode="speed",
            )
            return TickResult(sample)

        deadline = None if duration_s is None else t0 + duration_s
        self._run_ticks(report, start_s=t0, deadline_s=deadline, step=step)
        if duration_s is None:
            report.duration_s = self.clock.now() - t0
        self._stop_from_current(report, plan, t0)

    def _run_ramped(self, report: MotionReport, plan: MotionPlan, t0: float, duration_s: float) -> None:
        """速度/力矩模式: 运行段按斜坡下发, 运行时长结束后按实际转速缓停."""
        deadline = t0 + duration_s
        applied = report.ramp_applied_s or 0.0
        phase_prev = ""

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            nonlocal phase_prev
            value, phase = ramp_in_setpoint(plan.value, ctx.elapsed, duration_s, applied)
            if phase != phase_prev:
                phase_prev = phase
                self.emit("ramp", phase=phase, target=plan.value, seconds=applied)
            remaining_ms = max(1, int(round((deadline - ctx.now) * 1000.0)))
            send(plan.mode, value, min(remaining_ms, self.setpoint_ms))
            sample = self._sample(self.clock.now() - t0)
            sample.command = value
            sample.command_mode = plan.mode
            return TickResult(sample)

        self._run_ticks(report, start_s=t0, deadline_s=deadline, step=step)
        self._stop_from_current(report, plan, t0)

    def _run_float(self, report: MotionReport, plan: MotionPlan, t0: float, duration_s: float | None) -> None:
        """零重力漂浮模式: 全程 0x93 力矩模式, 松手后力矩缓降."""
        limit = plan.max_rpm if plan.max_rpm is not None else self._output_limit_rpm()
        report.decay_rpm_s = plan.decay_rpm_s
        report.max_rpm = limit
        self.emit(
            "float_mode",
            decay_rpm_s=plan.decay_rpm_s,
            max_rpm=limit,
            hz=1.0 / self.period_s,
        )

        controller = FloatController()
        last_feedback: frames.Feedback | None = None

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            nonlocal last_feedback
            dt = min(HOLD_DT_MAX_S, max(0.0, ctx.dt))
            measured = self._current_rpm()
            if measured is None and last_feedback is not None:
                measured = last_feedback.speed_rpm
            if measured is None:
                measured = 0.0
            prev_state = controller.state
            # controller 内部做 3 点中值滤波, 状态判断用滤波值, 记录保留原始转速.
            mode, target = controller.step(measured, dt, plan.decay_rpm_s, limit)
            if controller.state != prev_state:
                self.emit("float_state", state=controller.state, rpm=measured)
            feedback = send(mode, target)
            last_feedback = feedback
            sample = Sample(
                self.clock.now() - t0,
                measured,
                feedback.pos_rad,
                float(feedback.temp_c),
                self.client.indicator(IND_IQ),
                command=target,
                command_mode=mode,
            )
            return TickResult(sample)

        deadline = None if duration_s is None else t0 + duration_s
        self._run_ticks(report, start_s=t0, deadline_s=deadline, step=step)
        if duration_s is None:
            report.duration_s = self.clock.now() - t0
        self._stop_from_current(report, plan, t0)

    def _stop_from_current(self, report: MotionReport, plan: MotionPlan, t0: float) -> None:
        """运行时长结束后缓停.

        速度模式: 从实际转速按减速斜率把速度环目标降到 0.
        力矩模式: 轴已转起来时切到速度环, 按同样的曲线刹车; 轴没转则只缓释放力矩.
        """
        rpm = self._current_rpm()
        if rpm is None:
            rpm = report.rpm_before_stop
        if plan.mode == "speed":
            if rpm is not None:
                start = rpm
            elif plan.kind == "float":
                start = report.rpm_before_stop or 0.0
            else:
                start = report.last_command or 0.0
            if report.max_rpm is not None:
                # 静止保持/零重力模式下转速可能被手拨到输出上限以上; 超限的速度帧会被
                # 电驱拒绝并置异常, 所以退出缓停的首拍目标也钳到上限.
                start = max(-report.max_rpm, min(report.max_rpm, start))
            self._decelerate_speed(
                report, plan, t0, start,
                first_duration_ms=0 if plan.kind == "float" else None,
            )
            self._settle(report, t0)
            return

        if rpm is not None and abs(rpm) >= BRAKE_MIN_RPM:
            self._decelerate_speed(report, plan, t0, rpm)
            self._settle(report, t0)
            return

        start_torque = report.last_command or 0.0
        report.decel_from_rpm = 0.0 if rpm is None else abs(rpm)
        report.decel_s = max(0.0, plan.ramp_s)
        self.emit("decel", mode="torque", seconds=report.decel_s, from_value=start_torque,
                  from_rpm=report.decel_from_rpm, rate=0.0)
        self._release_torque(report, t0, start_torque, report.decel_s)

    def _decelerate_speed(
        self,
        report: MotionReport,
        plan: MotionPlan,
        t0: float,
        start_rpm: float,
        *,
        first_duration_ms: int | None = None,
    ) -> None:
        """把速度环目标从实际转速按 S 形降到 0; 转速越高耗时越长."""
        start_rpm = float(start_rpm)
        report.decel_from_rpm = abs(start_rpm)
        report.decel_s = decel_seconds(start_rpm, plan.ramp_s, plan.decel_rpm_s)
        self.emit("decel", mode="speed", seconds=report.decel_s, from_value=start_rpm,
                  from_rpm=report.decel_from_rpm, rate=plan.decel_rpm_s)

        seconds = report.decel_s
        t_start = self.clock.now()

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            value = start_rpm * (1.0 - smoothstep(ctx.elapsed / seconds))
            duration_ms = first_duration_ms if ctx.index == 0 else None
            send("speed", value, duration_ms)
            sample = self._sample(self.clock.now() - t0)
            sample.command = value
            sample.command_mode = "speed"
            return TickResult(sample)

        self._run_ticks(
            report,
            start_s=t_start,
            deadline_s=t_start + seconds,
            step=step,
            book_first=False,
        )
        zero = self._send_command("speed", 0.0)
        report.last_command = 0.0
        report.res_zero = zero.res_code
        self.emit("settle", feedback=zero)

    def _release_torque(self, report: MotionReport, t0: float, start_torque: float, seconds: float) -> None:
        """轴未转时只把力矩指令缓释放到 0."""
        t_start = self.clock.now()

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            value = float(start_torque) * (1.0 - smoothstep(ctx.elapsed / seconds))
            send("torque", value)
            sample = self._sample(self.clock.now() - t0)
            sample.command = value
            sample.command_mode = "torque"
            return TickResult(sample)

        self._run_ticks(
            report,
            start_s=t_start,
            deadline_s=t_start + seconds,
            step=step,
            book_first=False,
        )
        zero = self._send_command("torque", 0.0)
        report.last_command = 0.0
        report.res_zero = zero.res_code
        self.emit("settle", feedback=zero)

    def _settle(self, report: MotionReport, t0: float) -> None:
        """速度模式缓降到 0 后, 等输出轴真正停住再交回 finally 发 0x92.

        速度环跟随斜坡有滞后, 斜坡归零时轴可能还有几 RPM; 立刻断使能等于在残余
        转速下撤掉力矩, 正是要规避的抽搐. 最多等 SETTLE_MAX_S, 读不到转速不等.
        """
        t_start = self.clock.now()
        settle_until = t_start + SETTLE_MAX_S

        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            send("speed", 0.0)
            sample = self._sample(self.clock.now() - t0)
            sample.command = 0.0
            sample.command_mode = "speed"
            done = sample.rpm is None or abs(sample.rpm) <= SETTLE_RPM
            return TickResult(sample, done=done)

        self._run_ticks(
            report,
            start_s=t_start,
            deadline_s=settle_until,
            step=step,
            book_first=False,
            start_delay_s=self.period_s,
            include_deadline_tick=True,
            relative_schedule=True,
        )

    def _ease_down(self, report: MotionReport, plan: MotionPlan, t0: float) -> None:
        """中断时在 0x92 之前从当前转速缓停; 尽力而为, 不覆盖原错误."""
        try:
            self._stop_from_current(report, plan, t0)
        except KeyboardInterrupt:
            self.emit("ease_down_aborted")
        except DevkitError as exc:
            report.error = f"{report.error} / 缓停止中断: {type(exc).__name__}: {exc}"
            self.emit("error", message=report.error)

    def _monitor(self, report: MotionReport, t0: float, duration_s: float) -> None:
        def step(ctx: TickContext, send: SendCommand) -> TickResult:
            return TickResult(self._sample(ctx.now - t0))

        self._run_ticks(
            report,
            start_s=t0,
            deadline_s=t0 + duration_s,
            step=step,
            book_first=False,
            include_deadline_tick=True,
        )

    def _record(self, report: MotionReport, sample: Sample) -> None:
        report.samples.append(sample)
        if sample.rpm is not None:
            report.peak_rpm = max(report.peak_rpm, abs(sample.rpm))
            report.rpm_before_stop = sample.rpm
        if sample.angle_rad is not None:
            report.angle_end = sample.angle_rad
        if sample.temp_c is not None:
            report.temp_max = sample.temp_c if report.temp_max is None else max(report.temp_max, sample.temp_c)
        if sample.iq_a is not None:
            report.iq_peak = max(report.iq_peak, abs(sample.iq_a))
        self.emit("sample", sample=sample)

    def _safe_stop(self, report: MotionReport) -> None:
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
        report.fault_after = self._fault_value()
        self.emit("stop", stop_res=list(report.stop_res), fault_after=report.fault_after)