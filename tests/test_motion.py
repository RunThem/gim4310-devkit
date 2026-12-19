"""运动执行器(motion.MotionRunner)的自检.

全部离线: 用 `tests/fake_drive.py` 的假电驱, 不打开适配器, 不发送真实帧.
重点覆盖:
1. 启动前速度 0 覆盖残留指令, 启动后一定补发停止帧;
2. 停止后 0.3~0.4 s 内拒绝启动时按间隔重试;
3. 停止帧丢失时重发, 用户中断与指令失败时仍然停止;
4. 速度/位置/力矩三种模式的行程与反馈.
"""

from __future__ import annotations

import struct
import unittest
from dataclasses import dataclass

from devkit import frames
from devkit.client import GimClient
from devkit.errors import ConfigError, ProtocolError, ResponseError
from devkit.motion import (
    DEFAULT_FLOAT_DECAY_RPM_S,
    DEFAULT_HOLD_LIMIT_IQ_A,
    FLOAT_DECAY_GRACE_SAMPLES,
    FLOAT_RELEASE_ERROR_RPM,
    FLOAT_START_RPM,
    MIN_MOVE_S,
    CommandMode,
    CommandSent,
    Decel,
    Enable,
    EnableRetry,
    FloatController,
    FloatMode,
    FloatModeStarted,
    FloatStateChanged,
    HoldMode,
    HoldModeStarted,
    MotionRunner,
    MoveMode,
    MoveReport,
    Neutralize,
    PlanStarted,
    SampleTaken,
    Settled,
    SpinMode,
    Stopped,
    TorqueMode,
    decel_seconds,
    hold_target,
    ramp_in_setpoint,
    ramp_seconds,
    smoothstep,
)

from tests.fake_drive import FakeTransport, MockGimDrive, VirtualClock


@dataclass
class Rig:
    """运动测试夹具: 共享同一个虚拟时钟的假电驱, 传输层, 客户端与执行器."""

    drive: MockGimDrive
    transport: FakeTransport
    client: GimClient
    runner: MotionRunner
    clock: VirtualClock


def make_runner(drive: MockGimDrive | None = None, **runner_kwargs) -> Rig:
    clock = VirtualClock()
    if drive is None:
        drive = MockGimDrive(clock=clock)
    transport = FakeTransport(drive, clock)
    client = GimClient(transport, drive.drive_id, timeout_s=0.02, retries=0, clock=clock)
    kwargs = {"hz": 100.0}
    kwargs.update(runner_kwargs)
    runner = MotionRunner(client, **kwargs)
    return Rig(drive, transport, client, runner, clock)


class SpinTest(unittest.TestCase):
    def test_spin_runs_and_stops(self) -> None:
        rig = make_runner()
        report = rig.runner.run(SpinMode.plan(20, 0.5))
        self.assertTrue(report.executed)
        self.assertTrue(report.ok, (report.error, report.stop_res))
        self.assertEqual(report.res_start, 0)
        self.assertEqual(report.res_hold, 0)
        self.assertEqual(report.res_command, 0)
        self.assertEqual(report.stop_res, [0])
        self.assertEqual(report.fault_after, 0)
        self.assertGreater(report.peak_rpm, 15)
        self.assertLessEqual(report.peak_rpm, 20.5)
        self.assertIsNotNone(report.travel_deg)
        self.assertGreater(report.travel_deg, 0)
        self.assertFalse(rig.drive.enabled)
        self.assertAlmostEqual(report.feedback.pos_rad, report.angle_start, places=2)
        rig.client.close()

    def test_negative_speed_travels_backwards(self) -> None:
        rig = make_runner()
        report = rig.runner.run(SpinMode.plan(-20, 0.5))
        self.assertTrue(report.ok, report.error)
        self.assertLess(report.travel_deg, 0)

    def test_non_finite_or_empty_plan_is_rejected(self) -> None:
        rig = make_runner()
        for args in ((float("inf"), 1.0), (20, 0.0), (20, -1.0)):
            with self.subTest(args=args):
                with self.assertRaises(ConfigError):
                    SpinMode.plan(*args)

    def test_large_speed_is_allowed(self) -> None:
        """限值已移除: 400 RPM 只做编码, 不再在规划阶段拒绝."""
        rig = make_runner()
        self.assertEqual(SpinMode.plan(400, 1.0).rpm, 400)


class EnableSequenceTest(unittest.TestCase):
    def test_stale_command_is_neutralized_before_enable(self) -> None:
        """实机行为: 上一轮残留的 60 RPM 目标必须在启动帧之前被速度 0 覆盖."""
        rig = make_runner()
        rig.client.speed(60, 500)
        self.assertEqual(rig.drive._pending[1], 60)
        report = rig.runner.run(SpinMode.plan(20, 0.3))
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.res_neutral, 0)
        self.assertLessEqual(report.peak_rpm, 20.5)
        self.assertEqual(rig.drive.control_log[1:4], [0x94, 0x91, 0x94])  # 覆盖 -> 启动 -> 保持

        sent = [bytes(f.data) for f in rig.transport.sent]
        start_index = [f[0] for f in sent].index(frames.CMD_START)
        control_before_start = [
            frame
            for frame in sent[:start_index]
            if frame[0] in (frames.CMD_SPEED, frames.CMD_TORQUE)
        ]
        self.assertEqual(control_before_start[-1][1:5], struct.pack("<f", 0.0))
        first_config = [
            i for i, frame in enumerate(sent) if frame[0] == frames.CMD_READ_CONFIG
        ]
        first_control = [
            i
            for i, frame in enumerate(sent)
            if frame[0] in (frames.CMD_SPEED, frames.CMD_TORQUE)
        ]
        self.assertLess(first_control[0], first_config[0])
        rig.client.close()

    def test_nonzero_fault_refuses_to_move(self) -> None:
        rig = make_runner()
        rig.drive.fault_no = 0x04
        with self.assertRaises(ResponseError) as ctx:
            rig.runner.run(SpinMode.plan(20, 0.2))
        self.assertEqual(ctx.exception.code, 0x04)
        self.assertEqual(
            [bytes(frame.data)[0] for frame in rig.transport.sent],
            [frames.CMD_FAULT],
        )
        self.assertFalse(rig.drive.enabled)
        rig.client.close()

    def test_fault_read_failure_refuses_to_move(self) -> None:
        class _NoFaultReplyDrive(MockGimDrive):
            def handle(self, frame: bytes) -> bytes | None:
                if bytes(frame)[0] == frames.CMD_FAULT:
                    return None
                return super().handle(frame)

        rig = make_runner(_NoFaultReplyDrive())
        with self.assertRaises(ProtocolError):
            rig.runner.run(SpinMode.plan(20, 0.2))
        self.assertEqual(
            [bytes(frame.data)[0] for frame in rig.transport.sent],
            [frames.CMD_FAULT],
        )
        self.assertFalse(rig.drive.enabled)
        rig.client.close()

    def test_neutralize_rejected_never_enables(self) -> None:
        class _NeutralizeRejectedDrive(MockGimDrive):
            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if data[0] == 0x94 and not self.enabled:
                    return bytes([0x94, 0x01, 0, 0, 0, 0, 0, 0])
                return super().handle(data)

        rig = make_runner(_NeutralizeRejectedDrive())
        with self.assertRaises(ResponseError):
            rig.runner.run(SpinMode.plan(20, 0.3))
        self.assertNotIn(frames.CMD_START, rig.drive.control_log)
        self.assertFalse(rig.drive.enabled)

    def test_back_to_back_runs_survive_restart_lockout(self) -> None:
        """实机在停止后 0.3~0.4 s 内拒绝启动: 第二次运行必须重试到成功."""
        rig = make_runner()
        self.assertTrue(rig.runner.run(SpinMode.plan(20, 0.2)).ok)
        events = []
        rig.runner.on_event = events.append
        second = rig.runner.run(SpinMode.plan(20, 0.2))
        self.assertTrue(second.ok, second.error)
        self.assertEqual(second.res_start, 0)
        self.assertTrue(any(isinstance(event, EnableRetry) for event in events))
        self.assertFalse(rig.drive.enabled)
        rig.client.close()

    def test_start_retries_are_bounded(self) -> None:
        rig = make_runner()
        rig.runner.start_retries = 2
        rig.runner.restart_delay_s = 0.02
        original = rig.drive.handle

        def always_reject_start(frame: bytes) -> bytes | None:
            if bytes(frame)[0] == frames.CMD_START:
                return bytes([frames.CMD_START, 0x01, 0, 0, 0, 0, 0, 0])
            return original(frame)

        rig.drive.handle = always_reject_start
        report = rig.runner.run(SpinMode.plan(20, 0.2))
        self.assertEqual(report.res_start, 1)
        self.assertFalse(report.ok)
        self.assertTrue(report.executed)
        sent = [bytes(f.data) for f in rig.transport.sent]
        self.assertEqual(sum(1 for f in sent if f[0] == frames.CMD_START), 3)  # 1 次 + 2 次重试
        last_start = max(i for i, f in enumerate(sent) if f[0] == frames.CMD_START)
        tail = [f[0] for f in sent[last_start + 1:]]
        self.assertEqual(tail[0], frames.CMD_STOP)
        self.assertNotIn(0x94, tail)
        self.assertEqual(tail[-1], 0xB2)  # 复检异常
        self.assertFalse(rig.drive.enabled)
        rig.client.close()


class TypedEventTest(unittest.TestCase):
    """运动层通过类型化事件向外汇报, 不依赖字符串 kind/payload."""

    def test_spin_emits_typed_events_and_converts_feedback_torque(self):
        rig = make_runner()
        events = []
        rig.runner.on_event = events.append
        report = rig.runner.run(SpinMode.plan(20, 0.2))
        self.assertTrue(report.ok, report.error)
        sent_commands = [bytes(frame.data)[0] for frame in rig.transport.sent]
        self.assertEqual(sent_commands[0], frames.CMD_FAULT)
        self.assertIsInstance(events[0], PlanStarted)
        self.assertTrue(
            any(
                isinstance(event, Neutralize)
                and event.mode is CommandMode.SPEED
                for event in events
            )
        )
        self.assertTrue(any(isinstance(event, Enable) and event.res == 0 for event in events))
        commands = [event for event in events if isinstance(event, CommandSent)]
        self.assertTrue(commands)
        self.assertEqual(commands[0].feedback.command, frames.CMD_SPEED)
        self.assertIsNotNone(commands[0].feedback.torque_nm)
        self.assertTrue(any(isinstance(event, SampleTaken) for event in events))
        self.assertTrue(
            any(isinstance(event, Decel) and event.mode == "speed" for event in events)
        )
        self.assertTrue(any(isinstance(event, Settled) for event in events))
        stopped = [event for event in events if isinstance(event, Stopped)]
        self.assertTrue(stopped)
        self.assertEqual(stopped[-1].stop_res, (0,))

    def test_legacy_two_arg_event_callback_still_works(self):
        rig = make_runner()
        legacy_events = []
        rig.runner.on_event = lambda kind, payload: legacy_events.append(
            (kind, payload)
        )
        report = rig.runner.run(SpinMode.plan(20, 0.2))
        self.assertTrue(report.ok, report.error)
        kinds = [kind for kind, _ in legacy_events]
        self.assertIn("neutralize", kinds)
        self.assertIn("enable", kinds)
        self.assertIn("command", kinds)
        self.assertIn("sample", kinds)
        self.assertIn("stop", kinds)
        neutralize = next(payload for kind, payload in legacy_events if kind == "neutralize")
        self.assertEqual(neutralize["res"], 0)
        self.assertEqual(neutralize["mode"], "speed")
        stopped = next(payload for kind, payload in legacy_events if kind == "stop")
        self.assertEqual(stopped["stop_res"], [0])

    def test_hold_and_float_emit_mode_events(self):
        hold_events = []
        hold_rig = make_runner()
        hold_rig.runner.on_event = hold_events.append
        self.assertTrue(
            hold_rig.runner.run(
                HoldMode.plan(seconds=0.06, ramp_s=0.05, decel_rpm_s=480)
            ).ok
        )
        self.assertTrue(any(isinstance(event, HoldModeStarted) for event in hold_events))

        float_events = []
        float_rig = make_runner()
        float_rig.runner.on_event = float_events.append
        self.assertTrue(
            float_rig.runner.run(
                FloatMode.plan(seconds=0.06, ramp_s=0.05, decel_rpm_s=480)
            ).ok
        )
        self.assertTrue(any(isinstance(event, FloatModeStarted) for event in float_events))
        self.assertTrue(
            any(
                isinstance(event, Neutralize)
                and event.mode is CommandMode.TORQUE
                for event in float_events
            )
        )


class RampTest(unittest.TestCase):
    """速度/力矩模式的缓启动/缓停止: 自由放置的电机不能在起停时被阶跃."""

    def _rpm_commands(self, report) -> list[float]:
        return [s.command_rpm for s in report.samples if s.command_rpm is not None]

    def test_ramp_in_shape_and_decel_formula(self) -> None:
        self.assertEqual(smoothstep(0.0), 0.0)
        self.assertEqual(smoothstep(1.0), 1.0)
        self.assertAlmostEqual(smoothstep(0.5), 0.5, places=9)
        self.assertAlmostEqual(ramp_in_setpoint(60, 0.0, 1.0, 0.2)[0], 0.0, places=6)
        self.assertAlmostEqual(ramp_in_setpoint(60, 0.1, 1.0, 0.2)[0], 30.0, places=6)
        self.assertAlmostEqual(ramp_in_setpoint(60, 0.5, 1.0, 0.2)[0], 60.0, places=6)
        self.assertAlmostEqual(ramp_in_setpoint(-60, 0.1, 1.0, 0.2)[0], -30.0, places=6)
        # 运行时长不足斜坡时, 缓启动按时长截断
        self.assertAlmostEqual(ramp_in_setpoint(60, 0.1, 0.2, 5)[0], 30.0, places=6)
        with self.assertRaises(ConfigError):
            ramp_in_setpoint(60, 0.5, 1.0, 0)
        # 缓启动: 速度模式按目标转速缩放, 下限 ramp_s
        self.assertAlmostEqual(ramp_seconds(120, 0.5, 120), 1.0, places=6)
        self.assertAlmostEqual(ramp_seconds(240, 0.5, 120), 2.0, places=6)
        self.assertAlmostEqual(ramp_seconds(30, 0.5, 120), 0.5, places=6)
        self.assertAlmostEqual(ramp_seconds(120, 0.5, 0), 0.5, places=6)
        with self.assertRaises(ConfigError):
            ramp_seconds(120, 0, 120)
        # 缓停: 转速越高越久, 下限 ramp_s
        self.assertEqual(decel_seconds(30, 0.5, 120), 0.5)
        self.assertAlmostEqual(decel_seconds(300, 0.5, 120), 2.5, places=6)
        self.assertAlmostEqual(decel_seconds(-300, 0.5, 120), 2.5, places=6)
        self.assertEqual(decel_seconds(300, 0.5, 0), 0.5)
        with self.assertRaises(ConfigError):
            decel_seconds(30, 0, 120)

    def _last_control_before_stop(self, transport) -> bytes:
        sent = [bytes(f.data) for f in transport.sent]
        stop_index = [f[0] for f in sent].index(frames.CMD_STOP)
        return next(
            f for f in reversed(sent[:stop_index]) if f[0] in (frames.CMD_SPEED, frames.CMD_TORQUE)
        )

    def test_speed_ramp_goes_up_holds_and_comes_back_to_zero(self) -> None:
        rig = make_runner()
        report = rig.runner.run(SpinMode.plan(60, 1.0, ramp_s=0.2))
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.ramp_s, 0.2)
        self.assertAlmostEqual(report.ramp_target_s or 0.0, 0.5, places=6)  # 60 RPM / 120 RPM/s
        self.assertAlmostEqual(report.ramp_applied_s or 0.0, 0.5, places=6)
        self.assertEqual(report.accel_rpm_s, 120)
        self.assertAlmostEqual(report.decel_s or 0.0, 0.5, places=6)  # 60 RPM / 120
        self.assertGreater(report.total_s, 1.4)  # 运行 1 s + 缓停 0.5 s

        cmds = self._rpm_commands(report)
        self.assertGreater(len(cmds), 10)
        self.assertLess(abs(cmds[0]), 0.5)            # 第一拍从 0 起步
        self.assertAlmostEqual(max(cmds), 60.0, delta=0.1)
        self.assertAlmostEqual(cmds[-1], 0.0, places=6)

        peak = cmds.index(max(cmds))
        for i in range(peak):
            self.assertLessEqual(cmds[i], cmds[i + 1] + 1e-6)
        for i in range(peak, len(cmds) - 1):
            self.assertGreaterEqual(cmds[i] + 1e-6, cmds[i + 1])

        last = self._last_control_before_stop(rig.transport)
        self.assertEqual(struct.unpack("<f", last[1:5])[0], 0.0)
        self.assertIsNotNone(report.rpm_before_stop)
        self.assertLessEqual(abs(report.rpm_before_stop), 1.0)  # 停住后才发 0x92
        self.assertFalse(rig.drive.enabled)
        rig.client.close()

    def test_acceleration_scales_with_target_speed(self) -> None:
        rig = make_runner()
        report = rig.runner.run(SpinMode.plan(120, 2.0, ramp_s=0.2))
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.accel_rpm_s, 120)
        self.assertAlmostEqual(report.ramp_target_s or 0.0, 1.0, places=6)  # 120 RPM / 120 RPM/s
        self.assertAlmostEqual(report.ramp_applied_s or 0.0, 1.0, places=6)
        reach = next(s.t for s in report.samples if (s.command_rpm or 0.0) >= 119.5)
        self.assertGreaterEqual(reach, 0.85)
        self.assertLessEqual(reach, 1.15)
        rig.client.close()

    def test_torque_mode_brakes_via_speed_loop(self) -> None:
        rig = make_runner()
        report = rig.runner.run(TorqueMode.plan(0.3, 0.2, ramp_s=0.05))
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.target_nm, 0.3)

        torque_cmds = [
            s.command_nm for s in report.samples
            if s.command_nm is not None and s.command_mode is CommandMode.TORQUE
        ]
        self.assertAlmostEqual(max(torque_cmds), 0.3, delta=1e-4)
        self.assertGreater(report.decel_from_rpm or 0.0, 5.0)
        self.assertGreater(report.decel_s or 0.0, report.ramp_s or 0.0)
        self.assertTrue(any(s.command_mode is CommandMode.SPEED for s in report.samples))
        self.assertLessEqual(abs(report.rpm_before_stop or 0.0), 1.0)
        self.assertEqual(struct.unpack("<f", self._last_control_before_stop(rig.transport)[1:5])[0], 0.0)
        self.assertFalse(rig.drive.enabled)
        rig.client.close()

    def test_torque_mode_releases_torque_when_shaft_is_still(self) -> None:
        rig = make_runner()
        report = rig.runner.run(TorqueMode.plan(0.001, 0.2, ramp_s=0.1))
        self.assertTrue(report.ok, report.error)
        self.assertLess(report.decel_from_rpm or 0.0, 5.0)
        self.assertAlmostEqual(report.decel_s or 0.0, 0.1, places=6)
        # 轴没转: 不切速度环, 只用 0x93 缓释放力矩
        self.assertEqual(report.samples[-1].command_mode, CommandMode.TORQUE)
        self.assertFalse(any(s.command_mode is CommandMode.SPEED for s in report.samples))
        rig.client.close()

    def test_higher_speed_takes_longer_to_stop(self) -> None:
        slow_rig = make_runner()
        slow = slow_rig.runner.run(SpinMode.plan(30, 0.3, ramp_s=0.1))
        self.assertTrue(slow.ok, slow.error)
        self.assertAlmostEqual(slow.decel_s or 0.0, 0.25, places=6)  # 30 RPM / 120 RPM/s

        fast_rig = make_runner()
        fast = fast_rig.runner.run(SpinMode.plan(120, 1.5, ramp_s=0.1))
        self.assertTrue(fast.ok, fast.error)
        self.assertAlmostEqual(fast.decel_s or 0.0, 1.0, delta=0.2)  # 120 RPM / 120 RPM/s
        self.assertGreater(fast.decel_s or 0.0, slow.decel_s or 0.0)
        self.assertGreater(fast.total_s, slow.total_s)
        slow_rig.client.close()
        fast_rig.client.close()

    def test_ramp_is_clamped_by_duration(self) -> None:
        rig = make_runner()
        report = rig.runner.run(SpinMode.plan(30, 0.2, ramp_s=1.0))
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(report.ramp_applied_s or 0.0, 0.2, places=6)
        rig.client.close()

    def test_zero_ramp_is_rejected(self) -> None:
        with self.assertRaises(ConfigError):
            SpinMode.plan(20, 0.3, ramp_s=0)
        with self.assertRaises(ConfigError):
            TorqueMode.plan(0.1, 0.3, ramp_s=0)
        with self.assertRaises(ConfigError):
            HoldMode.plan(seconds=0.3, ramp_s=0)
        with self.assertRaises(ConfigError):
            FloatMode.plan(seconds=0.3, ramp_s=0)

    def test_setpoint_duration_is_one_control_period(self) -> None:
        """每拍目标只写一个控制周期的 Duration, 不能写整段剩余时长.

        电驱把 Duration 当作到达该目标的插值时间: 写整段剩余时长时, 目标被摊到整段
        运行时长上缓慢逼近 (spin --rpm 400 --sec 40 到最后几秒才接近 400 RPM).
        """
        rig = make_runner()  # hz = 100 -> 10 ms
        report = rig.runner.run(SpinMode.plan(60, 1.0, ramp_s=0.2))
        self.assertTrue(report.ok, report.error)

        sent = [bytes(f.data) for f in rig.transport.sent]
        durations = [
            f[5] | (f[6] << 8) | (f[7] << 16)
            for f in sent
            if f[0] in (frames.CMD_SPEED, frames.CMD_TORQUE)
            and struct.unpack("<f", f[1:5])[0] != 0.0
        ]
        self.assertTrue(durations)
        self.assertEqual(set(durations), {10})
        rig.client.close()

    def test_tail_tick_also_uses_full_control_period(self) -> None:
        rig = make_runner(hz=20.0)  # 50 ms 周期
        report = rig.runner.run(SpinMode.plan(20, 0.12, ramp_s=0.05))
        self.assertTrue(report.ok, report.error)
        sent = [bytes(f.data) for f in rig.transport.sent]
        run_durations = [
            f[5] | (f[6] << 8) | (f[7] << 16)
            for f in sent
            if f[0] == frames.CMD_SPEED
            and struct.unpack("<f", f[1:5])[0] not in (0.0,)
        ]
        self.assertTrue(run_durations)
        self.assertEqual(set(run_durations), {50})
        rig.client.close()

    def test_invalid_ramp_is_rejected(self) -> None:
        with self.assertRaises(ConfigError):
            SpinMode.plan(20, 1.0, ramp_s=-0.1)
        with self.assertRaises(ConfigError):
            TorqueMode.plan(0.1, 1.0, ramp_s=float("nan"))
        with self.assertRaises(ConfigError):
            SpinMode.plan(20, 1.0, accel_rpm_s=-1)
        with self.assertRaises(ConfigError):
            SpinMode.plan(20, 1.0, decel_rpm_s=-1)

    def test_keyboard_interrupt_mid_ramp_eases_down_before_stop(self) -> None:
        rig = make_runner()
        fired = False

        def interrupt(event) -> None:
            nonlocal fired
            if (
                isinstance(event, SampleTaken)
                and not fired
                and (event.sample.command_rpm or 0.0) > 5.0
            ):
                fired = True
                raise KeyboardInterrupt

        rig.runner.on_event = interrupt
        report = rig.runner.run(SpinMode.plan(40, 1.0, ramp_s=0.2))
        self.assertIn("中断", report.error)
        self.assertEqual(report.res_zero, 0)
        self.assertIsNotNone(report.decel_s)
        last = self._last_control_before_stop(rig.transport)
        self.assertEqual(struct.unpack("<f", last[1:5])[0], 0.0)
        self.assertEqual(report.stop_res, [0])
        self.assertFalse(rig.drive.enabled)
        rig.client.close()


class AlwaysStopTest(unittest.TestCase):
    def test_keyboard_interrupt_still_stops(self) -> None:
        rig = make_runner()

        def interrupt(event) -> None:
            if isinstance(event, SampleTaken):
                raise KeyboardInterrupt

        rig.runner.on_event = interrupt
        report = rig.runner.run(SpinMode.plan(20, 0.3))
        self.assertTrue(report.executed)
        self.assertEqual(report.stop_res, [0])
        self.assertIn("中断", report.error)
        self.assertFalse(rig.drive.enabled)

    def test_res_rejected_on_hold_still_stops(self) -> None:
        class _ResRejectedDrive(MockGimDrive):
            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if data[0] == 0x94 and self.enabled:
                    return bytes([0x94, 0x01, 0, 0, 0, 0, 0, 0])
                return super().handle(data)

        rig = make_runner(_ResRejectedDrive())
        report = rig.runner.run(SpinMode.plan(20, 0.3))
        self.assertTrue(report.executed)
        self.assertFalse(report.ok)
        self.assertIn("ResponseError", report.error)
        self.assertEqual(report.stop_res, [0])
        self.assertEqual(rig.drive.control_log[-1], frames.CMD_STOP)
        self.assertFalse(rig.drive.enabled)

    def test_stop_is_sent_twice_when_first_has_no_reply(self) -> None:
        class DeafStopDrive(MockGimDrive):
            stop_seen = 0

            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if data[0] == frames.CMD_STOP:
                    self.stop_seen += 1
                    if self.stop_seen == 1:
                        return None  # 第一帧停止丢失
                return super().handle(data)

        rig = make_runner(DeafStopDrive())
        report = rig.runner.run(SpinMode.plan(20, 0.2))
        self.assertEqual(report.stop_res, [-1, 0])
        self.assertEqual(rig.drive.stop_seen, 2)


class MoveTest(unittest.TestCase):
    def test_absolute_move(self) -> None:
        rig = make_runner()
        start = rig.drive.angle_rad
        report = rig.runner.run(MoveMode.plan(start + 0.2, seconds=0.5))
        self.assertIsInstance(report, MoveReport)
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(rig.drive.angle_rad, start + 0.2, places=3)
        self.assertAlmostEqual(report.travel_rad, 0.2, places=3)
        self.assertAlmostEqual(report.target_rad or 0.0, start + 0.2, places=5)

    def test_jog_is_relative(self) -> None:
        rig = make_runner()
        start = rig.drive.angle_rad
        report = rig.runner.run(MoveMode.plan(-0.2, relative=True, cruise_rpm=60))
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(rig.drive.angle_rad, start - 0.2, places=3)
        self.assertGreaterEqual(report.duration_s, MIN_MOVE_S)

    def test_default_cruise_is_slow(self) -> None:
        rig = make_runner()
        report = rig.runner.run(MoveMode.plan(rig.drive.angle_rad + 0.3))
        self.assertTrue(report.ok, report.error)
        self.assertLessEqual(report.peak_rpm, 31)


class TorqueTest(unittest.TestCase):
    def test_small_torque_pulse(self) -> None:
        rig = make_runner()
        report = rig.runner.run(TorqueMode.plan(0.02, 0.2))
        self.assertTrue(report.ok, report.error)
        self.assertGreater(report.travel_deg, 0)
        self.assertFalse(rig.drive.enabled)

    def test_torque_plan_keeps_requested_value(self) -> None:
        rig = make_runner()
        self.assertEqual(TorqueMode.plan(1.5, 0.2).torque_nm, 1.5)


class _HighIqDrive(MockGimDrive):
    """恒定上报高 Iq, 模拟施加的力超过极限."""

    iq_a: float = 2.0

    def handle(self, frame: bytes) -> bytes | None:
        data = bytes(frame)
        if data[0] == frames.CMD_INDICATOR and data[1] == 0x09:
            self._advance(self.clock.now())
            return bytes([frames.CMD_INDICATOR, 0x09, 0x00, 0x00]) + struct.pack("<f", self.iq_a)
        return super().handle(data)


class HoldTest(unittest.TestCase):
    """静止保持模式: 0x94 目标速度 0, 外力未超限时保持停止, 超限才让出."""

    def test_hold_target_helper(self) -> None:
        # 未超限: 目标恒为 0
        self.assertEqual(hold_target(0.0), 0.0)
        self.assertEqual(hold_target(60.0, limit_iq_a=1.0, iq_a=0.4), 0.0)
        self.assertEqual(hold_target(-60.0, limit_iq_a=1.0, iq_a=-0.9), 0.0)
        # 达到或超过极限: 目标取实测转速, 允许轴被拨动
        self.assertAlmostEqual(
            hold_target(60.0, limit_iq_a=1.0, iq_a=1.0), 60.0, places=6
        )
        self.assertAlmostEqual(
            hold_target(-60.0, limit_iq_a=1.0, iq_a=-2.0), -60.0, places=6
        )
        self.assertAlmostEqual(
            hold_target(60.0, limit_iq_a=1.0, iq_a=2.0, max_rpm=10.0), 10.0, places=6
        )
        self.assertAlmostEqual(
            hold_target(-60.0, limit_iq_a=1.0, iq_a=2.0, max_rpm=10.0), -10.0, places=6
        )
        # 不设软件上限时不超限判定: 始终目标 0
        self.assertEqual(hold_target(60.0, limit_iq_a=0.0, iq_a=5.0), 0.0)
        self.assertEqual(hold_target(60.0, limit_iq_a=None, iq_a=5.0), 0.0)
        # 非法读数按未超限处理
        self.assertEqual(hold_target(float("nan"), limit_iq_a=1.0, iq_a=5.0), 0.0)
        self.assertEqual(hold_target(60.0, limit_iq_a=1.0, iq_a=float("nan")), 0.0)

    def test_plan_hold_defaults_and_validation(self) -> None:
        rig = make_runner()
        plan = HoldMode.plan()
        self.assertEqual(plan.kind, "hold")
        self.assertEqual(plan.limit_iq_a, DEFAULT_HOLD_LIMIT_IQ_A)
        self.assertEqual(plan.limit_iq_a, 0.0)
        self.assertIsNone(plan.duration_ms)
        self.assertIsNone(plan.max_rpm)
        self.assertIsNone(HoldMode.plan(limit_iq_a=None).limit_iq_a)
        with self.assertRaises(ConfigError):
            HoldMode.plan(limit_iq_a=-0.1)
        with self.assertRaises(ConfigError):
            HoldMode.plan(limit_iq_a=float("nan"))
        with self.assertRaises(ConfigError):
            HoldMode.plan(seconds=0)
        with self.assertRaises(ConfigError):
            HoldMode.plan(max_rpm=0)
        with self.assertRaises(ConfigError):
            HoldMode.plan(ramp_s=-0.1)
        with self.assertRaises(ConfigError):
            HoldMode.plan(ramp_s=0)

    def test_hold_brakes_and_keeps_stopped_below_limit(self) -> None:
        rig = make_runner()
        injected = False

        def inject(event) -> None:
            nonlocal injected
            if (
                isinstance(event, SampleTaken)
                and not injected
                and event.sample.t >= 0.02
            ):
                injected = True
                rig.drive.omega_rad_s = 60.0 * (2.0 * 3.141592653589793 / 60.0)  # 手拨到 60 RPM

        rig.runner.on_event = inject
        report = rig.runner.run(
            HoldMode.plan(
                seconds=0.4, ramp_s=0.05, decel_rpm_s=480, max_rpm=200,
                limit_iq_a=1.0,
            )
        )
        self.assertTrue(injected)
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.limit_iq_a, 1.0)
        self.assertFalse(rig.drive.enabled)
        self.assertEqual(report.stop_res, [0])

        samples = [
            s for s in report.samples
            if s.rpm is not None and s.command_rpm is not None
        ]
        self.assertTrue(all(s.command_mode is CommandMode.SPEED for s in samples))
        # 未超限: 始终给 0 目标, 轴被速度环刹停
        self.assertTrue(all(s.command_rpm == 0.0 for s in samples))
        peak = max(s.rpm for s in samples)
        self.assertGreater(peak, 40.0)
        self.assertLess(samples[-1].rpm, 1.0)
        rig.client.close()

    def test_hold_yields_when_force_exceeds_limit(self) -> None:
        rig = make_runner(_HighIqDrive())
        injected = False

        def inject(event) -> None:
            nonlocal injected
            if isinstance(event, SampleTaken) and not injected:
                injected = True
                rig.drive.omega_rad_s = 60.0 * (2.0 * 3.141592653589793 / 60.0)

        rig.runner.on_event = inject
        report = rig.runner.run(
            HoldMode.plan(
                seconds=0.2, ramp_s=0.05, decel_rpm_s=480, max_rpm=200,
                limit_iq_a=1.0,
            )
        )
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.limit_iq_a, 1.0)
        hold_samples = [
            s for s in report.samples
            if s.t < report.duration_s - 1e-6
            and s.rpm is not None and s.command_rpm is not None
        ]
        self.assertTrue(hold_samples)
        self.assertTrue(all(abs(s.command_rpm - s.rpm) < 1e-6 for s in hold_samples))
        self.assertGreater(max(s.command_rpm for s in hold_samples), 40.0)
        self.assertGreater(hold_samples[-1].rpm, 40.0)
        rig.client.close()

    def test_hold_clamps_commands_to_limit(self) -> None:
        rig = make_runner(_HighIqDrive())
        injected = False

        def inject(event) -> None:
            nonlocal injected
            if isinstance(event, SampleTaken) and not injected:
                injected = True
                rig.drive.omega_rad_s = 60.0 * (2.0 * 3.141592653589793 / 60.0)

        rig.runner.on_event = inject
        report = rig.runner.run(
            HoldMode.plan(
                seconds=0.15, ramp_s=0.05, decel_rpm_s=480, max_rpm=10,
            )
        )
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.max_rpm, 10)
        sent = [bytes(f.data) for f in rig.transport.sent]
        speed_cmds = [
            struct.unpack("<f", f[1:5])[0]
            for f in sent
            if f[0] == frames.CMD_SPEED and struct.unpack("<f", f[1:5])[0] != 0.0
        ]
        self.assertTrue(speed_cmds)
        self.assertLessEqual(max(abs(v) for v in speed_cmds), 10.0 + 1e-6)
        self.assertAlmostEqual(max(abs(v) for v in speed_cmds), 10.0, places=4)
        rig.client.close()

    def test_hold_derives_limit_from_config(self) -> None:
        rig = make_runner(_HighIqDrive())
        rig.drive.configs[(0x00, 0x02)] = 100
        rig.drive.configs[(0x00, 0x11)] = 10  # 输出上限 = 10 RPM
        rig.drive.omega_rad_s = 50.0 * (2.0 * 3.141592653589793 / 60.0)
        report = rig.runner.run(
            HoldMode.plan(seconds=0.12, ramp_s=0.05, decel_rpm_s=480)
        )
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(report.max_rpm or 0.0, 10.0, places=6)
        sent = [bytes(f.data) for f in rig.transport.sent]
        speed_cmds = [
            struct.unpack("<f", f[1:5])[0]
            for f in sent
            if f[0] == frames.CMD_SPEED
        ]
        self.assertLessEqual(max(abs(v) for v in speed_cmds), 10.0 + 1e-6)
        rig.client.close()

    def test_hold_derives_limit_without_torque_constant(self) -> None:
        class _MissingKtDrive(_HighIqDrive):
            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if (
                    data[0] == frames.CMD_READ_CONFIG
                    and data[1] == 0x01
                    and data[2] == 0x03
                ):
                    return bytes([0x84, 0x01, 0x03, 0x05, 0, 0, 0, 0])
                return super().handle(data)

        rig = make_runner(_MissingKtDrive())
        rig.drive.configs[(0x00, 0x02)] = 100
        rig.drive.configs[(0x00, 0x11)] = 10  # 输出上限 = 10 RPM
        report = rig.runner.run(
            HoldMode.plan(seconds=0.12, ramp_s=0.05, decel_rpm_s=480)
        )
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(report.max_rpm or 0.0, 10.0, places=6)
        rig.client.close()

    def test_hold_keyboard_interrupt_exits_cleanly(self) -> None:
        rig = make_runner()
        fired = False

        def interrupt(event) -> None:
            nonlocal fired
            if isinstance(event, SampleTaken) and not fired:
                fired = True
                raise KeyboardInterrupt

        rig.runner.on_event = interrupt
        report = rig.runner.run(HoldMode.plan(seconds=None, ramp_s=0.05, decel_rpm_s=480))
        self.assertTrue(fired)
        self.assertEqual(report.error, "")
        self.assertTrue(report.ok, (report.error, report.stop_res))
        self.assertFalse(rig.drive.enabled)
        rig.client.close()


class FloatTest(unittest.TestCase):
    """零重力漂浮模式: 全程 0x93 力矩, 待机力矩 0, 松手后力矩缓降."""

    @staticmethod
    def _drive_to_decay(ctrl: FloatController, sign: float = 1.0):
        for _ in range(3):
            ctrl.step(0.0, 0.01, 20.0)
        for rpm in (5.0, 20.0, 40.0, 45.0, 38.0, 34.0, 30.0):
            ctrl.step(sign * rpm, 0.01, 20.0)
        return ctrl.step(sign * 25.0, 0.01, 20.0)

    def test_plan_float_defaults_and_validation(self) -> None:
        rig = make_runner()
        plan = FloatMode.plan()
        self.assertEqual(plan.kind, "float")
        self.assertEqual(plan.decay_rpm_s, DEFAULT_FLOAT_DECAY_RPM_S)
        self.assertIsNone(plan.duration_ms)
        self.assertIsNone(plan.max_rpm)
        with self.assertRaises(ConfigError):
            FloatMode.plan(decay_rpm_s=0)
        with self.assertRaises(ConfigError):
            FloatMode.plan(decay_rpm_s=-1)
        with self.assertRaises(ConfigError):
            FloatMode.plan(decay_rpm_s=float("nan"))
        with self.assertRaises(ConfigError):
            FloatMode.plan(seconds=0)
        with self.assertRaises(ConfigError):
            FloatMode.plan(max_rpm=0)
        with self.assertRaises(ConfigError):
            FloatMode.plan(ramp_s=-0.1)
        with self.assertRaises(ConfigError):
            FloatMode.plan(ramp_s=0)

    def test_float_controller_filters_single_glitch(self) -> None:
        ctrl = FloatController()
        for _ in range(3):
            self.assertEqual(ctrl.step(0.0, 0.01, 20.0), 0.0)
        # 静止时 0xB4/0x14 的单点尖峰 (实测约 +-1.4 RPM) 不应触发拨动状态
        for rpm in (1.4, 0.0, 0.0, -1.4, 0.0, 0.0):
            self.assertEqual(ctrl.step(rpm, 0.01, 20.0), 0.0)
            self.assertEqual(ctrl.state, "idle")

    def test_float_controller_state_machine(self) -> None:
        ctrl = FloatController()
        cmd_nm = self._drive_to_decay(ctrl)
        self.assertEqual(ctrl.state, "decay")
        # 进入缓降后一拍: ref=27.6, 滤波=30 => 0.068 + 0.005*(27.6-30) = 0.056
        self.assertAlmostEqual(cmd_nm, 0.056, places=6)

        # 正常跟随参考: 力矩稳定在正的小值, 全程仍是 0x93 力矩模式
        for _ in range(20):
            cmd_nm = ctrl.step(ctrl.ref_rpm, 0.01, 20.0)
        self.assertEqual(ctrl.state, "decay")
        self.assertGreater(cmd_nm, 0.03)
        self.assertLess(cmd_nm, 0.09)

        # 手重新介入: 建立期后速度偏离参考超过阈值连续 2 拍 => free
        for _ in range(FLOAT_DECAY_GRACE_SAMPLES):
            ctrl.step(ctrl.ref_rpm, 0.01, 20.0)
        self.assertEqual(ctrl.state, "decay")
        target_bad = ctrl.ref_rpm + 12.0
        ctrl.step(target_bad, 0.01, 20.0)
        ctrl.step(target_bad, 0.01, 20.0)
        self.assertEqual(ctrl.state, "free")

        # 手还在拖着减速时保持 free, 力矩斜率释放到 0
        cur = ctrl.filtered_rpm
        for delta in (2.0, 4.0, 6.0, 8.0):
            ctrl.step(cur - delta, 0.01, 20.0)
            self.assertEqual(ctrl.state, "free")
        self.assertAlmostEqual(ctrl.torque_cmd_nm, 0.0, places=6)

        # 速度稳定几拍后重新进入 driven (仍无力矩), 松手后再进入缓降
        stable = cur - 8.0
        for _ in range(5):
            ctrl.step(stable, 0.01, 20.0)
        self.assertEqual(ctrl.state, "driven")
        self.assertAlmostEqual(ctrl.torque_cmd_nm, 0.0, places=6)
        for rpm in (stable - 4.0, stable - 8.0, stable - 12.0, stable - 16.0):
            ctrl.step(rpm, 0.01, 20.0)
        self.assertEqual(ctrl.state, "decay")

    def test_float_controller_negative_direction(self) -> None:
        ctrl = FloatController()
        cmd_nm = self._drive_to_decay(ctrl, sign=-1.0)
        self.assertEqual(ctrl.state, "decay")
        self.assertAlmostEqual(cmd_nm, -0.056, places=6)
        # 方向为负时缓降力矩也为负
        cmd_nm = ctrl.step(ctrl.ref_rpm, 0.01, 20.0)
        self.assertLess(cmd_nm, 0.0)

    def test_float_controller_torque_slew_and_limit(self) -> None:
        ctrl = FloatController()
        self._drive_to_decay(ctrl)
        self.assertEqual(ctrl.state, "decay")
        # 给一个很大的负速度误差, 目标力矩会被钳到上限, 但每拍变化不超过斜率
        prev_nm = ctrl.torque_cmd_nm
        for _ in range(6):
            cmd_nm = ctrl.step(5.0, 0.01, 20.0)
            self.assertLessEqual(abs(cmd_nm - prev_nm), 0.04 + 1e-9)
            self.assertLessEqual(abs(cmd_nm), 0.15 + 1e-9)
            prev_nm = cmd_nm
        self.assertAlmostEqual(prev_nm, 0.15, places=6)

    def test_float_controller_decay_grace(self) -> None:
        ctrl = FloatController()
        self._drive_to_decay(ctrl)
        self.assertEqual(ctrl.state, "decay")
        # 刚进入缓降的建立期内, 速度偏差不应把状态踢出
        for _ in range(FLOAT_DECAY_GRACE_SAMPLES - 1):
            ctrl.step(ctrl.ref_rpm - 6.0, 0.01, 20.0)
            self.assertEqual(ctrl.state, "decay")
        # 建立期过后同样的偏差连续 2 拍会判定手介入
        for _ in range(4):
            ctrl.step(ctrl.ref_rpm - 6.0, 0.01, 20.0)
        self.assertEqual(ctrl.state, "free")

    def test_float_standby_and_active_decay(self) -> None:
        rig = make_runner()
        phase = 0
        states: list[str] = []

        def scripted(event) -> None:
            nonlocal phase
            if isinstance(event, FloatStateChanged):
                states.append(event.state)
                if event.state == "decay":
                    phase = 3
                return
            if not isinstance(event, SampleTaken):
                return
            t = event.sample.t
            if phase == 0 and t >= 0.05:
                phase = 1
                rig.drive.omega_rad_s = 60.0 * (2.0 * 3.141592653589793 / 60.0)  # 手拨到 60 RPM
            elif phase == 1 and t >= 0.15:
                phase = 2
            elif phase == 2:
                # 模拟松手后的减速器摩擦: 每拍下降 2 RPM
                rig.drive.omega_rad_s = max(0.0, rig.drive.rpm - 2.0) * (
                    2.0 * 3.141592653589793 / 60.0
                )

        rig.runner.on_event = scripted
        report = rig.runner.run(
            FloatMode.plan(
                decay_rpm_s=20, seconds=0.4, ramp_s=0.05, decel_rpm_s=480, max_rpm=200
            )
        )
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.kind, "float")
        self.assertFalse(rig.drive.enabled)
        self.assertEqual(report.stop_res, [0])
        self.assertIn("driven", states)
        self.assertIn("decay", states)
        # 先按规则速度 0 覆盖残留, 再切力矩 0, 再启动, 保持力矩 0
        self.assertEqual(rig.drive.control_log[:4], [
            frames.CMD_SPEED, frames.CMD_TORQUE, frames.CMD_START, frames.CMD_TORQUE
        ])
        run_samples = [
            s for s in report.samples
            if s.t < report.duration_s - 1e-6 and s.command_nm is not None
        ]
        self.assertTrue(run_samples)
        self.assertTrue(all(s.command_mode is CommandMode.TORQUE for s in run_samples))
        self.assertTrue(any((s.command_nm or 0.0) != 0.0 for s in run_samples))
        rig.client.close()

    def test_float_keyboard_interrupt_exits_cleanly(self) -> None:
        rig = make_runner()
        fired = False

        def interrupt(event) -> None:
            nonlocal fired
            if isinstance(event, SampleTaken) and not fired:
                fired = True
                raise KeyboardInterrupt

        rig.runner.on_event = interrupt
        report = rig.runner.run(FloatMode.plan(seconds=None, ramp_s=0.05, decel_rpm_s=480))
        self.assertTrue(fired)
        self.assertEqual(report.error, "")
        self.assertTrue(report.ok, (report.error, report.stop_res))
        self.assertFalse(rig.drive.enabled)
        rig.client.close()


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
