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
import time
import unittest

from devkit import frames
from devkit.client import GimClient
from devkit.errors import ConfigError, ResponseError
from devkit.motion import (
    MIN_MOVE_S,
    MotionRunner,
    decel_seconds,
    ramp_in_setpoint,
    ramp_seconds,
    smoothstep,
)

from tests.fake_drive import FakeTransport, MockGimDrive


def make_runner(drive: MockGimDrive | None = None, **runner_kwargs) -> tuple[MockGimDrive, MotionRunner, GimClient]:
    drive = drive or MockGimDrive()
    client = GimClient(FakeTransport(drive), drive.drive_id, timeout_s=0.02, retries=0)
    kwargs = {"hz": 100.0}
    kwargs.update(runner_kwargs)
    return drive, MotionRunner(client, **kwargs), client


class SpinTest(unittest.TestCase):
    def test_spin_runs_and_stops(self) -> None:
        drive, runner, client = make_runner()
        report = runner.run(runner.plan_spin(20, 0.5))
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
        self.assertFalse(drive.enabled)
        self.assertAlmostEqual(report.feedback.pos_rad, report.angle_start, places=2)
        client.close()

    def test_negative_speed_travels_backwards(self) -> None:
        _, runner, _ = make_runner()
        report = runner.run(runner.plan_spin(-20, 0.5))
        self.assertTrue(report.ok, report.error)
        self.assertLess(report.travel_deg, 0)

    def test_non_finite_or_empty_plan_is_rejected(self) -> None:
        _, runner, _ = make_runner()
        for args in ((float("inf"), 1.0), (20, 0.0), (20, -1.0)):
            with self.subTest(args=args):
                with self.assertRaises(ConfigError):
                    runner.plan_spin(*args)

    def test_large_speed_is_allowed(self) -> None:
        """限值已移除: 400 RPM 只做编码, 不再在规划阶段拒绝."""
        _, runner, _ = make_runner()
        self.assertEqual(runner.plan_spin(400, 1.0).value, 400)


class EnableSequenceTest(unittest.TestCase):
    def test_stale_command_is_neutralized_before_enable(self) -> None:
        """实机行为: 上一轮残留的 60 RPM 目标必须在启动帧之前被速度 0 覆盖."""
        drive, runner, client = make_runner()
        client.speed(60, 500)
        self.assertEqual(drive._pending[1], 60)
        report = runner.run(runner.plan_spin(20, 0.3))
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.res_neutral, 0)
        self.assertLessEqual(report.peak_rpm, 20.5)
        self.assertEqual(drive.control_log[1:4], [0x94, 0x91, 0x94])  # 覆盖 -> 启动 -> 保持

        sent = [bytes(f.data) for f in client._transport.sent]
        start_index = [f[0] for f in sent].index(frames.CMD_START)
        self.assertEqual(sent[start_index - 1][1:5], struct.pack("<f", 0.0))
        client.close()

    def test_neutralize_rejected_never_enables(self) -> None:
        class _NeutralizeRejectedDrive(MockGimDrive):
            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if data[0] == 0x94 and not self.enabled:
                    return bytes([0x94, 0x01, 0, 0, 0, 0, 0, 0])
                return super().handle(data)

        drive, runner, _ = make_runner(_NeutralizeRejectedDrive())
        with self.assertRaises(ResponseError):
            runner.run(runner.plan_spin(20, 0.3))
        self.assertNotIn(frames.CMD_START, drive.control_log)
        self.assertFalse(drive.enabled)

    def test_back_to_back_runs_survive_restart_lockout(self) -> None:
        """实机在停止后 0.3~0.4 s 内拒绝启动: 第二次运行必须重试到成功."""
        drive, runner, client = make_runner()
        self.assertTrue(runner.run(runner.plan_spin(20, 0.2)).ok)
        events: list[str] = []
        runner.on_event = lambda kind, payload: events.append(kind)
        second = runner.run(runner.plan_spin(20, 0.2))
        self.assertTrue(second.ok, second.error)
        self.assertEqual(second.res_start, 0)
        self.assertIn("enable_retry", events)
        self.assertFalse(drive.enabled)
        client.close()

    def test_start_retries_are_bounded(self) -> None:
        drive, runner, client = make_runner()
        runner.start_retries = 2
        runner.restart_delay_s = 0.02
        original = drive.handle

        def always_reject_start(frame: bytes) -> bytes | None:
            if bytes(frame)[0] == frames.CMD_START:
                return bytes([frames.CMD_START, 0x01, 0, 0, 0, 0, 0, 0])
            return original(frame)

        drive.handle = always_reject_start
        report = runner.run(runner.plan_spin(20, 0.2))
        self.assertEqual(report.res_start, 1)
        self.assertFalse(report.ok)
        self.assertTrue(report.executed)
        sent = [bytes(f.data) for f in client._transport.sent]
        self.assertEqual(sum(1 for f in sent if f[0] == frames.CMD_START), 3)  # 1 次 + 2 次重试
        last_start = max(i for i, f in enumerate(sent) if f[0] == frames.CMD_START)
        tail = [f[0] for f in sent[last_start + 1:]]
        self.assertEqual(tail[0], frames.CMD_STOP)
        self.assertNotIn(0x94, tail)
        self.assertEqual(tail[-1], 0xB2)  # 复检异常
        self.assertFalse(drive.enabled)
        client.close()


class RampTest(unittest.TestCase):
    """速度/力矩模式的缓启动/缓停止: 自由放置的电机不能在起停时被阶跃."""

    def _commands(self, report) -> list[float]:
        return [s.command for s in report.samples if s.command is not None]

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
        self.assertEqual(ramp_in_setpoint(60, 0.5, 1.0, 0), (60, "cruise"))
        # 缓启动: 速度模式按目标转速缩放, 下限 ramp_s
        self.assertAlmostEqual(ramp_seconds(120, 0.5, 120), 1.0, places=6)
        self.assertAlmostEqual(ramp_seconds(240, 0.5, 120), 2.0, places=6)
        self.assertAlmostEqual(ramp_seconds(30, 0.5, 120), 0.5, places=6)
        self.assertAlmostEqual(ramp_seconds(120, 0.5, 0), 0.5, places=6)
        self.assertEqual(ramp_seconds(120, 0, 120), 0.0)
        # 缓停: 转速越高越久, 下限 ramp_s
        self.assertEqual(decel_seconds(30, 0.5, 120), 0.5)
        self.assertAlmostEqual(decel_seconds(300, 0.5, 120), 2.5, places=6)
        self.assertAlmostEqual(decel_seconds(-300, 0.5, 120), 2.5, places=6)
        self.assertEqual(decel_seconds(300, 0.5, 0), 0.5)

    def _last_control_before_stop(self, client) -> bytes:
        sent = [bytes(f.data) for f in client._transport.sent]
        stop_index = [f[0] for f in sent].index(frames.CMD_STOP)
        return next(
            f for f in reversed(sent[:stop_index]) if f[0] in (frames.CMD_SPEED, frames.CMD_TORQUE)
        )

    def test_speed_ramp_goes_up_holds_and_comes_back_to_zero(self) -> None:
        drive, runner, client = make_runner()
        report = runner.run(runner.plan_spin(60, 1.0, ramp_s=0.2))
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.ramp_s, 0.2)
        self.assertAlmostEqual(report.ramp_target_s or 0.0, 0.5, places=6)  # 60 RPM / 120 RPM/s
        self.assertAlmostEqual(report.ramp_applied_s or 0.0, 0.5, places=6)
        self.assertEqual(report.accel_rpm_s, 120)
        self.assertAlmostEqual(report.decel_s or 0.0, 0.5, places=6)  # 60 RPM / 120
        self.assertGreater(report.total_s, 1.4)  # 运行 1 s + 缓停 0.5 s

        cmds = self._commands(report)
        self.assertGreater(len(cmds), 10)
        self.assertLess(abs(cmds[0]), 0.5)            # 第一拍从 0 起步
        self.assertAlmostEqual(max(cmds), 60.0, delta=0.1)
        self.assertAlmostEqual(cmds[-1], 0.0, places=6)

        peak = cmds.index(max(cmds))
        for i in range(peak):
            self.assertLessEqual(cmds[i], cmds[i + 1] + 1e-6)
        for i in range(peak, len(cmds) - 1):
            self.assertGreaterEqual(cmds[i] + 1e-6, cmds[i + 1])

        last = self._last_control_before_stop(client)
        self.assertEqual(struct.unpack("<f", last[1:5])[0], 0.0)
        self.assertIsNotNone(report.rpm_before_stop)
        self.assertLessEqual(abs(report.rpm_before_stop), 1.0)  # 停住后才发 0x92
        self.assertFalse(drive.enabled)
        client.close()

    def test_acceleration_scales_with_target_speed(self) -> None:
        _, runner, client = make_runner()
        report = runner.run(runner.plan_spin(120, 2.0, ramp_s=0.2))
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.accel_rpm_s, 120)
        self.assertAlmostEqual(report.ramp_target_s or 0.0, 1.0, places=6)  # 120 RPM / 120 RPM/s
        self.assertAlmostEqual(report.ramp_applied_s or 0.0, 1.0, places=6)
        reach = next(s.t for s in report.samples if (s.command or 0.0) >= 119.5)
        self.assertGreaterEqual(reach, 0.85)
        self.assertLessEqual(reach, 1.15)
        client.close()

    def test_torque_mode_brakes_via_speed_loop(self) -> None:
        drive, runner, client = make_runner()
        report = runner.run(runner.plan_torque(0.3, 0.2, ramp_s=0.05))
        self.assertTrue(report.ok, report.error)

        torque_cmds = [
            s.command for s in report.samples
            if s.command is not None and s.command_mode == "torque"
        ]
        self.assertAlmostEqual(max(torque_cmds), 0.3, delta=1e-4)
        self.assertGreater(report.decel_from_rpm or 0.0, 5.0)
        self.assertGreater(report.decel_s or 0.0, report.ramp_s or 0.0)
        self.assertTrue(any(s.command_mode == "speed" for s in report.samples))
        self.assertLessEqual(abs(report.rpm_before_stop or 0.0), 1.0)
        self.assertEqual(struct.unpack("<f", self._last_control_before_stop(client)[1:5])[0], 0.0)
        self.assertFalse(drive.enabled)
        client.close()

    def test_torque_mode_releases_torque_when_shaft_is_still(self) -> None:
        _, runner, client = make_runner()
        report = runner.run(runner.plan_torque(0.001, 0.2, ramp_s=0.1))
        self.assertTrue(report.ok, report.error)
        self.assertLess(report.decel_from_rpm or 0.0, 5.0)
        self.assertAlmostEqual(report.decel_s or 0.0, 0.1, places=6)
        # 轴没转: 不切速度环, 只用 0x93 缓释放力矩
        self.assertEqual(report.samples[-1].command_mode, "torque")
        self.assertFalse(any(s.command_mode == "speed" for s in report.samples))
        client.close()

    def test_higher_speed_takes_longer_to_stop(self) -> None:
        _, slow_runner, slow_client = make_runner()
        slow = slow_runner.run(slow_runner.plan_spin(30, 0.3, ramp_s=0.1))
        self.assertTrue(slow.ok, slow.error)
        self.assertAlmostEqual(slow.decel_s or 0.0, 0.25, places=6)  # 30 RPM / 120 RPM/s

        _, fast_runner, fast_client = make_runner()
        fast = fast_runner.run(fast_runner.plan_spin(120, 1.5, ramp_s=0.1))
        self.assertTrue(fast.ok, fast.error)
        self.assertAlmostEqual(fast.decel_s or 0.0, 1.0, delta=0.2)  # 120 RPM / 120 RPM/s
        self.assertGreater(fast.decel_s or 0.0, slow.decel_s or 0.0)
        self.assertGreater(fast.total_s, slow.total_s)
        slow_client.close()
        fast_client.close()

    def test_ramp_is_clamped_by_duration(self) -> None:
        _, runner, client = make_runner()
        report = runner.run(runner.plan_spin(30, 0.2, ramp_s=1.0))
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(report.ramp_applied_s or 0.0, 0.2, places=6)
        client.close()

    def test_zero_ramp_keeps_step(self) -> None:
        _, runner, client = make_runner()
        report = runner.run(runner.plan_spin(20, 0.3, ramp_s=0))
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.ramp_s, 0.0)
        self.assertEqual(report.ramp_applied_s, 0.0)
        self.assertAlmostEqual(self._commands(report)[0], 20.0, places=6)  # 首拍就是目标
        self.assertAlmostEqual(report.decel_s or 0.0, 20 / 120, places=6)
        client.close()

    def test_setpoint_duration_is_one_control_period(self) -> None:
        """每拍目标只写一个控制周期的 Duration, 不能写整段剩余时长.

        电驱把 Duration 当作到达该目标的插值时间: 写整段剩余时长时, 目标被摊到整段
        运行时长上缓慢逼近 (spin --rpm 400 --seconds 40 到最后几秒才接近 400 RPM).
        """
        drive, runner, client = make_runner()  # hz = 100 -> 10 ms
        report = runner.run(runner.plan_spin(60, 1.0, ramp_s=0.2))
        self.assertTrue(report.ok, report.error)

        sent = [bytes(f.data) for f in client._transport.sent]
        durations = [
            f[5] | (f[6] << 8) | (f[7] << 16)
            for f in sent
            if f[0] in (frames.CMD_SPEED, frames.CMD_TORQUE)
            and struct.unpack("<f", f[1:5])[0] != 0.0
        ]
        self.assertTrue(durations)
        self.assertLessEqual(max(durations), 10)
        self.assertGreaterEqual(min(durations), 1)
        client.close()

    def test_negative_ramp_is_rejected(self) -> None:
        _, runner, _ = make_runner()
        with self.assertRaises(ConfigError):
            runner.plan_spin(20, 1.0, ramp_s=-0.1)
        with self.assertRaises(ConfigError):
            runner.plan_torque(0.1, 1.0, ramp_s=float("nan"))
        with self.assertRaises(ConfigError):
            runner.plan_spin(20, 1.0, accel_rpm_s=-1)
        with self.assertRaises(ConfigError):
            runner.plan_spin(20, 1.0, decel_rpm_s=-1)

    def test_keyboard_interrupt_mid_ramp_eases_down_before_stop(self) -> None:
        drive, runner, client = make_runner()
        fired = False

        def interrupt(kind: str, payload: dict) -> None:
            nonlocal fired
            if kind == "sample" and not fired and (payload["sample"].command or 0.0) > 5.0:
                fired = True
                raise KeyboardInterrupt

        runner.on_event = interrupt
        report = runner.run(runner.plan_spin(40, 1.0, ramp_s=0.2))
        self.assertIn("中断", report.error)
        self.assertEqual(report.res_zero, 0)
        self.assertIsNotNone(report.decel_s)
        last = self._last_control_before_stop(client)
        self.assertEqual(struct.unpack("<f", last[1:5])[0], 0.0)
        self.assertEqual(report.stop_res, [0])
        self.assertFalse(drive.enabled)
        client.close()


class AlwaysStopTest(unittest.TestCase):
    def test_keyboard_interrupt_still_stops(self) -> None:
        drive, runner, _ = make_runner()

        def interrupt(kind: str, payload: dict) -> None:
            if kind == "sample":
                raise KeyboardInterrupt

        runner.on_event = interrupt
        report = runner.run(runner.plan_spin(20, 0.3))
        self.assertTrue(report.executed)
        self.assertEqual(report.stop_res, [0])
        self.assertIn("中断", report.error)
        self.assertFalse(drive.enabled)

    def test_res_rejected_on_hold_still_stops(self) -> None:
        class _ResRejectedDrive(MockGimDrive):
            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if data[0] == 0x94 and self.enabled:
                    return bytes([0x94, 0x01, 0, 0, 0, 0, 0, 0])
                return super().handle(data)

        drive, runner, _ = make_runner(_ResRejectedDrive())
        report = runner.run(runner.plan_spin(20, 0.3))
        self.assertTrue(report.executed)
        self.assertFalse(report.ok)
        self.assertIn("ResponseError", report.error)
        self.assertEqual(report.stop_res, [0])
        self.assertEqual(drive.control_log[-1], frames.CMD_STOP)
        self.assertFalse(drive.enabled)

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

        drive, runner, _ = make_runner(DeafStopDrive())
        report = runner.run(runner.plan_spin(20, 0.2))
        self.assertEqual(report.stop_res, [-1, 0])
        self.assertEqual(drive.stop_seen, 2)


class MoveTest(unittest.TestCase):
    def test_absolute_move(self) -> None:
        drive, runner, _ = make_runner()
        start = drive.angle_rad
        report = runner.run(runner.plan_move(start + 0.2, seconds=0.5))
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(drive.angle_rad, start + 0.2, places=3)
        self.assertAlmostEqual(report.travel_rad, 0.2, places=3)

    def test_jog_is_relative(self) -> None:
        drive, runner, _ = make_runner()
        start = drive.angle_rad
        report = runner.run(runner.plan_move(-0.2, relative=True, cruise_rpm=60))
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(drive.angle_rad, start - 0.2, places=3)
        self.assertGreaterEqual(report.duration_s, MIN_MOVE_S)

    def test_default_cruise_is_slow(self) -> None:
        drive, runner, _ = make_runner()
        report = runner.run(runner.plan_move(drive.angle_rad + 0.3))
        self.assertTrue(report.ok, report.error)
        self.assertLessEqual(report.peak_rpm, 31)


class TorqueTest(unittest.TestCase):
    def test_small_torque_pulse(self) -> None:
        drive, runner, _ = make_runner()
        report = runner.run(runner.plan_torque(0.02, 0.2))
        self.assertTrue(report.ok, report.error)
        self.assertGreater(report.travel_deg, 0)
        self.assertFalse(drive.enabled)

    def test_torque_plan_keeps_requested_value(self) -> None:
        _, runner, _ = make_runner()
        self.assertEqual(runner.plan_torque(1.5, 0.2).value, 1.5)


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
