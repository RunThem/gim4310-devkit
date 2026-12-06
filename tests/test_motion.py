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
from devkit.motion import MIN_MOVE_S, MotionRunner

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
