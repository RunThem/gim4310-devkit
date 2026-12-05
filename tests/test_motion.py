"""运动执行器(motion.MotionRunner)的自检.

全部离线: 用 `SimulatedTransport` 冒充电驱, 不打开适配器, 不发送真实帧.
重点覆盖四件事:
1. 前置检查不通过时**根本不使能**(异常态 / 过温 / 轴已在转动 / 超限);
2. 只要尝试过使能, 无论正常结束, 跳闸, RES 失败还是 Ctrl-C, 都一定补发停止帧;
3. 超速跳闸与电驱异常跳闸;
4. 位置模式的步长与隐含转速受上限约束.
"""

from __future__ import annotations

import os
import struct
import unittest

os.environ.setdefault("GIM_DEVKIT_NO_HARDWARE", "1")  # 必须先于 devkit 导入

from devkit import frames  # noqa: E402
from devkit.client import GimClient
from devkit.errors import ConfigError, FaultActiveError, ResponseError
from devkit.motion import MIN_MOVE_S, MotionRunner
from devkit.models import IND_BOARD_TEMP
from devkit.safety import Risk, sanitize_limits
from devkit.simulator import MockGimDrive, SimulatedTransport


def make_runner(drive: MockGimDrive | None = None, **runner_kwargs) -> tuple[MockGimDrive, MotionRunner, GimClient]:
    drive = drive or MockGimDrive(drive_id=0x201, host_id=0x202)
    # 模拟电驱的 0x13 必须与应答仲裁 ID 一致, 客户端才能按读回值过滤应答
    drive.configs[(0x00, 0x13)] = drive.reply_id
    client = GimClient(
        SimulatedTransport(drive), 0x201, permission=Risk.MOTION, dry_run=False, timeout_s=0.05
    )
    client.connect()
    kwargs = {"countdown_s": 0.0, "hz": 100.0, "grace_s": 0.1, "settle_s": 0.1}
    kwargs.update(runner_kwargs)
    return drive, MotionRunner(client, **kwargs), client


class _DoubleClickDrive(MockGimDrive):
    """固件把速度目标放大一倍: 用来触发超速跳闸."""

    def _command(self, mode: str, value: float, duration_s: float) -> None:
        super()._command(mode, value * 2.0 if mode == "speed" else value, duration_s)


class _ResRejectedDrive(MockGimDrive):
    """使能后的速度保持段(速度 0)被固件拒绝: 用来验证失败后仍会补发停止."""

    def handle(self, frame: bytes) -> bytes | None:
        data = bytes(frame)
        if data[0] == 0x94 and self.enabled:
            self._advance(__import__("time").monotonic())
            return bytes([0x94, 0x01, 0, 0, 0, 0, 0, 0])
        return super().handle(data)


class _NeutralizeRejectedDrive(MockGimDrive):
    """启动前的速度 0 覆盖帧被拒绝: 此时还没使能, 应当根本不启动."""

    def handle(self, frame: bytes) -> bytes | None:
        data = bytes(frame)
        if data[0] == 0x94 and not self.enabled:
            return bytes([0x94, 0x01, 0, 0, 0, 0, 0, 0])
        return super().handle(data)


class SpinTest(unittest.TestCase):
    def test_spin_runs_and_stops(self) -> None:
        drive, runner, _ = make_runner()
        report = runner.run(runner.plan_spin(20, 0.5))
        self.assertTrue(report.executed)
        self.assertTrue(report.ok, (report.trips, report.error, report.stop_res))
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
        # 反馈帧里的位置与指标 0x13 同一坐标系, 解包应一致
        self.assertAlmostEqual(report.feedback.pos_rad, report.angle_start, places=2)

    def test_negative_speed_travels_backwards(self) -> None:
        drive, runner, _ = make_runner()
        report = runner.run(runner.plan_spin(-20, 0.5))
        self.assertTrue(report.ok)
        self.assertLess(report.travel_deg, 0)

    def test_limit_violations_are_rejected_before_enabling(self) -> None:
        drive, runner, _ = make_runner()
        for plan_args in ((400, 1.0), (20, 60.0), (float("inf"), 1.0)):
            with self.subTest(plan_args=plan_args):
                with self.assertRaises(ConfigError):
                    runner.plan_spin(*plan_args)
        self.assertEqual(drive.control_log, [])

    def test_custom_limits_apply(self) -> None:
        _, runner, _ = make_runner()
        runner.limits = sanitize_limits(max_rpm=10)
        with self.assertRaises(ConfigError):
            runner.plan_spin(11, 1.0)
        self.assertEqual(runner.plan_spin(10, 1.0).value, 10)

    def test_duration_is_bounded_by_limits_even_with_runner_override(self) -> None:
        _, runner, client = make_runner()
        runner.limits = sanitize_limits(max_duration_s=500)  # 被夹到 120
        self.assertEqual(runner.limits.max_duration_s, 120.0)
        with self.assertRaises(ConfigError):
            runner.plan_spin(20, 121)
        client.close()


class SafetyGateBeforeEnableTest(unittest.TestCase):
    def test_fault_state_refuses_to_enable(self) -> None:
        drive, runner, _ = make_runner(MockGimDrive(drive_id=0x201, host_id=0x202, fault_no=0x02))
        with self.assertRaises(FaultActiveError):
            runner.run(runner.plan_spin(20, 0.3))
        self.assertNotIn(frames.CMD_START, drive.control_log)

    def test_moving_shaft_refuses_to_enable(self) -> None:
        drive, runner, _ = make_runner()
        drive.omega_rad_s = 2.0
        with self.assertRaises(ConfigError):
            runner.run(runner.plan_spin(20, 0.3))
        self.assertNotIn(frames.CMD_START, drive.control_log)
        self.assertFalse(drive.enabled)

    def test_hot_motor_refuses_to_enable(self) -> None:
        drive, runner, _ = make_runner()
        drive.temp_c = 61.0
        drive.indicators[IND_BOARD_TEMP] = 61.0
        with self.assertRaises(ConfigError):
            runner.run(runner.plan_spin(20, 0.3))
        self.assertNotIn(frames.CMD_START, drive.control_log)


class TripTest(unittest.TestCase):
    def test_overspeed_trips_and_stops(self) -> None:
        drive, runner, _ = make_runner(_DoubleClickDrive(drive_id=0x201, host_id=0x202))
        report = runner.run(runner.plan_spin(100, 2.0))
        self.assertTrue(report.executed)
        self.assertFalse(report.ok)
        self.assertEqual(len(report.trips), 1)
        self.assertIn("超速跳闸", report.trips[0])
        self.assertLess(report.peak_rpm, 190)  # 2 s 的指令在 150 RPM 附近就被切断
        self.assertEqual(report.stop_res, [0])
        self.assertFalse(drive.enabled)

    def test_drive_fault_trips(self) -> None:
        drive, runner, _ = make_runner()
        drive.trip_rpm = 10  # 模拟固件在 10 RPM 报软件异常
        report = runner.run(runner.plan_spin(60, 1.0))
        self.assertFalse(report.ok)
        self.assertTrue(any("异常" in trip for trip in report.trips))
        self.assertFalse(drive.enabled)


class _LyingStopDrive(MockGimDrive):
    """第一次停止帧回 RES=0 却没真停: 用来验证停止后会核对轴是否静止."""

    stops = 0

    def handle(self, frame: bytes) -> bytes | None:
        data = bytes(frame)
        if data[0] == 0x92:
            self.stops += 1
            if self.stops == 1:
                self.control_log.append(0x92)
                return bytes([0x92, 0x00, 0, 0, 0, 0, 0, 0])
        return super().handle(data)


class AlwaysStopTest(unittest.TestCase):
    def test_axis_still_moving_after_stop_is_detected_and_stopped_again(self) -> None:
        drive, runner, client = make_runner(_LyingStopDrive(drive_id=0x201, host_id=0x202))
        runner.settle_s = 0.15
        report = runner.run(runner.plan_spin(30, 0.3))
        self.assertFalse(report.ok)
        self.assertTrue(any("仍在转动" in trip for trip in report.trips), report.trips)
        self.assertGreaterEqual(len(report.stop_res), 2)
        self.assertFalse(drive.enabled)
        self.assertEqual(drive.rpm, 0.0)
        client.close()

    def test_neutralize_rejected_never_enables(self) -> None:
        drive, runner, _ = make_runner(_NeutralizeRejectedDrive(drive_id=0x201, host_id=0x202))
        with self.assertRaises(ResponseError):
            runner.run(runner.plan_spin(20, 0.3))
        self.assertNotIn(frames.CMD_START, drive.control_log)
        self.assertFalse(drive.enabled)

    def test_stale_command_is_neutralized_before_enable(self) -> None:
        """实机行为: 电驱保存最后一条控制指令并在使能瞬间执行. 上一轮残留的 60 RPM
        目标必须在启动帧之前被速度 0 覆盖, 否则启动瞬间就会被执行."""
        drive, runner, client = make_runner()
        client.speed(60, 500)  # 未使能: RES=0, 被保存
        self.assertEqual(drive._pending[1], 60)
        report = runner.run(runner.plan_spin(20, 0.3))
        self.assertTrue(report.ok, (report.trips, report.error))
        self.assertEqual(report.res_neutral, 0)
        self.assertLessEqual(report.peak_rpm, 20.5)
        log = drive.control_log
        self.assertEqual(log[1:4], [0x94, 0x91, 0x94])  # 覆盖 -> 启动 -> 保持
        sent = [bytes(f.data) for f in client._transport._inner.sent]
        start_index = [f[0] for f in sent].index(frames.CMD_START)
        self.assertEqual(sent[start_index - 1][1:5], struct.pack("<f", 0.0))  # 启动帧之前是速度 0
        client.close()

    def test_back_to_back_runs_survive_restart_lockout(self) -> None:
        """实机在停止后 0.3~0.4 s 内拒绝启动(RES=1): 紧接着的第二次运行必须重试到成功."""
        drive, runner, client = make_runner()
        self.assertTrue(runner.run(runner.plan_spin(20, 0.2)).ok)
        events: list[str] = []
        runner.on_event = lambda kind, payload: events.append(kind)
        second = runner.run(runner.plan_spin(20, 0.2))  # countdown 0, 紧接上一次的停止帧
        self.assertTrue(second.ok, (second.trips, second.error, second.res_start))
        self.assertEqual(second.res_start, 0)
        self.assertIn("enable_retry", events)
        self.assertFalse(drive.enabled)
        client.close()

    def test_start_retries_are_bounded(self) -> None:
        drive, runner, client = make_runner()
        runner.start_retries = 2
        runner.restart_delay_s = 0.05
        original = drive.handle

        def always_reject_start(frame: bytes) -> bytes | None:
            if bytes(frame)[0] == frames.CMD_START:
                return bytes([frames.CMD_START, 0x01, 0, 0, 0, 0, 0, 0])
            return original(frame)

        drive.handle = always_reject_start
        report = runner.run(runner.plan_spin(20, 0.2))
        self.assertEqual(report.res_start, 1)
        self.assertFalse(report.ok)
        sent = [bytes(f.data) for f in client._transport._inner.sent]
        self.assertEqual(sum(1 for f in sent if f[0] == frames.CMD_START), 3)  # 1 次 + 2 次重试
        last_start = max(i for i, f in enumerate(sent) if f[0] == frames.CMD_START)
        tail = [f[0] for f in sent[last_start + 1:]]
        self.assertEqual(tail[0], frames.CMD_STOP)  # 未使能时不发主指令, 直接补发停止
        self.assertNotIn(0x94, tail)
        self.assertEqual(tail[-1], 0xB2)  # 复检异常
        self.assertFalse(drive.enabled)
        client.close()

    def test_res_rejected_on_hold_still_stops(self) -> None:
        drive, runner, _ = make_runner(_ResRejectedDrive(drive_id=0x201, host_id=0x202))
        report = runner.run(runner.plan_spin(20, 0.3))
        self.assertTrue(report.executed)
        self.assertFalse(report.ok)
        self.assertIn("ResponseError", report.error)
        self.assertEqual(report.stop_res, [0])
        self.assertEqual(drive.control_log[-1], frames.CMD_STOP)
        self.assertFalse(drive.enabled)

    def test_keyboard_interrupt_still_stops(self) -> None:
        drive, runner, _ = make_runner()

        def interrupt(kind: str, payload: dict) -> None:
            if kind == "sample":
                raise KeyboardInterrupt

        runner.on_event = interrupt
        report = runner.run(runner.plan_spin(20, 0.3))
        self.assertTrue(report.executed)
        self.assertEqual(report.stop_res, [0])
        self.assertTrue(any("中断" in trip for trip in report.trips))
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

        drive = DeafStopDrive(drive_id=0x201, host_id=0x202)
        drive.configs[(0x00, 0x13)] = drive.reply_id
        client = GimClient(
            SimulatedTransport(drive), 0x201, permission=Risk.MOTION, dry_run=False, timeout_s=0.01, retries=0
        )
        client.connect()
        runner = MotionRunner(client, countdown_s=0.0, hz=100.0, grace_s=0.1)
        report = runner.run(runner.plan_spin(20, 0.2))
        self.assertEqual(report.stop_res, [-1, 0])  # 第一帧丢失记 -1, 第二帧被应答
        self.assertEqual(drive.stop_seen, 2)


class MoveTest(unittest.TestCase):
    def test_absolute_move(self) -> None:
        drive, runner, _ = make_runner()
        start = drive.angle_rad
        report = runner.run(runner.plan_move(start + 0.2, seconds=0.5))
        self.assertTrue(report.ok, (report.trips, report.error))
        self.assertAlmostEqual(drive.angle_rad, start + 0.2, places=3)
        self.assertAlmostEqual(report.travel_rad, 0.2, places=3)

    def test_jog_is_relative(self) -> None:
        drive, runner, _ = make_runner()
        start = drive.angle_rad
        report = runner.run(runner.plan_move(-0.2, relative=True, cruise_rpm=60))
        self.assertTrue(report.ok)
        self.assertAlmostEqual(drive.angle_rad, start - 0.2, places=3)
        self.assertGreaterEqual(report.duration_s, MIN_MOVE_S)

    def test_move_step_limit(self) -> None:
        _, runner, _ = make_runner()
        runner.limits = sanitize_limits(max_move_rad=0.25)
        with self.assertRaises(ConfigError):
            runner.run(runner.plan_move(0.65))  # 当前角 0.35, 步长 0.30 rad 超过 0.25
        # 步长 0.05 rad 在允许范围内, 应正常执行
        report = runner.run(runner.plan_move(0.40))
        self.assertTrue(report.ok)

    def test_implied_speed_limit(self) -> None:
        _, runner, _ = make_runner()
        with self.assertRaises(ConfigError):
            runner.run(runner.plan_move(12.85, seconds=0.3))  # 12.5 rad / 0.3 s = 398 RPM, 超过 300

    def test_default_cruise_is_slow(self) -> None:
        drive, runner, _ = make_runner()
        report = runner.run(runner.plan_move(drive.angle_rad + 0.3))
        self.assertTrue(report.ok)
        self.assertLessEqual(report.peak_rpm, 31)


class TorqueTest(unittest.TestCase):
    def test_small_torque_pulse(self) -> None:
        drive, runner, _ = make_runner()
        report = runner.run(runner.plan_torque(0.02, 0.2))
        self.assertTrue(report.ok, (report.trips, report.error))
        self.assertGreater(report.travel_deg, 0)
        self.assertFalse(drive.enabled)

    def test_torque_over_limit_rejected(self) -> None:
        _, runner, _ = make_runner()
        with self.assertRaises(ConfigError):
            runner.plan_torque(1.5, 0.2)

    def test_torque_overspeed_trips_at_fixed_threshold(self) -> None:
        drive, runner, _ = make_runner()
        runner.limits = sanitize_limits()
        report = runner.run(runner.plan_torque(0.5, 2.0))
        self.assertFalse(report.ok)
        self.assertTrue(any("超速" in trip for trip in report.trips))
        self.assertLess(report.peak_rpm, 120)
        self.assertFalse(drive.enabled)


class DryRunTest(unittest.TestCase):
    def test_dry_run_never_touches_bus(self) -> None:
        drive = MockGimDrive(drive_id=0x201, host_id=0x202)
        transport = SimulatedTransport(drive)
        client = GimClient(transport, 0x201, permission=Risk.MOTION, dry_run=True)
        runner = MotionRunner(client, countdown_s=0.0)
        plan = runner.plan_spin(30, 2.0)
        self.assertEqual(transport.sent, [])
        self.assertIn("94", plan.command_hex)
        labels = [label for label, _ in plan.frame_list()]
        self.assertEqual(labels[0], "前置-读异常")
        self.assertEqual(labels[-1], "停止 x2")


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
