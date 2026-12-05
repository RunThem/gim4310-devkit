"""devkit 自检: 帧布局, 安全闸门, 模拟器闭环, CLI 冒烟.

全部离线运行, 不打开 CAN 适配器, 不发送任何真实帧.
"""

from __future__ import annotations

import io
import math
import struct
import unittest
from contextlib import redirect_stdout

from devkit import frames
from devkit.cli import main as cli_main
from devkit.client import GimClient
from devkit.errors import FaultActiveError, NoReplyError, ResponseError, SafetyViolation, TransportError
from devkit.models import ModelParams, config_position_to_rad, describe_fault
from devkit.safety import COMMAND_RISK, DISCOVERY_PROBES, Risk, assert_read_only
from devkit.simulator import MockGimDrive, SimulatedTransport
from devkit.transport import CanFrame, CanTransport, GuardedTransport, Transport


class RecordingTransport(Transport):
    """记录发送内容的假传输层, 不产生应答."""

    def __init__(self) -> None:
        self.sent: list[CanFrame] = []
        self.closed = False

    def send(self, arbitration_id: int, data: bytes) -> None:
        self.sent.append(CanFrame(int(arbitration_id), bytes(data)))

    def recv(self, timeout_s: float):
        return None

    def close(self) -> None:
        self.closed = True


class FrameLayoutTest(unittest.TestCase):
    def test_read_only_frames_match_agents_table(self):
        """AGENTS §2.1 的五条白名单帧必须逐字节一致."""
        cases = {
            frames.encode_get_version(): "B1 00 00 00 00 00 00 00",
            frames.encode_get_fault(): "B2 00 00 00 00 00 00 00",
            frames.encode_read_config(0x00, 0x11): "84 00 11 00 00 00 00 00",
            frames.encode_read_param(0x04): "A2 04 00 00 00 00 00 00",
            frames.encode_read_indicator(0x13): "B4 13 00 00 00 00 00 00",
        }
        for frame, expected in cases.items():
            self.assertEqual(frames.hexdump(frame), expected)

    def test_config_float_type_byte(self):
        self.assertEqual(frames.encode_read_config(0x01, 0x03)[1], 0x01)

    def test_torque_control_encoding_is_little_endian_float(self):
        frame = frames.encode_torque_control(0.1, 200)
        self.assertEqual(frame, b"\x93" + struct.pack("<f", 0.1) + b"\xc8\x00\x00")
        self.assertEqual(frames.hexdump(frame), "93 CD CC CC 3D C8 00 00")

    def test_duration_is_24_bit(self):
        frame = frames.encode_position_control(0.2, 0x010203)
        self.assertEqual(frame[5:8], b"\x03\x02\x01")

    def test_duration_out_of_range(self):
        with self.assertRaises(Exception):
            frames.encode_speed_control(50.0, 0x1000000)

    def test_response_alias_for_calibrate(self):
        self.assertEqual(frames.response_commands(frames.CMD_CALIBRATE), (0xB5, 0xB4))
        self.assertEqual(frames.response_commands(frames.CMD_INDICATOR), (0xB4,))

    def test_res_index_differs_per_command(self):
        config_reply = bytes.fromhex("84 00 11 01 00 00 00 00".replace(" ", ""))
        self.assertEqual(frames.res_code(config_reply), 0x01)
        indicator_reply = bytes.fromhex("B400000000000000")
        self.assertEqual(frames.res_code(indicator_reply), 0x00)


class SafetyGateTest(unittest.TestCase):
    def test_read_commands_pass_read_only_gate(self):
        for cmd, risk in COMMAND_RISK.items():
            if risk == Risk.READ:
                self.assertEqual(assert_read_only(bytes([cmd] + [0] * 7)), cmd)

    def test_every_non_read_command_is_rejected_by_read_only_gate(self):
        for cmd, risk in COMMAND_RISK.items():
            if risk != Risk.READ:
                with self.assertRaises(SafetyViolation):
                    assert_read_only(bytes([cmd] + [0] * 7))

    def test_guarded_transport_default_never_forwards_control(self):
        inner = RecordingTransport()
        guard = GuardedTransport(inner)
        with self.assertRaises(SafetyViolation):
            guard.send(0x01, frames.encode_start())
        with self.assertRaises(SafetyViolation):
            guard.send(0x01, frames.encode_torque_control(0.1, 200))
        self.assertEqual(inner.sent, [])
        self.assertEqual(len(guard.rejected), 2)

    def test_guarded_transport_permission_is_a_ceiling(self):
        inner = RecordingTransport()
        guard = GuardedTransport(inner, permission=Risk.MOTION)
        guard.send(0x01, frames.encode_get_version())
        guard.send(0x01, frames.encode_start())
        guard.send(0x01, frames.encode_speed_control(30, 500))
        with self.assertRaises(SafetyViolation):
            guard.send(0x01, frames.encode_write_param(0x04, 1))
        with self.assertRaises(SafetyViolation):
            guard.send(0x01, frames.encode_reset_config())
        self.assertEqual(len(inner.sent), 3)
        self.assertEqual(len(guard.rejected), 2)

    def test_discovery_probes_pass_read_only_gate(self):
        for probe in DISCOVERY_PROBES:
            self.assertEqual(assert_read_only(probe), probe[0])

    def test_wrong_frame_length_rejected(self):
        with self.assertRaises(SafetyViolation):
            assert_read_only(b"\xB1\x00\x00")

    def test_unknown_command_is_rejected_at_any_permission(self):
        guard = GuardedTransport(RecordingTransport(), permission=Risk.DESTRUCTIVE)
        with self.assertRaises(SafetyViolation):
            guard.send(0x01, bytes([0x00] + [0] * 7))

    def test_can_transport_is_a_dumb_pipe(self):
        """风险裁决只在 GuardedTransport; CanTransport 本身只校验帧长."""
        transport = CanTransport()

        class _FakeBus:
            def __init__(self):
                self.sent = []

            def send(self, msg):
                self.sent.append(msg)

        class _FakeMessage:
            def __init__(self, **kwargs):
                self.kwargs = kwargs

        class _FakeCan:
            Message = _FakeMessage

        transport._bus = _FakeBus()
        transport._can = _FakeCan
        with self.assertRaises(TransportError):
            transport.send(0x01, b"\x91\x00")
        transport.send(0x01, frames.encode_get_version())
        self.assertEqual(len(transport._bus.sent), 1)


class FeedbackDecodeTest(unittest.TestCase):
    def test_decode_known_frame(self):
        frame = bytes.fromhex("93 00 28 80 00 80 80 80".replace(" ", ""))
        model = ModelParams(gear_ratio=100.0, torque_constant_nm_per_a=0.006)
        feedback = frames.decode_feedback(frame, model)

        self.assertEqual(feedback.res_code, 0x00)
        self.assertEqual(feedback.temp_c, 0x28)
        self.assertEqual(feedback.pos_int, 0x8000)
        self.assertAlmostEqual(feedback.pos_rad, 0.00019, places=3)
        self.assertEqual(feedback.speed_int, 2056)
        self.assertAlmostEqual(feedback.speed_rad_s, 0.2698, places=3)
        self.assertEqual(feedback.torque_int, 128)
        self.assertAlmostEqual(feedback.torque_nm, -126.56, places=2)

    def test_torque_requires_model(self):
        feedback = frames.decode_feedback(bytes.fromhex("9300288000800080"))
        self.assertIsNone(feedback.torque_nm)
        self.assertIn("未提供减速比", feedback.note)

    def test_position_range_endpoints(self):
        low = frames.decode_feedback(bytes.fromhex("9300000000000000"))
        high = frames.decode_feedback(bytes.fromhex("93 00 00 FF FF 00 00 00".replace(" ", "")))
        self.assertAlmostEqual(low.pos_rad, -12.5, places=6)
        self.assertAlmostEqual(high.pos_rad, 12.5, places=4)

    def test_reject_non_control_frame(self):
        with self.assertRaises(Exception):
            frames.decode_feedback(frames.encode_get_version())

    def test_model_full_scale(self):
        model = ModelParams(gear_ratio=9.0, torque_constant_nm_per_a=0.45)
        self.assertAlmostEqual(model.torque_full_scale_nm, 911.25, places=6)


class ModelHelpersTest(unittest.TestCase):
    def test_config_position_is_full_turn_mapping(self):
        self.assertAlmostEqual(config_position_to_rad(0), 0.0, places=9)
        self.assertAlmostEqual(config_position_to_rad(0x8000), math.pi, places=6)
        self.assertAlmostEqual(config_position_to_rad(0xFFFF), 2 * math.pi - 2 * math.pi / 65536, places=6)

    def test_describe_fault_combines_bits(self):
        self.assertEqual(describe_fault(0), "无异常")
        self.assertEqual(describe_fault(0x02 | 0x08), "过压 + 过温")


class ClientWithSimulatorTest(unittest.TestCase):
    def setUp(self):
        self.drive = MockGimDrive()
        self.transport = SimulatedTransport(self.drive)
        self.client = GimClient(
            self.transport,
            self.drive.drive_id,
            dry_run=False,
            model=self.drive.model_params(),
        )

    def tearDown(self):
        self.client.close()

    def test_read_version(self):
        reading = self.client.read_version()
        self.assertTrue(reading.ok)
        self.assertEqual(reading.value, self.drive.version)
        self.assertEqual(reading.exchange.request_hex, "B1 00 00 00 00 00 00 00")

    def test_read_fault_zero(self):
        self.assertEqual(self.client.read_fault().value, 0)

    def test_read_int_config(self):
        reading = self.client.read_config(0x00, 0x11)
        self.assertEqual(reading.value, 9)
        self.assertEqual(reading.unit, "")

    def test_read_float_config(self):
        reading = self.client.read_config(0x01, 0x03)
        self.assertAlmostEqual(reading.value, 0.45, places=5)
        self.assertEqual(reading.unit, "N·m/A")

    def test_read_param(self):
        self.assertEqual(self.client.read_param(0x04).value, 200)

    def test_read_indicator(self):
        self.assertAlmostEqual(self.client.read_indicator(0x00).value, 48.0, places=5)

    def test_unknown_indicator_raises_response_error(self):
        with self.assertRaises(ResponseError) as ctx:
            self.client.read_indicator(0x77)
        self.assertEqual(ctx.exception.code, 0x05)

    def test_snapshot_reads_in_order_and_all_ok(self):
        readings = self.client.snapshot()
        self.assertGreaterEqual(len(readings), 10)
        self.assertTrue(all(r.ok for r in readings))
        self.assertEqual(readings[0].key, "fault")
        self.assertEqual(readings[1].key, "version")

    def test_snapshot_full_covers_all_configs_and_params(self):
        readings = self.client.snapshot(full=True)
        self.assertTrue(all(r.ok for r in readings))
        keys = {r.key for r in readings}
        self.assertIn("config.01.05", keys)
        self.assertIn("param.08", keys)
        self.assertGreater(len(readings), 30)

    def test_fault_gate_blocks_further_frames(self):
        self.drive.fault_no = 0x02
        with self.assertRaises(FaultActiveError):
            self.client.ensure_no_fault()
        self.assertEqual(len(self.transport.sent), 1)
        with self.assertRaises(FaultActiveError):
            self.client.snapshot()

    def test_dry_run_never_sends(self):
        client = GimClient(self.transport, self.drive.drive_id, dry_run=True)
        reading = client.read_version()
        self.assertFalse(reading.sent)
        self.assertEqual(self.transport.sent, [])
        self.assertIn("dry-run", reading.note)

    def test_dry_run_snapshot_does_not_touch_bus(self):
        client = GimClient(self.transport, self.drive.drive_id, dry_run=True)
        readings = client.snapshot()
        self.assertEqual(self.transport.sent, [])
        self.assertTrue(all(not r.sent for r in readings))

    def test_client_wraps_transport_in_guard(self):
        with self.assertRaises(SafetyViolation):
            self.client._transport.send(0x01, frames.encode_start())
        self.assertEqual(self.drive.touch_write_commands, [])


class NoReplyTest(unittest.TestCase):
    def test_timeout_raises_and_retries_once(self):
        transport = RecordingTransport()
        client = GimClient(transport, 0x01, dry_run=False, timeout_s=0.02, retries=0)
        with self.assertRaises(NoReplyError):
            client.read_version()
        self.assertEqual(len(transport.sent), 1)


class CliSmokeTest(unittest.TestCase):
    def _run(self, argv: list[str]) -> tuple[int, str]:
        buffer = io.StringIO()
        with redirect_stdout(buffer):
            code = cli_main(argv)
        return code, buffer.getvalue()

    def test_plan_torque_is_offline_and_rejected(self):
        code, out = self._run(["plan", "torque", "--nm", "0.1", "--duration", "200"])
        self.assertEqual(code, 0)
        self.assertIn("93 CD CC CC 3D C8 00 00", out)
        self.assertIn("拒绝发送", out)
        self.assertIn("发送通道", out)

    def test_dry_run_version_does_not_open_bus(self):
        code, out = self._run(["version", "--id", "1", "--bitrate", "1M"])
        self.assertEqual(code, 0)
        self.assertIn("未发送", out)
        self.assertIn("B1 00 00 00 00 00 00 00", out)
        self.assertIn("dry-run", out)

    def test_sim_snapshot_ok(self):
        code, out = self._run(["sim"])
        self.assertEqual(code, 0)
        self.assertIn("模拟器", out)
        self.assertIn("写入类命令调用 0 次", out)

    def test_sim_with_fault_aborts(self):
        code, out = self._run(["sim", "--fault", "0x02"])
        self.assertEqual(code, 1)
        self.assertIn("过压", out)
        self.assertIn("已中止", out)

    def test_decode_feedback(self):
        code, out = self._run([
            "decode", "--kind", "feedback", "--hex", "93 00 28 80 00 80 00 80",
            "--kt", "0.006", "--gear", "100",
        ])
        self.assertEqual(code, 0)
        self.assertIn("-126.56", out)

    def test_safety_listing(self):
        code, out = self._run(["safety"])
        self.assertEqual(code, 0)
        self.assertIn("0x91", out)
        self.assertIn("启动电机", out)

    def test_missing_id_is_usage_error(self):
        with self.assertRaises(SystemExit):
            with redirect_stdout(io.StringIO()):
                cli_main(["version", "--bitrate", "1M"])


if __name__ == "__main__":
    unittest.main()
