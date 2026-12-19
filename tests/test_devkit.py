"""devkit 自检: 帧布局, 反馈解码, 客户端收发, CLI 冒烟.

全部离线: 用 `tests/fake_drive.py` 的假电驱与假传输层, 不打开适配器, 不发送真实帧.
"""

from __future__ import annotations

import io
import json
import math
import struct
import unittest
from contextlib import redirect_stderr, redirect_stdout

from devkit import frames, operations
from devkit.cli import EXIT_PROTOCOL, build_parser, main as cli_main
from devkit.client import Ack, Exchange, GimClient, Reading
from devkit.defaults import DEFAULT_CHANNEL, DEFAULT_INTERFACE, default_interface_channel
from devkit.errors import ConfigError, NoReplyError, ProtocolError, ResponseError, TransportError
from devkit.machine import MachineParams
from devkit.models import (
    CONFIG_FLOAT,
    CONFIG_INT,
    CONF_GEAR_RATIO,
    CONF_MAX_MOTOR_RPM,
    CONF_RATED_CURRENT,
    CONF_TORQUE_CONSTANT,
    Feedback,
    ModelParams,
    config_position_to_rad,
    describe_fault,
)
from devkit.motion import (
    CommandMode,
    CommandSent,
    Decel,
    Enable,
    FloatModeStarted,
    FloatStateChanged,
    HoldModeStarted,
    Neutralize,
    PlanStarted,
    Sample,
    SampleTaken,
    Settled,
    Stopped,
)
from devkit.operations import (
    MotionResult,
    RawResult,
    ReadingsResult,
    StopResult,
    WriteResult,
)
from devkit.render import (
    JsonRenderer,
    NullPresenter,
    TerminalPresenter,
    TextRenderer,
)
from devkit.transport import CanTransport

from tests.fake_drive import FakeTransport, MockGimDrive, RecordingTransport, VirtualClock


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
        with self.assertRaises(ConfigError):
            frames.encode_speed_control(50.0, 0x1000000)

    def test_response_alias_for_calibrate(self):
        self.assertEqual(frames.response_commands(frames.CMD_CALIBRATE), (0xB5, 0xB4))
        self.assertEqual(frames.response_commands(frames.CMD_INDICATOR), (0xB4,))

    def test_res_index_differs_per_command(self):
        config_reply = bytes.fromhex("84 00 11 01 00 00 00 00".replace(" ", ""))
        self.assertEqual(frames.res_code(config_reply), 0x01)
        self.assertEqual(frames.res_code(config_reply, frames.CMD_READ_CONFIG), 0x01)
        indicator_reply = bytes.fromhex("B400000000000000")
        self.assertEqual(frames.res_code(indicator_reply), 0x00)
        with self.assertRaises(ProtocolError):
            frames.res_code(indicator_reply, frames.CMD_READ_CONFIG)

    def test_unknown_command_has_no_reply_contract(self):
        with self.assertRaises(ProtocolError):
            frames.reply_spec(0x99)
        with self.assertRaises(ProtocolError):
            frames.response_commands(0x99)
        with self.assertRaises(ProtocolError):
            frames.decode_reply(0x99, frames.encode_get_version())
        with self.assertRaises(ProtocolError):
            frames.res_code(bytes([0x99, 0, 0, 0, 0, 0, 0, 0]))

    def test_decode_reply_checks_header_and_echo(self):
        config_reply = bytes([0x84, 0x00, 0x11, 0x00]) + struct.pack("<i", 9)
        decoded = frames.decode_reply(
            frames.CMD_READ_CONFIG,
            config_reply,
            frames.ReplyContext(conf_type=CONFIG_INT, conf_id=0x11),
        )
        self.assertEqual(decoded.res_code, 0)
        self.assertEqual(decoded.value, 9)
        wrong_header = bytes([0xB1]) + config_reply[1:]
        with self.assertRaises(ProtocolError):
            frames.decode_reply(
                frames.CMD_READ_CONFIG,
                wrong_header,
                frames.ReplyContext(conf_type=CONFIG_INT, conf_id=0x11),
            )
        with self.assertRaises(ProtocolError):
            frames.decode_reply(
                frames.CMD_READ_CONFIG,
                config_reply,
                frames.ReplyContext(conf_type=CONFIG_INT, conf_id=0x12),
            )
        param_reply = bytes([0xA2, 0x04, 0x00, 0x00]) + struct.pack("<I", 200)
        with self.assertRaises(ProtocolError):
            frames.decode_reply(
                frames.CMD_READ_PARAM,
                param_reply,
                frames.ReplyContext(para_id=0x05),
            )

    def test_indicator_reply_echo_is_checked(self):
        reply = bytes([0xB4, 0x01, 0x00, 0x00]) + struct.pack("<f", 33.0)
        self.assertAlmostEqual(frames.decode_indicator_value(reply, 0x01), 33.0, places=4)
        with self.assertRaises(ProtocolError):
            frames.decode_indicator_value(reply, 0x00)

    def test_indicator_reply_rejects_other_command(self):
        with self.assertRaises(ProtocolError):
            frames.decode_indicator_value(frames.encode_get_version(), 0x00)


class FeedbackDecodeTest(unittest.TestCase):
    def test_decode_known_frame(self):
        frame = bytes.fromhex("93 00 28 80 00 80 80 80".replace(" ", ""))
        model = ModelParams(gear_ratio=100.0, torque_constant_nm_per_a=0.006)
        feedback = frames.decode_feedback(frame, model)

        self.assertEqual(feedback.res_code, 0x00)
        self.assertEqual(feedback.temp_c, 0x28)
        self.assertEqual(feedback.pos_int, 0x0080)
        self.assertAlmostEqual(feedback.pos_rad, 128 * 25 / 65535 - 12.5, places=6)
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

    def test_real_frames_position_is_low_byte_first(self):
        still = frames.decode_feedback(bytes.fromhex("94 00 20 3D B8 7F F7 FF"))
        self.assertEqual(still.temp_c, 32)
        self.assertEqual(still.pos_int, 0xB83D)
        self.assertAlmostEqual(still.pos_rad, 5.4923, places=4)
        self.assertAlmostEqual(still.speed_rad_s, -0.016, places=3)
        self.assertEqual(still.torque_int, 0x7FF)

        moving = frames.decode_feedback(bytes.fromhex("94 00 20 B6 BE 83 B8 01"))
        self.assertEqual(moving.pos_int, 0xBEB6)
        self.assertAlmostEqual(moving.pos_rad, 6.1244, places=4)
        self.assertAlmostEqual(moving.speed_rad_s * 60 / (2 * math.pi), 18.04, places=2)
        self.assertEqual(moving.torque_int, 0x801)

    def test_reject_non_control_frame(self):
        with self.assertRaises(Exception):
            frames.decode_feedback(frames.encode_get_version())

    def test_model_full_scale(self):
        model = ModelParams(gear_ratio=9.0, torque_constant_nm_per_a=0.45)
        self.assertAlmostEqual(model.torque_full_scale_nm, 911.25, places=6)


class MachineParamsTest(unittest.TestCase):
    def test_derives_model_and_limits_from_config_values(self):
        machine = MachineParams.from_config_values({
            (CONFIG_INT, CONF_RATED_CURRENT): 12,
            (CONFIG_INT, CONF_MAX_MOTOR_RPM): 4600,
            (CONFIG_INT, CONF_GEAR_RATIO): 10,
            (CONFIG_FLOAT, CONF_TORQUE_CONSTANT): 0.45,
        })
        self.assertIsNotNone(machine)
        assert machine is not None
        self.assertEqual(machine.model, ModelParams(10.0, 0.45))
        self.assertAlmostEqual(machine.torque_limit_nm or 0.0, 54.0, places=6)
        self.assertAlmostEqual(machine.output_limit_rpm or 0.0, 460.0, places=6)
        self.assertAlmostEqual(machine.model.torque_full_scale_nm, 1012.5, places=6)

    def test_missing_gear_ratio_returns_none(self):
        self.assertIsNone(MachineParams.from_config_values({}))
        self.assertIsNone(MachineParams.from_config_values({
            (CONFIG_INT, CONF_GEAR_RATIO): 0,
            (CONFIG_FLOAT, CONF_TORQUE_CONSTANT): 0.45,
        }))

    def test_missing_torque_constant_keeps_output_limit(self):
        machine = MachineParams.from_config_values({
            (CONFIG_INT, CONF_GEAR_RATIO): 9,
            (CONFIG_INT, CONF_MAX_MOTOR_RPM): 300,
            (CONFIG_FLOAT, CONF_TORQUE_CONSTANT): float("nan"),
        })
        self.assertIsNotNone(machine)
        assert machine is not None
        self.assertIsNone(machine.model)
        self.assertIsNone(machine.torque_limit_nm)
        self.assertAlmostEqual(machine.output_limit_rpm or 0.0, 300.0 / 9.0, places=6)
        self.assertFalse(machine.complete)

    def test_missing_optional_limits_are_none(self):
        machine = MachineParams.from_config_values({
            (CONFIG_INT, CONF_GEAR_RATIO): 9,
            (CONFIG_FLOAT, CONF_TORQUE_CONSTANT): 0.45,
        })
        self.assertIsNotNone(machine)
        assert machine is not None
        self.assertIsNone(machine.torque_limit_nm)
        self.assertIsNone(machine.output_limit_rpm)


class ModelHelpersTest(unittest.TestCase):
    def test_config_position_is_full_turn_mapping(self):
        self.assertAlmostEqual(config_position_to_rad(0), 0.0, places=9)
        self.assertAlmostEqual(config_position_to_rad(0x8000), math.pi, places=6)
        self.assertAlmostEqual(config_position_to_rad(0xFFFF), 2 * math.pi - 2 * math.pi / 65536, places=6)

    def test_describe_fault_combines_bits(self):
        self.assertEqual(describe_fault(0), "无异常")
        self.assertEqual(describe_fault(0x02 | 0x08), "过压 + 过温")


class WrongEchoDrive(MockGimDrive):
    """指标应答把 IndID 回显改错的假电驱, 用于验证客户端校验回显."""

    def handle(self, frame: bytes):
        reply = super().handle(frame)
        if reply is not None and reply[0] == 0xB4:
            return bytes([reply[0], (reply[1] + 1) & 0xFF]) + reply[2:]
        return reply


class ClientTest(unittest.TestCase):
    def setUp(self):
        self.clock = VirtualClock()
        self.drive = MockGimDrive(clock=self.clock)
        self.transport = FakeTransport(self.drive, self.clock)
        self.client = GimClient(
            self.transport, self.drive.drive_id, timeout_s=0.02, retries=0, clock=self.clock
        )
        self.addCleanup(self.client.close)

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

    def test_read_float_config(self):
        reading = self.client.read_config(0x01, 0x03)
        self.assertAlmostEqual(reading.value, 0.45, places=5)
        self.assertEqual(reading.unit, "N·m/A")

    def test_read_param(self):
        self.assertEqual(self.client.read_param(0x04).value, 200)

    def test_read_indicator(self):
        self.assertAlmostEqual(self.client.read_indicator(0x00).value, 48.0, places=5)

    def test_read_indicator_rejects_wrong_echo(self):
        clock = VirtualClock()
        drive = WrongEchoDrive(clock=clock)
        client = GimClient(
            FakeTransport(drive, clock), drive.drive_id, timeout_s=0.02, retries=0, clock=clock
        )
        self.addCleanup(client.close)
        with self.assertRaises(ProtocolError):
            client.read_indicator(0x00)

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

    def test_snapshot_keeps_going_when_one_item_fails(self):
        self.drive.configs.pop((0x00, 0x16))
        readings = self.client.snapshot()
        failed = [r for r in readings if not r.ok]
        self.assertEqual([r.key for r in failed], ["config.00.16"])
        self.assertEqual(readings[0].value, 0)

    def test_machine_params_are_read_once_and_cached(self):
        machine = self.client.machine_params()
        self.assertIsNotNone(machine)
        assert machine is not None
        self.assertEqual(machine.rated_current_a, 10)
        self.assertAlmostEqual(machine.torque_limit_nm or 0.0, 40.5, places=4)
        self.assertAlmostEqual(machine.output_limit_rpm or 0.0, 300.0 / 9.0, places=6)

        sent_before = len(self.transport.sent)
        self.assertIs(self.client.machine_params(), machine)
        self.assertEqual(len(self.transport.sent), sent_before)

    def test_machine_params_can_be_attached_without_rereading(self):
        machine = MachineParams(
            gear_ratio=10.0,
            torque_constant_nm_per_a=0.45,
            rated_current_a=12.0,
            max_motor_rpm=4600.0,
        )
        sent_before = len(self.transport.sent)
        self.client.attach_machine_params(machine)
        self.assertIs(self.client.machine_params(), machine)
        self.assertEqual(len(self.transport.sent), sent_before)
        self.assertEqual(self.client.effective_model, machine.model)

    def test_snapshot_attaches_machine_params_from_readings(self):
        self.client.snapshot()
        machine = self.client.machine
        self.assertIsNotNone(machine)
        sent_before = len(self.transport.sent)
        self.assertIs(self.client.machine_params(), machine)
        self.assertEqual(len(self.transport.sent), sent_before)

    def test_snapshot_failed_reads_do_not_lock_machine_cache(self):
        class _MissingGearDrive(MockGimDrive):
            fail_gear = True

            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if (
                    self.fail_gear
                    and data[0] == frames.CMD_READ_CONFIG
                    and data[1] == 0x00
                    and data[2] == 0x11
                ):
                    return bytes([0x84, 0x00, 0x11, 0x05, 0, 0, 0, 0])
                return super().handle(data)

        clock = VirtualClock()
        drive = _MissingGearDrive(clock=clock)
        client = GimClient(
            FakeTransport(drive, clock),
            drive.drive_id,
            timeout_s=0.02,
            retries=0,
            clock=clock,
        )
        self.addCleanup(client.close)
        client.snapshot()
        self.assertIsNone(client.machine)
        self.assertFalse(client._machine_loaded)
        drive.fail_gear = False
        machine = client.machine_params()
        self.assertIsNotNone(machine)
        assert machine is not None
        self.assertAlmostEqual(machine.gear_ratio or 0.0, 9.0, places=6)

    def test_snapshot_applies_injected_model_override(self):
        model = ModelParams(10.0, 0.5)
        client = GimClient(
            self.transport,
            self.drive.drive_id,
            timeout_s=0.02,
            retries=0,
            clock=self.clock,
            model=model,
        )
        self.addCleanup(client.close)
        client.snapshot()
        machine = client.machine
        self.assertIsNotNone(machine)
        assert machine is not None
        self.assertEqual(machine.model, model)
        self.assertAlmostEqual(machine.output_limit_rpm or 0.0, 30.0, places=6)

    def test_write_config_invalidates_machine_cache(self):
        first = self.client.machine_params()
        self.assertIsNotNone(first)
        self.assertTrue(self.client.write_config(0x00, 0x11, 10).ok)
        second = self.client.machine_params()
        self.assertIsNot(second, first)
        assert second is not None
        self.assertAlmostEqual(second.model.gear_ratio, 10.0, places=6)

    def test_control_sends_before_reading_machine_config(self):
        feedback = self.client.speed(30, 300)
        self.assertEqual(self.transport.sent[0].data[0], frames.CMD_SPEED)
        self.assertIsNone(feedback.torque_nm)

    def test_partial_machine_params_retry_after_missing_kt(self):
        class _MissingKtDrive(MockGimDrive):
            fail_kt = True

            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if (
                    self.fail_kt
                    and data[0] == frames.CMD_READ_CONFIG
                    and data[1] == CONFIG_FLOAT
                    and data[2] == CONF_TORQUE_CONSTANT
                ):
                    return bytes([0x84, CONFIG_FLOAT, CONF_TORQUE_CONSTANT, 0x05, 0, 0, 0, 0])
                return super().handle(data)

        clock = VirtualClock()
        drive = _MissingKtDrive(clock=clock)
        client = GimClient(
            FakeTransport(drive, clock),
            drive.drive_id,
            timeout_s=0.02,
            retries=0,
            clock=clock,
        )
        self.addCleanup(client.close)
        first = client.machine_params()
        self.assertIsNotNone(first)
        assert first is not None
        self.assertIsNone(first.model)
        self.assertAlmostEqual(first.output_limit_rpm or 0.0, 300.0 / 9.0, places=6)
        self.assertFalse(client._machine_loaded)
        drive.fail_kt = False
        second = client.machine_params()
        self.assertIsNotNone(second)
        assert second is not None
        self.assertIsNotNone(second.model)
        self.assertTrue(client._machine_loaded)

    def test_send_raw_rejects_unknown_command_without_sending(self):
        with self.assertRaises(ProtocolError):
            self.client.send_raw(bytes([0x99, 0, 0, 0, 0, 0, 0, 0]))
        self.assertEqual(self.transport.sent, [])

    def test_send_raw_allows_defined_unsupported_command(self):
        frame = bytes([frames.CMD_COMBINED, 0, 0, 0, 0, 0, 0, 0])
        exchange = self.client.send_raw(frame)
        self.assertEqual(exchange.reply[0], frames.CMD_COMBINED)
        self.assertEqual(self.transport.sent[-1].data, frame)


class FakeClockSharingTest(unittest.TestCase):
    def test_fake_transport_shares_injected_clock_with_drive(self):
        clock = VirtualClock()
        drive = MockGimDrive()
        transport = FakeTransport(drive, clock)
        self.assertIs(drive.clock, clock)
        self.assertIs(transport.clock, clock)
        client = GimClient(
            transport, drive.drive_id, timeout_s=0.02, retries=0, clock=clock
        )
        self.addCleanup(client.close)
        client.start()
        client.speed(30, 300)
        clock.sleep(0.2)
        self.assertAlmostEqual(client.read_indicator(0x14).value, 30.0, delta=2.0)


class ControlApiTest(unittest.TestCase):
    def _client(self, drive: MockGimDrive | None = None, **kwargs) -> tuple[MockGimDrive, VirtualClock, GimClient]:
        clock = VirtualClock()
        if drive is None:
            drive = MockGimDrive(clock=clock)
        client = GimClient(
            FakeTransport(drive, clock),
            drive.drive_id,
            timeout_s=0.02,
            retries=0,
            clock=clock,
            **kwargs,
        )
        self.addCleanup(client.close)
        return drive, clock, client

    def test_speed_roundtrip_and_feedback(self):
        drive, clock, client = self._client()
        self.assertIsNotNone(client.machine_params())

        pending = client.speed(30, 300)
        self.assertEqual(pending.res_code, 0)
        clock.sleep(0.2)
        drive._advance(clock.now())
        self.assertEqual(drive.rpm, 0.0)
        self.assertTrue(client.start().ok)
        clock.sleep(0.2)
        drive._advance(clock.now())
        self.assertAlmostEqual(drive.rpm, 30.0, delta=2.0)
        feedback = client.speed(30, 300)
        self.assertEqual(feedback.res_code, 0)
        self.assertEqual(feedback.command, frames.CMD_SPEED)
        self.assertIsNotNone(feedback.torque_nm)

        clock.sleep(0.2)
        drive._advance(clock.now())
        self.assertAlmostEqual(drive.rpm, 30.0, delta=2.0)
        self.assertAlmostEqual(client.read_indicator(0x14).value, drive.rpm, places=3)

        self.assertTrue(client.stop().ok)
        self.assertFalse(drive.enabled)
        self.assertEqual(drive.control_log, [0x94, 0x91, 0x94, 0x92])

    def test_position_and_torque_requests(self):
        drive, _, client = self._client()
        client.start()
        fb = client.position(0.5, 500)
        self.assertEqual(fb.res_code, 0)
        self.assertEqual(drive.mode, "position")
        fb = client.torque(0.02, 150)
        self.assertEqual(fb.res_code, 0)
        self.assertEqual(drive.mode, "torque")
        self.assertTrue(client.stop().ok)
        self.assertEqual(drive.mode, "")
        self.assertFalse(drive.enabled)

    def test_duration_expiry_does_not_stop_motion(self):
        """实机定案: Duration 到期不停车, 只有 0x92 能停."""
        drive, clock, client = self._client()
        client.start()
        client.speed(30, 300)
        clock.sleep(1.0)
        drive._advance(clock.now())
        self.assertAlmostEqual(drive.rpm, 30.0, delta=0.5)
        client.stop()
        self.assertEqual(drive.rpm, 0.0)

    def test_write_config_persists_and_readonly_item_is_refused(self):
        drive, _, client = self._client()

        ack = client.write_config(0x00, 0x11, 11)
        self.assertTrue(ack.ok)
        self.assertEqual(client.read_config(0x00, 0x11).value, 11)
        self.assertTrue(client.write_param(0x04, 7).ok)
        self.assertEqual(client.read_param(0x04).value, 7)
        self.assertTrue(client.refresh_config().ok)
        self.assertTrue(client.reset_config().ok)
        self.assertEqual(drive.configs, MockGimDrive().configs)

        with self.assertRaises(ConfigError):
            client.write_config(0x00, 0x15, 1)  # 断电位置: 只读寄存器

    def test_send_raw(self):
        _, _, client = self._client()
        exchange = client.send_raw(frames.encode_read_param(0x04))
        self.assertEqual(frames.decode_param_value(exchange.reply), 200)

    def test_send_raw_checks_frame_length(self):
        _, _, client = self._client()
        with self.assertRaises(Exception):
            client.send_raw(b"\xB1\x00\x00")


class NoReplyTest(unittest.TestCase):
    def test_timeout_raises_and_retries_once(self):
        clock = VirtualClock()
        transport = RecordingTransport(clock)
        client = GimClient(transport, 0x01, timeout_s=0.02, retries=0, clock=clock)
        with self.assertRaises(NoReplyError):
            client.read_version()
        self.assertEqual(len(transport.sent), 1)
        self.assertAlmostEqual(clock.now(), 0.02, places=9)

    def test_timeout_retries_default_twice(self):
        clock = VirtualClock()
        transport = RecordingTransport(clock)
        client = GimClient(transport, 0x01, timeout_s=0.02, clock=clock)
        with self.assertRaises(NoReplyError) as ctx:
            client.read_version()
        self.assertEqual(len(transport.sent), 3)
        self.assertEqual(ctx.exception.attempts, 3)
        self.assertAlmostEqual(clock.now(), 0.06, places=9)


class CanTransportTest(unittest.TestCase):
    def test_can_transport_checks_frame_length(self):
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

    def test_open_failure_is_transport_error(self):
        transport = CanTransport(channel="NO_SUCH_CHANNEL", interface="no_such_backend")
        with self.assertRaises(TransportError):
            transport.open()


class PlatformDefaultsTest(unittest.TestCase):
    def test_platform_link_defaults(self):
        self.assertEqual(default_interface_channel("linux"), ("socketcan", "can0"))
        self.assertEqual(default_interface_channel("linux2"), ("socketcan", "can0"))
        self.assertEqual(default_interface_channel("win32"), ("pcan", "PCAN_USBBUS1"))
        self.assertEqual(default_interface_channel("darwin"), ("pcan", "PCAN_USBBUS1"))

    def test_transport_and_cli_use_platform_defaults(self):
        transport = CanTransport()
        self.assertEqual(transport.interface, DEFAULT_INTERFACE)
        self.assertEqual(transport.channel, DEFAULT_CHANNEL)
        self.assertEqual(transport.bitrate, 1_000_000)
        args = build_parser().parse_args(["version"])
        self.assertEqual(args.interface, DEFAULT_INTERFACE)
        self.assertEqual(args.channel, DEFAULT_CHANNEL)
        self.assertEqual(args.bitrate, 1_000_000)


class CliSmokeTest(unittest.TestCase):
    """操作层冒烟: 直接注入假客户端, 不抓 stdout."""

    def _run(
        self,
        argv: list[str],
        drive: MockGimDrive | None = None,
    ):
        clock = VirtualClock()
        if drive is None:
            drive = MockGimDrive(clock=clock)
        transport = FakeTransport(drive, clock)
        client = GimClient(
            transport, drive.drive_id, timeout_s=0.05, retries=1, clock=clock
        )
        self.addCleanup(client.close)
        args = build_parser().parse_args(argv)
        result = args.operation(client, args)
        return result, drive, client, transport

    def test_status(self):
        result, _, client, _ = self._run(["status"])
        self.assertIsInstance(result, ReadingsResult)
        self.assertTrue(result.ok)
        self.assertIsNotNone(client.machine)
        keys = [reading.key for reading in result.readings]
        self.assertEqual(keys[0], "fault")
        self.assertIn("version", keys)
        derived = {
            reading.key: reading.value
            for reading in result.readings
            if reading.key.startswith("derived.")
        }
        self.assertAlmostEqual(derived["derived.output_limit_rpm"], 300.0 / 9.0, places=3)
        self.assertAlmostEqual(derived["derived.torque_limit_nm"], 40.5, places=3)

    def test_status_is_not_ok_when_reading_fails(self):
        drive = MockGimDrive()
        drive.configs.pop((0x00, 0x16))
        result, _, _, _ = self._run(["status"], drive=drive)
        self.assertFalse(result.ok)

    def test_status_keeps_output_limit_without_torque_constant(self):
        class _MissingKtDrive(MockGimDrive):
            def handle(self, frame: bytes) -> bytes | None:
                data = bytes(frame)
                if (
                    data[0] == frames.CMD_READ_CONFIG
                    and data[1] == CONFIG_FLOAT
                    and data[2] == CONF_TORQUE_CONSTANT
                ):
                    return bytes([0x84, CONFIG_FLOAT, CONF_TORQUE_CONSTANT, 0x05, 0, 0, 0, 0])
                return super().handle(data)

        result, _, _, _ = self._run(["status"], drive=_MissingKtDrive())
        derived = {
            reading.key: reading.value
            for reading in result.readings
            if reading.key.startswith("derived.")
        }
        self.assertAlmostEqual(derived["derived.output_limit_rpm"], 300.0 / 9.0, places=3)
        self.assertNotIn("derived.torque_limit_nm", derived)

    def test_link_options_work_before_and_after_subcommand(self):
        options = [
            "--id", "7", "--bitrate", "1M", "--channel", "can0", "--interface", "socketcan",
            "--timeout", "0.5", "--retries", "4", "--json", "--show-frames", "-v",
        ]
        for argv in (options + ["version"], ["version"] + options):
            with self.subTest(argv=argv):
                args = build_parser().parse_args(argv)
                self.assertEqual(args.drive_id, 7)
                self.assertEqual(args.bitrate, 1_000_000)
                self.assertEqual(args.channel, "can0")
                self.assertEqual(args.interface, "socketcan")
                self.assertEqual(args.timeout, 0.5)
                self.assertEqual(args.retries, 4)
                self.assertTrue(args.json)
                self.assertTrue(args.show_frames)
                self.assertTrue(args.verbose)
                self.assertIs(args.operation, operations.read)

    def test_version_reading_keeps_request_frame(self):
        result, _, _, _ = self._run(["version"])
        reading = result.readings[0]
        self.assertEqual(reading.exchange.request_hex, "B1 00 00 00 00 00 00 00")
        self.assertEqual(reading.value, 0x00010203)

    def test_config_get_by_alias_and_id(self):
        result, _, _, _ = self._run(["config", "get", "gear"])
        self.assertEqual(result.readings[0].name, "减速比")
        self.assertEqual(result.readings[0].value, 9)
        result, _, _, _ = self._run(["config", "get", "1/0x03"])
        self.assertEqual(result.readings[0].name, "转矩常数")
        self.assertAlmostEqual(result.readings[0].value, 0.45, places=5)

    def test_config_set_writes_and_reads_back(self):
        result, drive, _, _ = self._run(["config", "set", "gear", "11"])
        self.assertIsInstance(result, WriteResult)
        self.assertTrue(result.ack.ok)
        self.assertEqual(result.readback.value, 11)
        self.assertEqual(drive.configs[(0x00, 0x11)], 11)

    def test_config_set_id_reads_back_with_new_id(self):
        result, drive, _, _ = self._run(["config", "set", "id", "5"])
        self.assertTrue(result.ack.ok)
        self.assertEqual(result.readback.value, 5)
        self.assertEqual(drive.drive_id, 5)

    def test_config_reset(self):
        result, _, _, _ = self._run(["config", "reset"])
        self.assertEqual(result.ack.res_code, 0)

    def test_param_set_and_dump(self):
        result, _, _, _ = self._run(["param", "set", "0x04", "5"])
        self.assertTrue(result.ack.ok)
        self.assertEqual(result.readback.value, 5)
        result, _, _, _ = self._run(["param", "dump"])
        self.assertIn("位置环 KP", [reading.name for reading in result.readings])

    def test_stop(self):
        result, _, _, _ = self._run(["stop"])
        self.assertIsInstance(result, StopResult)
        self.assertTrue(result.ack.ok)

    def test_spin(self):
        result, drive, _, _ = self._run(["spin", "--rpm", "30", "--sec", "0.3"])
        self.assertIsInstance(result, MotionResult)
        report = result.report
        self.assertTrue(result.ok, report.error)
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(report.ramp_applied_s or 0.0, 0.3, places=6)
        self.assertAlmostEqual(report.decel_s or 0.0, 0.5, places=6)
        self.assertEqual(report.stop_res, [0])
        self.assertIsNotNone(report.feedback.torque_nm)
        self.assertEqual(report.res_zero, 0)
        self.assertEqual(report.samples[-1].command_rpm, 0.0)
        self.assertFalse(drive.enabled)

    def test_spin_ramp_flag(self):
        result, _, _, _ = self._run(
            ["spin", "--rpm", "20", "--sec", "0.4", "--ramp", "0.1"]
        )
        report = result.report
        self.assertTrue(report.ok, report.error)
        self.assertAlmostEqual(report.ramp_target_s or 0.0, 20.0 / 120.0, places=6)
        with self.assertRaises(ConfigError):
            self._run(["spin", "--rpm", "20", "--sec", "0.2", "--ramp", "0"])

    def test_spin_accel_rate(self):
        result, _, _, _ = self._run(
            ["spin", "--rpm", "120", "--sec", "0.7", "--accel-rpm-s", "60"]
        )
        report = result.report
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.accel_rpm_s, 60)
        self.assertAlmostEqual(report.ramp_target_s or 0.0, 2.0, places=6)
        self.assertAlmostEqual(report.ramp_applied_s or 0.0, 0.7, places=6)

    def test_spin_json_payload(self):
        result, _, _, _ = self._run(["spin", "--rpm", "30", "--sec", "0.3"])
        out = io.StringIO()
        JsonRenderer(out, io.StringIO()).render(result)
        payload = json.loads(out.getvalue())
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["kind"], "spin")
        self.assertEqual(payload["target_rpm"], 30)
        self.assertEqual(payload["ramp_s"], 0.5)
        self.assertAlmostEqual(payload["ramp_target_s"], 0.5, places=6)
        self.assertAlmostEqual(payload["ramp_applied_s"], 0.3, places=6)
        self.assertEqual(payload["accel_rpm_s"], 120)
        self.assertAlmostEqual(payload["decel_s"], 0.5, places=6)
        self.assertGreater(payload["total_s"], 0.3)
        self.assertEqual(payload["res"]["zero"], 0)
        self.assertEqual(payload["samples"][-1]["cmd"], 0.0)
        self.assertIsNotNone(payload["feedback"]["torque_nm"])

    def test_move_and_jog(self):
        result, _, _, _ = self._run(["move", "--rad", "0.5", "--sec", "0.3"])
        self.assertTrue(result.report.ok, result.report.error)
        result, _, _, _ = self._run(["jog", "--deg", "15", "--sec", "0.3"])
        self.assertTrue(result.report.ok, result.report.error)

    def test_torque(self):
        result, _, _, _ = self._run(["torque", "--nm", "0.02", "--sec", "0.2"])
        self.assertTrue(result.report.ok, result.report.error)
        self.assertNotIn("轴几乎没动", " ".join(result.report.hint_lines()))

    def test_torque_below_friction_reports_hint(self):
        result, _, _, _ = self._run(
            ["torque", "--nm", "0.001", "--sec", "0.2", "--ramp", "0.05"]
        )
        self.assertTrue(result.report.ok, result.report.error)
        self.assertIn("轴几乎没动", " ".join(result.report.hint_lines()))

    def test_hold(self):
        result, drive, _, _ = self._run(
            ["hold", "--sec", "0.12", "--limit-iq-a", "1.5", "--ramp", "0.05",
             "--decel-rpm-s", "480"]
        )
        report = result.report
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.kind, "hold")
        self.assertEqual(report.limit_iq_a, 1.5)
        self.assertAlmostEqual(report.max_rpm or 0.0, 300.0 / 9.0, places=2)
        self.assertIn("超限前保持停止", " ".join(report.detail_lines()))
        self.assertIn(frames.CMD_SPEED, drive.control_log)
        self.assertFalse(drive.enabled)

    def test_hold_json_and_default_hz(self):
        args = build_parser().parse_args(["hold"])
        self.assertEqual(args.hz, 50.0)
        self.assertEqual(args.limit_iq, 0.0)
        self.assertIsNone(args.seconds)
        result, _, _, _ = self._run(
            ["hold", "--sec", "0.12", "--ramp", "0.05", "--decel-rpm-s", "480"]
        )
        out = io.StringIO()
        JsonRenderer(out, io.StringIO()).render(result)
        payload = json.loads(out.getvalue())
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["kind"], "hold")
        self.assertNotIn("decay_rpm_s", payload)
        self.assertNotIn("ramp_s", payload)
        self.assertEqual(payload["limit_iq_a"], 0.0)
        self.assertAlmostEqual(payload["max_rpm"], 300.0 / 9.0, places=2)
        self.assertEqual(payload["res"]["start"], 0)
        self.assertEqual(payload["res"]["command"], 0)
        self.assertEqual(payload["res"]["zero"], 0)
        self.assertTrue(payload["samples"])
        self.assertTrue(all(s["cmd_mode"] in (None, "speed") for s in payload["samples"]))
        self.assertTrue(any(s["cmd_mode"] == "speed" for s in payload["samples"]))

    def test_float(self):
        result, drive, _, _ = self._run(
            ["float", "--sec", "0.12", "--ramp", "0.05", "--decel-rpm-s", "480"]
        )
        report = result.report
        self.assertTrue(report.ok, report.error)
        self.assertEqual(report.kind, "float")
        self.assertEqual(report.decay_rpm_s, 5)
        self.assertIsNotNone(report.feedback.torque_nm)
        self.assertIn(frames.CMD_TORQUE, drive.control_log)
        self.assertFalse(drive.enabled)

    def test_float_json_and_default_hz(self):
        args = build_parser().parse_args(["float"])
        self.assertEqual(args.hz, 100.0)
        self.assertIsNone(args.seconds)
        result, _, _, _ = self._run(
            ["float", "--sec", "0.12", "--ramp", "0.05", "--decel-rpm-s", "480"]
        )
        out = io.StringIO()
        JsonRenderer(out, io.StringIO()).render(result)
        payload = json.loads(out.getvalue())
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["kind"], "float")
        self.assertEqual(payload["decay_rpm_s"], 5)
        self.assertAlmostEqual(payload["max_rpm"], 300.0 / 9.0, places=2)
        self.assertEqual(payload["res"]["start"], 0)
        self.assertEqual(payload["res"]["command"], 0)
        self.assertEqual(payload["res"]["zero"], 0)
        self.assertTrue(payload["samples"])
        self.assertEqual(payload["samples"][1]["cmd_mode"], "torque")
        self.assertEqual(payload["samples"][1]["cmd"], 0.0)

    def test_raw(self):
        result, _, _, _ = self._run(["raw", "--hex", "84 00 11 00 00 00 00 00"])
        self.assertIsInstance(result, RawResult)
        self.assertEqual(result.exchange.reply_hex, "84 00 11 00 09 00 00 00")

    def test_removed_flags_are_rejected(self):
        for argv in (
            ["spin", "--rpm", "30", "--sec", "1", "--run"],
            ["spin", "--rpm", "30", "--sec", "1", "--sim"],
            ["status", "--dry-run"],
            ["safety"],
            ["plan", "speed", "--rpm", "30", "--duration", "200"],
        ):
            with self.subTest(argv=argv):
                with self.assertRaises(SystemExit):
                    with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                        cli_main(argv)

    def test_missing_arguments_are_usage_errors(self):
        for argv in (
            ["spin", "--rpm", "30"],
            ["spin", "--sec", "1"],
            ["move"],
            ["move", "--rad", "1", "--deg", "5"],
            ["torque"],
            ["raw"],
        ):
            with self.subTest(argv=argv):
                with self.assertRaises(SystemExit):
                    with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                        cli_main(argv)


class RendererTest(unittest.TestCase):
    def test_text_renderer_formats_readings_and_meta(self):
        reading = Reading(
            "fault",
            "异常状态",
            0,
            "",
            Exchange(
                "获取异常",
                frames.encode_get_fault(),
                bytes.fromhex("B2 00 00 00 00 00 00 00"),
                1.23,
            ),
            "无异常",
            "hex2",
        )
        out = io.StringIO()
        renderer = TextRenderer(out, show_frames=True, verbose=False)
        renderer.meta("[链路] fake")
        renderer.render(ReadingsResult([reading]))
        text = out.getvalue()
        self.assertIn("[链路] fake", text)
        self.assertIn("异常状态 = 0x00", text)
        self.assertIn("请求帧", text)
        self.assertIn("共 1 项: 已发送 1, 失败 0", text)

    def test_text_renderer_formats_write_and_stop(self):
        ack = Ack(
            frames.CMD_REFRESH_CONFIG,
            0,
            Exchange(
                "刷新配置",
                frames.encode_refresh_config(),
                bytes([0x82, 0, 0, 0, 0, 0, 0, 0]),
                0.5,
            ),
        )
        out = io.StringIO()
        renderer = TextRenderer(out)
        renderer.render(WriteResult(what="刷新配置", ack=ack))
        self.assertIn("刷新配置", out.getvalue())
        self.assertIn("RES = 0x00(成功)", out.getvalue())
        self.assertIn("提示", out.getvalue())
        out = io.StringIO()
        TextRenderer(out).render(StopResult(ack=ack, rpm_after=1.5))
        self.assertIn("0x92 停止: RES = 0x00(成功)", out.getvalue())
        self.assertIn("停止后输出轴转速: 1.500 RPM", out.getvalue())

    def test_json_renderer_puts_meta_on_stderr_and_uses_null_presenter(self):
        out, err = io.StringIO(), io.StringIO()
        renderer = JsonRenderer(out, err)
        renderer.meta("[链路] fake")
        self.assertIsInstance(renderer.event_presenter(), NullPresenter)
        renderer.render(ReadingsResult([]))
        self.assertIn("[链路] fake", err.getvalue())
        payload = json.loads(out.getvalue())
        self.assertEqual(payload, {"ok": True, "readings": []})

    def test_renderers_format_errors(self):
        out, err = io.StringIO(), io.StringIO()
        TextRenderer(out, error_stream=err).render_error(
            "无应答", "timeout", EXIT_PROTOCOL
        )
        self.assertEqual(out.getvalue(), "")
        self.assertIn("[无应答] timeout", err.getvalue())

        out, err = io.StringIO(), io.StringIO()
        JsonRenderer(out, err).render_error("无应答", "timeout", EXIT_PROTOCOL)
        payload = json.loads(out.getvalue())
        self.assertFalse(payload["ok"])
        self.assertEqual(payload["error"]["title"], "无应答")
        self.assertEqual(payload["error"]["exit_code"], EXIT_PROTOCOL)

    def test_terminal_presenter_renders_typed_events(self):
        out = io.StringIO()
        presenter = TerminalPresenter(out)
        feedback = Feedback(
            command=frames.CMD_SPEED,
            res_code=0,
            temp_c=36,
            pos_int=0,
            pos_rad=0.0,
            speed_int=2048,
            speed_rad_s=0.0,
            torque_int=2048,
            torque_nm=0.0,
        )
        events = [
            PlanStarted("速度模式: 目标 20 RPM"),
            Neutralize(res=0, mode=CommandMode.SPEED),
            Enable(res=0),
            CommandSent(feedback=feedback, t0=0.0),
            SampleTaken(Sample(t=0.0, rpm=0.0, angle_rad=0.0, temp_c=36.0, iq_a=0.0)),
            HoldModeStarted(limit_iq_a=1.5, max_rpm=10.0, hz=50.0),
            FloatModeStarted(decay_rpm_s=5.0, max_rpm=20.0, hz=100.0),
            FloatStateChanged(state="decay", rpm=12.3),
            Decel(mode=CommandMode.SPEED, seconds=0.5, from_rpm=20.0, rate_rpm_s=120.0),
            Settled(feedback=feedback),
            Stopped(stop_res=(0,), fault_after=0),
        ]
        for event in events:
            presenter(event)
        text = out.getvalue()
        self.assertIn("[运动] 速度模式", text)
        self.assertIn("0x94 速度 0 覆盖残留指令: RES = 0x00", text)
        self.assertIn("0x91 启动: RES = 0x00", text)
        self.assertIn("指令应答: RES = 0x00", text)
        self.assertIn("静止保持模式", text)
        self.assertIn("零重力漂浮模式", text)
        self.assertIn("零重力: 检测到外力消失", text)
        self.assertIn("缓停止 0.50 s", text)
        self.assertIn("0x94 速度 回零", text)
        self.assertIn("0x92 停止: RES = 0x00; 复检异常码 0x00", text)


if __name__ == "__main__":
    unittest.main()
