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
from unittest import mock

from devkit import frames
from devkit.cli import build_parser, main as cli_main
from devkit.client import GimClient
from devkit.defaults import DEFAULT_CHANNEL, DEFAULT_INTERFACE, default_interface_channel
from devkit.errors import ConfigError, NoReplyError, ProtocolError, ResponseError, TransportError
from devkit.models import CONFIG_INT, ModelParams, config_position_to_rad, describe_fault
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
        indicator_reply = bytes.fromhex("B400000000000000")
        self.assertEqual(frames.res_code(indicator_reply), 0x00)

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
    """全部走假电驱, 不打开适配器."""

    def _run(self, argv: list[str], drive: MockGimDrive | None = None) -> tuple[int, str, str, MockGimDrive]:
        clock = VirtualClock()
        if drive is None:
            drive = MockGimDrive(clock=clock)

        def fake_build(args) -> GimClient:
            return GimClient(
                FakeTransport(drive, clock), drive.drive_id, timeout_s=0.05, retries=1, clock=clock
            )

        out, err = io.StringIO(), io.StringIO()
        with mock.patch("devkit.cli.build_client", fake_build), redirect_stdout(out), redirect_stderr(err):
            code = cli_main(argv)
        return code, out.getvalue(), err.getvalue(), drive

    def test_status(self):
        code, out, _, _ = self._run(["status"])
        self.assertEqual(code, 0)
        self.assertIn("[链路]", out)
        self.assertIn("异常状态 = 0x00", out)
        self.assertIn("固件版本", out)

    def test_status_json_is_parseable(self):
        code, out, err, _ = self._run(["status", "--json"])
        self.assertEqual(code, 0)
        payload = json.loads(out)
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["readings"][0]["key"], "fault")
        self.assertIn("[链路]", err)

    def test_link_options_work_before_and_after_subcommand(self):
        drive = MockGimDrive(drive_id=7)
        captured: dict[str, object] = {}

        def fake_build(args) -> GimClient:
            captured.update(vars(args))
            clock = VirtualClock()
            return GimClient(
                FakeTransport(drive, clock), drive.drive_id, timeout_s=0.05, retries=1, clock=clock
            )

        options = [
            "--id", "7", "--bitrate", "1M", "--channel", "can0", "--interface", "socketcan",
            "--timeout", "0.5", "--retries", "4", "--json", "--show-frames", "-v",
        ]
        for argv in (options + ["version"], ["version"] + options):
            with self.subTest(argv=argv):
                captured.clear()
                out, err = io.StringIO(), io.StringIO()
                with mock.patch("devkit.cli.build_client", fake_build), \
                        redirect_stdout(out), redirect_stderr(err):
                    code = cli_main(argv)
                self.assertEqual(code, 0, out.getvalue() + err.getvalue())
                self.assertEqual(captured["drive_id"], 7)
                self.assertEqual(captured["bitrate"], 1_000_000)
                self.assertEqual(captured["channel"], "can0")
                self.assertEqual(captured["interface"], "socketcan")
                self.assertEqual(captured["timeout"], 0.5)
                self.assertEqual(captured["retries"], 4)
                self.assertTrue(captured["json"])
                self.assertTrue(captured["show_frames"])
                self.assertTrue(captured["verbose"])

    def test_version_shows_request_frame(self):
        code, out, _, _ = self._run(["version", "--show-frames"])
        self.assertEqual(code, 0)
        self.assertIn("B1 00 00 00 00 00 00 00", out)
        self.assertIn("0x00010203", out)

    def test_config_get_by_alias_and_id(self):
        code, out, _, _ = self._run(["config", "get", "gear"])
        self.assertEqual(code, 0)
        self.assertIn("减速比 = 9", out)
        code, out, _, _ = self._run(["config", "get", "1/0x03"])
        self.assertEqual(code, 0)
        self.assertIn("转矩常数 = 0.45", out)

    def test_config_set_writes_and_reads_back(self):
        code, out, _, drive = self._run(["config", "set", "gear", "11"])
        self.assertEqual(code, 0)
        self.assertIn("回读: 11", out)
        self.assertEqual(drive.configs[(0x00, 0x11)], 11)

    def test_config_set_id_reads_back_with_new_id(self):
        code, out, _, drive = self._run(["config", "set", "id", "5"])
        self.assertEqual(code, 0)
        self.assertIn("回读: 5", out)
        self.assertEqual(drive.drive_id, 5)

    def test_config_reset(self):
        code, out, _, _ = self._run(["config", "reset"])
        self.assertEqual(code, 0)
        self.assertIn("RES = 0x00", out)

    def test_param_set_and_dump(self):
        code, out, _, _ = self._run(["param", "set", "0x04", "5"])
        self.assertEqual(code, 0)
        self.assertIn("回读: 5", out)
        code, out, _, _ = self._run(["param", "dump"])
        self.assertEqual(code, 0)
        self.assertIn("位置环 KP", out)

    def test_stop(self):
        code, out, _, _ = self._run(["stop"])
        self.assertEqual(code, 0)
        self.assertIn("0x92 停止: RES = 0x00", out)

    def test_spin(self):
        code, out, _, _ = self._run(["spin", "--rpm", "30", "--sec", "0.3"])
        self.assertEqual(code, 0, out)
        self.assertIn("[结果] 正常", out)
        self.assertIn("0x91 启动: RES = 0x00", out)
        self.assertIn("0x92 停止: RES = 0x00", out)
        self.assertIn("缓启动    0.30 s(按此需 0.50 s, 受运行时长限制)", out)
        self.assertIn("缓停止    0.50 s", out)
        self.assertIn("总耗时", out)

    def test_spin_ramp_flag(self):
        code, out, _, _ = self._run(["spin", "--rpm", "20", "--sec", "0.4", "--ramp", "0.1"])
        self.assertEqual(code, 0, out)
        self.assertIn("缓启动    0.17 s(120 RPM/s)", out)
        code, out, _, _ = self._run(["spin", "--rpm", "20", "--sec", "0.2", "--ramp", "0"])
        self.assertEqual(code, 0, out)
        self.assertIn("缓启动    不缓", out)

    def test_spin_accel_rate(self):
        code, out, _, _ = self._run(
            ["spin", "--rpm", "120", "--sec", "0.7", "--accel-rpm-s", "60", "--json"]
        )
        self.assertEqual(code, 0, out)
        payload = json.loads(out)
        self.assertEqual(payload["accel_rpm_s"], 60)
        self.assertAlmostEqual(payload["ramp_target_s"], 2.0, places=6)  # 120 RPM / 60 RPM/s
        self.assertAlmostEqual(payload["ramp_applied_s"], 0.7, places=6)  # 受运行时长截断

    def test_spin_json(self):
        code, out, _, _ = self._run(["spin", "--rpm", "30", "--sec", "0.3", "--json"])
        self.assertEqual(code, 0)
        payload = json.loads(out)
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["kind"], "spin")
        self.assertEqual(payload["ramp_s"], 0.5)
        self.assertAlmostEqual(payload["ramp_target_s"], 0.5, places=6)
        self.assertAlmostEqual(payload["ramp_applied_s"], 0.3, places=6)
        self.assertEqual(payload["accel_rpm_s"], 120)
        self.assertAlmostEqual(payload["decel_s"], 0.5, places=6)
        self.assertGreater(payload["total_s"], 0.3)
        self.assertEqual(payload["res"]["zero"], 0)
        self.assertEqual(payload["samples"][-1]["cmd"], 0.0)

    def test_move_and_jog(self):
        code, out, _, _ = self._run(["move", "--rad", "0.5", "--sec", "0.3"])
        self.assertEqual(code, 0, out)
        self.assertIn("[结果] 正常", out)
        code, out, _, _ = self._run(["jog", "--deg", "15", "--sec", "0.3"])
        self.assertEqual(code, 0, out)

    def test_torque(self):
        code, out, _, _ = self._run(["torque", "--nm", "0.02", "--sec", "0.2"])
        self.assertEqual(code, 0, out)
        self.assertNotIn("轴几乎没动", out)

    def test_torque_below_friction_prints_hint(self):
        code, out, _, _ = self._run(["torque", "--nm", "0.001", "--sec", "0.2", "--ramp", "0"])
        self.assertEqual(code, 0, out)
        self.assertIn("轴几乎没动", out)

    def test_hold(self):
        code, out, _, drive = self._run(
            ["hold", "--sec", "0.12", "--limit-iq-a", "1.5", "--ramp", "0.05",
             "--decel-rpm-s", "480"]
        )
        self.assertEqual(code, 0, out)
        self.assertIn("[结果] 正常", out)
        self.assertIn("静止保持模式", out)
        self.assertIn("静止保持  软件力极限 1.5 A, 速度上限", out)
        self.assertIn("超限前保持停止", out)
        self.assertIn("0x91 启动: RES = 0x00", out)
        self.assertIn("0x92 停止: RES = 0x00", out)
        self.assertIn(frames.CMD_SPEED, drive.control_log)
        self.assertFalse(drive.enabled)

    def test_hold_json_and_default_hz(self):
        args = build_parser().parse_args(["hold"])
        self.assertEqual(args.hz, 50.0)
        self.assertEqual(args.limit_iq, 0.0)
        self.assertIsNone(args.seconds)
        code, out, _, _ = self._run(
            ["hold", "--sec", "0.12", "--ramp", "0.05", "--decel-rpm-s", "480", "--json"]
        )
        self.assertEqual(code, 0, out)
        payload = json.loads(out)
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
        code, out, _, drive = self._run(
            ["float", "--sec", "0.12", "--ramp", "0.05", "--decel-rpm-s", "480"]
        )
        self.assertEqual(code, 0, out)
        self.assertIn("[结果] 正常", out)
        self.assertIn("零重力漂浮模式", out)
        self.assertIn("0x93 力矩 0 覆盖残留指令", out)
        self.assertIn("0x93 力矩 0 保持", out)
        self.assertIn("零重力    缓降 5 RPM/s", out)
        self.assertIn("0x92 停止: RES = 0x00", out)
        self.assertIn(frames.CMD_TORQUE, drive.control_log)
        self.assertFalse(drive.enabled)

    def test_float_json_and_default_hz(self):
        args = build_parser().parse_args(["float"])
        self.assertEqual(args.hz, 100.0)
        self.assertIsNone(args.seconds)
        code, out, _, _ = self._run(
            ["float", "--sec", "0.12", "--ramp", "0.05", "--decel-rpm-s", "480", "--json"]
        )
        self.assertEqual(code, 0, out)
        payload = json.loads(out)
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
        code, out, _, _ = self._run(["raw", "--hex", "84 00 11 00 00 00 00 00"])
        self.assertEqual(code, 0)
        self.assertIn("应答帧: 84 00 11 00 09 00 00 00", out)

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


if __name__ == "__main__":
    unittest.main()
