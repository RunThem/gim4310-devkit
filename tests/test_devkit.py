"""devkit 自检: 帧布局, 安全闸门, 协议闸门, 控制 API, 模拟器闭环, CLI 冒烟.

全部离线运行, 不打开 CAN 适配器, 不发送任何真实帧. 模块导入时置位 GIM_DEVKIT_NO_HARDWARE,
任何试图打开真实适配器的代码路径都会立即报错.
"""

from __future__ import annotations

import io
import json
import math
import os
import struct
import time
import unittest
from contextlib import redirect_stderr, redirect_stdout

os.environ.setdefault("GIM_DEVKIT_NO_HARDWARE", "1")  # 必须先于 devkit 导入

from devkit import frames  # noqa: E402
from devkit.cli import main as cli_main
from devkit.client import GimClient
from devkit.errors import (
    ConfigError,
    FaultActiveError,
    LinkStateError,
    NoReplyError,
    ProtocolError,
    ResponseError,
    SafetyViolation,
    TransportError,
)
from devkit.models import CONFIG_INT, ModelParams, config_position_to_rad, describe_fault
from devkit.safety import (
    COMMAND_RISK,
    DISCOVERY_PROBES,
    MIT_FAULT_QUERY,
    PROBE_READ_FAULT,
    PROBE_READ_PROTOCOL,
    Limits,
    Risk,
    assert_read_only,
    classify,
    is_mit_safe,
    sanitize_limits,
    with_mit_zero_tail,
)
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

    def test_every_command_above_read_is_rejected_by_read_only_gate(self):
        for cmd, risk in COMMAND_RISK.items():
            if risk > Risk.READ:
                with self.assertRaises(SafetyViolation):
                    assert_read_only(bytes([cmd] + [0] * 7))

    def test_stop_and_abort_are_allowed_at_every_level(self):
        """急停永远不必解锁: SAFETY 级低于默认的 READ 级."""
        self.assertLess(Risk.SAFETY, Risk.READ)
        guard = GuardedTransport(RecordingTransport())
        guard.send(0x01, frames.encode_stop())
        guard.send(0x01, frames.encode_abort())
        self.assertEqual(len(guard.rejected), 0)
        with self.assertRaises(SafetyViolation):
            guard.send(0x01, frames.encode_clear_fault())

    def test_mit_zero_tail_only_applies_to_safety_commands(self):
        self.assertEqual(
            with_mit_zero_tail(frames.encode_stop()),
            bytes.fromhex("92 00 00 00 00 00 08 00"),
        )
        self.assertTrue(is_mit_safe(with_mit_zero_tail(frames.encode_clear_fault())))
        # 零力矩尾不降低风险等级: 消异常仍需 WRITE 级
        self.assertEqual(classify(with_mit_zero_tail(frames.encode_clear_fault())), Risk.WRITE)
        # 标准安全帧尾部全零, 在 MIT 下是满负力矩, 不算 MIT 安全
        self.assertFalse(is_mit_safe(frames.encode_stop()))
        self.assertFalse(is_mit_safe(frames.encode_get_version()))
        # 控制帧的尾部是时长, 不得被改写
        frame = frames.encode_speed_control(30, 500)
        self.assertEqual(with_mit_zero_tail(frame), frame)
        self.assertFalse(is_mit_safe(frame))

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
        # 手册示例把位置中点写成 `80 00`(按其公式 = 0x8000); 实机为低字节在前, 故解出 0x0080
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
        """实机采样(docs/05 §2): 位置按手册公式解出 -6.4727 / +5.3462 rad, 与指标 0x13
        (5.4932 / 6.1278 rad)不符; 低字节在前则为 5.4923 / 6.1244 rad."""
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
        self.client.connect()  # 协议闸门: 未确认 GIM 之前客户端不发任何标准帧

    def tearDown(self):
        self.client.close()

    def test_connect_sent_only_safe_probe_first(self):
        self.assertEqual(self.client.protocol, "gim")
        self.assertEqual(bytes(self.transport.sent[0].data), PROBE_READ_PROTOCOL)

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
        before = len(self.transport.sent)
        with self.assertRaises(FaultActiveError):
            self.client.ensure_no_fault()
        self.assertEqual(len(self.transport.sent), before + 1)
        with self.assertRaises(FaultActiveError):
            self.client.snapshot()

    def test_dry_run_never_sends(self):
        transport = SimulatedTransport(self.drive)
        client = GimClient(transport, self.drive.drive_id, dry_run=True)
        reading = client.read_version()
        self.assertFalse(reading.sent)
        self.assertEqual(transport.sent, [])
        self.assertIn("dry-run", reading.note)

    def test_dry_run_snapshot_does_not_touch_bus(self):
        transport = SimulatedTransport(self.drive)
        client = GimClient(transport, self.drive.drive_id, dry_run=True)
        readings = client.snapshot()
        self.assertEqual(transport.sent, [])
        self.assertTrue(all(not r.sent for r in readings))

    def test_client_wraps_transport_in_guard(self):
        with self.assertRaises(SafetyViolation):
            self.client._transport.send(0x01, frames.encode_start())
        self.assertEqual(self.drive.control_log, [])


class ControlApiTest(unittest.TestCase):
    """控制与写入 API 在模拟器上的闭环: 授权等级, 限值校验, 协议闸门后的收发."""

    def _client(self, drive: MockGimDrive, permission: Risk, **kwargs) -> GimClient:
        transport = SimulatedTransport(drive)
        client = GimClient(
            transport,
            drive.drive_id,
            dry_run=False,
            timeout_s=0.02,
            permission=permission,
            **kwargs,
        )
        self.addCleanup(client.close)
        return client

    def test_connect_reads_reply_id_and_model_from_drive(self):
        drive = MockGimDrive()
        drive.configs[(0x00, 0x13)] = 0x55  # 应答 ID 与电驱 ID 不同
        client = self._client(drive, Risk.READ)

        info = client.connect()

        self.assertEqual(info.protocol, "gim")
        self.assertEqual(info.protocol_value, 0)
        self.assertEqual(client.host_id, 0x55)
        self.assertAlmostEqual(info.model.gear_ratio, 9.0)
        # 第一帧必须是两种协议下都安全的探针
        first = client._transport._inner.sent[0].data
        self.assertEqual(bytes(first), PROBE_READ_PROTOCOL)
        # 后续只读帧按 0x55 过滤应答
        self.assertEqual(client.read_config(0x00, 0x11).value, 9)

    def test_explicit_host_id_skips_auto_read(self):
        drive = MockGimDrive()
        drive.configs[(0x00, 0x13)] = 0x55
        client = self._client(drive, Risk.READ, host_id=0x55)
        client.connect()
        self.assertEqual(client.host_id, 0x55)
        sent = [bytes(f.data) for f in client._transport._inner.sent]
        self.assertNotIn(frames.encode_read_config(0x00, 0x13), sent)

    def test_read_level_rejects_every_call_above_read(self):
        drive = MockGimDrive()
        client = self._client(drive, Risk.READ)
        client.connect()
        before = len(client._transport._inner.sent)

        for call in (
            client.start,
            client.clear_fault,
            client.refresh_config,
            client.reset_config,
            lambda: client.calibrate(0),
            client.upgrade_mode,
            lambda: client.speed(30, 200),
            lambda: client.position(0.1, 200),
            lambda: client.torque(0.05, 200),
            lambda: client.write_config(0x00, 0x11, 11),
            lambda: client.write_param(0x04, 5),
            lambda: client.send_raw(frames.encode_start()),
        ):
            with self.subTest(call=call):
                with self.assertRaises(SafetyViolation):
                    call()

        self.assertEqual(len(client._transport._inner.sent), before)
        self.assertEqual(drive.control_log, [])
        # 停止/中止是唯一例外: 任何等级都可发
        self.assertTrue(client.stop().ok)
        self.assertTrue(client.abort().ok)
        self.assertEqual(drive.control_log, [0x92, 0x97])

    def test_speed_and_torque_limits_enforced_before_send(self):
        drive = MockGimDrive()
        client = self._client(drive, Risk.MOTION)
        client.connect()
        before = len(client._transport._inner.sent)

        with self.assertRaises(ConfigError):
            client.speed(301, 200)
        with self.assertRaises(ConfigError):
            client.speed(-301, 200)
        with self.assertRaises(ConfigError):
            client.speed(30, 0)
        with self.assertRaises(ConfigError):
            client.speed(30, 30_001)
        with self.assertRaises(ConfigError):
            client.torque(1.01, 200)
        self.assertEqual(len(client._transport._inner.sent), before)
        self.assertEqual(drive.control_log, [])

    def test_speed_roundtrip_and_feedback(self):
        drive = MockGimDrive()
        client = self._client(drive, Risk.MOTION)
        client.connect()

        # 未使能时速度帧照样 RES=0, 但被保存而不执行(实机行为)
        pending = client.speed(30, 300)
        self.assertEqual(pending.res_code, 0)
        drive._advance(time.monotonic() + 0.2)
        self.assertEqual(drive.rpm, 0.0)
        self.assertTrue(client.start().ok)
        drive._advance(time.monotonic() + 0.2)  # 使能瞬间执行保存的 30 RPM
        self.assertAlmostEqual(drive.rpm, 30.0, delta=2.0)
        feedback = client.speed(30, 300)
        self.assertEqual(feedback.res_code, 0)
        self.assertEqual(feedback.command, frames.CMD_SPEED)

        drive._advance(time.monotonic() + 0.2)
        self.assertAlmostEqual(drive.rpm, 30.0, delta=2.0)
        self.assertAlmostEqual(client.read_indicator(0x14).value, drive.rpm, places=3)

        self.assertTrue(client.stop().ok)
        self.assertFalse(drive.enabled)
        self.assertEqual(drive.control_log, [0x94, 0x91, 0x94, 0x92])

    def test_position_and_torque_requests(self):
        drive = MockGimDrive()
        client = self._client(drive, Risk.MOTION)
        client.connect()
        client.start()
        fb = client.position(0.5, 500)
        self.assertEqual(fb.res_code, 0)
        self.assertEqual(drive.mode, "position")
        fb = client.torque(0.02, 150)
        self.assertEqual(fb.res_code, 0)
        self.assertEqual(drive.mode, "torque")
        self.assertTrue(client.abort().ok)
        self.assertEqual(drive.mode, "torque")  # 0x97 中止不停车(实机定案)
        self.assertTrue(client.stop().ok)
        self.assertEqual(drive.mode, "")
        self.assertFalse(drive.enabled)

    def test_duration_expiry_does_not_stop_motion(self):
        """实机定案: Duration 到期不停车, 只有 0x92 能停."""
        drive = MockGimDrive()
        client = self._client(drive, Risk.MOTION)
        client.connect()
        client.start()
        client.speed(30, 300)
        drive._advance(time.monotonic() + 1.0)
        self.assertAlmostEqual(drive.rpm, 30.0, delta=0.5)  # 300 ms 早已到期, 仍在转
        client.abort()
        drive._advance(time.monotonic() + 0.5)
        self.assertAlmostEqual(drive.rpm, 30.0, delta=0.5)
        client.stop()
        self.assertEqual(drive.rpm, 0.0)

    def test_write_config_persists_and_readonly_item_is_refused(self):
        drive = MockGimDrive()
        client = self._client(drive, Risk.WRITE)
        client.connect()

        ack = client.write_config(0x00, 0x11, 11)
        self.assertTrue(ack.ok)
        self.assertEqual(client.read_config(0x00, 0x11).value, 11)
        self.assertTrue(client.write_param(0x04, 7).ok)
        self.assertEqual(client.read_param(0x04).value, 7)
        self.assertTrue(client.refresh_config().ok)
        self.assertTrue(client.clear_fault().ok)

        with self.assertRaises(ConfigError):
            client.write_config(0x00, 0x15, 1)  # 断电位置: 只读寄存器

    def test_link_config_needs_destructive_and_grant_only_raises(self):
        drive = MockGimDrive()
        drive.configs[(0x00, 0x13)] = 0x55  # 应答 ID 独立于电驱 ID, 与实机一致
        client = self._client(drive, Risk.WRITE)
        client.connect()

        for conf_type, conf_id in ((0x00, 0x12), (0x00, 0x18), (0x00, 0x1C), (0x00, 0x14)):
            with self.subTest(conf_id=conf_id):
                with self.assertRaises(SafetyViolation):
                    client.write_config(conf_type, conf_id, 1)
        self.assertEqual(drive.control_log, [])

        client.grant(Risk.DESTRUCTIVE)
        client.grant(Risk.READ)  # 只能升不能降
        self.assertEqual(client.permission, Risk.DESTRUCTIVE)
        self.assertTrue(client.write_config(CONFIG_INT, 0x12, 0x05).ok)
        self.assertEqual(drive.drive_id, 0x05)
        with self.assertRaises(NoReplyError):  # 旧 ID 已无设备
            client.read_config(0x00, 0x11)
        client.drive_id = 0x05
        self.assertEqual(client.read_config(0x00, 0x11).value, 9)

    def test_destructive_calls(self):
        drive = MockGimDrive()
        client = self._client(drive, Risk.WRITE)
        client.connect()

        for call in (client.reset_config, lambda: client.calibrate(0), client.upgrade_mode):
            with self.assertRaises(SafetyViolation):
                call()

        client.grant(Risk.DESTRUCTIVE)
        self.assertTrue(client.calibrate(0).ok)  # 应答首字节 0xB4 也能匹配
        self.assertTrue(client.reset_config().ok)
        self.assertEqual(drive.configs, MockGimDrive().configs)

        exchange = client.upgrade_mode()
        self.assertTrue(exchange.sent)
        self.assertIsNone(exchange.reply)
        self.assertTrue(drive.in_bootloader)
        with self.assertRaises(NoReplyError):
            client.read_version()

    def test_fault_state_allows_only_clear_fault(self):
        drive = MockGimDrive()
        drive.fault_no = 0x10
        client = self._client(drive, Risk.MOTION)

        info = client.connect()  # 闸门无应答 -> unknown
        self.assertEqual(info.protocol, "unknown")
        with self.assertRaises(LinkStateError):
            client.start()
        with self.assertRaises(LinkStateError):
            client.read_version()
        with self.assertRaises(NoReplyError):  # stop 放行但重试 3 次均无应答
            client.stop()
        self.assertEqual(drive.control_log[-3:], [0x92, 0x92, 0x92])
        # 异常态下电驱仍应答 B2: 用 MIT 安全探针读到具体异常码
        self.assertEqual(client.read_fault().value, 0x10)
        # 协议未确认时上总线的全部帧都带 MIT 零力矩尾
        for frame in client._transport._inner.sent[2:]:
            data = bytes(frame.data)
            self.assertEqual(data[6:8], b"\x08\x00", frames.hexdump(data))
        with self.assertRaises(LinkStateError):
            client.read_version()  # 标准只读帧在协议未确认时不上总线

        with self.assertRaises(SafetyViolation):  # 消异常仍是 WRITE 级, 零力矩尾不降低授权要求
            client.clear_fault()
        client.grant(Risk.WRITE)
        self.assertTrue(client.clear_fault().ok)
        self.assertEqual(drive.fault_no, 0)
        client.connect()
        self.assertEqual(client.protocol, "gim")
        self.assertTrue(client.start().ok)

    def test_send_raw_is_classified(self):
        drive = MockGimDrive()
        client = self._client(drive, Risk.WRITE)
        client.connect()
        exchange = client.send_raw(frames.encode_read_param(0x04))
        self.assertTrue(exchange.sent)
        self.assertEqual(frames.decode_param_value(exchange.reply), 200)
        with self.assertRaises(SafetyViolation):
            client.send_raw(frames.encode_reset_config())
        with self.assertRaises(SafetyViolation):
            client.send_raw(bytes([0x00] + [0] * 7))


class ProtocolGateTest(unittest.TestCase):
    def _client(self, drive: MockGimDrive, permission: Risk = Risk.DESTRUCTIVE) -> GimClient:
        transport = SimulatedTransport(drive)
        client = GimClient(transport, drive.drive_id, dry_run=False, timeout_s=0.02, permission=permission)
        self.addCleanup(client.close)
        return client

    def _sent(self, client: GimClient) -> list[bytes]:
        return [bytes(f.data) for f in client._transport._inner.sent]

    def test_mit_mode_rejects_every_gim_frame_even_when_enabled(self):
        drive = MockGimDrive()
        drive.configs[(0x00, 0x1C)] = 1
        drive.enabled = True  # 已使能的 MIT 电驱对任何帧都回 6 字节状态帧
        client = self._client(drive)

        info = client.connect()
        self.assertEqual(info.protocol, "mit")
        self.assertIsNone(info.model)
        self.assertEqual(self._sent(client), [PROBE_READ_PROTOCOL, MIT_FAULT_QUERY])

        for call in (client.start, client.stop, client.read_version, client.reset_config):
            with self.subTest(call=call):
                with self.assertRaises(LinkStateError) as ctx:
                    call()
                self.assertEqual(ctx.exception.protocol, "mit")
        self.assertEqual(self._sent(client), [PROBE_READ_PROTOCOL, MIT_FAULT_QUERY])

    def test_unknown_protocol_only_passes_mit_safe_frames(self):
        drive = MockGimDrive()
        client = self._client(drive)
        client.protocol = "unknown"

        self.assertTrue(client.stop().ok)
        self.assertTrue(client.abort().ok)
        self.assertTrue(client.clear_fault().ok)
        self.assertEqual(self._sent(client), [
            bytes.fromhex("92 00 00 00 00 00 08 00"),
            bytes.fromhex("97 00 00 00 00 00 08 00"),
            bytes.fromhex("B3 00 00 00 00 00 08 00"),
        ])
        with self.assertRaises(LinkStateError):
            client.read_version()  # 标准只读帧在协议未确认时被闸门拦下, 不上总线
        for call in (client.start, client.reset_config):
            with self.assertRaises(LinkStateError) as ctx:
                call()
        self.assertEqual(ctx.exception.protocol, "unknown")
        self.assertEqual(len(self._sent(client)), 3)

    def test_unknown_protocol_fault_probe_is_mit_safe(self):
        drive = MockGimDrive()
        client = self._client(drive)
        client.protocol = "unknown"

        reading = client.read_fault()

        self.assertEqual(reading.value, 0)
        self.assertEqual(self._sent(client), [PROBE_READ_FAULT])
        self.assertTrue(is_mit_safe(PROBE_READ_FAULT))
        # 探针在 MIT 位域下: KP = 0, KD = 0, 力矩码 0x800
        b = PROBE_READ_FAULT
        kp = ((b[3] & 0x0F) << 8) | b[4]
        kd = (b[5] << 4) | (b[6] >> 4)
        t = ((b[6] & 0x0F) << 8) | b[7]
        self.assertEqual((kp, kd, t), (0, 0, 0x800))

    def test_confirmed_gim_uses_standard_frames(self):
        drive = MockGimDrive()
        client = self._client(drive, Risk.WRITE)
        client.connect()
        client.stop()
        client.clear_fault()
        self.assertEqual(self._sent(client)[-2:], [
            bytes.fromhex("92 00 00 00 00 00 00 00"),
            bytes.fromhex("B3 00 00 00 00 00 00 00"),
        ])

    def test_raw_safety_frame_gets_zero_tail_when_unknown(self):
        drive = MockGimDrive()
        client = self._client(drive)
        client.protocol = "unknown"

        exchange = client.send_raw(frames.encode_stop())

        self.assertEqual(exchange.request, with_mit_zero_tail(frames.encode_stop()))
        with self.assertRaises(LinkStateError):
            client.send_raw(frames.encode_get_version())

    def test_gim_confirmed_by_protocol_config(self):
        drive = MockGimDrive()
        client = self._client(drive)
        client.connect()
        self.assertEqual(client.protocol, "gim")
        self.assertEqual(self._sent(client)[0], PROBE_READ_PROTOCOL)


class NoReplyTest(unittest.TestCase):
    def test_timeout_raises_and_retries_once(self):
        transport = RecordingTransport()
        client = GimClient(transport, 0x01, dry_run=False, timeout_s=0.02, retries=0)
        client.protocol = "gim"  # 协议已确认, 才会真正发送
        with self.assertRaises(NoReplyError):
            client.read_version()
        self.assertEqual(len(transport.sent), 1)

    def test_timeout_retries_default_twice(self):
        transport = RecordingTransport()
        client = GimClient(transport, 0x01, dry_run=False, timeout_s=0.02)
        client.protocol = "gim"
        with self.assertRaises(NoReplyError) as ctx:
            client.read_version()
        self.assertEqual(len(transport.sent), 3)
        self.assertEqual(ctx.exception.attempts, 3)


class CliSmokeTest(unittest.TestCase):
    """全部走 `--sim` 或 `--dry-run`, 不打开适配器."""

    def _run(self, argv: list[str]) -> tuple[int, str, str]:
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = cli_main(argv)
        return code, out.getvalue(), err.getvalue()

    def test_status_on_simulator(self):
        code, out, _ = self._run(["status", "--sim"])
        self.assertEqual(code, 0)
        self.assertIn("模拟器", out)
        self.assertIn("异常状态 = 0x00", out)
        self.assertIn("协议=GIM", out)

    def test_status_json_is_parseable(self):
        code, out, err = self._run(["status", "--sim", "--json"])
        self.assertEqual(code, 0)
        payload = json.loads(out)
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["readings"][0]["key"], "fault")
        self.assertIn("[链路]", err)  # 元信息走 stderr, stdout 只有 JSON

    def test_defaults_need_no_arguments(self):
        code, out, _ = self._run(["version", "--dry-run"])
        self.assertEqual(code, 0)
        self.assertIn("ID=0x201", out)
        self.assertIn("B1 00 00 00 00 00 00 00", out)
        self.assertIn("dry-run 未发送", out)

    def test_dry_run_does_not_need_sim_or_hardware(self):
        code, out, _ = self._run(["config", "get", "gear", "--dry-run"])
        self.assertEqual(code, 0)
        self.assertIn("84 00 11 00 00 00 00 00", out)

    def test_spin_on_simulator(self):
        code, out, _ = self._run(["spin", "--rpm", "30", "--seconds", "0.5", "--sim", "--run", "--countdown", "0"])
        self.assertEqual(code, 0, out)
        self.assertIn("[结果] 正常", out)
        self.assertIn("0x91 启动: RES = 0x00", out)
        self.assertIn("0x92 停止: RES = 0x00", out)

    def test_motion_without_run_is_refused(self):
        for argv in (
            ["spin", "--rpm", "30", "--seconds", "1", "--sim"],
            ["move", "--rad", "1", "--sim"],
            ["jog", "--deg", "15", "--sim"],
            ["torque", "--nm", "0.05", "--sim"],
            ["raw", "--hex", "91 00 00 00 00 00 00 00", "--sim"],
        ):
            with self.subTest(argv=argv):
                code, out, err = self._run(argv)
                self.assertEqual(code, 4)
                self.assertIn("--run", err)

    def test_motion_dry_run_prints_plan_without_countdown_or_bus(self):
        code, out, _ = self._run(["spin", "--rpm", "30", "--seconds", "2", "--dry-run"])
        self.assertEqual(code, 0)
        self.assertIn("[计划]", out)
        self.assertIn("94 00 00 F0 41 D0 07 00", out)
        self.assertIn("停止 x2", out)
        self.assertNotIn("[结果]", out)

    def test_motion_over_limit_is_usage_error(self):
        code, out, err = self._run(["spin", "--rpm", "400", "--seconds", "1", "--sim", "--run"])
        self.assertEqual(code, 2)
        self.assertIn("超过上限 300 RPM", err)
        code, out, err = self._run(["spin", "--rpm", "400", "--seconds", "1", "--sim", "--run", "--max-rpm", "0"])
        self.assertEqual(code, 2)
        self.assertIn("必须为正数", err)
        # 解锁开关只能把上限提到硬上限, 不能突破
        self.assertEqual(sanitize_limits(max_rpm=600).max_rpm, 500)
        self.assertEqual(sanitize_limits(max_duration_s=9999).max_duration_s, 120)
        self.assertEqual(sanitize_limits(max_torque_nm=50).max_torque_nm, 2)

    def test_move_requires_one_target(self):
        for argv in (["move", "--sim", "--run"], ["move", "--rad", "1", "--deg", "5", "--sim", "--run"]):
            with self.subTest(argv=argv):
                with self.assertRaises(SystemExit):
                    with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                        cli_main(argv)

    def test_config_get_by_alias_and_id(self):
        code, out, _ = self._run(["config", "get", "gear", "--sim"])
        self.assertEqual(code, 0)
        self.assertIn("减速比 = 9", out)
        code, out, _ = self._run(["config", "get", "1/0x03", "--sim"])
        self.assertEqual(code, 0)
        self.assertIn("转矩常数 = 0.45", out)

    def test_config_set_needs_yes(self):
        code, _, err = self._run(["config", "set", "gear", "11", "--sim"])
        self.assertEqual(code, 4)
        self.assertIn("--yes", err)
        code, out, _ = self._run(["config", "set", "gear", "11", "--sim", "--yes"])
        self.assertEqual(code, 0)
        self.assertIn("回读: 11", out)

    def test_link_config_needs_phrase(self):
        code, _, err = self._run(["config", "set", "id", "5", "--sim", "--yes"])
        self.assertEqual(code, 4)
        self.assertIn("RELINK", err)
        code, out, _ = self._run(["config", "set", "id", "5", "--sim", "--yes", "--confirm", "RELINK"])
        self.assertEqual(code, 0)
        self.assertIn("回读: 5", out)

    def test_config_reset_needs_exact_phrase(self):
        code, _, err = self._run(["config", "reset", "--sim", "--yes", "--confirm", "reset"])
        self.assertEqual(code, 4)
        code, out, _ = self._run(["config", "reset", "--sim", "--yes", "--confirm", "RESET"])
        self.assertEqual(code, 0)
        self.assertIn("RES = 0x00", out)

    def test_param_set_and_dump(self):
        code, out, _ = self._run(["param", "set", "0x04", "5", "--sim", "--yes"])
        self.assertEqual(code, 0)
        self.assertIn("回读: 5", out)
        code, out, _ = self._run(["param", "dump", "--sim"])
        self.assertEqual(code, 0)
        self.assertIn("位置环 KP", out)

    def test_stop_and_clear(self):
        code, out, _ = self._run(["stop", "--sim"])
        self.assertEqual(code, 0)
        self.assertIn("0x92 停止: RES = 0x00", out)
        code, _, err = self._run(["clear", "--sim"])
        self.assertEqual(code, 4)
        code, out, _ = self._run(["clear", "--sim", "--yes"])
        self.assertEqual(code, 0)
        self.assertIn("清除后异常码: 0x00", out)

    def test_safety_and_list_commands(self):
        code, out, _ = self._run(["safety"])
        self.assertEqual(code, 0)
        self.assertIn("--run", out)
        self.assertIn("RELINK", out)
        self.assertIn("CALIBRATE", out)
        code, out, _ = self._run(["list", "commands"])
        self.assertEqual(code, 0)
        self.assertIn("0x92", out)
        self.assertIn("安全", out)

    def test_monitor_json(self):
        code, out, _ = self._run(["monitor", "--sim", "--seconds", "0.1", "--hz", "50", "--json"])
        self.assertEqual(code, 0)
        payload = json.loads(out)
        self.assertTrue(payload["rows"])
        self.assertIn("0x14", payload["rows"][0])

    def test_discover_dry_run(self):
        code, out, _ = self._run(["discover", "--dry-run"])
        self.assertEqual(code, 0)
        self.assertIn("84 00 00 00 00 00 08 00", out)
        self.assertIn("不会打开适配器", out)

    def test_plan_reports_risk(self):
        code, out, _ = self._run(["plan", "torque", "--nm", "0.1", "--duration", "200"])
        self.assertEqual(code, 0)
        self.assertIn("93 CD CC CC 3D C8 00 00", out)
        self.assertIn("运动级", out)

    def test_decode_feedback(self):
        code, out, _ = self._run([
            "decode", "--kind", "feedback", "--hex", "93 00 28 80 00 80 00 80",
            "--kt", "0.006", "--gear", "100",
        ])
        self.assertEqual(code, 0)
        self.assertIn("-126.56", out)

    def test_missing_value_is_usage_error(self):
        with self.assertRaises(SystemExit):
            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                cli_main(["spin", "--rpm", "30", "--dry-run"])


if __name__ == "__main__":
    unittest.main()
