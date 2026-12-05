"""设备发现(discovery)的自检.

全部离线: 用 `SimulatedTransport` 冒充电驱, 不打开适配器, 不发送真实帧.
重点覆盖三件事:
1. 探针帧在 MIT 解析下力矩必须为零--这是"不驱动电机"的唯一保证;
2. 探针帧必须落在安全白名单里, 且标准 B1/B2 在 MIT 下的风险被显式记录;
3. 扫描/回读在模拟器上能定位到正确 ID, 且不会误命中其它 ID.
"""

from __future__ import annotations

import io
import os
import unittest
from contextlib import redirect_stdout

os.environ.setdefault("GIM_DEVKIT_NO_HARDWARE", "1")  # 必须先于 devkit 导入

from devkit import frames  # noqa: E402
from devkit.cli import main as cli_main
from devkit.discovery import (
    IDENTIFY_ITEMS,
    PROBES,
    Probe,
    TORQUE_NEUTRAL_INT,
    decode_config_reply,
    format_probe_table,
    identify,
    parse_id_range,
    scan,
)
from devkit.safety import DISCOVERY_PROBES, assert_read_only
from devkit.simulator import MockGimDrive, SimulatedTransport


def _mit_torque_code(frame: bytes) -> int:
    """MIT 解析下的 12 位力矩码."""
    return ((frame[6] & 0x0F) << 8) | frame[7]


def _mit_kp(frame: bytes) -> int:
    return ((frame[3] & 0x0F) << 8) | frame[4]


def _mit_kd(frame: bytes) -> int:
    return (frame[5] << 4) | (frame[6] >> 4)


class ProbeSafetyTest(unittest.TestCase):
    """探针帧的双协议语义--任何一条不成立, 整个方案就不安全."""

    def test_every_probe_is_zero_torque_under_mit(self) -> None:
        for probe in PROBES:
            with self.subTest(probe=probe.key):
                self.assertTrue(probe.safe)
                if probe.family != "mit_dynamic":
                    continue
                self.assertEqual(_mit_torque_code(probe.frame), TORQUE_NEUTRAL_INT)
                self.assertEqual(_mit_kp(probe.frame), 0)
                self.assertEqual(_mit_kd(probe.frame), 0)
                self.assertTrue(probe.torque_neutral)

    def test_mit_fault_query_probe_is_readonly(self) -> None:
        probe = next(p for p in PROBES if p.key == "mit_fault_query")
        self.assertEqual(probe.family, "mit_command")
        self.assertEqual(probe.frame, bytes([0xFF] * 6 + [0x00, 0xFB]))
        # F_CMD = 0x00 != 0xFF, 按 [MIT §5.2] 退化为查询, 不清异常, 不进控制通道
        self.assertNotEqual(probe.frame[6], 0xFF)

    def test_probe_frames_are_exactly_whitelisted(self) -> None:
        for probe in PROBES:
            with self.subTest(probe=probe.key):
                self.assertIn(probe.frame, DISCOVERY_PROBES)
                self.assertEqual(assert_read_only(probe.frame), probe.frame[0])

    def test_standard_read_frames_would_be_full_negative_torque_under_mit(self) -> None:
        """记录风险本身: 标准 B1/B2 的力矩码为 0, 即 MIT 的 -A 满负偏.

        这条断言不是在肯定该行为, 而是防止有人悄悄把扫描改回 B1/B2 而不自知.
        """
        for frame in (frames.encode_get_version(), frames.encode_get_fault()):
            with self.subTest(frame=frames.hexdump(frame)):
                self.assertEqual(_mit_torque_code(frame), 0x000)

    def test_probe_table_mentions_both_protocols(self) -> None:
        text = format_probe_table()
        self.assertIn("GIM", text)
        self.assertIn("MIT", text)
        self.assertIn("84 00 00 00 00 00 08 00", text)

    def test_scan_refuses_non_neutral_probe(self) -> None:
        bad = Probe(
            "bad", frames.make_frame(0xB1, 0, 0, 0, 0, 0, 0, 0),
            "mit_dynamic", "读版本", "满负力矩",
        )
        transport = SimulatedTransport(MockGimDrive(drive_id=0x01))
        with self.assertRaises(AssertionError):
            scan(transport, [0x01], probes=(bad,), per_id_timeout_s=0.001)
        self.assertEqual(transport.sent, [])  # 一帧都没发出去


class IdRangeTest(unittest.TestCase):
    def test_forms(self) -> None:
        self.assertEqual(parse_id_range("1-5"), [1, 2, 3, 4, 5])
        self.assertEqual(parse_id_range("0x10-0x12"), [16, 17, 18])
        self.assertEqual(parse_id_range("1,3,0xFF"), [1, 3, 255])
        self.assertEqual(len(parse_id_range("1-100")), 100)

    def test_reversed_range_and_dedup(self) -> None:
        self.assertEqual(parse_id_range("5-3"), [3, 4, 5])
        self.assertEqual(parse_id_range("2,2,2"), [2])

    def test_rejects_out_of_range(self) -> None:
        with self.assertRaises(ValueError):
            parse_id_range("0x800")


class ScanTest(unittest.TestCase):
    def setUp(self) -> None:
        self.drive = MockGimDrive(drive_id=0x12)
        self.transport = SimulatedTransport(self.drive)

    def test_finds_matching_id(self) -> None:
        result = scan(self.transport, list(range(1, 20)), per_id_timeout_s=0.001)
        self.assertTrue(result.found)
        self.assertEqual(result.best_id, 0x12)
        self.assertEqual(result.hits[0].probe_key, "pole_pairs")
        self.assertEqual(result.hits[0].reply_id, 0x12)

    def test_does_not_hit_wrong_ids(self) -> None:
        result = scan(self.transport, [0x01, 0x02, 0x03], per_id_timeout_s=0.001)
        self.assertFalse(result.found)
        self.assertEqual(result.probes_sent, 12)  # 3 个 ID × 4 个探针

    def test_hit_judgement_is_gim_config_reply(self) -> None:
        result = scan(self.transport, [0x12], per_id_timeout_s=0.001)
        hit = result.hits[0]
        self.assertIn("GIM 配置应答", hit.kind)
        res, value = decode_config_reply(hit)
        self.assertEqual(res, 0x00)
        self.assertEqual(value, 14)  # 模拟器极对数

    def test_unknown_item_probe_gets_05(self) -> None:
        """第一探针若被固件拒答, 第二探针仍能凭 0x05 证明"这个 ID 是活的"."""

        class SilentPolePairs(MockGimDrive):
            """对 `84 00 00`(读极对数)静默丢弃, 模拟严格校验的固件."""

            def handle(self, frame: bytes) -> bytes | None:
                if bytes(frame)[:3] == bytes([0x84, 0x00, 0x00]):
                    return None
                return super().handle(frame)

        transport = SimulatedTransport(SilentPolePairs(drive_id=0x12))
        result = scan(transport, [0x12], per_id_timeout_s=0.001)
        self.assertTrue(result.found)
        self.assertEqual(result.hits[0].probe_key, "unknown_item")
        res, value = decode_config_reply(result.hits[0])
        self.assertEqual(res, 0x05)
        self.assertIsNone(value)

    def test_max_hits_stops_early(self) -> None:
        result = scan(self.transport, [0x12, 0x13], per_id_timeout_s=0.001, max_hits=1)
        self.assertEqual(len(result.hits), 1)


class IdentifyTest(unittest.TestCase):
    def test_reads_key_configs_with_safe_tail(self) -> None:
        drive = MockGimDrive(drive_id=0x12)
        transport = SimulatedTransport(drive)
        hits = identify(transport, 0x12, timeout_s=0.01)
        self.assertEqual(len(hits), len(IDENTIFY_ITEMS))
        values = {}
        for hit in hits:
            conf_id = int(hit.probe_key.split("_")[1], 16)
            _res, value = decode_config_reply(hit)
            values[conf_id] = value
        self.assertEqual(values[0x11], 9)   # 减速比(模拟值)
        self.assertEqual(values[0x1C], 0)   # 模拟器按 GIM 模式
        # 所有回读帧的尾部同样带 08 00, 即 MIT 下零力矩
        for sent in transport.sent:
            self.assertEqual(_mit_torque_code(sent.data), TORQUE_NEUTRAL_INT)
            self.assertEqual(_mit_kp(sent.data), 0)
            self.assertEqual(_mit_kd(sent.data), 0)


class DiscoverCliTest(unittest.TestCase):
    def test_dry_run_does_not_touch_bus(self) -> None:
        """`discover` 默认真正扫描; 测试必须带 --dry-run, 否则会向真实总线发探针."""
        buffer = io.StringIO()
        with redirect_stdout(buffer):
            code = cli_main(["discover", "--bitrate", "1M", "--dry-run"])
        out = buffer.getvalue()
        self.assertEqual(code, 0)
        self.assertIn("dry-run", out)
        self.assertIn("84 00 00 00 00 00 08 00", out)
        self.assertIn("不会打开适配器", out)

    def test_bad_range_exits_with_config_error(self) -> None:
        buffer = io.StringIO()
        with redirect_stdout(buffer):
            code = cli_main(["discover", "--bitrate", "1M", "--range", "0x800-0x801", "--dry-run"])
        self.assertEqual(code, 2)

    def test_hardware_guard_blocks_adapter_open(self) -> None:
        """测试环境下适配器一律打不开; 这是不小心漏掉 --sim/--dry-run 时的最后一道闸."""
        from devkit.errors import TransportError
        from devkit.transport import CanTransport

        self.assertEqual(os.environ["GIM_DEVKIT_NO_HARDWARE"], "1")
        with self.assertRaises(TransportError):
            CanTransport().open()


if __name__ == "__main__":  # pragma: no cover
    unittest.main()
