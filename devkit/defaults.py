"""默认连接参数: 让常用命令零参数可用.

默认: 电驱 CAN ID 1, 上位机 CAN ID 0, 1 Mbps, GIM 协议. 命令行 `--id` /
`--bitrate` / `--channel` / `--interface` 可逐项覆盖; 应答仲裁 ID(上位机 ID, 配置项
`0x13`) 由 `GimClient.connect()` 从电驱自动读回, 不需要手填.

CAN ID 与上位机 ID 只在重新上电时切换; 写 `0x18` 后立即切到新波特率 (0x83 应答
可能超时); `0x82` 刷新不会改变当前链路 (实测, 见 docs/05 §4). 设备不在默认链路时,
按实际回读值传 `--id` / `--bitrate`.

波特率配置项 `0x18` 是编码而不是 bps 数值: 回读 `1000000` 实测对应 1 Mbps
(详见 docs/03 §4).
"""

from __future__ import annotations

import sys

#: 电驱 CAN ID(发帧目标), 配置项 0x12; 出厂默认 1
DEFAULT_DRIVE_ID = 0x001

#: 上位机 CAN ID(应答仲裁 ID), 配置项 0x13; 出厂默认 0, 仅作自动读取失败时的兜底
DEFAULT_HOST_ID = 0

#: CAN 波特率 bps; 默认 1 Mbps (配置项 0x18 = 1000000)
DEFAULT_BITRATE = 1_000_000


def default_interface_channel(platform: str | None = None) -> tuple[str, str]:
    """按平台返回默认的 (python-can 后端, 通道).

    Windows 用 PEAK PCAN-Basic 的 pcan 后端; Linux 用内核 SocketCAN (can0);
    其它平台回退到 pcan / PCAN_USBBUS1.
    """
    platform = sys.platform if platform is None else platform
    if platform.startswith("linux"):
        return "socketcan", "can0"
    return "pcan", "PCAN_USBBUS1"


#: python-can 后端与通道, 按当前平台选择: Windows pcan, Linux socketcan
DEFAULT_INTERFACE, DEFAULT_CHANNEL = default_interface_channel()

#: 单次应答超时与重试次数
DEFAULT_TIMEOUT_S = 0.25
DEFAULT_RETRIES = 2
