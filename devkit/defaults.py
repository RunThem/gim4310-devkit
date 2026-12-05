"""本机当前生效的连接参数: 让常用命令零参数可用.

由 `0x82` 刷新前的当前连接参数; 出厂默认 (ID 1 / 上位机 0 / 1 Mbps) 见
`docs/04-联机与调试.md` §1. 命令行 `--id` / `--bitrate` / `--channel` /
`--interface` 可逐项覆盖; 应答仲裁 ID(上位机 ID, 配置项 `0x13`) 由
`GimClient.connect()` 从电驱自动读回, 不需要手填.
"""

from __future__ import annotations

#: 电驱 CAN ID(发帧目标), 配置项 0x12
DEFAULT_DRIVE_ID = 0x201

#: 上位机 CAN ID(应答仲裁 ID), 配置项 0x13; 仅作自动读取失败时的兜底
DEFAULT_HOST_ID = 0x202

#: CAN 波特率 bps, 配置项 0x18
DEFAULT_BITRATE = 1_000_000

#: PEAK PCAN-USB 的通道与 python-can 后端
DEFAULT_CHANNEL = "PCAN_USBBUS1"
DEFAULT_INTERFACE = "pcan"

#: 单次应答超时与重试次数
DEFAULT_TIMEOUT_S = 0.25
DEFAULT_RETRIES = 2
