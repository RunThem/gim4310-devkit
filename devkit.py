#!/usr/bin/env python3
"""GIM4310 只读通信工具入口.

用法:
    python devkit.py ports
    python devkit.py version --id 0x201 --host-id 0x202 --bitrate 1M           # dry-run, 不发帧
    python devkit.py snapshot --id 0x201 --host-id 0x202 --bitrate 1M --send    # 真正发送只读查询
    python devkit.py sim --full                             # 无硬件自检
    python devkit.py plan torque --nm 0.1 --duration 200    # 离线编码控制帧(不发送)

安全边界见 devkit/safety.py 与根目录 AGENTS.md §2.
"""

from __future__ import annotations

import sys

from devkit.cli import main

if __name__ == "__main__":
    sys.exit(main())
