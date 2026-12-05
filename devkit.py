#!/usr/bin/env python3
"""GIM4310 只读通信工具入口.

用法:
    python devkit.py ports                                  # 枚举 CAN 后端, 不发帧
    python devkit.py status --dry-run                       # 只打印计划帧, 不打开总线
    python devkit.py status --sim                           # 无硬件自检
    python devkit.py status                                 # 只读体检(默认出厂链路: ID 1, 500 kbps)
    python devkit.py plan torque --nm 0.1 --duration 200    # 离线编码控制帧(不发送)

安全边界见 devkit/safety.py 与根目录 AGENTS.md §2.
"""

from __future__ import annotations

import sys

from devkit.cli import main

if __name__ == "__main__":
    sys.exit(main())
