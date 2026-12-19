#!/usr/bin/env python3
"""GIM4310 电驱命令行工具入口.

用法:
    python devkit.py status                                # 只读体检(默认: ID 1, 1 Mbps)
    python devkit.py config get gear                       # 读配置项
    python devkit.py config set 0x06 48                    # 写配置项
    python devkit.py spin --rpm 30 --sec 2                 # 速度模式(默认 0.5 s 缓起停)
    python devkit.py move --rad 1.5                        # 到绝对位置
    python devkit.py stop                                  # 停车(唯一能停车的帧)
    python devkit.py raw --hex "84 00 11 00 00 00 00 00"   # 任意 8 字节帧
"""

from __future__ import annotations

import sys

from devkit.cli import main

if __name__ == "__main__":
    sys.exit(main())
