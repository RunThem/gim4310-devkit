# devkit - GIM4310 只读通信工具

基于 `docs/01-GIM接口协议手册-rev2.2.md` 的 SteadyWin GIM 原生协议实现.
**默认只读, 默认 dry-run**: 可以查版本, 查异常, 读配置/参数/指标, 定位电驱 CAN ID, 但没有任何手段让电机转起来.

只读链路已在实机验证(本机 `0x201` / 1 Mbps / GIM, 读回值见 `docs/06-实测参数快照.md`). 全部采集过程未使能, 未写配置.

## 1. 能力边界

| 允许 | 禁止(代码层无通道) |
|---|---|
| `B1` 获取版本 | `0x91` 启动 / `0x92` 停止 / `0x93` 力矩 / `0x94` 速度 / `0x95` 位置 / `0x97` 中止 |
| `B2` 获取异常 | `0x81` 重置配置 / `0x82` 刷新配置 / `0x83` 修改配置项 |
| `84` 获取配置项 | `0xA1` 修改参数项 |
| `A2` 获取参数项 | `0xB3` 消除异常 / `0xB5` 校准 / `0xC1` 进入升级模式 |
| `B4` 获取指标项 | 白名单与探针帧以外的任何帧 |
| `discover`: 4 个零力矩探针帧按 ID 段扫描 | |

控制帧的**编码函数**保留在 `devkit/frames.py`, 只用于核对字节布局与量纲, 不接传输层.

## 2. 无硬件快速开始

```bash
python devkit.py sim --full                 # 对内置模拟电驱跑一次完整体检
python devkit.py plan torque --nm 0.1 --duration 200
python devkit.py decode --hex "93 00 28 80 00 80 00 80" --kt 0.066 --gear 10
python -m unittest discover -s tests -v     # 离线测试
```

`sim` 使用 `devkit/simulator.py` 的 `MockGimDrive`, 全部数值为占位值, 不是实机参数.

## 3. 接实机

本机连接参数: 电驱 CAN ID `0x201`, 应答仲裁 ID `0x202`(上位机 ID), 1 Mbps, GIM 模式.

```bash
python devkit.py ports                                              # 只枚举后端, 不开总线
python devkit.py fault     --id 0x201 --host-id 0x202 --bitrate 1M           # dry-run: 只打印计划帧
python devkit.py fault     --id 0x201 --host-id 0x202 --bitrate 1M --send    # 真正发送 B2
python devkit.py snapshot  --id 0x201 --host-id 0x202 --bitrate 1M --send    # 按 AGENTS §7 顺序只读体检
```

- `--send` 是唯一的发帧开关; 不加它连适配器都不会打开.
- `snapshot` 首帧固定为 `B2`; 读回异常非 0 时立即中止, 不再发后续帧.
- 其它只读子命令在 `--send` 下也会先插一帧 `B2` 做异常闸门.
- 默认通道 `PCAN_USBBUS1`, 后端 `pcan`(本机 PCAN-USB, `device_type=5`).
- 电驱用上位机 ID(`0x13` = `0x202`)作应答仲裁 ID, 客户端按该 ID 过滤应答, 因此**必须传 `--host-id 0x202`**.

更换电驱后 ID 未知时, 用零力矩探针扫描(需用户授权):

```bash
python devkit.py discover --bitrate 1M --send              # 默认扫 1-127,128-1023
```

扫描帧帧尾带 `08 00`, 在 GIM/MIT 两种解析下都不产生力矩, 原理见 `docs/05`. 本机 ID `0x201` 在 128~1023 段内, 只扫 0~127 找不到.

## 4. 子命令

| 命令 | 作用 | 是否可能发帧 |
|---|---|---|
| `ports` | 枚举 CAN 后端与通道 | 否 |
| `list config\|param\|indicator\|fault\|commands` | 查编号表 | 否 |
| `safety` | 打印白名单与被禁命令 | 否 |
| `version` / `fault` | `B1` / `B2` | 仅 `--send` |
| `config --item/--all --type 0\|1` | `84` | 仅 `--send` |
| `param --item/--all` | `A2` | 仅 `--send` |
| `indicator --item 0x00,0x13,0x14` | `B4` | 仅 `--send` |
| `snapshot [--full]` | 只读体检 | 仅 `--send` |
| `discover [--range 1-127,128-1023]` | 零力矩探针扫描, 定位电驱 ID 并回读关键配置项 | 仅 `--send` |
| `plan torque\|speed\|position\|start\|calibrate\|upgrade` | 离线编码控制帧 | 否 |
| `decode --hex ...` | 离线解码应答/反馈 | 否 |
| `sim [--fault 0x02]` | 模拟器自检 | 模拟链路 |

全局: `--json`(JSON 输出, 元信息走 stderr), `--show-frames`, `--verbose`.
退出码: `0` 成功, `1` 协议/应答/异常态, `2` 参数错误, `3` 传输层失败, `4` 安全拒绝.

## 5. 安全实现: 三道闸门

1. **CLI**: 控制类命令没有子命令入口; `plan` 只打印字节并输出"拒绝发送"结论; 未加 `--send` 时不构造 `CanTransport`.
2. **传输层**: `GuardedTransport.send()` 在调用内层适配器之前执行 `safety.assert_read_only()`, 非白名单命令抛 `SafetyViolation`, 帧不可能到达总线; `CanTransport.send()` 内再校验一次, 绕过客户端直接调用也发不出控制帧. `discover` 的探针按**整帧字节**白名单放行, 且要求 MIT 解析下零力矩. 没有环境变量或参数可以关闭它.
3. **客户端**: `GimClient` 只有 5 个 `read_*` 方法与 `snapshot()`, 不存在力矩/速度/位置/启停方法.

## 6. 代码结构

| 文件 | 职责 |
|---|---|
| `devkit.py` | 入口, `python devkit.py <子命令>` |
| `devkit/frames.py` | 帧编解码; 量化公式唯一实现处(AGENTS §9) |
| `devkit/models.py` | 编号注册表(表 7/8/9/10), 量程常数, 数据类 |
| `devkit/safety.py` | 只读白名单, 探针整帧白名单与拒绝理由 |
| `devkit/transport.py` | `Transport` 抽象, `GuardedTransport`, `CanTransport` |
| `devkit/client.py` | 只读客户端, 超时重试, 异常闸门, `snapshot` |
| `devkit/discovery.py` | 零力矩探针, ID 段扫描, 命中后回读 |
| `devkit/simulator.py` | `MockGimDrive` + `SimulatedTransport` |
| `devkit/cli.py` | argparse 子命令与输出 |
| `tests/test_devkit.py` | 帧布局, 安全闸门, 反馈解码, 模拟器闭环, CLI 冒烟 |
| `tests/test_discovery.py` | 探针零力矩自检, ID 段解析, 扫描与回读 |
| `tools/check_punctuation.py` | 标点检查与改写(AGENTS §9.1), 供提交钩子调用 |
| `tests/test_check_punctuation.py` | 检查器自检 |
| `.githooks/pre-commit` | 提交前拦截全角标点 |

## 7. 实现中已规避的协议坑

- **RES 字节位置随命令不同**(`0x84` 在 BYTE3, `0xA2`/`0xB4` 在 BYTE2, `0xB1`/`0xB2` 在 BYTE1), 已在 `RES_INDEX` 集中定义.
- **`0xB2` 应答只有前 3 字节有效**: BYTE3..7 是上一条应答的缓冲残留, `decode_fault_reply` 只取 BYTE2.
- **应答仲裁 ID 是上位机 ID**(`0x13`), 与目标 ID 不同; 客户端用 `--host-id` 指定.
- **两套位置编码不可互换**: 配置项 `0x14/0x15` 是 16 位全周映射 `pos*2π/65536`; 运行反馈是 25 rad 跨度 `pos*25/65535-12.5`.
- **力矩反馈必须带机型参数**: `A = 225 × Kt × GR`, 未提供 Kt/GR 时只给码值, 不给 N·m(AGENTS §2.3-4).
- **速度单位矛盾**: `0x94` 入参 RPM, 反馈公式标注 rad/s 且 12 位仅覆盖约 ±621 RPM; 高速闭环应改用指标项 `0x14`.
- **指标项有效编号只有 `0x00`~`0x15`**, 其余回 `RES = 0x03`.
- **`0xB5` 应答首字节**印为 `0xB4`, 应答匹配同时容忍两值.
- **版本号编码**手册未定义, 只按 32 位无符号整数呈现, 不猜点分格式.

## 8. 已知限制

- MIT 协议(`0x1C=1`)未实现, 本工具只处理 GIM 原生协议.
- 控制帧(`0x93/0x94/0x95`)的反馈解码尚未在实机验证(全程未使能); 16 位位置的高/低字节顺序按 AGENTS §4.4(`BYTE3` 为高字节)解包, 首测需核对一次.
- 指标 `0xB4/0x00` 母线电压的读数含义未定案(`docs/06` §6), 工具原样呈现, 不做解释.
- `ports` 会触发 python-can 探测所有后端, stderr 会出现一串"某后端不可用"的提示, 不影响 pcan.
- PCAN 状态字不反映总线错误(ACK 与否无法由软件判定), 无应答时按 `docs/03` 排查.
- 电驱处于异常态时对它发任何帧都可能得不到应答, 这是固件行为, 不是工具缺陷.

## 9. 相关文档

- `AGENTS.md` - 工程红线, 环境事实, 协议速查, 文档缺陷, 联机顺序
- `docs/01-GIM接口协议手册-rev2.2.md` - GIM 协议全文
- `docs/02-MIT协议手册-rev1.4.md` - MIT 协议全文(本工具未使用)
- `docs/03-物理层复核清单.md` - 无应答时的现场排查
- `docs/05-无上位机ID定位方案.md` - `discover` 的原理与判读
- `docs/06-实测参数快照.md` - 本机实测参数

## 10. 标点检查

规则见 `AGENTS.md` §9.1: 回复, 代码, 注释, 文档统一用英文半角标点, `,` `.` `;` `:` `?` `!` 后按需补一个空格.

```bash
python tools/check_punctuation.py --all          # 全仓库, 违规时退出码 1
python tools/check_punctuation.py --staged       # 只查 git 暂存区
python tools/check_punctuation.py --all --fix    # 自动改写: 替换标点 + 补空格
python tools/check_punctuation.py --table        # 打印映射表与例外字符
```

提交时由 `.githooks/pre-commit` 自动检查暂存文件, 违规即拒绝提交. 钩子靠 `core.hooksPath` 生效, 新克隆需执行一次:

```bash
git config core.hooksPath .githooks
```

检查器不做全仓库扫描, 只看本次提交涉及的文件; 需要一次性体检时用 `--all`.
