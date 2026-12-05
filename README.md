# devkit - GIM4310 电驱通信与控制工具

基于 `docs/01-GIM接口协议手册-rev2.2.md` 的 SteadyWin GIM 原生协议实现. 覆盖协议全部命令字: 只读查询, 运动(速度/位置/力矩), 配置与参数写入, 校准与升级. **所有驱动电机的流程都走本工具**, 不手拼控制帧.

默认连接参数即本机实测值(`0x201` / 应答 `0x202` / 1 Mbps / `PCAN_USBBUS1` / GIM), 常用功能不需要任何连接参数.

## 1. 三句话的安全模型

1. **只读命令默认真正发送**: `status`, `fault`, `indicator` 等直接出结果. 不想上总线就加 `--dry-run`(只打印计划帧)或 `--sim`(用模拟电驱).
2. **运动要 `--run`, 写入要 `--yes`, 破坏性要 `--yes --confirm <口令>`**: 这些开关只防误操作, **不代替授权**. 是否可以让电机动, 由用户在当前会话决定.
3. **实机定案: 只有 `0x92` 能停车**(`docs/06` §6.2). Duration 到期不停车, `0x97` 中止也不停车. 运动命令因此固定走执行器: 倒计时 -> 前置检查 -> 速度 0 覆盖残留指令 -> 启动 -> 速度 0 保持 -> 指令 -> 监视跳闸 -> 停止 -> 核对轴静止, 停止帧写在 `finally`.

> 运行前确认手边能切断电驱供电. 上位机进程被强杀时没有人发停止帧; 总线断开时电驱是否自停**尚未实测**, 不得假设会停.

## 2. 不接硬件

```bash
python devkit.py status --sim                                   # 模拟电驱上的完整体检
python devkit.py spin --rpm 30 --seconds 2 --sim --run --countdown 0   # 在模拟器上演练一次运行
python devkit.py spin --rpm 30 --seconds 2 --dry-run             # 只打印将发送的帧, 不开总线
python devkit.py plan torque --nm 0.1 --duration 200             # 离线编码一帧
python devkit.py decode --kind feedback --hex "94 00 20 B6 BE 83 B8 01" --kt 0.066 --gear 10
python devkit.py safety                                         # 风险分级, 解锁开关, 硬上限, 口令
python -m unittest discover -s tests                            # 离线测试(适配器被强制禁用)
```

`--sim` 使用 `devkit/simulator.py` 的 `MockGimDrive`, 数值为占位值, 但复现实机已定案的行为(残留指令回放, 启动闭锁期, Duration 不停车, 异常态不应答, MIT 模式). 测试模块导入时置位 `GIM_DEVKIT_NO_HARDWARE`, 此时 `CanTransport.open()` 一律拒绝.

## 3. 接实机

```bash
python devkit.py status                 # 协议闸门 -> 异常 -> 版本 -> 安全配置 -> 机型参数 -> 指标
python devkit.py fault                  # 只读异常; 异常态下仍可用
python devkit.py monitor --hz 10        # 连续看转速/角度/温度/Iq, Ctrl-C 结束
python devkit.py config get gear        # 别名读配置项(0x11 减速比)
python devkit.py config dump            # 全部配置项
python devkit.py indicator 0x09 0x14    # 指定指标项
```

更换电驱后 ID 未知时(需用户授权, 只发两种协议下都零力矩的探针):

```bash
python devkit.py discover --dry-run     # 先看扫描计划
python devkit.py discover               # 默认扫 1-127,128-1023
```

## 4. 运动(需 `--run`)

```bash
python devkit.py spin --rpm 10 --seconds 1 --run          # 速度模式, 默认倒计时 3 s
python devkit.py jog --deg 30 --run                       # 相对当前位置转 30 度(位置模式, 巡航 30 RPM)
python devkit.py move --rad 1.5 --run                     # 到绝对位置(多圈, rad)
python devkit.py torque --nm 0.1 --seconds 0.2 --run      # 力矩脉冲; 空载时轴会加速
python devkit.py stop                                     # 任何时候都能发, 不需要解锁
```

- 默认限值: 转速 ≤ 300 RPM, 力矩 ≤ 1 N·m, 时长 ≤ 30 s, 位置步长 ≤ 4π rad, 温度 < 60 °C. `--max-rpm` 等只能在硬上限(500 RPM / 2 N·m / 120 s / 100π rad / 70 °C)以内调整, 超过硬上限的值被夹到上限.
- 监视频率默认 20 Hz; 超速(目标 × 1.5 或目标 + 15 RPM 取大者), 过温, 电驱报异常或指标读取失败都会跳闸并停止.
- 前置检查不通过(异常码非 0, 轴已在转动 > 5 RPM, 超限)时根本不使能.
- 启动后约 0.3~0.4 s 内再次启动会被电驱拒绝(RES=1), 执行器自动按 0.5 s 间隔重试.

## 5. 写入与维护

| 命令 | 解锁 | 说明 |
|---|---|---|
| `config set <项> <值>` | `--yes` | 一般配置项; 回读校验. 改电驱 ID 后先按新 ID 回读 |
| `config set id/bitrate/protocol/zero ...` | `--yes --confirm RELINK` / `ZERO` | 改链路参数可能直接失联, 改零点使多圈位置失效 |
| `config refresh` | `--yes` | `0x82`, 使配置生效 |
| `param set <ID> <值>` | `--yes` | 控制环增益 |
| `clear` | `--yes` | 消除异常; 先定位根因 |
| `config reset` | `--yes --confirm RESET` | 全部配置回默认, **可能失联** |
| `calibrate` | `--yes --confirm CALIBRATE` | 校准中电机自行转动 |
| `upgrade` | `--yes --confirm UPGRADE` | 进入刷机态, 不再回复, 需重新上电 |
| `raw --hex "..."` | 按命令字分级 | 发任意 8 字节帧; 未知命令字拒绝 |

## 6. 子命令总表

| 类别 | 子命令 |
|---|---|
| 离线 | `ports` `list config\|param\|indicator\|fault\|commands` `safety` `plan` `decode` |
| 只读(默认发送) | `status` `version` `fault` `indicator` `monitor` `config get\|dump` `param get\|dump` `discover` |
| 安全帧 | `stop` `abort`(实机不能停车) |
| 运动 | `spin` `move` `jog` `torque` |
| 写入 | `config set\|refresh\|reset` `param set` `clear` `calibrate` `upgrade` `raw` |

全局: `--json`(stdout 只有 JSON, 元信息走 stderr), `--show-frames`, `-v`. 连接与解锁选项对子命令隐藏, 用 `python devkit.py <子命令> -h` 看常用参数, `python devkit.py -h` 看全部.

退出码: `0` 成功 · `1` 协议/应答失败 · `2` 参数错误 · `3` 传输层失败 · `4` 安全拒绝(缺 `--run` / `--yes` / 口令) · `5` 运行跳闸 · `130` Ctrl-C.

## 7. 代码结构

| 文件 | 职责 |
|---|---|
| `devkit.py` | 入口 |
| `devkit/frames.py` | 帧编解码; 量化公式唯一实现处(AGENTS §9) |
| `devkit/models.py` | 编号注册表(表 7/8/9/10), 量程常数, 数据类 |
| `devkit/safety.py` | 风险分级, 探针白名单, MIT 零力矩尾, 限值与硬上限 |
| `devkit/transport.py` | `Transport` 抽象, `GuardedTransport`(按等级放行), `CanTransport` |
| `devkit/client.py` | 客户端: 协议闸门, 自动应答 ID 与机型参数, 只读/控制/写入 API, 超时重试 |
| `devkit/motion.py` | 运动执行器 `MotionRunner`: 规划, 前置检查, 监视跳闸, 兜底停止 |
| `devkit/discovery.py` | 零力矩探针, ID 段扫描, 命中后回读 |
| `devkit/simulator.py` | `MockGimDrive` + `SimulatedTransport`, 复现实机行为 |
| `devkit/cli.py` | argparse 子命令与输出 |
| `tests/` | 帧布局, 安全闸门, 协议闸门, 控制 API, 运动执行器, 设备发现, CLI 冒烟 |

库用法:

```python
from devkit import GimClient, Risk
from devkit.transport import CanTransport

with CanTransport().open() as link:
    with GimClient(link, permission=Risk.MOTION) as motor:
        motor.connect()            # 协议闸门: 确认 GIM 模式, 自动读应答 ID 与机型参数
        motor.ensure_no_fault()
        motor.start()
        try:
            motor.speed(30, 1000)  # 30 RPM, Duration 1000 ms
        finally:
            motor.stop()           # 唯一能停车的帧; 必须放在 finally
```

## 8. 实机已定案的行为(细节与原始帧见 `docs/06` §5, §6.2)

- **反馈位置低字节在前**: `pos_int = BYTE4 << 8 \| BYTE3`, 与手册 §3.2.7 的公式相反; 速度与力矩位域与手册一致.
- **残留指令回放**: 电驱保存最后一条控制指令, 使能瞬间执行; 未使能时控制帧照样回 RES=0. 执行器在启动前先发速度 0 覆盖.
- **启动闭锁**: 停止后约 0.3~0.4 s 内 `0x91` 回 RES=1.
- **只有 `0x92` 能停车**: Duration 到期与 `0x97` 中止都不停.
- **版本号在 BYTE4..7**: 本机 `0x00000021`; BYTE2 是缓冲残留.
- **MIT 零力矩尾 `08 00`**: `B2` 与 `92` 带此尾在 GIM 模式下被正常接受, 协议未确认时客户端只发这种帧.
- **12 位速度反馈是输出轴 rad/s**: 运动中反馈 1.889 rad/s 对指标 18.28 RPM, 一致.

## 9. 已知限制与待确认

- 总线断开或长时间无 CAN 帧时电驱是否自停: **未实测**. 实测前运行时手边必须能断电.
- MIT 模式(`0x1C=1`)只做到识别并拒绝发送, 不提供 MIT 控制; MIT 应答的字节序未实测.
- 指标 `0xB4/0x00` 母线电压读数不可信(`docs/06` §6), 工具原样呈现, 不用于保护判断.
- 母线真实电压未知, **禁止带载运行与长时间高速使能**.
- PCAN 状态字不反映总线错误, 无应答时按 `docs/03` 排查.

## 10. 标点检查

规则见 `AGENTS.md` §9.1: 回复, 代码, 注释, 文档统一用英文半角标点.

```bash
python tools/check_punctuation.py --all          # 全仓库, 违规时退出码 1
python tools/check_punctuation.py --staged       # 只查 git 暂存区
python tools/check_punctuation.py --all --fix    # 自动改写: 替换标点 + 补空格
git config core.hooksPath .githooks              # 启用提交拦截(新克隆执行一次)
```
