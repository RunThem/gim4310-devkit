"""CLI 输出适配器: 文本/JSON 结果渲染与运动实时事件 presenter."""

from __future__ import annotations

import json
import sys
from typing import TextIO

from . import frames
from .client import Ack, Reading
from .motion import (
    CommandSent,
    Decel,
    EaseDownAborted,
    Enable,
    EnableRetry,
    ErrorOccurred,
    FloatModeStarted,
    FloatStateChanged,
    Hold,
    HoldModeStarted,
    Interrupt,
    MotionEvent,
    Neutralize,
    PlanStarted,
    Ramp,
    SampleTaken,
    Settled,
    Stopped,
)
from .operations import (
    MotionResult,
    RawResult,
    ReadingsResult,
    StopResult,
    WriteResult,
)

#: 运动监视的实时行
LIVE_FORMAT = "  t=%5.2fs  rpm=%8.2f  angle=%9.4f rad  temp=%5.1f C  iq=%6.3f A"


def _idle_command_label(mode: str) -> str:
    return "0x93 力矩 0" if mode == "torque" else "0x94 速度 0"


# --- 格式化与负载 ------------------------------------------------------------
def format_value(reading: Reading) -> str:
    if reading.value is None:
        return "-"
    value = reading.value
    if reading.fmt == "hex8":
        return f"0x{int(value):08X}(十进制 {int(value)})"
    if reading.fmt == "hex2":
        return f"0x{int(value):02X}"
    text = f"{value:.6g}" if isinstance(value, float) else str(value)
    return f"{text} {reading.unit}".strip()


def reading_payload(reading: Reading) -> dict:
    return {
        "key": reading.key,
        "name": reading.name,
        "value": reading.value,
        "unit": reading.unit,
        "note": reading.note,
        "error": reading.error,
        "request": reading.exchange.request_hex,
        "reply": reading.exchange.reply_hex,
        "latency_ms": None
        if reading.exchange.latency_ms is None
        else round(reading.exchange.latency_ms, 2),
    }


def ack_payload(ack: Ack) -> dict:
    return {
        "ok": ack.ok,
        "command": f"0x{ack.command:02X}",
        "res": f"0x{ack.res_code:02X}",
        "res_text": frames.describe_res(ack.res_code),
        "request": ack.exchange.request_hex,
        "reply": ack.exchange.reply_hex,
    }


def summarize(readings: list[Reading]) -> tuple[int, int]:
    total = len(readings)
    failed = sum(1 for reading in readings if not reading.ok)
    return total, failed


# --- 运动事件 presenter ------------------------------------------------------
class NullPresenter:
    """JSON 模式与测试用的空 presenter: 丢弃实时事件."""

    def __call__(self, event: MotionEvent) -> None:
        return None


class TerminalPresenter:
    """把类型化运动事件渲染为终端实时输出."""

    def __init__(self, stream: TextIO | None = None) -> None:
        self.stream = sys.stdout if stream is None else stream
        self._tty = bool(getattr(self.stream, "isatty", lambda: False)())
        self._live = False
        self._row_t = -1.0

    def _end_live(self) -> None:
        if self._live:
            print(file=self.stream, flush=True)
            self._live = False

    def _say(self, text: str) -> None:
        self._end_live()
        print(text, file=self.stream, flush=True)

    def __call__(self, event: MotionEvent) -> None:
        if isinstance(event, PlanStarted):
            self._say(f"\n[运动] {event.describe}")
        elif isinstance(event, Neutralize):
            self._say(
                f"  {_idle_command_label(event.mode)} 覆盖残留指令: RES = 0x{event.res:02X}"
            )
        elif isinstance(event, EnableRetry):
            self._say(
                f"  0x91 启动 RES = 0x{event.res:02X}, "
                f"{event.delay_s:g} s 后重试({event.attempt})"
            )
        elif isinstance(event, Enable):
            self._say(f"  0x91 启动: RES = 0x{event.res:02X}")
        elif isinstance(event, Hold):
            self._say(
                f"  {_idle_command_label(event.mode)} 保持: RES = 0x{event.res:02X}"
            )
        elif isinstance(event, CommandSent):
            self._command(event)
        elif isinstance(event, Interrupt):
            self._say("  收到中断, 按实际转速缓停后发 0x92")
        elif isinstance(event, Ramp):
            if event.phase == "ramp_up":
                target = (
                    event.target_rpm
                    if event.target_rpm is not None
                    else event.target_nm
                )
                self._say(f"  缓启动 {event.seconds:g} s: 0 -> {target:g}")
        elif isinstance(event, Decel):
            self._decel(event)
        elif isinstance(event, Settled):
            what = (
                "0x93 力矩"
                if event.feedback.command == frames.CMD_TORQUE
                else "0x94 速度"
            )
            self._say(f"  {what} 回零: RES = 0x{event.feedback.res_code:02X}")
        elif isinstance(event, EaseDownAborted):
            self._say("  缓停止被二次中断, 直接发停止帧")
        elif isinstance(event, SampleTaken):
            self._sample(event)
        elif isinstance(event, ErrorOccurred):
            self._say(f"  !! 异常: {event.message}")
        elif isinstance(event, Stopped):
            self._stop(event)
        elif isinstance(event, HoldModeStarted):
            limit_text = "" if event.max_rpm is None else f", 速度上限 {event.max_rpm:.1f} RPM"
            force_text = (
                f"|Iq| 超过 {event.limit_iq_a:g} A 才允许被拨动"
                if event.limit_iq_a
                else "受电驱 0x01 电流上限约束"
            )
            self._say(
                f"  静止保持模式: 目标速度 0, {force_text}{limit_text}; "
                "外力未超限时保持停止, Ctrl-C 退出"
            )
        elif isinstance(event, FloatModeStarted):
            limit_text = "" if event.max_rpm is None else f", 速度上限 {event.max_rpm:.1f} RPM"
            self._say(
                "  零重力漂浮模式: 待机 0x93 力矩 0, 检测到拨动后继续无力矩跟随; "
                f"松手后按 {event.decay_rpm_s:g} RPM/s 主动缓降{limit_text}, Ctrl-C 退出"
            )
        elif isinstance(event, FloatStateChanged):
            text = {
                "driven": "检测到拨动, 无力矩跟随",
                "decay": "检测到外力消失, 开始主动缓降",
                "free": "检测到手介入, 退回无力矩跟随",
                "idle": "停到低速, 回到无力矩待机",
            }.get(event.state, event.state)
            self._say(f"  零重力: {text} (rpm={event.rpm:+.2f})")
        else:  # pragma: no cover - 事件类型新增时显式失败
            raise TypeError(f"未知运动事件: {event!r}")

    def _command(self, event: CommandSent) -> None:
        feedback = event.feedback
        text = (
            f"  指令应答: RES = 0x{feedback.res_code:02X}  反馈 "
            f"temp={feedback.temp_c} C pos={feedback.pos_rad:+.4f} rad "
            f"speed={feedback.speed_rad_s:+.3f} rad/s"
        )
        if feedback.torque_nm is not None:
            text += f" torque={feedback.torque_nm:+.4f} N·m"
        self._say(text)

    def _decel(self, event: Decel) -> None:
        if event.mode == "speed":
            self._say(
                f"  缓停止 {event.seconds:.2f} s: {event.from_rpm:+.1f} RPM -> 0 "
                f"({event.rate_rpm_s:g} RPM/s)"
            )
        else:
            from_torque_nm = 0.0 if event.from_torque_nm is None else event.from_torque_nm
            self._say(
                f"  缓释放 {event.seconds:.2f} s: {from_torque_nm:g} -> 0 N·m(轴未转)"
            )

    def _sample(self, event: SampleTaken) -> None:
        sample = event.sample
        line = LIVE_FORMAT % (
            sample.t,
            sample.rpm or 0.0,
            sample.angle_rad or 0.0,
            sample.temp_c or 0.0,
            sample.iq_a or 0.0,
        )
        if self._tty:
            print("\r" + line + "   ", end="", file=self.stream, flush=True)
            self._live = True
        elif sample.t - self._row_t >= 0.5:
            self._row_t = sample.t
            self._say(line)

    def _stop(self, event: Stopped) -> None:
        res_text = ", ".join(
            "无应答" if res < 0 else f"0x{res:02X}" for res in event.stop_res
        )
        fault_text = "未知" if event.fault_after is None else f"0x{event.fault_after:02X}"
        self._say(f"  0x92 停止: RES = {res_text}; 复检异常码 {fault_text}")


# --- 结果渲染适配器 ----------------------------------------------------------
class TextRenderer:
    """文本结果渲染器: 元信息, 读数与报告写同一输出流."""

    def __init__(
        self,
        stream: TextIO | None = None,
        *,
        show_frames: bool = False,
        verbose: bool = False,
        error_stream: TextIO | None = None,
    ) -> None:
        self.stream = sys.stdout if stream is None else stream
        self.error_stream = sys.stderr if error_stream is None else error_stream
        self.show_frames = show_frames
        self.verbose = verbose

    def meta(self, text: str) -> None:
        print(text, file=self.stream)

    def render_error(self, title: str, message: str, code: int) -> None:
        print(f"\n[{title}] {message}", file=self.error_stream)

    def event_presenter(self) -> TerminalPresenter:
        return TerminalPresenter(self.stream)

    def render(self, result) -> None:
        if isinstance(result, ReadingsResult):
            self._readings(result.readings)
        elif isinstance(result, WriteResult):
            self._write(result)
        elif isinstance(result, StopResult):
            self._stop(result)
        elif isinstance(result, RawResult):
            self._raw(result)
        elif isinstance(result, MotionResult):
            for line in result.report.text_lines():
                print(line, file=self.stream)
        else:  # pragma: no cover
            raise TypeError(f"未知结果类型: {type(result).__name__}")

    def _readings(self, readings: list[Reading]) -> None:
        for reading in readings:
            if reading.error:
                print(f"  × {reading.name}: {reading.error}", file=self.stream)
                if self.show_frames and reading.exchange.request:
                    print(
                        f"      请求帧: {reading.exchange.request_hex}",
                        file=self.stream,
                    )
                continue
            print(
                f"  · {reading.name} = {format_value(reading)}",
                file=self.stream,
            )
            if reading.note:
                print(f"      说明: {reading.note}", file=self.stream)
            if self.show_frames or self.verbose:
                print(
                    f"      请求帧: {reading.exchange.request_hex}",
                    file=self.stream,
                )
                print(
                    f"      应答帧: {reading.exchange.reply_hex}",
                    file=self.stream,
                )
                if reading.exchange.latency_ms is not None:
                    print(
                        f"      往返: {reading.exchange.latency_ms:.2f} ms",
                        file=self.stream,
                    )
        total, failed = summarize(readings)
        sent = sum(1 for reading in readings if not reading.key.startswith("derived."))
        derived = total - sent
        extra = f"(含推算 {derived} 项)" if derived else ""
        print(f"\n共 {total} 项{extra}: 已发送 {sent}, 失败 {failed}", file=self.stream)

    def _write(self, result: WriteResult) -> None:
        print(f"  {result.what}", file=self.stream)
        ack = result.ack
        print(
            f"  · {ack.exchange.label}: RES = 0x{ack.res_code:02X}"
            f"({frames.describe_res(ack.res_code)})",
            file=self.stream,
        )
        if self.show_frames or self.verbose:
            print(f"      请求帧: {ack.exchange.request_hex}", file=self.stream)
            print(f"      应答帧: {ack.exchange.reply_hex}", file=self.stream)
        if result.readback is not None:
            print(
                f"  回读: {format_value(result.readback)}",
                file=self.stream,
            )
        if result.note:
            print(f"  注意: {result.note}", file=self.stream)
        if ack.ok:
            print(
                "  提示: 部分配置项需 `config refresh`(0x82)或重新上电后生效.",
                file=self.stream,
            )

    def _stop(self, result: StopResult) -> None:
        ack = result.ack
        print(
            f"  0x92 停止: RES = 0x{ack.res_code:02X}"
            f"({frames.describe_res(ack.res_code)})",
            file=self.stream,
        )
        if result.rpm_after is not None:
            print(f"  停止后输出轴转速: {result.rpm_after:.3f} RPM", file=self.stream)

    def _raw(self, result: RawResult) -> None:
        exchange = result.exchange
        print(
            f"  已发送 0x{result.frame[0]:02X}: {exchange.request_hex}",
            file=self.stream,
        )
        print(f"  应答帧: {exchange.reply_hex or '(无)'}", file=self.stream)
        if exchange.latency_ms is not None:
            print(f"  往返: {exchange.latency_ms:.2f} ms", file=self.stream)


class JsonRenderer:
    """JSON 结果渲染器: 结果走 stdout, 元信息走 stderr, 实时事件丢弃."""

    def __init__(
        self,
        stream: TextIO | None = None,
        meta_stream: TextIO | None = None,
    ) -> None:
        self.stream = sys.stdout if stream is None else stream
        self.meta_stream = sys.stderr if meta_stream is None else meta_stream

    def meta(self, text: str) -> None:
        print(text, file=self.meta_stream)

    def render_error(self, title: str, message: str, code: int) -> None:
        self._dump(
            {
                "ok": False,
                "error": {
                    "title": title,
                    "message": message,
                    "exit_code": code,
                },
            },
            indent=2,
        )

    def event_presenter(self) -> NullPresenter:
        return NullPresenter()

    def render(self, result) -> None:
        if isinstance(result, ReadingsResult):
            payload = {
                "ok": result.ok,
                "readings": [reading_payload(reading) for reading in result.readings],
            }
            self._dump(payload, indent=2)
        elif isinstance(result, WriteResult):
            payload = ack_payload(result.ack)
            if result.readback is not None:
                payload["readback"] = reading_payload(result.readback)
            if result.note:
                payload["note"] = result.note
            self._dump(payload, indent=2)
        elif isinstance(result, StopResult):
            self._dump(
                {**ack_payload(result.ack), "rpm_after": result.rpm_after},
                indent=2,
            )
        elif isinstance(result, RawResult):
            exchange = result.exchange
            self._dump(
                {
                    "ok": exchange.reply is not None,
                    "request": exchange.request_hex,
                    "reply": exchange.reply_hex,
                    "latency_ms": exchange.latency_ms,
                },
                indent=2,
            )
        elif isinstance(result, MotionResult):
            self._dump(result.report.to_dict(), indent=None)
        else:  # pragma: no cover
            raise TypeError(f"未知结果类型: {type(result).__name__}")

    def _dump(self, payload: dict, *, indent: int | None) -> None:
        print(
            json.dumps(payload, ensure_ascii=False, indent=indent),
            file=self.stream,
        )
