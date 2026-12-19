#!/usr/bin/env python3
"""拒绝仓库内任何文本文件中的中文全角标点.

规则出处: `AGENTS.md` §9.1(强制). 回复, 代码, 注释, 文档一律使用英文半角标点.
本工具是该规则的唯一裁决点, 与 `devkit/safety.py` 之于只读红线同构:
规则写在文档里, 但**判定只在这一个函数**里, 避免多处各写一份字符表.

用法:

    python tools/check_punctuation.py --all            # 扫描全仓库
    python tools/check_punctuation.py docs README.md   # 扫描指定路径
    python tools/check_punctuation.py --staged         # 只扫描 git 暂存区(判定依据是索引内容)
    python tools/check_punctuation.py --all --fix      # 就地改写
    python tools/check_punctuation.py --table          # 打印映射表与例外

退出码:

    0  无违规(或 --fix 已全部修完)
    1  发现违规(或 --fix 后仍有残留)
    2  用法错误 / 内部错误

设计取舍:

1. **替换后按需补一个空格**. "状态:正常" 要改成 "状态: 正常", 而不是照抄成 "状态:正常".
   `,` `.` `;` `:` `?` `!` 后接非空白, 且后接的不是收尾标点时, 补一个半角空格;
   行尾, 已有空白, 或后接 `)` `]` `"` 一类收尾标点时不补.
   括号, 引号, 破折号, 省略号的另一侧不补, 避免 "工程师) 的" 这种中英混排伪空格.
2. **检查器自身不含全角字面量**. 字符表以码位 + `chr()` 构造, 注释只写英文名,
   否则工具会把自己判成违规, 与 linter 忽略自身的惯例冲突.
3. **不自动改写于钩子中**. pre-commit 钩子只做检查并让提交失败, `--fix` 是显式动作,
   由人决定. 钩子静默改文件会让人不知道发生了什么.
4. **不改动二进制/非 UTF-8 文件**. 含 NUL 字节或无法按 UTF-8 解码的文件直接跳过,
   不报错也不写回.
5. **只处理被替换的那个字符**. 原文本来就是半角的标点(`devkit.py`, `2.5`, `f(a,b)`)
   一律不碰, 因此不需要"这个点号是小数点还是句号"的判断, 也不会误改代码.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

#: 参与检查的扩展名. PDF/PNG 等二进制不在其中, 由扩展名先挡一层.
SOURCE_SUFFIXES = frozenset(
    {
        ".py",
        ".md",
        ".toml",
        ".yaml",
        ".yml",
        ".txt",
        ".cfg",
        ".ini",
        ".sh",
        ".json",
    }
)

#: 无扩展名但必须检查的文本文件. 少了这一项, `--all` 会漏掉 git 钩子本身.
NAMED_FILES = frozenset(
    {
        "pre-commit",
        "pre-push",
        "pre-merge-commit",
        "pre-rebase",
        "commit-msg",
        "Makefile",
        "Dockerfile",
    }
)

#: 遍历时整体跳过的目录.
EXCLUDED_DIRS = frozenset(
    {
        ".git",
        ".venv",
        "__pycache__",
        ".pytest_cache",
        ".mypy_cache",
        ".workbuddy",
        "node_modules",
    }
)

#: 全角标点 -> 半角标点. 键为码位的十六进制串, 值为替换文本.
#:
#: 用码位而非字面量书写: 工具不能包含它自己要禁的字符(见模块 docstring 第 2 条).
#: 注释只写字符的英文名, 不写字形本身, 原因同上.
_PUNCT_TABLE: tuple[tuple[str, str], ...] = (
    # --- CJK-specific punctuation ---
    ("3000", " "),  # ideographic space
    ("3001", ","),  # ideographic comma (dunhao)
    ("3002", "."),  # ideographic full stop
    ("300a", '"'),  # double angle bracket, open
    ("300b", '"'),  # double angle bracket, close
    ("300c", '"'),  # corner bracket, open
    ("300d", '"'),  # corner bracket, close
    ("300e", '"'),  # white corner bracket, open
    ("300f", '"'),  # white corner bracket, close
    ("3010", "["),  # lenticular bracket, open
    ("3011", "]"),  # lenticular bracket, close
    ("3014", "["),  # tortoise shell bracket, open
    ("3015", "]"),  # tortoise shell bracket, close
    ("2018", "'"),  # left single quotation mark
    ("2019", "'"),  # right single quotation mark
    ("201c", '"'),  # left double quotation mark
    ("201d", '"'),  # right double quotation mark
    ("2026", "..."),  # horizontal ellipsis
    ("2013", "-"),  # en dash
    ("2014", "-"),  # em dash (a pair reads as the Chinese dash)
    ("2015", "-"),  # horizontal bar
    ("30fb", ","),  # katakana middle dot
    # --- fullwidth ASCII variants ---
    ("ff01", "!"),  # fullwidth exclamation mark
    ("ff02", '"'),  # fullwidth quotation mark
    ("ff03", "#"),  # fullwidth number sign
    ("ff04", "$"),  # fullwidth dollar sign
    ("ff05", "%"),  # fullwidth percent sign
    ("ff06", "&"),  # fullwidth ampersand
    ("ff07", "'"),  # fullwidth apostrophe
    ("ff08", "("),  # fullwidth left parenthesis
    ("ff09", ")"),  # fullwidth right parenthesis
    ("ff0a", "*"),  # fullwidth asterisk
    ("ff0b", "+"),  # fullwidth plus sign
    ("ff0c", ","),  # fullwidth comma
    ("ff0d", "-"),  # fullwidth hyphen-minus
    ("ff0f", "/"),  # fullwidth solidus
    ("ff1a", ":"),  # fullwidth colon
    ("ff1b", ";"),  # fullwidth semicolon
    ("ff1c", "<"),  # fullwidth less-than sign
    ("ff1d", "="),  # fullwidth equals sign
    ("ff1e", ">"),  # fullwidth greater-than sign
    ("ff1f", "?"),  # fullwidth question mark
    ("ff20", "@"),  # fullwidth commercial at
    ("ff3b", "["),  # fullwidth left square bracket
    ("ff3c", "\\"),  # fullwidth reverse solidus
    ("ff3d", "]"),  # fullwidth right square bracket
    ("ff3e", "^"),  # fullwidth circumflex
    ("ff3f", "_"),  # fullwidth low line
    ("ff40", "`"),  # fullwidth grave accent
    ("ff5b", "{"),  # fullwidth left curly bracket
    ("ff5c", "|"),  # fullwidth vertical line
    ("ff5d", "}"),  # fullwidth right curly bracket
    ("ff5e", "~"),  # fullwidth tilde
)

#: 刻意不纳入禁令的邻近字符. 列在此处是为了让"为什么它没被报"有据可查.
ALLOWED_NEIGHBOURS: dict[str, str] = {
    "\u00b7": "U+00B7 MIDDLE DOT(拉丁补充区, 非全角), 用作行内分隔符, 如 `0x00` 极对数 · `0x01`",
    "\u00b0": "U+00B0 度符号, 非标点",
    "\u00b1": "U+00B1 正负号, 非标点",
    "\u03a9": "U+03A9 欧姆, 单位符号",
    "\u03c0": "U+03C0 圆周率, 常量符号",
}

#: 替换结果落在这个集合里时, 其后补一个空格(只针对被替换的字符).
SPACED_AFTER = frozenset(",.;:?!")  # noqa: SIM905 - 字符集比 list 更能表达语义

#: 紧邻其前不补空格的字符: 收尾标点(半角与全角都列出, 因为全角还在源文里).
#:
#: `*` 与 `_` 也在其中: 句号紧接 `**` 时补空格会把收尾强调符变成 "** ", markdown
#: 粗体随即失效, 这是语义损失, 比排版拥挤更不可接受. `|` 同理, 避免表格单元格尾随空格.
_NO_SPACE_BEFORE = frozenset(",.;:?!)]}\"'*_|") | frozenset(
    chr(code)
    for code in (
        0x3001,  # ideographic comma
        0x3002,  # ideographic full stop
        0x300D,  # corner bracket, close
        0x300F,  # white corner bracket, close
        0x3011,  # lenticular bracket, close
        0x3015,  # tortoise shell bracket, close
        0x2019,  # right single quotation mark
        0x201D,  # right double quotation mark
        0x2014,  # em dash
        0x2026,  # horizontal ellipsis
        0xFF01,  # fullwidth exclamation mark
        0xFF09,  # fullwidth right parenthesis
        0xFF0C,  # fullwidth comma
        0xFF1A,  # fullwidth colon
        0xFF1B,  # fullwidth semicolon
        0xFF1F,  # fullwidth question mark
    )
)


@dataclass(frozen=True)
class Issue:
    """一处违规. line/column 均为 1 基, column 按字符数而非字节数计."""

    path: str
    line: int
    column: int
    char: str
    replacement: str

    def as_text(self) -> str:
        return (
            f"{self.path}:{self.line}:{self.column}: "
            f"U+{ord(self.char):04X} {self.char!r} -> {self.replacement!r}"
        )

    def as_dict(self) -> dict[str, object]:
        return {
            "path": self.path,
            "line": self.line,
            "column": self.column,
            "codepoint": f"U+{ord(self.char):04X}",
            "char": self.char,
            "replacement": self.replacement,
        }


def build_mapping() -> dict[str, str]:
    """把码位表展开为 char -> replacement. 只在这里构造, 调用方不得另建副本."""
    return {chr(int(code, 16)): repl for code, repl in _PUNCT_TABLE}


def scan_text(text: str, path: str = "<text>") -> list[Issue]:
    """扫描一段文本, 按出现顺序返回全部违规. 纯函数, 不做 IO."""
    mapping = build_mapping()
    issues: list[Issue] = []
    for lineno, line in enumerate(text.splitlines(), start=1):
        for column, char in enumerate(line, start=1):
            replacement = mapping.get(char)
            if replacement is not None:
                issues.append(Issue(path, lineno, column, char, replacement))
    return issues


def fix_text(text: str) -> tuple[str, int]:
    """按映射替换并补空格. 返回 (新文本, 改动字符数). 纯函数.

    改动字符数包含替换与补入的空格, 便于 CLI 汇报"动了多少处".
    """
    mapping = build_mapping()
    out: list[str] = []
    changed = 0
    for index, char in enumerate(text):
        replacement = mapping.get(char)
        if replacement is None:
            out.append(char)
            continue
        out.append(replacement)
        changed += 1
        if replacement not in SPACED_AFTER:
            continue
        following = text[index + 1] if index + 1 < len(text) else ""
        if not following or following.isspace() or following in _NO_SPACE_BEFORE:
            continue
        out.append(" ")
        changed += 1
    return "".join(out), changed


def read_text(path: Path) -> str | None:
    """按 UTF-8 读取; 二进制或非 UTF-8 返回 None(跳过而非报错).

    直接按字节解码而非用 `open()` 的文本模式: 后者会做换行翻译, 写回时可能
    把 CRLF 变成 LF, 那不是本工具的职责.
    """
    try:
        raw = path.read_bytes()
    except OSError:
        return None
    if b"\x00" in raw[:4096]:
        return None
    try:
        return raw.decode("utf-8")
    except UnicodeDecodeError:
        return None


def is_candidate(path: Path) -> bool:
    """是否纳入检查: 目录不在 EXCLUDED_DIRS, 且扩展名命中或文件名在 NAMED_FILES.

    目录排除放在这里而不是只放在 `iter_repo_files`: `--all`, `--staged` 与显式路径
    三条入口必须给同一个结论, 否则同一次提交里 `--all` 放过 `.workbuddy/` 的笔记,
    钩子却把它拦下, 规则就自相矛盾了.
    """
    if any(part in EXCLUDED_DIRS for part in path.parts):
        return False
    if not path.is_file():
        return False
    return path.suffix.lower() in SOURCE_SUFFIXES or path.name in NAMED_FILES


def iter_repo_files(root: Path = REPO_ROOT) -> list[Path]:
    """遍历仓库内所有候选文件, 跳过 EXCLUDED_DIRS. 结果按路径排序, 便于稳定输出."""
    found: list[Path] = []
    for path in sorted(root.rglob("*")):
        if any(part in EXCLUDED_DIRS for part in path.parts):
            continue
        if is_candidate(path):
            found.append(path)
    return found


def expand_targets(targets: list[str]) -> list[Path]:
    """把 CLI 参数展开为文件列表. 目录递归, 文件直取, 不存在的路径报错."""
    files: list[Path] = []
    for target in targets:
        path = Path(target)
        if not path.exists():
            raise FileNotFoundError(target)
        if path.is_dir():
            files.extend(p for p in sorted(path.rglob("*")) if is_candidate(p))
        elif is_candidate(path):
            files.append(path)
    return files


def read_staged_text(path: Path) -> str | None:
    """读取**索引里**的文本(`:<path>`), 二进制或非 UTF-8 返回 None.

    为什么不读工作区: 钩子要审的是即将提交的内容, 也就是索引里的对象. 两者在
    "add 之后又改工作区"时会不一致, 读工作区会放过索引里的全角标点, 也会
    误拦已经改好但还没重新 add 的文件. 这里读索引, 判定与提交内容严格一致.
    """
    try:
        raw = subprocess.run(
            ["git", "show", f":{display_name(path)}"],
            cwd=REPO_ROOT,
            capture_output=True,
            check=True,
        ).stdout
    except (subprocess.CalledProcessError, FileNotFoundError):
        return None
    if b"\x00" in raw[:4096]:
        return None
    try:
        return raw.decode("utf-8")
    except UnicodeDecodeError:
        return None


def staged_files() -> list[Path]:
    """取 git 暂存区中新增/修改/重命名的文件(绝对路径)."""
    try:
        raw = subprocess.run(
            ["git", "diff", "--cached", "--name-only", "--diff-filter=ACMR", "-z"],
            cwd=REPO_ROOT,
            capture_output=True,
            check=True,
        ).stdout
    except (subprocess.CalledProcessError, FileNotFoundError) as exc:
        raise RuntimeError("无法读取 git 暂存区") from exc
    files: list[Path] = []
    for name in raw.decode("utf-8", errors="replace").split("\x00"):
        if not name:
            continue
        path = (REPO_ROOT / name).resolve()
        if path.exists() and is_candidate(path):
            files.append(path)
    return files


def check_files(
    files: list[Path], *, fix: bool, from_index: bool = False
) -> tuple[list[Issue], int]:
    """检查(或修复)给定文件. 返回 (残留违规, 已修复字符数).

    `from_index=True` 时读索引内容且不允许改写(索引不可就地重写).
    """
    issues: list[Issue] = []
    fixed_total = 0
    for path in files:
        text = read_staged_text(path) if from_index else read_text(path)
        if text is None:
            continue
        display = display_name(path)
        if fix and not from_index:
            new_text, count = fix_text(text)
            if count:
                path.write_bytes(new_text.encode("utf-8"))
                fixed_total += count
            issues.extend(scan_text(new_text, display))
        else:
            issues.extend(scan_text(text, display))
    return issues, fixed_total


def display_name(path: Path) -> str:
    """仓库内文件用相对路径输出, 便于编辑器跳转与 diff 阅读."""
    try:
        return path.resolve().relative_to(REPO_ROOT).as_posix()
    except ValueError:
        return path.as_posix()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="check_punctuation",
        description="拒绝文本文件中的中文全角标点(规则见 AGENTS.md §9.1).",
    )
    parser.add_argument("paths", nargs="*", help="待检查的文件或目录")
    parser.add_argument("--all", action="store_true", help=f"检查整个仓库({REPO_ROOT.name})")
    parser.add_argument(
        "--staged",
        action="store_true",
        help="只检查 git 暂存区中的文件; 判定依据是索引里的对象, 不是工作区文件",
    )
    parser.add_argument("--fix", action="store_true", help="就地改写为半角标点")
    parser.add_argument("--table", action="store_true", help="打印映射表与例外清单, 然后退出")
    parser.add_argument("--json", action="store_true", help="以 JSON 输出结果, 便于机器消费")
    parser.add_argument("--quiet", "-q", action="store_true", help="只输出汇总, 不逐条列违规")
    parser.add_argument("--max-report", type=int, default=200, help="最多逐条列出的违规数")
    return parser


def print_table() -> None:
    mapping = build_mapping()
    print(f"映射表({len(mapping)} 个字符):")
    for code, repl in _PUNCT_TABLE:
        char = chr(int(code, 16))
        print(f"  U+{code.upper()}  {char}  ->  {repl}")
    print()
    print("刻意允许的邻近字符:")
    for char, reason in ALLOWED_NEIGHBOURS.items():
        print(f"  U+{ord(char):04X}  {reason}")


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.table:
        print_table()
        return 0

    try:
        if args.staged:
            files = staged_files()
        elif args.all:
            files = iter_repo_files()
        elif args.paths:
            files = expand_targets(args.paths)
        else:
            print("错误: 需要 --all, --staged 或至少一个路径", file=sys.stderr)
            return 2
    except FileNotFoundError as exc:
        print(f"错误: 路径不存在: {exc}", file=sys.stderr)
        return 2
    except RuntimeError as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 2

    if args.staged and args.fix:
        print(
            "错误: --staged 与 --fix 不能同用. 改写只能作用于工作区文件, "
            "索引里的对象无法就地重写; 请先对工作区执行 --fix, 重新 add 后再提交.",
            file=sys.stderr,
        )
        return 2

    issues, fixed_total = check_files(files, fix=args.fix, from_index=args.staged)

    if args.json:
        print(
            json.dumps(
                {
                    "scanned": len(files),
                    "fixed": fixed_total,
                    "issues": [issue.as_dict() for issue in issues],
                },
                ensure_ascii=False,
                indent=2,
            )
        )
    else:
        if not args.quiet:
            for issue in issues[: args.max_report]:
                print(issue.as_text())
            if len(issues) > args.max_report:
                print(f"... 另有 {len(issues) - args.max_report} 条未列出(用 --max-report 调整)")
        if args.fix:
            print(f"已修复 {fixed_total} 处, 残留 {len(issues)} 处, 扫描 {len(files)} 个文件")
            if issues:
                print("错误: 仍有全角标点未修复", file=sys.stderr)
        else:
            print(f"违规 {len(issues)} 处, 扫描 {len(files)} 个文件")
            if issues:
                print(
                    "错误: 发现中文全角标点(规则见 AGENTS.md §9.1). "
                    "可用 --fix 自动改写, 或手工修正后重新提交.",
                    file=sys.stderr,
                )

    return 1 if issues else 0


if __name__ == "__main__":
    sys.exit(main())
