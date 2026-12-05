"""tools/check_punctuation.py 的自检.

覆盖: 码位映射的正确性与纯 ASCII 性, 违规定位的行列号, 1:1 替换与幂等性,
例外字符的放行, 文件级修复与二进制跳过, CLI 退出码与 JSON 输出,
以及仓库当前状态本身是否干净.

全部离线运行: 样本写在临时目录里, 不触碰总线和仓库内文件.
夹具中的全角字符一律用 `chr()` 构造, 否则本文件会违反它自己检查的规则.
"""

from __future__ import annotations

import io
import json
import shutil
import subprocess
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest import mock

from tools import check_punctuation
from tools.check_punctuation import (
    ALLOWED_NEIGHBOURS,
    REPO_ROOT,
    build_mapping,
    check_files,
    expand_targets,
    fix_text,
    is_candidate,
    iter_repo_files,
    main,
    read_text,
    scan_text,
)

COMMA = chr(0xFF0C)
DUNHAO = chr(0x3001)
FULL_STOP = chr(0x3002)
COLON = chr(0xFF1A)
SEMICOLON = chr(0xFF1B)
QUESTION = chr(0xFF1F)
LPAREN = chr(0xFF08)
RPAREN = chr(0xFF09)
LENTICULAR_OPEN = chr(0x3010)
LENTICULAR_CLOSE = chr(0x3011)
CORNER_OPEN = chr(0x300C)
CORNER_CLOSE = chr(0x300D)
CURLY_OPEN = chr(0x201C)
CURLY_CLOSE = chr(0x201D)
ELLIPSIS = chr(0x2026)
EM_DASH = chr(0x2014)
IDEO_SPACE = chr(0x3000)
MIDDLE_DOT = chr(0x00B7)


def run_main(argv: list[str]) -> tuple[int, str, str]:
    """跑一次 CLI, 返回 (退出码, stdout, stderr)."""
    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
        code = main(argv)
    return code, out.getvalue(), err.getvalue()


class MappingTest(unittest.TestCase):
    """映射表本身的性质."""

    def test_representative_characters(self) -> None:
        mapping = build_mapping()
        self.assertEqual(mapping[COMMA], ",")
        self.assertEqual(mapping[DUNHAO], ",")
        self.assertEqual(mapping[FULL_STOP], ".")
        self.assertEqual(mapping[COLON], ":")
        self.assertEqual(mapping[SEMICOLON], ";")
        self.assertEqual(mapping[QUESTION], "?")
        self.assertEqual(mapping[LPAREN], "(")
        self.assertEqual(mapping[RPAREN], ")")
        self.assertEqual(mapping[LENTICULAR_OPEN], "[")
        self.assertEqual(mapping[LENTICULAR_CLOSE], "]")
        self.assertEqual(mapping[CORNER_OPEN], '"')
        self.assertEqual(mapping[CORNER_CLOSE], '"')
        self.assertEqual(mapping[CURLY_OPEN], '"')
        self.assertEqual(mapping[CURLY_CLOSE], '"')
        self.assertEqual(mapping[ELLIPSIS], "...")
        self.assertEqual(mapping[EM_DASH], "-")
        self.assertEqual(mapping[IDEO_SPACE], " ")

    def test_replacements_are_pure_ascii(self) -> None:
        for char, replacement in build_mapping().items():
            self.assertTrue(
                all(ord(item) < 128 for item in replacement),
                f"U+{ord(char):04X} 的替换值不是纯 ASCII: {replacement!r}",
            )

    def test_allowed_neighbours_are_not_mapped(self) -> None:
        mapping = build_mapping()
        for char in ALLOWED_NEIGHBOURS:
            self.assertNotIn(char, mapping, f"U+{ord(char):04X} 应当被放行")

    def test_mapping_is_stable(self) -> None:
        self.assertEqual(build_mapping(), build_mapping())


class ScanTest(unittest.TestCase):
    """违规定位."""

    def test_reports_line_and_column(self) -> None:
        text = "clean first line\n" + "状态" + COMMA + "正常" + FULL_STOP + "\n"
        issues = scan_text(text, "sample.md")
        self.assertEqual(len(issues), 2)
        self.assertEqual(issues[0].line, 2)
        self.assertEqual(issues[0].column, 3)
        self.assertEqual(issues[0].replacement, ",")
        self.assertEqual(issues[1].line, 2)
        self.assertEqual(issues[1].column, 6)
        self.assertEqual(issues[1].replacement, ".")

    def test_multiple_issues_on_one_line(self) -> None:
        text = COMMA + DUNHAO + FULL_STOP
        self.assertEqual(len(scan_text(text)), 3)

    def test_inline_code_and_fenced_block_are_scanned(self) -> None:
        text = "说明" + COLON + "代码里也不能有标点\n\n```\n# 注释" + COMMA + "逗号\n```\n"
        issues = scan_text(text, "sample.md")
        self.assertEqual(len(issues), 2, "围栏代码块与正文适用同一规则")

    def test_clean_text_yields_nothing(self) -> None:
        text = "State: ok, value=0x1C; ratio 2.5\n" + "状态: 正常" + "\n"
        self.assertEqual(scan_text(text), [])

    def test_issue_serialisation(self) -> None:
        issue = scan_text("a" + COMMA, "x.py")[0]
        self.assertIn("x.py:1:2", issue.as_text())
        payload = issue.as_dict()
        self.assertEqual(payload["codepoint"], "U+FF0C")
        self.assertEqual(payload["replacement"], ",")
        json.dumps(payload)


class FixTest(unittest.TestCase):
    """替换语义: 替换标点, 并按需补一个空格, 幂等."""

    def test_basic_substitution(self) -> None:
        fixed, count = fix_text("a" + COMMA + "b" + FULL_STOP + "c" + COLON)
        self.assertEqual((fixed, count), ("a, b. c:", 5))

    def test_space_added_after_colon(self) -> None:
        fixed, count = fix_text("状态" + COLON + "正常")
        self.assertEqual((fixed, count), ("状态: 正常", 2))

    def test_space_added_between_cjk_after_comma(self) -> None:
        fixed, _ = fix_text("配置" + COMMA + "参数")
        self.assertEqual(fixed, "配置, 参数")

    def test_space_after_semicolon_and_question(self) -> None:
        fixed, _ = fix_text("a" + SEMICOLON + "b" + QUESTION + "c")
        self.assertEqual(fixed, "a; b? c")

    def test_colon_before_ascii_gets_space(self) -> None:
        fixed, _ = fix_text("见" + COLON + "`§5.3`")
        self.assertEqual(fixed, "见: `§5.3`")

    def test_no_space_at_line_end(self) -> None:
        fixed, count = fix_text("结束" + FULL_STOP + "\n")
        self.assertEqual((fixed, count), ("结束.\n", 1))

    def test_no_space_before_closing_bracket(self) -> None:
        fixed, count = fix_text(LPAREN + "见 §7" + FULL_STOP + RPAREN)
        self.assertEqual((fixed, count), ("(见 §7.)", 3))

    def test_no_space_before_emphasis_marker(self) -> None:
        fixed, count = fix_text("**不得当作事实使用" + FULL_STOP + "**")
        self.assertEqual((fixed, count), ("**不得当作事实使用.**", 1), "收尾 ** 前补空格会让粗体失效")

    def test_no_space_before_table_separator(self) -> None:
        fixed, _ = fix_text("| 参数" + COMMA + "|")
        self.assertEqual(fixed, "| 参数,|")

    def test_no_space_before_fullwidth_punctuation(self) -> None:
        fixed, count = fix_text("正文" + COMMA + DUNHAO + "后")
        self.assertEqual((fixed, count), ("正文,, 后", 3))

    def test_no_space_inside_brackets(self) -> None:
        fixed, _ = fix_text(LPAREN + "a" + RPAREN)
        self.assertEqual(fixed, "(a)")

    def test_ellipsis_expands_without_trailing_space(self) -> None:
        fixed, count = fix_text("待确认" + ELLIPSIS + "后")
        self.assertEqual((fixed, count), ("待确认...后", 1))

    def test_em_dash_pair_becomes_double_hyphen(self) -> None:
        fixed, count = fix_text("A" + EM_DASH + EM_DASH + "B")
        self.assertEqual((fixed, count), ("A--B", 2))

    def test_ideographic_space_becomes_ascii_space(self) -> None:
        fixed, _ = fix_text("a" + IDEO_SPACE + "b")
        self.assertEqual(fixed, "a b")

    def test_corner_quotes_become_double_quotes(self) -> None:
        fixed, _ = fix_text(CORNER_OPEN + "原文如此" + CORNER_CLOSE)
        self.assertEqual(fixed, '"原文如此"')

    def test_middle_dot_is_preserved(self) -> None:
        source = "`0x00` 极对数 " + MIDDLE_DOT + " `0x01`"
        fixed, count = fix_text(source)
        self.assertEqual((fixed, count), (source, 0))

    def test_idempotent(self) -> None:
        source = "配置项" + COMMA + LPAREN + "只读" + RPAREN + ELLIPSIS
        once, first = fix_text(source)
        twice, second = fix_text(once)
        self.assertGreater(first, 0)
        self.assertEqual(once, twice)
        self.assertEqual(second, 0)
        self.assertEqual(scan_text(once), [])


class FileTest(unittest.TestCase):
    """文件级行为: 写回, 保留换行, 跳过二进制."""

    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_fix_writes_back_and_leaves_nothing(self) -> None:
        path = self.root / "sample.md"
        path.write_text("配置" + COMMA + "参数", encoding="utf-8")
        issues, fixed = check_files([path], fix=True)
        self.assertEqual(fixed, 2)
        self.assertEqual(issues, [])
        self.assertEqual(path.read_text(encoding="utf-8"), "配置, 参数")

    def test_check_only_does_not_modify(self) -> None:
        path = self.root / "sample.md"
        path.write_text("a" + COMMA, encoding="utf-8")
        issues, fixed = check_files([path], fix=False)
        self.assertEqual((len(issues), fixed), (1, 0))
        self.assertEqual(path.read_text(encoding="utf-8"), "a" + COMMA)

    def test_crlf_preserved(self) -> None:
        path = self.root / "sample.md"
        path.write_bytes(("a" + COMMA + "b\r\nc\r\n").encode("utf-8"))
        check_files([path], fix=True)
        self.assertEqual(path.read_bytes(), b"a, b\r\nc\r\n")

    def test_binary_file_skipped(self) -> None:
        path = self.root / "blob.md"
        path.write_bytes(b"\x00\x01" + COMMA.encode("utf-8"))
        self.assertIsNone(read_text(path))
        self.assertEqual(check_files([path], fix=True), ([], 0))
        self.assertIn(b"\x00", path.read_bytes(), "二进制文件不应被改写")

    def test_non_utf8_file_skipped(self) -> None:
        path = self.root / "gbk.md"
        path.write_bytes(b"\xd6\xd0\xce\xc4")
        self.assertIsNone(read_text(path))
        self.assertEqual(check_files([path], fix=False), ([], 0))

    def test_exclusion_applies_to_explicit_paths_too(self) -> None:
        notes = self.root / ".workbuddy" / "memory"
        notes.mkdir(parents=True)
        path = notes / "2026-12-06.md"
        path.write_text("笔记" + COMMA + "含全角标点\n", encoding="utf-8")
        self.assertFalse(is_candidate(path), "显式路径也要遵守目录排除")
        self.assertEqual(expand_targets([str(path)]), [], "显式路径也要遵守目录排除")
        self.assertEqual(scan_text(read_text(path), "x")[0].line, 1, "文件本身仍有全角标点, 只是被排除")

    def test_suffix_filter(self) -> None:
        for name, expected in (("a.py", True), ("a.md", True), ("a.pdf", False)):
            path = self.root / name
            path.write_text("x", encoding="utf-8")
            self.assertEqual(is_candidate(path), expected, name)

    def test_extensionless_hook_is_candidate(self) -> None:
        path = self.root / "pre-commit"
        path.write_text("#!/bin/sh\n", encoding="utf-8")
        self.assertTrue(is_candidate(path), "无扩展名的 git 钩子必须被检查")

    def test_hook_in_this_repo_is_scanned(self) -> None:
        path = REPO_ROOT / ".githooks" / "pre-commit"
        self.assertTrue(is_candidate(path))
        self.assertIn(path, iter_repo_files())


class CliTest(unittest.TestCase):
    """退出码与输出格式."""

    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_no_target_is_usage_error(self) -> None:
        code, out, err = run_main([])
        self.assertEqual(code, 2)
        self.assertIn("错误", err)

    def test_missing_path_is_usage_error(self) -> None:
        code, _, err = run_main([str(self.root / "absent.md")])
        self.assertEqual(code, 2)
        self.assertIn("不存在", err)

    def test_clean_file_exits_zero(self) -> None:
        path = self.root / "ok.md"
        path.write_text("状态: 正常\n", encoding="utf-8")
        code, out, _ = run_main([str(path)])
        self.assertEqual(code, 0)
        self.assertIn("违规 0 处", out)

    def test_dirty_file_exits_one(self) -> None:
        path = self.root / "bad.md"
        path.write_text("a" + COMMA + "b\n", encoding="utf-8")
        code, out, err = run_main([str(path)])
        self.assertEqual(code, 1)
        self.assertIn("U+FF0C", out)
        self.assertIn("§9.1", err)

    def test_quiet_suppresses_details(self) -> None:
        path = self.root / "bad.md"
        path.write_text("a" + COMMA + "\n", encoding="utf-8")
        code, out, _ = run_main([str(path), "--quiet"])
        self.assertEqual(code, 1)
        self.assertNotIn("U+FF0C", out)

    def test_fix_exits_zero_after_repair(self) -> None:
        path = self.root / "bad.md"
        path.write_text("a" + COMMA + "\n", encoding="utf-8")
        code, out, _ = run_main([str(path), "--fix"])
        self.assertEqual(code, 0)
        self.assertIn("已修复 1 处", out)
        self.assertEqual(path.read_text(encoding="utf-8"), "a,\n")

    def test_json_output(self) -> None:
        path = self.root / "bad.md"
        path.write_text("a" + COMMA + "\n", encoding="utf-8")
        code, out, _ = run_main([str(path), "--json"])
        self.assertEqual(code, 1)
        payload = json.loads(out)
        self.assertEqual(payload["scanned"], 1)
        self.assertEqual(len(payload["issues"]), 1)
        self.assertEqual(payload["issues"][0]["codepoint"], "U+FF0C")

    def test_directory_argument_recurses(self) -> None:
        (self.root / "nested").mkdir()
        (self.root / "nested" / "a.md").write_text("a" + COMMA, encoding="utf-8")
        code, out, _ = run_main([str(self.root)])
        self.assertEqual(code, 1)
        self.assertIn("a.md", out)


GIT = shutil.which("git")


@unittest.skipUnless(GIT, "需要 git 可执行文件")
class StagedIndexTest(unittest.TestCase):
    """--staged 必须按索引内容判定, 否则钩子会放过索引里的违规."""

    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.repo = Path(self._tmp.name)
        self._git("init", "-q")
        self._git("config", "user.email", "test@example.com")
        self._git("config", "user.name", "test")
        self._patch = mock.patch.object(check_punctuation, "REPO_ROOT", self.repo)
        self._patch.start()

    def tearDown(self) -> None:
        self._patch.stop()
        self._tmp.cleanup()

    def _git(self, *args: str) -> None:
        subprocess.run(["git", *args], cwd=self.repo, check=True, capture_output=True)

    def test_index_content_wins_over_worktree(self) -> None:
        path = self.repo / "a.md"
        path.write_text("旧" + COMMA + "版本\n", encoding="utf-8")
        self._git("add", "a.md")
        path.write_text("工作区已改好\n", encoding="utf-8")  # 故意不再 add
        files = check_punctuation.staged_files()
        self.assertEqual([p.name for p in files], ["a.md"])
        issues, fixed = check_punctuation.check_files(files, fix=False, from_index=True)
        self.assertEqual(fixed, 0)
        self.assertEqual(len(issues), 1, "索引里仍是旧内容, 应当报违规")

    def test_clean_index_passes(self) -> None:
        path = self.repo / "b.md"
        path.write_text("状态: 正常\n", encoding="utf-8")
        self._git("add", "b.md")
        files = check_punctuation.staged_files()
        self.assertEqual(check_punctuation.check_files(files, fix=False, from_index=True), ([], 0))

    def test_staged_with_fix_is_usage_error(self) -> None:
        path = self.repo / "c.md"
        path.write_text("a" + COMMA, encoding="utf-8")
        self._git("add", "c.md")
        code, _, err = run_main(["--staged", "--fix"])
        self.assertEqual(code, 2)
        self.assertIn("不能同用", err)


class RepoGuardTest(unittest.TestCase):
    """这些用例把"仓库当前是否合规"变成可断言的事实."""

    def test_tool_source_is_clean(self) -> None:
        source = read_text(REPO_ROOT / "tools" / "check_punctuation.py")
        self.assertIsNotNone(source)
        self.assertEqual(scan_text(source, "tools/check_punctuation.py"), [])

    def test_this_file_is_clean(self) -> None:
        source = read_text(Path(__file__).resolve())
        self.assertIsNotNone(source)
        self.assertEqual(scan_text(source, "tests/test_check_punctuation.py"), [])

    def test_repository_is_clean(self) -> None:
        issues, _ = check_files(iter_repo_files(), fix=False)
        if issues:
            listing = "\n".join(issue.as_text() for issue in issues[:20])
            self.fail(f"仓库内仍有全角标点(共 {len(issues)} 处):\n{listing}")

    def test_excluded_directories_are_skipped(self) -> None:
        parts = {part for path in iter_repo_files() for part in path.parts}
        self.assertNotIn(".git", parts)
        self.assertNotIn("__pycache__", parts)


if __name__ == "__main__":
    unittest.main()
