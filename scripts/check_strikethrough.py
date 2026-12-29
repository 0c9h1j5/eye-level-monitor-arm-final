# /// script
# dependencies = ["cmarkgfm==2025.10.22"]
# ///
"""범위 표시가 취소선으로 바뀌는지 검사한다.

실행: uv run scripts/check_strikethrough.py
의도한 취소선은 물결표 두 개씩으로 감싼다.
"""
import re
from pathlib import Path

from cmarkgfm import github_flavored_markdown_to_html
from cmarkgfm.cmark import Options

ROOT = Path(__file__).resolve().parents[1]


def deletions(source, *, double_only=False):
    options = Options.CMARK_OPT_UNSAFE
    if double_only:
        options |= Options.CMARK_OPT_STRIKETHROUGH_DOUBLE_TILDE
    html = github_flavored_markdown_to_html(source, options)
    return re.findall(r"<del>.*?</del>", html, re.DOTALL)


def main():
    failures = 0
    for path in sorted(ROOT.rglob("*.md")):
        relative = path.relative_to(ROOT)
        if any(part.startswith(".") for part in relative.parts):
            continue
        source = path.read_text(encoding="utf-8")
        if "~" not in source:
            continue
        actual = deletions(source)
        expected = deletions(source, double_only=True)
        if actual != expected:
            failures += 1
            print(f"{relative}: 취소선 {len(actual)}개, 이중 물결표 기준 {len(expected)}개")
    print(f"의도하지 않은 취소선이 있는 문서 {failures}개")
    return int(failures > 0)


if __name__ == "__main__":
    raise SystemExit(main())
