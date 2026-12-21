"""문서의 상대 링크가 실제로 열리는지 검사한다.

사용: uv run python scripts/check_links.py

README.md와 docs/·blender/·logs/ 아래 Markdown·HTML 파일에서 Markdown 링크
[텍스트](대상)와 HTML href·src 속성의 상대 경로를 모아, 파일이 있는 폴더를
기준으로 대상 파일(또는 폴더)이 존재하는지 확인한다. http·https·mailto 링크와
#로 시작하는 같은 페이지 링크는 건너뛴다. 링크 뒤에 붙은 #조각(앵커)은 경로
존재만 본다(앵커 이름까지는 검사하지 않는다).
"""
import re
import sys
from pathlib import Path
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parent.parent
SCAN_DIRS = [ROOT, ROOT / "docs", ROOT / "blender", ROOT / "logs"]

MD_LINK = re.compile(r"!?\[[^\]]*\]\(\s*<([^>]+)>|!?\[[^\]]*\]\(\s*([^)\s]+)")
HTML_ATTR = re.compile(r"""(?:href|src)\s*=\s*["']([^"']+)["']""")


def targets(text):
    for m in MD_LINK.finditer(text):
        yield m.group(1) or m.group(2)
    for m in HTML_ATTR.finditer(text):
        yield m.group(1)


def check_file(path):
    bad = []
    for target in targets(path.read_text(encoding="utf-8", errors="replace")):
        if target.startswith(("#", "http://", "https://", "mailto:", "tel:")):
            continue
        rel = unquote(target.split("#", 1)[0].strip())
        if not rel:
            continue
        if not (path.parent / rel).exists():
            bad.append((path.relative_to(ROOT), target))
    return bad


def main():
    files = []
    seen = set()
    for d in SCAN_DIRS:
        for pattern in ("*.md", "*.html"):
            for p in sorted(d.rglob(pattern)):
                if ".venv" in p.parts or p in seen:
                    continue
                seen.add(p)
                files.append(p)
    bad = []
    for p in files:
        bad.extend(check_file(p))
    for where, target in bad:
        print(f"없음: {where} -> {target}")
    print(f"검사한 파일 {len(files)}개, 링크 실패 {len(bad)}건")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
