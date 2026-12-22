"""문서의 상대 링크가 실제로 열리는지 검사한다.

사용: uv run python scripts/check_links.py

README.md와 docs/·blender/·logs/ 아래 Markdown·HTML 파일에서 Markdown 링크
[텍스트](대상)와 HTML href·src 속성의 상대 경로를 모아, 파일이 있는 폴더를
기준으로 대상 파일(또는 폴더)이 존재하는지 확인한다. http·https·mailto 링크는 건너뛴다.
Markdown 파일로 가는 링크의 #조각(앵커)과 같은 페이지 #링크는 그 파일의 절 제목에서 만든
GitHub 식별자(소문자, 글자·숫자·밑줄·하이픈·공백만 남기고 공백은 하이픈, 같은 제목은 -1·-2)와 대조한다.
코드 블록 안 제목은 세지 않는다. HTML 파일의 #조각은 id 속성과 대조한다.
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


HEADING = re.compile(r"^(#{1,6})\s+(.+?)\s*#*\s*$")
_ANCHORS = {}


def slug(text):
    text = re.sub(r"<[^>]+>", "", text)
    text = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", text)     # 링크는 글자만
    text = text.replace("`", "").replace("*", "").strip().lower()
    text = "".join(ch for ch in text if ch.isalnum() or ch in "-_ ")
    return text.replace(" ", "-")


def anchors(path):
    if path in _ANCHORS:
        return _ANCHORS[path]
    found, counts, fence = set(), {}, False
    text = path.read_text(encoding="utf-8", errors="replace")
    if path.suffix == ".html":
        found = set(re.findall(r"""id\s*=\s*["']([^"']+)["']""", text))
    else:
        for line in text.splitlines():
            if line.lstrip().startswith(("```", "~~~")):
                fence = not fence
                continue
            m = None if fence else HEADING.match(line)
            if m:
                base = slug(m.group(2))
                n = counts.get(base, 0)
                counts[base] = n + 1
                found.add(base if n == 0 else f"{base}-{n}")
    _ANCHORS[path] = found
    return found


def check_file(path):
    bad = []
    for target in targets(path.read_text(encoding="utf-8", errors="replace")):
        if target.startswith(("http://", "https://", "mailto:", "tel:")):
            continue
        rel, _, frag = target.partition("#")
        rel = unquote(rel.strip())
        dest = path if not rel else path.parent / rel
        if not dest.exists():
            bad.append((path.relative_to(ROOT), target))
            continue
        frag = unquote(frag).strip()
        if frag and dest.is_file() and dest.suffix in (".md", ".html") and frag.lower() not in anchors(dest):
            bad.append((path.relative_to(ROOT), target + " (절 제목 없음)"))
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
