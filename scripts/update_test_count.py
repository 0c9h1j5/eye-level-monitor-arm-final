"""시험 수를 문서에 자동으로 맞춘다. 작성 최현준.

`pytest --collect-only -q`로 모은 시험 수를 D04의 "현재 N개 시험" 문구에 써 넣는다. 커밋 전에 돌린다.
실행: uv run python scripts/update_test_count.py [--check]   (--check는 다르면 1로 끝난다)
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TARGETS = [ROOT / "docs/D04_tests.md"]
PATTERN = re.compile(r"현재 \d+개 시험")


def collected() -> int:
    out = subprocess.run([sys.executable, "-m", "pytest", "--collect-only", "-q"], cwd=ROOT, capture_output=True, text=True).stdout
    m = re.search(r"(\d+) tests? collected", out)
    if not m:
        raise SystemExit("시험 수를 읽지 못했다:\n" + out[-500:])
    return int(m.group(1))


def main():
    n = collected()
    check = "--check" in sys.argv
    stale = []
    for p in TARGETS:
        s = p.read_text(encoding="utf-8")
        new = PATTERN.sub(f"현재 {n}개 시험", s)
        if new != s:
            stale.append(p.name)
            if not check:
                p.write_text(new, encoding="utf-8")
    print(f"시험 {n}개, {'다름: ' + ', '.join(stale) if stale else '문서와 같음'}{'' if check else ' (고침)' if stale else ''}")
    return 1 if check and stale else 0


if __name__ == "__main__":
    sys.exit(main())
