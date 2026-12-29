"""재현 명령이 실제로 도는지(D06-4·최종 사양에 적은 명령). 재검수에서 --move가 정의 순서 때문에 NameError로 끝났다."""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_move_requirement_command_runs():
    out = subprocess.run([sys.executable, str(ROOT / "scripts/search_stop_limits.py"), "--move", "--quick"],
                         cwd=ROOT, capture_output=True, text=True, timeout=600)
    assert out.returncode == 0, out.stderr[-2000:]
    line = [x for x in out.stdout.splitlines() if x.startswith("J3 ≥")][0]
    value = float(line.split("[")[1].split("]")[0].split()[0])
    assert abs(value - 29.76) < 0.05            # J2, J3 운전 범위(−85° 이상)


def test_return_sweep_includes_operating_floor():
    out = subprocess.run([sys.executable, str(ROOT / "scripts/check_return_sweep.py")], cwd=ROOT,
                         capture_output=True, text=True, timeout=600)
    assert out.returncode == 0, out.stderr[-2000:]
    assert "28.12" in out.stdout                 # −85° 경계를 넣은 최장(이전 10° 격자는 28.04)
    assert "이전 운전 규칙 안 101개" in out.stdout and "27.70" in out.stdout
    assert "230경로 중 새 운전 규칙 안 55개" in out.stdout and "27.60" in out.stdout
    assert "운전 범위 밖 출발 175개 포함 전체 230개 최장 27.83" in out.stdout
