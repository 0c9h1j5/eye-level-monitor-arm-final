"""v3 후보 계산(6일차 기구 설계 재설계). 작성 최현준.

models/monitor_arm_v2.xml에서 손목~모니터 받침(J6 피벗, monitor_mount) 위치와 손목 블록만 바꾼 후보 모델을 임시로 만들어
check_reach와 같은 방법(새 겹침 검사, 사람 몸 범위 통일, R-08~R-10)으로 비교한다. 관절 범위는 모두 ±150° 이내(v1·v2도 같음).
  뒤(back): 손목 중심에서 J6 피벗까지 -y 방향 거리(v2 0.056 m)
  높이(z0): 손목 중심에서 J6 피벗까지 앞팔 축(z) 방향. 음수 = 앞팔 쪽(v2 -0.080 m), 양수 = 앞팔 끝 너머
  손목 블록은 손목과 피벗 사이를 잇도록 z 가운데를 z0/4에 둔다(v2의 -0.020 m와 같은 비율).
사용: uv run python scripts/v3_candidates.py [후보 이름 ...]   (이름 없으면 전부)
"""
import re
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_reach as cr  # noqa: E402

V2 = (cr.ROOT / "models/monitor_arm_v2.xml").read_text(encoding="utf8")

CANDS = {          # 이름: (뒤 m, 높이 z0 m)
    "v2(기준)": (0.056, -0.080),
    "a 받침을 앞팔 끝 너머로": (0.056, +0.080),
    "b a + 뒤 80 mm": (0.080, +0.080),
    "c 앞팔 끝 너머 40 mm": (0.056, +0.040),
    "d 앞팔 끝 너머 120 mm": (0.056, +0.120),
    "e a + 뒤 100 mm": (0.100, +0.080),
}


def variant(back, z0):
    t = V2
    t, n = re.subn(r'(<body name="monitor_mount" pos="0 )-0\.0560 -0\.0800"', rf'\g<1>-{back:.4f} {z0:.4f}"', t)
    assert n == 1
    t, n = re.subn(r'(<geom name="wrist_block" type="box" pos="0 -0\.0400 )-0\.0200"', rf'\g<1>{z0 / 4:.4f}"', t)
    assert n == 1
    return t.replace('<include file="../scenes/monitor.xml"/>', f'<include file="{cr.ROOT / "scenes/monitor.xml"}"/>')


def evaluate(label, text, seeds=60):
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "cand.xml"
        f.write_text(text, encoding="utf8")
        r = cr.Reach(f)
        res = [r.check(k, seeds=seeds) for k in cr.KEYS]
    parts = []
    for x in res:
        parts.append(f"{x['key']}:" + ("닿음" if x["status"] == "닿음" else f"{x['status']}(최대 {cr.D_SCREEN - x['short']:.3f})"))
    per = {k: min(x["clear"][k] for x in res) * 1000 for k in ("겹침", "받침")}
    print(f"{label:<26} | " + " ".join(parts) + f" | 겹침 최소 {per['겹침']:.1f} mm", flush=True)
    return res


if __name__ == "__main__":
    names = sys.argv[1:] or list(CANDS)
    for n in names:
        b, z = CANDS[n]
        evaluate(f"{n} (뒤 {b*1000:.0f}, z0 {z*1000:+.0f})", variant(b, z))
