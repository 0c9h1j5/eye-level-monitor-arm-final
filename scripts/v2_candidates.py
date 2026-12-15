"""v2 후보 계산(6일차 기구 설계). 작성 최현준.

models/monitor_arm_v1.xml에서 값 몇 개만 바꾼 후보 모델을 임시로 만들어 check_reach와 같은 방법으로 닿는지·간격을 비교한다.
  가. 클램프(베이스) 위치를 책상 옆쪽으로: 베이스 x (v1 -0.25 m). 책상 가장자리 x = ±0.75 m, 베이스 받침 반지름 0.065 m라 |x| ≤ 0.685 m
  나. 아래팔 L2 늘리기 (v1 0.300 m)
  다. 손목~화면 거리 줄이기: J6 피벗(monitor_mount)을 손목 중심에서 뒤로 두는 거리 (v1 0.080 m). 0.056 m보다 줄이면 VESA 판이 손목 블록과 겹친다
사용: uv run python scripts/v2_candidates.py
"""
import re
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_reach as cr  # noqa: E402

V1 = (cr.ROOT / "models/monitor_arm_v1.xml").read_text(encoding="utf8")


def variant(base_x=None, l2=None, back=None):
    """v1 문서에서 값만 바꾼 모델 문서. 값 위치를 못 찾으면 멈춘다."""
    t = V1
    def sub(pat, rep):
        nonlocal t
        t, n = re.subn(pat, rep, t)
        assert n == 1, pat
    if base_x is not None:
        sub(r'(<body name="arm_base" pos=")-0\.25 0\.27 0\.72"', rf'\g<1>{base_x:.4f} 0.27 0.72"')
    if l2 is not None:
        sub(r'(<body name="j4_wrist" pos="0 0 )0\.3000"', rf'\g<1>{l2:.4f}"')
        sub(r'(fromto="0 0 0\.050 0 0 )0\.2200"', rf'\g<1>{l2 - 0.08:.4f}"')   # 앞팔 막대 끝은 L2 - 80 mm(v1과 같은 비율)
    if back is not None:
        sub(r'(<body name="monitor_mount" pos="0 )-0\.0800 -0\.0800"', rf'\g<1>-{back:.4f} -0.0800"')
    # 머리 주석 안의 include 경로는 그대로 두고, monitor.xml 경로만 절대 경로로
    t = t.replace('<include file="../scenes/monitor.xml"/>', f'<include file="{cr.ROOT / "scenes/monitor.xml"}"/>')
    return t


def evaluate(label, text, seeds=60):
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "cand.xml"
        f.write_text(text, encoding="utf8")
        r = cr.Reach(f)
        res = [r.check(k, seeds=seeds) for k in cr.KEYS]
    ok = all(x["status"] == "닿음" for x in res)
    # 간격 여유 = 닿은 해들의 요구 간격(R-08·R-10) 남는 양 중 가장 작은 값, 조건별로도
    per = {k: min((x["clear"][k] - cr.LIMITS[k]) for x in res) * 1000 for k in cr.REQ}
    status = " ".join(f"{x['key']}:{x['status']}" + (f"(최대 {cr.D_SCREEN - x['short']:.3f}m)" if x["status"] != "닿음" else "") for x in res)
    slack = min(per.values())
    print(f"{label:<28} | {status} | 여유 R-08 {per['R-08']:.1f} R-10 {per['R-10']:.1f} 최소 {slack:.1f} mm", flush=True)
    return ok, slack, res


if __name__ == "__main__":
    cands = [("v1(기준)", {})]
    cands += [(f"가 베이스 x {x:+.2f}", dict(base_x=x)) for x in (-0.35, -0.45, -0.55, -0.65)]
    cands += [(f"나 아래팔 {l:.2f}", dict(l2=l)) for l in (0.35, 0.40, 0.45)]
    cands += [(f"다 손목 뒤 {b:.3f}", dict(back=b)) for b in (0.070, 0.060, 0.056)]
    cands += [("가(-0.45)+다(0.056)", dict(base_x=-0.45, back=0.056))]
    for label, kw in cands:
        evaluate(label, variant(**kw))
