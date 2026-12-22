"""정전 하강 중 막혀 멈춰 버틸 수 있는 시간(R-19, D06-4 보조전원). 작성 최현준.

시작 자세에서 멈춰 버티는 동안의 모터 동손(중력 유지 토크, check_return_paths와 같은 모터 상수)과 비모터 부하를
하강 전에 더해, 230경로마다 보조전원 4S6P가 끝까지 6 V 위를 지키는 가장 긴 대기 시간을 찾는다(0.5 s 간격).
수명 말기·저온 조건, 정상과 모듈 하나 개방. 출발 전 대기만 본 보수 근사이며, 하강 도중 막히는 경우는 남은 경로가
짧아 이보다 여유가 크다. 실제 방전 시간이 아니다.

실행: uv run python scripts/check_block_wait.py
"""
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "scripts")]
import check_return_paths as crp  # noqa: E402
import check_reserve_bank as bank  # noqa: E402

STEP_S = 0.5


def hold_watts(idx):
    m = mj.MjModel.from_xml_path(str(crp.MODEL)); d = mj.MjData(m)
    R = crp.ROUTES
    out = []
    for i in idx:
        d.qpos[:] = crp.waypoints(R["routes"][i])[0]; d.qvel[:] = 0; d.qacc[:] = 0
        mj.mj_inverse(m, d)
        out.append(float(np.sum((d.qfrc_inverse / R["ratio"] / R["efficiency"] / R["Km_Nm_per_sqrt_W"]) ** 2)))
    return np.array(out)


def max_wait(idx, power, mask, hold, fault, t_max=30.0):
    """경로마다 통과하는 가장 긴 대기(s)"""
    best = np.full(len(idx), -1.0)
    for t in np.arange(0.0, t_max + 1e-9, STEP_S):
        n = int(round(t / crp.DT))
        extra = np.repeat(hold[:, None], n, 1)
        ok, _ = bank.bank(np.hstack((extra, power)), np.hstack((np.ones_like(extra, bool), mask)), 4, 6, fault)
        best = np.where(ok & (best == t - STEP_S) | (ok & (t == 0)), t, best)
        if not ok.any():
            break
    return best


def main():
    idx = crp.valid_routes()
    power, mask = crp.power_set("hold", index=idx)
    hold = hold_watts(idx)
    print(f"버티는 모터 동손 {hold.min():.2f}~{hold.max():.2f} W(비모터 부하는 검산기가 더함)")
    for fault in (False, True):
        w = max_wait(idx, power, mask, hold, fault)
        k = int(np.argmin(w))
        print(f"{'모듈 하나 개방' if fault else '정상'}: 모든 경로가 통과하는 대기 {w.min():.1f} s"
              f"(가장 빠듯한 경로 {idx[k]}), 경로별 중앙값 {np.median(w):.1f} s, 10 s 미만 {int((w < 10).sum())}개")


if __name__ == "__main__":
    main()
