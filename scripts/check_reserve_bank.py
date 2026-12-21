"""정전 복귀 보조전원 단자전압 검산(D06-4 ⑤). 작성 최현준.

설계 검토의 보조전원 모델을 옮겼다. 복귀 경로마다 10 ms 간격의 모터 입력 전력을 받아 비모터 부하를 더하고
1 ms 간격으로 슈퍼커패시터 직렬 단·병렬 가지의 전압을 줄여 가며 다음 중 하나라도 생기면 실패로 본다.
- 변환기 입력 단자전압 < min_stack_v, 단 전압 < min_stage_v
- 필요한 전력을 낼 수 없음(판별식 음수), 스택 전류 > max_current_a, 가지 전류 > max_branch_a
수치는 config/arm.toml [power]에서 읽는다. 저장소에는 보수 손실 가정(정지 관절이 끝단 유지 효율로 소비)에서
에너지 요구가 가장 큰 10°/s 경로 10개의 모터 입력 전력(tests/data/reserve_worst_r10_hold.npz)을 넣었다.
230경로 전체 결과는 D06-4 표에 있다. 운전 중 정전 인계, 막힘 대기, 받침 지지, 실제 셀 편차는 이 계산 밖이다.
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eye_level_arm.config import load_config  # noqa: E402

POWER = load_config()["power"]
DATA = ROOT / "tests/data/reserve_worst_r10_hold.npz"


def bank(power_w, mask, series, parallel, open_module=False, cfg=POWER, step_s=0.001, dt_s=0.01):
    """경로별 통과 여부와 통과 경로의 최저 단자전압(V)을 돌려준다.

    power_w는 모터 입력 전력(W)이며 비모터 부하(nonmotor_w)는 이 함수가 한 번 더한다.
    값이 유한하지 않거나, 모양이 다르거나, 유효 표본이 하나도 없는 경로가 있거나,
    표본·적분 간격이 양의 유한값이 아니거나 정수 배가 아니면 ValueError를 낸다.
    """
    power_w = np.asarray(power_w, float)
    mask = np.asarray(mask, bool)
    if power_w.ndim != 2 or power_w.shape != mask.shape:
        raise ValueError("전력과 마스크의 모양이 다르다")
    if not np.isfinite(power_w).all():
        raise ValueError("전력에 유한하지 않은 값이 있다")
    if not mask.any(axis=1).all():
        raise ValueError("유효 표본이 없는 경로가 있다")
    if not (np.isfinite(dt_s) and np.isfinite(step_s) and dt_s > 0 and step_s > 0):
        raise ValueError("표본·적분 간격은 양의 유한값이어야 한다")
    sub = dt_s / step_s
    if sub < 1 or abs(sub - round(sub)) > 1e-9:
        raise ValueError("표본 간격은 적분 간격의 정수 배여야 한다")
    unit = cfg["module_f"] * cfg["eol_factor"]
    init = cfg["charge_module_v"] * 0.98                    # 충전 전압 궤환 하한(설정값의 98 %)
    init *= 1 - 2 * 0.01 * (1 - 1.2 / (4 * init))          # 궤환 분압 저항 1 % 공차(기준 1.2 V)
    cap = np.full(series, parallel * unit)
    if open_module:
        cap[0] -= unit
    branches = cap / unit
    rs = cfg["stage_r_ohm"] / branches
    r = float(rs.sum() + cfg["path_r_ohm"])
    lo, hi = cfg["converter_eff"]
    ok = np.ones(len(power_w), bool)
    u = np.full((len(power_w), series), init)
    vmin = np.full(len(power_w), np.inf)
    for k, p in enumerate(power_w.T):
        active = mask[:, k] & ok
        if not active.any():
            continue
        out = p + cfg["nonmotor_w"]
        for _ in range(round(dt_s / step_s)):
            ov = u.sum(axis=1)
            eff = np.clip(lo + (ov - 6.0) * (hi - lo) / 12.0, lo, hi)
            disc = ov ** 2 - 4 * r * out / eff
            cur = (ov - np.sqrt(np.maximum(disc, 0.0))) / (2 * r)
            vt = ov - cur * r
            stage = (u - cur[:, None] * rs).min(axis=1)
            fail = ((disc < 0) | (vt < cfg["min_stack_v"]) | (stage < cfg["min_stage_v"])
                    | (cur > cfg["max_current_a"]) | (cur / branches.min() > cfg["max_branch_a"]))
            ok &= ~(active & fail)
            active &= ok
            vmin = np.where(active, np.minimum(vmin, vt), vmin)
            u -= np.where(active[:, None], cur[:, None] * step_s / cap, 0.0)
    return ok, (float(vmin[ok].min()) if ok.any() else None)


def load_worst():
    d = np.load(DATA)
    return d["power_W"].astype(float), d["mask"], d["route_index"]


def main():
    p, m, idx = load_worst()
    print(f"보수 손실 가정 10°/s 최대 요구 경로 {len(idx)}개(경로 번호 {idx.tolist()})")
    for par in (3, 4, 5, 6):
        row = []
        for fault in (False, True):
            ok, v = bank(p, m, POWER["reserve_series"], par, fault)
            row.append(f"{'모듈 하나 개방' if fault else '정상'} {int(ok.sum())}/{len(ok)}"
                       + (f" 최저 {v:.2f} V" if v else ""))
        print(f"4S{par}P: " + ", ".join(row))


if __name__ == "__main__":
    main()
