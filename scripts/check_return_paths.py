"""정전 복귀 경로의 시간 배분과 보조전원 단자전압 전수 검산(D06-4 ⑤, R-19). 작성 최현준.

계산 모델 G-H1의 10°/s 경로 표본 240개(models/gh1/return_routes.json) 가운데 시작 각도가 관절 범위 안인 230개를
다시 시간화한다. 끝점은 설정 [rest]의 쉬는 자세(v14r: J2 +20°, J3 +56.6°, J4 0°)이고, 받침 접근은 J3 마지막 1.87°다.
구간(시작 → 들어 올림 → J5·J6 0° → 경유 자세 → 받침 접근)마다 관절 공간 직선을 따르고, 공통 진행률을
사다리꼴(또는 삼각) 속도로 움직인다. 구간 시간은 모든 관절이 속도 상한(복귀 10°/s, 받침 접근 1°/s)과
관절별 가속 한도(config [joint] cmd_accel_deg_s2, 받침 접근은 approach_accel_deg_s2)를 넘지 않는 최소값이다.
2026-12-22 이전 계산은 가장 많이 움직이는 관절 기준 가속 20°/s²를 모든 관절에 썼고, J2·J3·J4·J5·J6 가속 한도를 넘었다.

모터 입력 전력은 G-H1 관성 모델(models/gh1/gh1_power.xml)의 역동역학 토크에 반사 관성을 더해 구한다. 손실 가정은
기존 계산과 같은 세 가지다: 기존 동손(baseline), 전달률 1(unity), 정지 관절 끝단 유지 동손(hold, 가장 보수).
단자전압은 check_reserve_bank.bank로 1 ms 적분한다(수명 말기·저온, 정상·모듈 하나 개방).

사용: uv run python scripts/check_return_paths.py [--old] [--json 출력.json]
"""
import argparse
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))
from eye_level_arm.config import load_config  # noqa: E402
import check_reserve_bank  # noqa: E402

CFG = load_config()
JOINT, POWER = CFG["joint"], CFG["power"]
ROUTES = json.loads((ROOT / "models/gh1/return_routes.json").read_text(encoding="utf-8"))
MODEL = ROOT / "models/gh1/gh1_power.xml"
DT = 0.01
LOSS_MODES = ("baseline", "unity", "hold")


def segment_time(delta_deg, speed_deg_s, accel_deg_s2):
    """관절 공간 직선 구간의 최소 시간(s)과 가속 구간 길이(s). 모든 관절이 속도·가속 한도 안이다."""
    d = np.abs(np.asarray(delta_deg, float))
    a_need = float(np.max(d / np.asarray(speed_deg_s, float)))   # 진행률 최고 속도 1/(T−ta)의 하한
    b_need = float(np.max(d / np.asarray(accel_deg_s2, float)))  # 진행률 가속 1/(ta(T−ta))의 하한
    if a_need <= 0:
        return 0.0, 0.0
    if math.sqrt(b_need) >= a_need:              # 삼각: 최고 속도에 닿기 전에 감속
        return 2 * math.sqrt(b_need), math.sqrt(b_need)
    return a_need + b_need / a_need, b_need / a_need


def _sample_new(p0, p1, speed, accel):
    d = p1 - p0
    total, ta = segment_time(np.degrees(d), speed, accel)
    if total <= 0:
        return
    cruise = total - ta
    for k in range(max(1, math.ceil(total / DT - 1e-9))):
        t = k * DT
        if t < ta:
            s, ds, dds = t * t / (2 * ta * cruise), t / (ta * cruise), 1 / (ta * cruise)
        elif t < total - ta:
            s, ds, dds = ta / (2 * cruise) + (t - ta) / cruise, 1 / cruise, 0.0
        else:
            tail = total - t
            s, ds, dds = 1 - tail * tail / (2 * ta * cruise), tail / (ta * cruise), -1 / (ta * cruise)
        yield p0 + d * s, d * ds, d * dds


def _sample_old(p0, p1, speed_deg_s):
    """2026-12-22 이전 방식(가장 많이 움직이는 관절 기준, 가속 = 2 × 속도). 비교용."""
    diff = p1 - p0
    span = float(np.max(np.abs(diff)))
    vmax = math.radians(speed_deg_s)
    accel = 2 * vmax
    if span <= 1e-12:
        return
    ta = min(vmax / accel, math.sqrt(span / accel))
    vp = accel * ta
    tc = max(0.0, span / vp - ta)
    end = 2 * ta + tc
    direction = diff / span
    for t in np.arange(0.0, end, DT):
        if t < ta:
            d, v, a = accel * t * t / 2, accel * t, accel
        elif t < ta + tc:
            d, v, a = accel * ta * ta / 2 + vp * (t - ta), vp, 0.0
        else:
            tail = end - t
            d, v, a = span - accel * tail * tail / 2, accel * tail, -accel
        yield p0 + direction * d, direction * v, direction * a


REST = CFG["rest"]


def waypoints(route, endpoint="rest"):
    """경유점(rad). endpoint="rest"는 설정 [rest] 쉬는 자세(v14r)로, "gh1"은 G-H1 원래 경유·받침 자세로 끝난다.

    rest: 경유 자세는 쉬는 자세의 J2·J4와 J3 − approach_deg, 받침 접근은 approach_joint(J3)만 approach_deg 움직인다.
    J1은 시작 각도를 유지한다(기존 계산과 같음).
    """
    start = np.radians(route["start_deg"])
    lift = start.copy()
    lift[1:4] = np.radians(route["w_deg"])
    align = lift.copy()
    align[4:] = 0.0
    staging = align.copy()
    if endpoint == "gh1":
        staging[1:4] = np.radians(ROUTES["staging_deg"])
        pad = staging.copy()
        pad[3] = math.radians(ROUTES["pad_j4_deg"])
        return [start, lift, align, staging, pad]
    rest = np.radians([REST[f"j{k}_deg"] for k in range(1, 7)])
    pad = align.copy()
    pad[1:4] = rest[1:4]
    staging = pad.copy()
    staging[POWER["approach_joint"] - 1] -= math.radians(POWER["approach_deg"])
    return [start, lift, align, staging, pad]


def samples(route, old=False):
    """(q, v, a) rad 표본을 DT 간격으로 낸다(받침 유지 구간 제외). old=True는 이전 배분·G-H1 끝점."""
    pts = waypoints(route, "gh1" if old else "rest")
    six = np.ones(6)
    for i, (p0, p1) in enumerate(zip(pts, pts[1:])):
        approach = i == 3
        if old:
            yield from _sample_old(p0, p1, POWER["approach_deg_s"] if approach else POWER["return_deg_s"])
        else:
            speed = six * (POWER["approach_deg_s"] if approach else POWER["return_deg_s"])
            accel = (six * POWER["approach_accel_deg_s2"] if approach
                     else np.minimum(np.asarray(JOINT["cmd_accel_deg_s2"], float), 2 * speed))
            yield from _sample_new(p0, p1, speed, accel)


def valid_routes():
    """시작 각도가 G-H1 관절 범위 안인 경로 번호(240개 중)."""
    m = mujoco.MjModel.from_xml_path(str(MODEL))
    q = np.radians([r["start_deg"] for r in ROUTES["routes"]])
    lo, hi = m.jnt_range[:, 0], m.jnt_range[:, 1]
    return np.flatnonzero(np.all((q >= lo - 5.01e-7) & (q <= hi + 5.01e-7), axis=1))


def timing(route, old=False):
    """경로 시간(s, 받침 유지 포함)과 관절별 최대 속도·가속(°/s, °/s²)."""
    n, vmax, amax = 0, np.zeros(6), np.zeros(6)
    for _, v, a in samples(route, old):
        n += 1
        vmax = np.maximum(vmax, np.degrees(np.abs(v)))
        amax = np.maximum(amax, np.degrees(np.abs(a)))
    return n * DT + POWER["pad_hold_s"], vmax, amax


def motor_power(route, mode="hold", old=False, model=None):
    """버스 쪽 모터 입력 전력(W) 파형, DT 간격. 받침 유지 구간 포함."""
    m = model or mujoco.MjModel.from_xml_path(str(MODEL))
    d = mujoco.MjData(m)
    ratio = np.asarray(ROUTES["ratio"], float)
    km = np.asarray(ROUTES["Km_Nm_per_sqrt_W"], float)
    iref = np.asarray(ROUTES["IREF_kgm2"], float)
    eta = ROUTES["efficiency"]
    still = {"baseline": eta, "unity": 1.0, "hold": 1 / eta}[mode]
    out = []
    for q, v, a in samples(route, old):
        d.qpos[:], d.qvel[:], d.qacc[:] = q, v, a
        mujoco.mj_inverse(m, d)
        tau = d.qfrc_inverse + iref * a
        tm = np.where(tau * v > 0, tau / (ratio * eta), tau * eta / ratio)
        if mode != "baseline":
            tm = np.where(v == 0.0, tau * still / ratio, tm)
        out.append(float(((tm / km) ** 2).sum() + np.maximum(tau * v, 0).sum() / eta))
    d.qpos[:] = waypoints(route, "gh1" if old else "rest")[-1]
    d.qvel[:] = d.qacc[:] = 0.0
    mujoco.mj_inverse(m, d)
    hold = float(((d.qfrc_inverse / ratio / eta / km) ** 2).sum())
    return np.asarray(out + [hold] * round(POWER["pad_hold_s"] / DT))


def power_set(mode="hold", old=False, index=None):
    m = mujoco.MjModel.from_xml_path(str(MODEL))
    index = valid_routes() if index is None else index
    traces = [motor_power(ROUTES["routes"][i], mode, old, m) for i in index]
    p = np.zeros((len(traces), max(map(len, traces))))
    mask = np.zeros(p.shape, bool)
    for k, t in enumerate(traces):
        p[k, :len(t)], mask[k, :len(t)] = t, True
    return p, mask


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--old", action="store_true", help="2026-12-22 이전 시간 배분으로 계산")
    ap.add_argument("--json", type=Path, help="요약을 JSON으로 저장")
    args = ap.parse_args()
    idx = valid_routes()
    limit = np.asarray(JOINT["cmd_accel_deg_s2"], float)
    rows = [timing(ROUTES["routes"][i], args.old) for i in idx]
    dur = np.array([r[0] for r in rows])
    amax = np.array([r[2] for r in rows]).max(axis=0)
    viol = int(sum((r[2] > limit + 1e-9).any() for r in rows))
    k = int(dur.argmax())
    summary = {"method": "old" if args.old else "retimed", "routes": len(idx),
               "duration_s": [round(float(dur.min()), 2), round(float(dur.max()), 2)],
               "longest_route": int(idx[k]), "longest_start_deg": ROUTES["routes"][idx[k]]["start_deg"],
               "over_deadline": int((dur > POWER["descent_s"]).sum()), "deadline_s": POWER["descent_s"],
               "accel_limit_violations": viol, "peak_accel_deg_s2": np.round(amax, 2).tolist(), "bank": []}
    print(f"{'이전' if args.old else '재시간화'} 경로 {len(idx)}개: {dur.min():.2f}~{dur.max():.2f} s, "
          f"최장 경로 {idx[k]} 시작 {ROUTES['routes'][idx[k]]['start_deg']}, {POWER['descent_s']} s 초과 "
          f"{summary['over_deadline']}개, 가속 한도 초과 경로 {viol}개, 관절별 최대 가속 {np.round(amax, 2).tolist()}")
    for limit_s in (24.0, 25.0, 26.18):
        summary[f"over_{limit_s:g}_s"] = int((dur > limit_s).sum())
    print("  " + ", ".join(f"{k} {v}" for k, v in summary.items() if k.startswith("over_")))
    cases = [("4S3P", 4, 3, {}), ("4S4P", 4, 4, {}), ("4S5P", 4, 5, {}), ("4S6P", 4, 6, {}),
             ("5S3P", 5, 3, {}), ("5S4P", 5, 4, {}), ("6S3P", 6, 3, {}), ("4S4P 변환기 하한 3 V", 4, 4, {"min_stack_v": 3.0})]
    sens = [("4S6P 비모터 +10 %", 4, 6, {"nonmotor_w": POWER["nonmotor_w"] * 1.1}),
            ("4S6P 충전 4.4 V", 4, 6, {"charge_module_v": 4.4}),
            ("4S6P 비모터 +10 %·충전 4.4 V", 4, 6, {"nonmotor_w": POWER["nonmotor_w"] * 1.1, "charge_module_v": 4.4}),
            ("4S5P 비모터 +10 %", 4, 5, {"nonmotor_w": POWER["nonmotor_w"] * 1.1}),
            ("4S5P 충전 4.4 V", 4, 5, {"charge_module_v": 4.4})]
    for mode in LOSS_MODES:
        p, mask = power_set(mode, args.old, idx)
        energy = float((p.sum(axis=1) * DT + mask.sum(axis=1) * DT * POWER["nonmotor_w"]).max())
        for name, series, par, over in cases + (sens if mode == "hold" else []):
            for fault in (False, True):
                ok, v = check_reserve_bank.bank(p, mask, series, par, fault, cfg={**POWER, **over})
                summary["bank"].append({"loss": mode, "case": name, "single_module_open": fault,
                                        "pass": int(ok.sum()), "of": len(ok),
                                        "min_terminal_v": None if v is None else round(v, 2),
                                        "max_output_energy_j": round(energy, 1)})
        print(f"  손실 {mode}: 최대 출력 요구(비모터 포함) {energy:.1f} J")
        for b in summary["bank"]:
            if b["loss"] == mode:
                print(f"    {b['case']} {'개방' if b['single_module_open'] else '정상'} {b['pass']}/{b['of']}"
                      + (f" 최저 {b['min_terminal_v']:.2f} V" if b["min_terminal_v"] else ""))
    if args.json:
        args.json.write_text(json.dumps(summary, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
