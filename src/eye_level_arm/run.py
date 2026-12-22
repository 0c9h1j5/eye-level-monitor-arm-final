"""통합 실행(최소 장면 하나): python -m eye_level_arm.run [--out results/run]

시뮬레이션 입력(눈 위치·손바닥·자세 변화·생존 신호) → 자세 판단 → 목표·역기구학 → 경로·안전 판단 → 상태 기계 →
사다리꼴 명령 → mj_step → 기록 순서로 한 장면을 끝까지 돈다. **사람 입력은 시뮬레이션 값이다**(카메라 인식 없음).

기본 대본: 쉬는 자세 → 등록 → 손바닥 → 앉기 → 기대기(따라가기, 1 s 유지 뒤) → 일어서기(손바닥 없이 바로)
→ 다시 앉기(1 s 유지 뒤 출발) → 이동 중 PC 연결 끊김 → 정지 → 쉬는 자세로 복귀. 끝나면 기록에서 R-01·02·03·11·15를 채점해 출력하고 results/에 남긴다.
계획과 명령은 같은 사다리꼴 시간 함수(control/motion.py trapezoid_state)를 쓴다.
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

from eye_level_arm.config import load_config
from eye_level_arm.control.ik import panel
from eye_level_arm.control.motion import alignment_error, interlock_waypoints, plan_move, route_command, stop_velocity, trapezoid_duration
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import Observation, PostureEvents, SelfCheck
from eye_level_arm.io.notify import heartbeat, show_popup
from eye_level_arm.io.sim import ArmSim, StopTorqueModel
from eye_level_arm.logging.judge import first_stable_entry
from eye_level_arm.logging.logger import log_event, write_result
from eye_level_arm.perception.perception import read_person
from eye_level_arm.safety.safety import interlock_segment_ok, link_alive

CFG = load_config()
ROOT = Path(__file__).resolve().parents[2]
DT = CFG["cycle"]["step_ms"] / 1000
EVERY = CFG["cycle"]["perception_every_steps"]
A = CFG["alignment"]
REST = np.radians([CFG["rest"][f"j{k}_deg"] for k in range(1, 7)])
FLOOR_Z = -0.7145
G32 = math.radians(32)
# 시뮬레이션 사람(사용자 영상 눈 위치, 모델 좌표 m)
EYES = {
    "sit": ((0.0, -0.76092, 1.19865 + FLOOR_Z), (0.0, 1.0, 0.0)),
    "recline": ((0.0, -1.04641, 0.90211 + FLOOR_Z), (0.0, math.cos(G32), math.sin(G32))),
    "stand": ((0.0, -0.80789, 1.56003 + FLOOR_Z), (0.0, 1.0, 0.0)),
}
# 대본: (시각 s, 사건)
SCRIPT = [(0.5, "register"), (1.0, "palm"), (12.0, "to_recline"), (25.0, "to_stand"), (38.0, "to_sit"),
          (42.0, "link_loss"), (100.0, "end")]
TRANSIT_S = 1.5   # 자세를 바꾸는 데 걸리는 시간(시뮬레이션 값)


class Scenario:
    """시각 → 사람 입력(눈·시선·손바닥·자세 변화)과 생존 신호. 자세 사이 눈은 TRANSIT_S 동안 직선으로 옮긴다."""

    def __init__(self):
        self.posture, self.prev, self.change_t = "sit", "sit", -10.0
        self.palm_t, self.register_t, self.loss_t = None, None, None

    def update(self, t):
        for when, ev in SCRIPT:
            if abs(t - when) < DT / 2:
                if ev == "palm":
                    self.palm_t = t
                elif ev == "register":
                    self.register_t = t
                elif ev == "link_loss":
                    self.loss_t = t
                elif ev.startswith("to_"):
                    self.prev, self.posture, self.change_t = self.posture, ev[3:], t

    def eye(self, t):
        e0, g0 = EYES[self.prev]
        e1, g1 = EYES[self.posture]
        u = min(1.0, max(0.0, (t - self.change_t) / TRANSIT_S))
        e = np.add(np.multiply(e0, 1 - u), np.multiply(e1, u))
        g = np.add(np.multiply(g0, 1 - u), np.multiply(g1, u))
        return e, g / np.linalg.norm(g)

    def moving(self, t):
        return 0 <= t - self.change_t < TRANSIT_S

    def held_s(self, t):
        return max(0.0, t - self.change_t - TRANSIT_S)


def toward(q_now, q_goal, eye):
    """목표 경로에서 사람(눈)–화면 거리가 줄어드는지(따라가기 방향 판정)."""
    y0, z0, _ = panel(q_now)
    y1, z1, _ = panel(q_goal)
    return math.hypot(y1 - eye[1], z1 - eye[2]) < math.hypot(y0 - eye[1], z0 - eye[2])


def run(out_dir):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for f in ("events.jsonl", "trace.csv", "score.csv"):
        (out / f).unlink(missing_ok=True)
    stop_model = StopTorqueModel()
    sim = ArmSim(REST)
    fsm = Fsm(stop_ratio=stop_model.ratio)
    sc = Scenario()
    plan = None            # (q_from, points, durations, 시작 시각)
    hold_from = None       # (정지 시작 시각, 시작 속도)
    q_cmd = REST.copy()
    last_state = None
    aligned_since = None
    trace = []
    pending_plan = None
    active_plan = None
    steps = int(SCRIPT[-1][0] / DT)
    for k in range(steps + 1):
        t = k * DT
        sc.update(t)
        eye, gaze = sc.eye(t)
        sim.set_eye(eye)
        if k % EVERY == 0:
            c, n = sim.screen()
            dist, err, face = alignment_error(c, n, eye, gaze)
            ok = A["min_m"] <= dist <= A["max_m"] and abs(err) <= A["error_mm"]
            aligned_since = (aligned_since if aligned_since is not None else t) if ok else None
            hb = None if sc.loss_t is not None and t >= sc.loss_t else heartbeat(t)
            palm = sc.palm_t is not None and abs(t - sc.palm_t) < EVERY * DT / 2
            person = read_person(sim.model, sim.data, {"t": t, "eye": eye, "gaze": gaze, "palm": palm})
            # 따라가기 방향: 새 자세의 목표 경로가 사람에게 다가가는지(판정 불가면 None)
            if sc.moving(t) or sc.held_s(t) > 0:
                target_eye, target_gaze = EYES[sc.posture]
                guess = plan_move(q_cmd, target_eye, target_gaze)
                direction = toward(q_cmd, guess.q_goal, target_eye) if guess.q_goal is not None else None
            else:
                direction = None
            stopped = bool(np.max(np.abs(np.degrees(sim.qd))) < 0.5)
            at_rest = bool(np.max(np.abs(np.degrees(sim.q[1:] - REST[1:]))) < 0.5)
            obs = Observation(
                t=t, person=person,
                events=PostureEvents(False, False, False, False),
                last_heartbeat_s=sc.loss_t if hb is None else hb["t"], button=False, encoder_fault=False,
                gap_violation=False, gap_recovered=False, plan=pending_plan or active_plan,
                aligned=aligned_since is not None and t - aligned_since >= 1.0,
                checks=SelfCheck(True, True, True), registered=sc.register_t is not None and t >= sc.register_t,
                stopped=stopped, at_rest=at_rest, q_now=tuple(sim.q),
                posture_moving=sc.moving(t), posture_held_s=sc.held_s(t), move_toward_person=direction,
                stop_input_ok=True if hb is None else hb["stop_input_ok"],
            )
            cmd = fsm.step(obs)
            if cmd.message:
                show_popup("알림", cmd.message)
            if cmd.state != last_state or cmd.action in ("plan", "descend") and plan is None:
                log_event(out / "events.jsonl", t, {"state": cmd.state, "action": cmd.action, "message": cmd.message,
                                                     "target": cmd.target})
                last_state = cmd.state
            pending_plan = None
            if cmd.action == "plan":
                aligned_since = None            # 새 목표: 기준 1 s 유지를 처음부터 다시 잰다
                # 목표 계산: 저장된 선 눈높이(stored)는 대본의 선 눈, measured는 지금 눈
                target_eye, target_gaze = (EYES["stand"] if cmd.target == "stored" else (eye, gaze))
                pending_plan = plan_move(q_cmd, target_eye, target_gaze, interlock_segment_ok, stop_model.ratio)  # 명령 기준 자세에서 계획
                log_event(out / "events.jsonl", t, {"plan": pending_plan.result, "goal_deg": None if pending_plan.q_goal is None
                                                     else np.round(np.degrees(pending_plan.q_goal), 2).tolist(),
                                                     "durations_s": pending_plan.durations_s})
                plan, hold_from = None, None
            elif cmd.action == "move" and plan is None and obs.plan is not None:
                p = active_plan = obs.plan
                plan = (np.array(p.q_from), [np.array(x) for x in (*p.waypoints, p.q_goal)], p.durations_s, t)
                hold_from = None
            elif cmd.action == "descend" and plan is None:
                route = interlock_waypoints(tuple(q_cmd), tuple(np.r_[q_cmd[0], REST[1:]]), interlock_segment_ok)
                pts = [np.array(x) for x in route]
                seq = [q_cmd, *pts]
                scale = CFG["power"]["return_deg_s"] / max(CFG["joint"]["cmd_speed_deg_s"])
                plan = (q_cmd.copy(), pts, tuple(trapezoid_duration(a, b, scale) for a, b in zip(seq, seq[1:])), t)
                hold_from = None
            elif cmd.action == "hold" and plan is not None and obs.aligned and cmd.state == "S1":
                active_plan = None              # 기준에 들어와 끝난 맞춤: 남은 사다리꼴을 그대로 마친다(멈춤 경사로 넘지 않게)
            elif cmd.action == "hold" and plan is not None:
                q0, pts, durs, t0 = plan
                if t - t0 >= sum(durs):
                    hold_from = None            # 이미 끝난 이동: 마지막 자세를 그대로 든다
                else:                           # 이동 중 정지: 명령 속도에서 150 ms 직선 감속
                    v_cmd = (route_command(q0, pts, durs, t - t0) - route_command(q0, pts, durs, t - t0 - DT)) / DT
                    hold_from = (t, v_cmd)
                plan, active_plan = None, None
            if cmd.action != "move":
                active_plan = None
            trace.append(dict(t=round(t, 3), state=cmd.state, action=cmd.action, posture=sc.posture,
                              dist_m=round(dist, 4), err_mm=round(err, 2), ok=int(ok), stopped=int(stopped),
                              **{f"q{j + 1}_deg": round(math.degrees(v), 3) for j, v in enumerate(sim.q)}))
        if plan is not None:
            q0, pts, durs, t0 = plan
            q_cmd = route_command(q0, pts, durs, t - t0)
        elif hold_from is not None:
            t_stop, v0 = hold_from
            q_cmd = q_cmd + stop_velocity(v0, t - t_stop) * DT
        sim.step(q_cmd)
    for row in trace:
        write_result(out / "trace.csv", row)
    return score(trace, sc, out)


def score(trace, sc, out):
    """기록에서 최초 진입·1 s 유지와 정지 시간을 뽑아 채점한다. 불합격도 그대로 남긴다."""
    rows = []
    times = [r["t"] for r in trace]
    def entry(start, end, posture):
        sel = [r for r in trace if start <= r["t"] < end and r["posture"] == posture]
        e = first_stable_entry([r["t"] for r in sel], [r["ok"] for r in sel])
        return None if e is None else round(e - start, 2), sel
    import json
    plans = [json.loads(x)["t"] for x in (out / "events.jsonl").read_text(encoding="utf-8").splitlines() if '"plan": "ok"' in x]
    episodes = [("앉기(손바닥 승인부터)", sc.palm_t, 12.0, "sit"),
                ("기대기(따라가기, 1 s 유지 뒤 출발부터)", 12.0, 25.0, "recline"),
                ("서기(따라가기, 일어서기 시작부터)", 25.0, 38.0, "stand")]
    for name, start, end, posture in episodes:
        if "유지 뒤" in name:     # 다가가는 이동은 1 s 유지 뒤 출발한 시각부터 잰다(R-25)
            start = next((p for p in plans if start <= p < end), start)
        e, sel = entry(start, end, posture)
        last = next((r for r in reversed(sel) if r["ok"]), sel[-1] if sel else None)
        dist = last["dist_m"] if last else float("nan")
        err = last["err_mm"] if last else float("nan")
        r03 = e is not None and e + 0.1 <= A["deadline_s"]   # 목표 계산 0.1 s 포함
        rows.append(dict(item=name, entry_s=e, dist_m=dist, err_mm=err,
                         R01=int(e is not None and A["min_m"] <= dist <= A["max_m"]),
                         R02=int(e is not None and abs(err) <= A["error_mm"]), R03=int(r03)))
    # R-11·18: 이동 중 연결 끊김. 마지막 생존 신호부터 정지까지 1 s 안(감지 0.4 s 포함, R-18 "끊긴 시점부터 1 s")
    after = [r for r in trace if r["t"] >= sc.loss_t]
    moving_at_loss = bool(after) and not after[0]["stopped"]
    stop_t = next((r["t"] for r in after if r["state"] == "S6" and r["stopped"]), None)
    rest_t = next((r["t"] for r in after if abs(r["q2_deg"] - 20) < 0.5 and abs(r["q3_deg"] - 56.6) < 0.5 and abs(r["q4_deg"]) < 0.5), None)
    rows.append(dict(item="이동 중 연결 끊김 정지(R-11·18)" + ("" if moving_at_loss else ", 끊김 때 이미 멈춰 있음"),
                     entry_s=None if stop_t is None else round(stop_t - sc.loss_t, 2),
                     dist_m="", err_mm="", R01="", R02="", R03=int(stop_t is not None and stop_t - sc.loss_t <= 1.0)))
    rows.append(dict(item="쉬는 자세 도착(외장 전원 하강)", entry_s=None if rest_t is None else round(rest_t - sc.loss_t, 2),
                     dist_m="", err_mm="", R01="", R02="", R03=int(rest_t is not None)))
    # R-15: 2.5 kg 화면을 단 채 위 맞춤을 모두 하고, 실행 궤적의 필요 토크 × 1.35가 전류 한도 안인지(최종 외형 질량 모델)
    model = StopTorqueModel()
    q = np.radians([[r[f"q{j}_deg"] for j in range(1, 7)] for r in trace])
    tt = np.array(times)
    v = np.gradient(q, tt, axis=0)
    a = np.gradient(v, tt, axis=0)
    margin = np.asarray(CFG["drive"]["current_limit_nm"]) / CFG["drive"]["torque_margin"]
    worst = max(float(np.max(np.abs(model.torque(qi, vi, ai)[1:4]) / margin)) for qi, vi, ai in zip(q, v, a))
    aligned_all = all(r["R01"] == 1 and r["R02"] == 1 and r["R03"] == 1 for r in rows if r["item"].startswith(("앉기", "기대기", "서기")))
    rows.append(dict(item="2.5 kg 화면으로 맞춤(R-15), 실행 궤적 토크 × 1.35 ÷ 전류 한도 최대", entry_s=round(worst, 3),
                     dist_m="", err_mm="", R01="", R02="", R03=int(aligned_all and worst <= 1.0)))
    for r in rows:
        write_result(out / "score.csv", r)
    return rows


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=str(ROOT / "results" / "run"))
    a = ap.parse_args()
    rows = run(a.out)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
