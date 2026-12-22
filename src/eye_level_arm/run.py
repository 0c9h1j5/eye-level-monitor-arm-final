"""통합 실행(최소 장면 하나): python -m eye_level_arm.run [--out results/run]

**대본으로 돌려 보는 실행이다.** 사람의 눈 위치·손바닥·자세 변화·정지 입력·생존 신호는 시험 대본이 주는 시뮬레이션 값이고
카메라 인식은 없다. 간격 위반·엔코더 고장·자기 점검은 이 대본에서 쓰지 않으며(거짓·정상으로 고정) 별도 함수 시험에서 본다.

한 걸음(2 ms)마다: 생존 신호·정지 입력 → 관측(엔코더 각·정지 여부·정렬) → 상태 기계 → 사다리꼴 명령 → mj_step.
사람 상태(눈·자세 변화)는 10 Hz로 갱신한다(D06-6). 이동·하강·되돌림은 모두 같은 계획 함수(control/motion.py plan_route)로
경로 검사·정지 토크 검사·구간 시간을 붙이고, 실행기는 그 시간 그대로 같은 사다리꼴 함수로 명령한다. 이동 중 다시 계획하면
150 ms로 감속해 멈춘 뒤 새 계획으로 다시 출발한다.

기본 대본: 쉬는 자세 → 등록 → 손바닥 → 앉기 → 기대기(따라가기) → 일어서기(따라가기, 선 뒤 보정) → 다시 앉기(따라가기)
→ 이동 중 PC 정지 입력 → 해제·정지 확인 뒤 손바닥 → 기대기(따라가기 꺼짐이라 제안 → 손바닥) → 이동 중 PC 연결 끊김 → 정지
→ 외장 전원으로 쉬는 자세. 끝나면 같은 기록에서 요구별로 채점하고, 이 대본이 다루지 않은 요구는 "미판정"으로 남긴다.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from eye_level_arm.config import load_config
from eye_level_arm.control.ik import panel
from eye_level_arm.control.motion import (alignment_error, plan_move, plan_route, return_points, route_command,
                                          stop_velocity)
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import Observation, PostureEvents, SelfCheck
from eye_level_arm.io.notify import heartbeat, show_popup
from eye_level_arm.io.sim import ArmSim, StopTorqueModel
from eye_level_arm.logging.judge import first_stable_entry
from eye_level_arm.logging.logger import log_event, write_result
from eye_level_arm.perception.perception import read_person
from eye_level_arm.safety.safety import interlock_segment_ok, six_axis_segment_ok

CFG = load_config()
ROOT = Path(__file__).resolve().parents[2]
DT = CFG["cycle"]["step_ms"] / 1000
EVERY = CFG["cycle"]["perception_every_steps"]
A = CFG["alignment"]
DECEL = CFG["safety"]["stop_decel_s"]
REST = np.radians([CFG["rest"][f"j{k}_deg"] for k in range(1, 7)])
RETURN_SCALE = CFG["power"]["return_deg_s"] / max(CFG["joint"]["cmd_speed_deg_s"])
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
          (42.0, "button_on"), (42.5, "button_off"), (43.5, "palm"), (46.0, "to_recline"), (51.0, "palm"),
          (53.0, "link_loss"), (120.0, "end")]
TRANSIT_S = 1.5    # 자세를 바꾸는 데 걸리는 시간(시뮬레이션 값)
PROPOSE_HOLD_S = 3.0   # R-04: 새 자세 3 s 유지면 제안(따라가기 꺼짐)


def segment_ok(a, b):
    return interlock_segment_ok(a, b) and six_axis_segment_ok(a, b)


class Scenario:
    """시각 → 사람 입력(눈·시선·손바닥·자세 변화·정지 입력)과 생존 신호."""

    def __init__(self):
        self.posture, self.prev, self.change_t = "sit", "sit", -10.0
        self.palm_ts = [w for w, e in SCRIPT if e == "palm"]
        self.palm_t = self.palm_ts[0]
        self.register_t = next(w for w, e in SCRIPT if e == "register")
        self.button_on_t = next((w for w, e in SCRIPT if e == "button_on"), None)
        self.button_off_t = next((w for w, e in SCRIPT if e == "button_off"), None)
        self.loss_t = next((w for w, e in SCRIPT if e == "link_loss"), None)
        self.changes = [(w, e[3:]) for w, e in SCRIPT if e.startswith("to_")]

    def update(self, t):
        for when, posture in self.changes:
            if abs(t - when) < DT / 2:
                self.prev, self.posture, self.change_t = self.posture, posture, t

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

    def palm(self, t):
        return any(0 <= t - p < DT / 2 for p in self.palm_ts)

    def button(self, t):
        return self.button_on_t is not None and self.button_on_t <= t < self.button_off_t

    def heartbeat_ok(self, t):
        return self.loss_t is None or t < self.loss_t


def toward(q_now, q_goal, eye):
    """목표 경로에서 사람(눈)–화면 거리가 줄어드는지(따라가기 방향 판정)."""
    y0, z0, _ = panel(q_now)
    y1, z1, _ = panel(q_goal)
    return math.hypot(y1 - eye[1], z1 - eye[2]) < math.hypot(y0 - eye[1], z0 - eye[2])


class Executor:
    """계획 시간 그대로 사다리꼴 명령을 내고, 멈출 때는 명령 속도에서 150 ms 직선 감속한다."""

    def __init__(self, q0):
        self.q_cmd = np.array(q0, float)
        self.route = None       # (출발, 지날 자세들, 구간 시간, 시작 시각)
        self.ramp = None        # (감속 시작 시각, 시작 속도)

    def start(self, plan, t):
        pts = [np.array(x) for x in (*plan.waypoints, plan.q_goal)]
        self.route, self.ramp = (np.array(plan.q_from), pts, plan.durations_s, t), None

    def running(self, t):
        return self.route is not None and t - self.route[3] < sum(self.route[2])

    def busy(self, t):
        return self.running(t) or self.ramp is not None

    def stop(self, t):
        if self.running(t):
            q0, pts, durs, t0 = self.route
            v = (route_command(q0, pts, durs, t - t0) - route_command(q0, pts, durs, max(0.0, t - t0 - DT))) / DT
            self.ramp = (t, v)
        self.route = None

    def command(self, t):
        if self.route is not None:
            q0, pts, durs, t0 = self.route
            self.q_cmd = route_command(q0, pts, durs, min(t - t0, sum(durs)))
        elif self.ramp is not None:
            t_stop, v0 = self.ramp
            self.q_cmd = self.q_cmd + stop_velocity(v0, t - t_stop) * DT
            if t - t_stop >= DECEL:
                self.ramp = None
        return self.q_cmd


def run(out_dir):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for f in ("events.jsonl", "trace.csv", "score.csv", "command.csv"):
        (out / f).unlink(missing_ok=True)
    stop_model = StopTorqueModel()
    sim = ArmSim(REST)
    fsm = Fsm(stop_ratio=stop_model.ratio)
    sc = Scenario()
    ex = Executor(REST)
    trace, ok_series = [], []
    last_state = None
    aligned_since = None
    pending_plan = active_plan = None
    want_target = None          # 이동 중 들어온 계획 요청: 감속해 멈춘 뒤 세운다
    finishing = False
    last_aligned_t = -1.0
    person = direction = None
    steps = int(SCRIPT[-1][0] / DT)
    for k in range(steps + 1):
        t = k * DT
        sc.update(t)
        eye, gaze = sc.eye(t)
        sim.set_eye(eye)
        q_now = sim.q
        c, n = sim.screen()
        dist, err, _ = alignment_error(c, n, eye, gaze)
        ok = A["min_m"] <= dist <= A["max_m"] and abs(err) <= A["error_mm"]
        ok_series.append((round(t, 3), sc.posture, int(ok)))
        aligned_since = (aligned_since if aligned_since is not None else t) if ok else None
        if k % EVERY == 0:      # 사람 상태 10 Hz
            person = read_person(sim.model, sim.data, {"t": t, "eye": eye, "gaze": gaze})
            if sc.moving(t) or sc.held_s(t) > 0:
                target_eye, target_gaze = EYES[sc.posture]
                guess = plan_move(ex.q_cmd, target_eye, target_gaze)
                direction = toward(ex.q_cmd, guess.q_goal, target_eye) if guess.q_goal is not None else None
            else:
                direction = None
        person.palm_new = sc.palm(t)
        hb_ok = sc.heartbeat_ok(t)
        hb = heartbeat(t) if hb_ok else None
        stopped = bool(np.max(np.abs(np.degrees(sim.qd))) < 0.5)
        at_rest = bool(np.max(np.abs(np.degrees(q_now[1:] - REST[1:]))) < 0.5)
        if want_target is not None and not ex.busy(t):
            pending_plan = plan_move(ex.q_cmd, *want_target, segment_ok, stop_model.ratio)
            log_event(out / "events.jsonl", t, {"plan": pending_plan.result, "goal_deg": None if pending_plan.q_goal is None
                                                 else np.round(np.degrees(pending_plan.q_goal), 2).tolist(),
                                                 "durations_s": pending_plan.durations_s, "after_stop": True})
            want_target = None
        held = sc.held_s(t)
        obs = Observation(
            t=t, person=person,
            # R-04 자세 변화: 맞춘 기준 자세에서 바뀐 채 3 s 유지. 바뀐 뒤 이미 맞췄으면 기준이 새 자세라 변화가 아니다
            events=PostureEvents(PROPOSE_HOLD_S <= held < PROPOSE_HOLD_S + 0.5 and last_aligned_t < sc.change_t,
                                 False, False, False),
            last_heartbeat_s=t if hb_ok else sc.loss_t, button=sc.button(t), encoder_fault=False,
            gap_violation=False, gap_recovered=False, plan=pending_plan or active_plan,
            aligned=aligned_since is not None and t - aligned_since >= 1.0,
            checks=SelfCheck(True, True, True), registered=t >= sc.register_t,
            stopped=stopped, at_rest=at_rest, q_now=tuple(q_now),
            posture_moving=sc.moving(t), posture_held_s=held, move_toward_person=direction,
            stop_input_ok=hb["stop_input_ok"] if hb else True,
        )
        cmd = fsm.step(obs)
        if cmd.message:
            show_popup("알림", cmd.message)
        if cmd.state != last_state:
            log_event(out / "events.jsonl", t, {"state": cmd.state, "action": cmd.action, "message": cmd.message,
                                                 "target": cmd.target})
            last_state = cmd.state
        submitted, pending_plan = obs.plan, None
        if cmd.action == "plan":
            aligned_since = None            # 새 목표: 기준 1 s 유지를 처음부터 다시 잰다
            target = (EYES["stand"] if cmd.target == "stored" else (eye, gaze))
            if ex.busy(t):
                ex.stop(t)                  # 움직이는 중이면 감속해 멈춘 뒤 다시 계획한다(속도 불연속 없음)
                want_target = target
            else:
                pending_plan = plan_move(ex.q_cmd, *target, segment_ok, stop_model.ratio)
                log_event(out / "events.jsonl", t, {"plan": pending_plan.result, "goal_deg": None if pending_plan.q_goal is None
                                                     else np.round(np.degrees(pending_plan.q_goal), 2).tolist(),
                                                     "durations_s": pending_plan.durations_s})
            active_plan = None
        elif cmd.action == "move":
            if submitted is not active_plan:
                active_plan = submitted
                ex.start(active_plan, t)
        elif cmd.action == "descend":
            if ex.route is None and ex.ramp is None:
                pts = return_points(ex.q_cmd, REST, segment_ok)
                plan = None if pts is None else plan_route(ex.q_cmd, pts, segment_ok, stop_model.ratio, RETURN_SCALE)
                log_event(out / "events.jsonl", t, {"descend_plan": None if plan is None else plan.result,
                                                     "durations_s": None if plan is None else plan.durations_s})
                if plan is not None and plan.result == "ok":
                    ex.start(plan, t)
            active_plan = None
        else:   # hold 등
            if active_plan is not None and obs.aligned and cmd.state == "S1":
                finishing, last_aligned_t = True, t            # 기준에 들어와 끝난 맞춤: 남은 사다리꼴을 그대로 마친다
            if ex.running(t) and (not finishing or cmd.state in ("S6", "S7", "S8", "S9", "outage")):
                ex.stop(t)                  # 그 밖의 멈춤은 명령 속도에서 150 ms 감속
            active_plan = None
        if not ex.running(t) or cmd.action in ("plan", "move", "descend"):
            finishing = finishing and ex.running(t) and cmd.action not in ("plan", "move", "descend")
        q_cmd = ex.command(t)
        sim.step(q_cmd)
        if k % EVERY == 0:
            trace.append(dict(t=round(t, 3), state=cmd.state, action=cmd.action, posture=sc.posture,
                              dist_m=round(dist, 4), err_mm=round(err, 2), ok=int(ok), stopped=int(stopped),
                              button=int(sc.button(t)), link=int(hb_ok),
                              **{f"q{j + 1}_deg": round(math.degrees(v), 3) for j, v in enumerate(q_now)}))
        if k % 1 == 0 and 26.5 <= t <= 28.5:
            write_result(out / "command.csv", dict(t=round(t, 3), **{f"cmd{j + 1}_deg": round(math.degrees(v), 5) for j, v in enumerate(q_cmd)}))
    for row in trace:
        write_result(out / "trace.csv", row)
    (out / "ok_2ms.json").write_text(json.dumps(ok_series))
    return score(trace, sc, out)


def _row(item, req, value, unit, verdict, note=""):
    return dict(item=item, requirement=req, value="" if value is None else value, unit=unit, verdict=verdict, note=note)


def score(trace, sc, out):
    """같은 기록에서 요구별로 채점한다. 값과 판정을 다른 열에 두고, 대본이 다루지 않은 요구는 "미판정"이다."""
    rows = []
    events = []
    ev_path = Path(out) / "events.jsonl"
    if ev_path.exists():
        events = [json.loads(x) for x in ev_path.read_text(encoding="utf-8").splitlines() if x.strip()]
    plans = [e["t"] for e in events if e.get("plan") == "ok"]
    trace = [{**r, **{k: float(r[k]) for k in r if k not in ("state", "action", "posture")}} for r in trace]

    def entry(start, end, posture):
        sel = [r for r in trace if start <= r["t"] < end and r["posture"] == posture]
        e = first_stable_entry([r["t"] for r in sel], [r["ok"] for r in sel])
        last = next((r for r in reversed(sel) if r["ok"]), sel[-1] if sel else None)
        return (None if e is None else round(e - start, 2)), last

    align = []
    for name, start, end, posture in [("앉기(손바닥 승인부터)", sc.palm_t, 12.0, "sit"),
                                      ("기대기(따라가기, 1 s 유지 뒤 출발부터)", 12.0, 25.0, "recline"),
                                      ("서기(따라가기, 일어서기 시작부터)", 25.0, 38.0, "stand")]:
        if "유지 뒤" in name:
            start = next((p for p in plans if start <= p < end), start)
        e, last = entry(start, end, posture)
        ok = e is not None and e <= A["deadline_s"]   # 시계가 이미 계획 요청·계산 시간을 포함한다(0.1 s를 다시 더하지 않음)
        align.append(ok)
        rows.append(_row(name + " 최초 진입", "R-03", e, "s", "합격" if ok else "불합격"))
        if last is not None:
            rows.append(_row(name + " 거리", "R-01", last["dist_m"], "m",
                             "합격" if e is not None and A["min_m"] <= last["dist_m"] <= A["max_m"] else "불합격"))
            rows.append(_row(name + " 높이 오차", "R-02", last["err_mm"], "mm",
                             "합격" if e is not None and abs(last["err_mm"]) <= A["error_mm"] else "불합격"))

    within = CFG["safety"]["stop_within_s"]
    r11 = False
    if getattr(sc, "button_on_t", None) is not None:
        after = [r for r in trace if r["t"] >= sc.button_on_t]
        moving = bool(after) and not after[0]["stopped"]
        stop_t = next((r["t"] for r in after if r["stopped"]), None)
        dt = None if stop_t is None else round(stop_t - sc.button_on_t, 2)
        r11 = moving and dt is not None and dt <= within
        rows.append(_row("이동 중 PC 정지 입력부터 정지", "R-11", dt, "s", "합격" if r11 else ("미판정" if not moving else "불합격"),
                         "" if moving else "입력 때 이미 멈춰 있음"))
        resumed = next((r["t"] for r in trace if r["t"] > sc.button_off_t and r["state"] == "S1"), None)
        rows.append(_row("해제·정지 확인 뒤 새 손바닥으로 재개", "R-12", resumed, "s",
                         "합격" if resumed is not None and resumed >= sc.palm_ts[1] else "불합격"))
    else:
        rows.append(_row("PC 정지 입력부터 정지", "R-11", None, "", "미판정", "대본에 정지 입력 없음"))

    if getattr(sc, "loss_t", None) is not None:
        after = [r for r in trace if r["t"] >= sc.loss_t]
        moving = bool(after) and not after[0]["stopped"]
        stop_t = next((r["t"] for r in after if r["state"] == "S6" and r["stopped"]), None)
        dt = None if stop_t is None else round(stop_t - sc.loss_t, 2)
        r18 = moving and dt is not None and dt <= within
        rows.append(_row("이동 중 PC 연결 끊김부터 정지", "R-18", dt, "s", "합격" if r18 else ("미판정" if not moving else "불합격"),
                         "" if moving else "끊김 때 이미 멈춰 있음"))
        rest_t = next((r["t"] for r in after if abs(r["q2_deg"] - 20) < 0.5 and abs(r["q3_deg"] - 56.6) < 0.5
                       and abs(r["q4_deg"]) < 0.5), None)
        rows.append(_row("외장 전원으로 쉬는 자세 도착", "R-18", None if rest_t is None else round(rest_t - sc.loss_t, 2), "s",
                         "합격" if rest_t is not None else "불합격"))

    model = StopTorqueModel()
    q = np.radians([[r[f"q{j}_deg"] for j in range(1, 7)] for r in trace])
    tt = np.array([r["t"] for r in trace])
    v = np.gradient(q, tt, axis=0)
    a = np.gradient(v, tt, axis=0)
    margin = np.asarray(CFG["drive"]["current_limit_nm"]) / CFG["drive"]["torque_margin"]
    worst = max(float(np.max(np.abs(model.torque(qi, vi, ai)[1:4]) / margin)) for qi, vi, ai in zip(q, v, a))
    rows.append(_row("실행 궤적 필요 토크 × 1.35 ÷ 전류 한도 최대", "R-15", round(worst, 3), "비율",
                     "합격" if worst <= 1.0 else "불합격"))
    r15 = all(align) and bool(r11) and worst <= 1.0
    rows.append(_row("2.5 kg 화면으로 R-01~03·R-11 동시 충족", "R-15", None, "", "합격" if r15 else "불합격",
                     "" if r15 else "세 맞춤·정지 입력·토크 가운데 합격이 아닌 것이 있음"))
    for req, why in [("R-06", "고개 내밂 감지 없음(상태 기계 처리만 함수 시험)"),
                     ("R-08·R-10", "사람·물건 간격 계산(clearances) 없음, 간격 위반은 이 대본에서 거짓 고정"),
                     ("R-13", "숙임 감지기 입력을 이 대본에서 쓰지 않음(함수 시험만)"),
                     ("R-19", "정전은 이 대본에 없음(함수 시험만)"),
                     ("R-22", "충돌 감지 수단 미정")]:
        rows.append(_row("이 대본에서 다루지 않음", req, None, "", "미판정", why))
    for r in rows:
        write_result(Path(out) / "score.csv", r)
    return rows


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=str(ROOT / "results" / "run"))
    a = ap.parse_args()
    for r in run(a.out):
        print(r)


if __name__ == "__main__":
    main()
