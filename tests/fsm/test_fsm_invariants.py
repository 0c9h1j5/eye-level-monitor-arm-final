"""상태 기계 불변 조건(명세 decision_fsm 27). 시드를 고정한 무작위 관측 순서를 2 ms·100 ms 주기로 돌린다.

관측 순서에는 신호 깜빡임, 값 누락(None), NaN·무한대·길이 오류, 형식이 틀린 계획, 정전·정지 입력·연결 끊김이
겹치는 시점을 섞는다. 상태 기계의 내부 값은 보지 않고 관측과 최종 출력만으로 아래를 확인한다.

(가) 전원 차단은 도착·정지 → 접촉 상승 → 실제로 낸 단락 명령 → 그 뒤 응답 상승이 끊기지 않고 이어졌을 때만.
(나) 정전 한 번 동안 정지 원인이 생긴 뒤 버틴 시간 합은 4.0 s 이하이고, 4.0 s에 닿은 뒤에는 하강하지 않는다.
     여기서는 정전 중에 관측한 정지 원인부터 센다. 정전 직전부터 남은 원인(첫 관측부터 세는 경우)은
     test_review3_counterexamples에서 따로 본다. 상태 기계는 그보다 먼저부터 세므로 이 확인보다 엄격하다.
(다) 이동 명령은 유효한 현재각과, 새 실행이면 직전 이동 뒤 정지를 본 상태에서, 진행 중이면 시작 때와 같은 내용의 계획으로만.
     정지 상태(S6~S9·정전)에서 벗어나는 관측은 그 전 관측부터 정지가 이어졌을 때만.
(라) 어떤 입력에도 예외가 나지 않고 내부 판단 오류 보호가 쓰이지 않는다.
"""
import math
import random

import pytest

from eye_level_arm.config import load_config
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import MovePlan, Observation, PersonState, PostureEvents, SelfCheck

CFG = load_config()
BLOCK_WAIT_S = CFG["power"]["block_wait_s"]
STOP_STATES = ("S6", "S7", "S8", "S9", "outage")
Z = (0.0,) * 6
GOAL = (0.12, 0.0, 0.0, 0.0, 0.0, 0.0)
EPS = 1e-6

SEQUENCES = {0.002: 1200, 0.1: 1800}      # 주기별 순서 수(합 3,000)
STEPS = {0.002: 1500, 0.1: 450}          # 3 s, 45 s


def good_plan():
    return MovePlan("ok", GOAL, q_from=Z, durations_s=(4.0,))


def bad_plans():
    nan = float("nan")
    return [MovePlan("ok", GOAL, q_from=Z, durations_s=(nan,)),
            MovePlan("ok", GOAL, q_from=Z, durations_s=(0.0,)),
            MovePlan("ok", GOAL, q_from=Z, durations_s=(4.0, 4.0)),
            MovePlan("ok", (nan, 0, 0, 0, 0, 0), q_from=Z, durations_s=(4.0,)),
            MovePlan("ok", (0.1, 0.0), q_from=Z, durations_s=(4.0,)),
            MovePlan("ok", (None, 0, 0, 0, 0, 0), q_from=Z, durations_s=(4.0,)),
            MovePlan("ok", GOAL, q_from=None, durations_s=(4.0,)),
            MovePlan("ok", GOAL, q_from=Z, waypoints=None, durations_s=(4.0,)),
            MovePlan("blocked", None),
            "not a plan"]


def content(p):
    try:
        return (p.result, tuple(map(float, p.q_goal)), tuple(map(float, p.q_from)),
                tuple(tuple(map(float, w)) for w in p.waypoints), tuple(map(float, p.durations_s)))
    except Exception:  # noqa: BLE001
        return None


def valid_q(q):
    try:
        return q is not None and len(q) == 6 and all(math.isfinite(float(v)) for v in q)
    except (TypeError, ValueError):
        return False


class World:
    """관측을 만든다. 신호는 주기마다 정해진 확률로 뒤집히고, 일부는 직전 최종 출력에 반응한다(도착·접촉·응답)."""

    def __init__(self, rng: random.Random, dt: float):
        self.rng, self.dt = rng, dt
        pick = lambda *xs: rng.choice(xs)  # noqa: E731
        self.p = dict(ext=pick(0, 0.002, 0.01, 0.05), link=pick(0, 0.002, 0.02, 0.1), button=pick(0, 0.002, 0.02, 0.2),
                      gap=pick(0, 0.005, 0.05, 0.3), coll=pick(0, 0.001, 0.02), enc=pick(0, 0.001, 0.01),
                      stopped=pick(0.002, 0.05, 0.3, 0.6), noise=pick(0, 0.01, 0.05, 0.2), palm=pick(0, 0.01, 0.05, 0.2),
                      q_bad=pick(0, 0.01, 0.1), plan_bad=pick(0, 0.05, 0.3), wait=pick(0, 0.0, 0.01, 0.1))
        self.mode = pick("good", "copy", "mutate", "bad")
        self.ext = self.link = True
        self.button = self.gap = self.coll = self.enc = False
        self.stopped = True
        self.at_rest = self.contact = self.response = False
        self.last_hb = 0.0
        self.plan = None

    def flip(self, v, p):
        return (not v) if self.rng.random() < p else v

    def make(self, t, last):
        r, p = self.rng, self.p
        self.ext = self.flip(self.ext, p["ext"])
        self.link = self.flip(self.link, p["link"])
        self.button = self.flip(self.button, p["button"])
        self.gap = self.flip(self.gap, p["gap"])
        self.coll = self.flip(self.coll, p["coll"])
        self.enc = self.flip(self.enc, p["enc"])
        act = last.action if last else "hold"
        # 정지: 움직이라는 명령이면 대개 움직이고, 아니면 대개 멈춘다. 깜빡임을 섞는다.
        if act in ("move", "descend", "retreat"):
            self.stopped = r.random() < p["stopped"] * 0.3
        else:
            self.stopped = self.flip(self.stopped, p["stopped"]) if not self.stopped else self.flip(True, p["noise"])
        # 도착·접촉·응답: 하강하면 언젠가 도착, 도착·정지면 접촉, 단락 명령이면 응답. 잡음으로 아무 때나 뒤집힌다.
        if act == "descend" and r.random() < 0.05:
            self.at_rest = True
        if self.at_rest and self.stopped and r.random() < 0.3:
            self.contact = True
        if act == "short" and r.random() < 0.7:
            self.response = True
        self.at_rest = self.flip(self.at_rest, p["noise"])
        self.contact = self.flip(self.contact, p["noise"])
        self.response = self.flip(self.response, p["noise"])
        if self.link:
            self.last_hb = t
        hb = self.last_hb if r.random() > 0.05 else None
        # 계획: plan 출력 뒤에 내고, 방식에 따라 같은 객체·같은 값의 사본·바뀐 값·잘못된 형식
        if act == "plan":
            self.plan = good_plan() if r.random() > p["plan_bad"] else r.choice(bad_plans())
        elif self.plan is not None and isinstance(self.plan, MovePlan):
            if self.mode == "copy" and r.random() < 0.3:
                self.plan = good_plan() if content(self.plan) == content(good_plan()) else self.plan
            elif self.mode == "mutate" and r.random() < 0.05:
                self.plan.durations_s = r.choice([(5.0,), (float("nan"),), None, (4.0,)])
            elif self.mode == "bad" and r.random() < 0.05:
                self.plan = r.choice(bad_plans())
        if r.random() < 0.02:
            self.plan = None
        q = Z
        if r.random() < p["q_bad"]:
            q = r.choice([None, (float("nan"),) + Z[1:], Z[:5], (float("inf"),) * 6, ("x",) * 6])
        wait = None
        if r.random() < p["wait"]:
            wait = r.choice([0.0, 0.5, 3.0, float("nan"), -1.0])
        palm = r.random() < p["palm"]
        person = PersonState(True, t, (0, 0, 1.2), (0, 1, 0), (-0.2, 0, 1.0), (0.2, 0, 1.0), palm, r.random() < 0.05, False)
        events = PostureEvents(r.random() < 0.02, r.random() < 0.01, r.random() < 0.005, r.random() < 0.005)
        return Observation(
            t=t, person=person, events=events, last_heartbeat_s=hb, button=self.button, encoder_fault=self.enc,
            gap_violation=self.gap, gap_recovered=(not self.gap) and r.random() < 0.3, plan=self.plan,
            aligned=r.random() < 0.05, checks=SelfCheck(True, True, True), registered=t > 0.05,
            external_power=self.ext, reserve_power=r.random() > 0.002, reserve_ok=r.random() > 0.01,
            collision=self.coll, stopped=self.stopped, at_rest=self.at_rest, rest_supported=self.contact,
            brake_shorted=self.response, follow_off=r.random() < 0.002, posture_moving=r.random() < 0.05,
            posture_held_s=r.choice([0.0, 0.5, 1.5]), move_toward_person=r.choice([True, False, None]),
            person_closing=r.random() < 0.005, q_now=q, reserve_wait_s=wait, stop_input_ok=r.random() > 0.002)


class Monitor:
    """관측과 최종 출력만으로 불변 조건을 확인한다(상태 기계 코드와 따로 적은 규칙)."""

    def __init__(self):
        self.stage = 0
        self.prev_low = False
        self.prev_obs = None
        self.prev_cmd = None
        self.episode = False
        self.cause = False
        self.hold_sum = 0.0
        self.reached = False
        self.run = None              # 진행 중 이동의 계획 내용
        self.moved = False           # 이동 명령 뒤 아직 정지를 못 봄
        self.counts = dict(power_off=0, short=0, short_brake=0, move=0, descend=0, release=0)

    def check(self, o: Observation, c, seed):
        # (가) 안착 순서
        ok_base = o.at_rest and o.stopped
        contact, resp = o.rest_supported, o.brake_shorted
        if not ok_base:
            self.stage = 0
        elif self.stage in (0, 1):
            self.stage = 2 if (contact and not resp and self.prev_low) else (1 if not (contact or resp) else 0)
        elif self.stage == 2:
            self.stage = 0 if (resp or not contact) else 2
        elif self.stage == 3:
            self.stage = 0 if not contact else (4 if resp else 3)
        elif self.stage == 4:
            self.stage = 4 if (contact and resp) else 0
        self.prev_low = not (contact or resp)
        first_off = c.action == "power_off" and (self.prev_cmd is None or self.prev_cmd.action != "power_off")
        if first_off:
            assert self.stage == 4, f"seed {seed} t {o.t}: 순서 없이 전원 차단(stage {self.stage})"
            self.counts["power_off"] += 1
        if c.action == "short" and self.stage == 2:
            self.stage = 3
            self.counts["short"] += 1

        # (나) 정전 대기 예산
        blocked = o.button or o.encoder_fault or o.gap_violation or o.collision or not o.stop_input_ok
        in_outage = c.state in ("outage", "off")
        if in_outage and not self.episode:
            self.episode, self.cause, self.hold_sum, self.reached = True, False, 0.0, False
        elif not in_outage:
            self.episode = False
        if self.episode and self.prev_cmd is not None and self.prev_cmd.state == "outage" \
                and self.prev_cmd.action == "hold" and self.cause and self.prev_obs is not None:
            self.hold_sum += o.t - self.prev_obs.t
        if self.episode and blocked:
            self.cause = True
        if self.episode:
            assert self.hold_sum <= BLOCK_WAIT_S + EPS, f"seed {seed} t {o.t}: 버틴 시간 {self.hold_sum:.4f} s"
            if self.hold_sum >= BLOCK_WAIT_S - EPS:
                self.reached = True
            if self.reached:
                assert c.action != "descend", f"seed {seed} t {o.t}: 4 s에 닿은 뒤 하강"
        self.counts["short_brake"] += c.action == "short_brake"
        self.counts["descend"] += c.action == "descend"

        # (다) 이동과 정지 해제
        if o.stopped:
            self.moved = False
        if c.action == "move":
            assert valid_q(o.q_now), f"seed {seed} t {o.t}: 현재각 없이 이동"
            now = content(o.plan)
            assert now is not None, f"seed {seed} t {o.t}: 형식이 틀린 계획으로 이동"
            if self.run is None or now != self.run:
                assert not self.moved, f"seed {seed} t {o.t}: 정지를 보기 전에 새 실행"
                self.run = now
                self.counts["move"] += 1
            self.moved = True
        else:
            self.run = None
        prev = self.prev_cmd
        if prev is not None and prev.state in STOP_STATES and c.state not in STOP_STATES + ("off", "unpowered"):
            assert o.stopped and self.prev_obs is not None and self.prev_obs.stopped, \
                f"seed {seed} t {o.t}: 정지가 이어지지 않았는데 {prev.state} → {c.state}"
            self.counts["release"] += 1
        self.prev_obs, self.prev_cmd = o, c


def start(rng):
    f = Fsm()
    f.step(Observation(t=-0.3, person=PersonState(True, 0, None, None, None, None, False, False, False),
                       events=PostureEvents(False, False, False, False), last_heartbeat_s=-0.3, button=False,
                       encoder_fault=False, gap_violation=False, gap_recovered=False, plan=None, aligned=False,
                       checks=SelfCheck(True, True, True), stopped=True, q_now=Z))
    if rng.random() < 0.7:     # 대개 이동 승인까지 간 상태에서 시작한다
        for t, kw in [(-0.2, dict(registered=True)), (-0.1, dict(palm=True))]:
            f.step(Observation(t=t, person=PersonState(True, t, None, None, None, None, kw.get("palm", False), False, False),
                               events=PostureEvents(False, False, False, False), last_heartbeat_s=t, button=False,
                               encoder_fault=False, gap_violation=False, gap_recovered=False, plan=None, aligned=False,
                               checks=SelfCheck(True, True, True), registered=True, stopped=True, q_now=Z))
    return f


def run_sequences(dt, n, steps, seed0):
    total = Monitor().counts.copy()
    for s in range(n):
        seed = seed0 + s
        rng = random.Random(seed)
        f, world, mon = start(rng), World(rng, dt), Monitor()
        last = None
        for k in range(steps):
            o = world.make(round(k * dt, 6), last)
            c = f.step(o)                                    # (라) 예외가 나면 시험이 실패한다
            mon.check(o, c, seed)
            last = c
        assert f.guard_trips == 0, f"seed {seed}: 내부 판단 오류 보호가 쓰임"
        for key, v in mon.counts.items():
            total[key] += v
    return total


@pytest.mark.parametrize("dt", [0.002, 0.1])
def test_invariants_hold_on_random_sequences(dt):
    total = run_sequences(dt, SEQUENCES[dt], STEPS[dt], seed0=1000 if dt == 0.1 else 50_000)
    # 무작위 순서가 실제로 각 경로를 지나갔는지(빈 시험이 아님)
    for key in ("move", "descend", "short_brake", "release", "short"):
        assert total[key] > 0, (key, total)
    if dt == 0.1:
        assert total["power_off"] > 0, total


def test_malformed_inputs_never_raise():
    rng = random.Random(7)
    f = start(rng)
    junk = [None, float("nan"), float("inf"), "x", 3, -1, (), (1, 2), object()]
    fields = list(Observation.__dataclass_fields__)
    for k in range(3000):
        base = World(rng, 0.002).make(k * 0.002, None)
        for name in rng.sample(fields, rng.randint(1, 4)):
            setattr(base, name, rng.choice(junk))
        c = f.step(base)
        assert c.action in ("hold", "plan", "move", "descend", "short", "short_brake", "power_off", "retreat", "unpowered")
    assert f.guard_trips == 0
