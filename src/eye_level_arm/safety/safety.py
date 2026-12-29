"""제어 보드의 연결·전원·간격·관절 범위 감시."""
from __future__ import annotations

import math

from eye_level_arm.config import load_config
from eye_level_arm.interfaces import Clearances
from eye_level_arm.io.sim import static_ok, static_segment_ok

CONFIG = load_config()
SAFETY = CONFIG["safety"]
JOINT = CONFIG["joint"]
INTERLOCK = CONFIG["interlock"]


def link_alive(last_heartbeat_s, t, timeout_s=CONFIG["link"]["timeout_s"]) -> bool:
    """R-18. 마지막 수신 시각이 없거나 기한에 이르면 단절로 본다."""
    return last_heartbeat_s is not None and last_heartbeat_s <= t < last_heartbeat_s + timeout_s


def power_source(external: bool, reserve: bool) -> str:
    """R-19. PC 통신과 별개로 전원을 선택한다."""
    if external:
        return "external"
    return "reserve" if reserve else "none"


def working_limits(j2_deg, j3_deg, j5_deg) -> bool:
    """D06-3 최종 외형 모델의 J2·J3·J5 기구 범위(deg). 경계는 포함한다. 운전 상한과 연동은 normal_goal이 본다."""
    return _working_limits(j2_deg, j3_deg, j5_deg, lambda degrees: degrees)


def _working_limits(j2, j3, j5, angle) -> bool:
    return (angle(JOINT["j2_min_deg"]) <= j2 <= angle(JOINT["j2_max_deg"])
            and angle(JOINT["j3_min_deg"]) <= j3 <= angle(JOINT["j3_max_deg"])
            and abs(j5) <= angle(JOINT["j5_limit_deg"]))


def front_margin_mm(q):
    """J1을 0으로 놓은 외곽 네 모서리 중 최소 전방 거리. STEP 영점, check_stop_decel.CORNERS."""
    _, b, c, d, e, f = q
    a = b + c + d
    ca, sa = math.cos(a), math.sin(a)
    u = ca * math.sin(e)
    y = -365*math.sin(b) - 235*math.cos(b+c) - ca*(46+104.9*math.cos(e)) - 14*sa
    return -y - 306*abs(u*math.cos(f)+sa*math.sin(f)) - 182*abs(u*math.sin(f)-sa*math.cos(f))


def front_segment_ok(a, b):
    # 각 모서리 y 변화율 상한은 회전축부터 모서리까지의 최대 거리 × 각속도의 합.
    span = sum(r*abs(x-y) for r,x,y in zip((0, 1200, 800, 550, 480, 360), a, b))
    stack = [(a, b, span)]
    while stack:
        left, right, width = stack.pop()
        mid = tuple((x+y)/2 for x,y in zip(left,right))
        margin = front_margin_mm(mid)
        if margin <= 0:
            return False
        if margin <= width/2:
            if width < 1e-6:
                return False
            stack.extend(((left,mid,width/2),(mid,right,width/2)))
    return True


def normal_goal(q_rad, *, returning=False) -> bool:
    """정상 이동 목표(rad)가 6축 기구 범위, J3 운전 상한, 큰 접힘 연동을 지키는지 본다(D06-3, D08 H-04)."""
    if q_rad is None or len(q_rad) != 6 or not all(map(math.isfinite, q_rad)):
        return False
    j1, j2, j3, j4, j5, j6 = q_rad
    return ((returning or (abs(j1) <= math.radians(JOINT["j1_operating_limit_deg"])
                            and front_margin_mm(q_rad) > 0))
            and abs(j1) <= math.radians(JOINT["j1_limit_deg"])
            and math.radians(JOINT["j4_min_deg"]) <= j4 <= math.radians(JOINT["j4_max_deg"])
            and abs(j6) <= math.radians(JOINT["j6_limit_deg"])
            and _working_limits(j2, j3, j5, math.radians)
            and interlock_ok(q_rad) and static_ok(q_rad))


def j4_interlock_max_deg(j2_deg) -> float:
    """큰 접힘 구간(J3 > interlock.j3_above_deg)의 J4 상한(deg).

    설정 표의 J2 표본 사이는 양 끝 값 중 작은 값, 표본 위는 이웃 두 구간 중 작은 값을 쓴다.
    범위 밖 J2는 끝 표본으로 자른다. 근거: MuJoCo j3_soft_limit_56_6(J3 +56.6°, J5 0°).
    """
    xs, vs = INTERLOCK["j2_deg"], INTERLOCK["j4_max_deg"]
    j2 = min(max(float(j2_deg), xs[0]), xs[-1])
    return min(min(vs[i], vs[i + 1]) for i in range(len(xs) - 1) if xs[i] <= j2 <= xs[i + 1])


def interlock_ok(q_rad) -> bool:
    """J3 운전 범위(−85°~+56.6°)와 큰 접힘 연동(D06-3, D08 H-04). 경계는 허용 오차 tol_deg를 두고 포함한다."""
    _, j2, j3, j4, _, _ = (math.degrees(float(v)) for v in q_rad)
    tol = INTERLOCK["tol_deg"]
    if j3 > JOINT["j3_operating_max_deg"] + tol or j3 < JOINT["j3_operating_min_deg"] - tol:
        return False
    return j3 <= INTERLOCK["j3_above_deg"] + tol or j4 <= j4_interlock_max_deg(j2) + tol


def mechanical_ok(q_rad) -> bool:
    """관절 6개(rad)가 기구 범위 안인지(운전 범위·연동은 보지 않음)."""
    if q_rad is None or len(q_rad) != 6 or not all(map(math.isfinite, q_rad)):
        return False
    j1, j2, j3, j4, j5, j6 = q_rad
    return (abs(j1) <= math.radians(JOINT["j1_limit_deg"]) and abs(j6) <= math.radians(JOINT["j6_limit_deg"])
            and math.radians(JOINT["j4_min_deg"]) <= j4 <= math.radians(JOINT["j4_max_deg"])
            and _working_limits(j2, j3, j5, math.radians))


def _front_nondecreasing(start, end):
    """J3 단독 회전. 최소 모서리가 바뀌는 각에서 나눠 여유의 미분 부호를 확인한다."""
    _, b, c, d, e, f = start
    lo, hi = b+c+d, b+end[2]+d
    # 여유 = 상수 + A cos x + B sin x − Σ r |u cos x + v sin x|
    terms = ((306, math.sin(e)*math.cos(f), math.sin(f)),
             (182, math.sin(e)*math.sin(f), -math.cos(f)))
    cuts = {lo, hi, (lo+hi)/2}  # 각 구간은 π보다 짧아 미분의 양 끝 부호로 충분하다.
    for _, u, v in terms:
        root = math.atan2(-u, v)
        k = math.ceil((lo-root)/math.pi)
        while root+k*math.pi < hi:
            cuts.add(max(lo, root+k*math.pi))
            k += 1
    cuts = sorted(cuts)
    for left, right in zip(cuts, cuts[1:]):
        x = (left+right)/2
        a, h = 235*math.cos(d)+46+104.9*math.cos(e), 235*math.sin(d)+14
        for radius, u, v in terms:
            weight = math.copysign(radius, u*math.cos(x)+v*math.sin(x))
            a -= weight*u
            h -= weight*v
        if any(h*math.cos(t)-a*math.sin(t) < 0 for t in (left, right)):
            return False
    return True


def recovery_segment_ok(q_from, q_to) -> bool:
    """운전 하한 밖(J3 < −85°, 기구 범위 안)에서 켜졌을 때의 되돌림 구간: J3만 올려 운전 범위 안 자세로 간다(명세 safety 17)."""
    if not (mechanical_ok(q_from) and normal_goal(q_to) and six_axis_ok(q_to)):
        return False
    if math.degrees(q_from[2]) >= JOINT["j3_operating_min_deg"] - INTERLOCK["tol_deg"]:
        return False
    same = all(a == b for k, (a, b) in enumerate(zip(q_from, q_to)) if k != 2)
    return same and q_to[2] > q_from[2] and _front_nondecreasing(q_from, q_to) and static_segment_ok(q_from, q_to)


def interlock_segment_ok(q_from, q_to, *, returning=False) -> bool:
    """두 자세(rad)를 잇는 관절 공간 직선 전체가 정상 범위와 연동을 지키는지 정확히 본다.

    끝점이 normal_goal을 지키면 범위·J3 상한은 직선 전체에서 지켜진다. 연동은 J2가 표본 각도를,
    J3가 연동 시작 각도를 지나는 점으로 직선을 나눠, 구간마다 J4 양 끝값을 그 구간의 상한과 비교한다.
    """
    if returning and q_from[0] != q_to[0]:
        return False
    if not (normal_goal(q_from, returning=returning) and normal_goal(q_to, returning=returning)
            and (returning or front_segment_ok(q_from, q_to)) and static_segment_ok(q_from, q_to)):
        return False
    a = [math.degrees(float(v)) for v in q_from]
    d = [math.degrees(float(v)) - x for v, x in zip(q_to, a)]
    tol, above = INTERLOCK["tol_deg"], INTERLOCK["j3_above_deg"]
    cuts = {0.0, 1.0}
    for k, level in [(1, x) for x in INTERLOCK["j2_deg"]] + [(2, above + tol)]:
        if d[k]:
            s = (level - a[k]) / d[k]
            if 0.0 < s < 1.0:
                cuts.add(s)
    points = sorted(cuts)
    for s0, s1 in zip(points, points[1:]):
        mid = (s0 + s1) / 2
        if a[2] + d[2] * mid <= above + tol:
            continue
        limit = j4_interlock_max_deg(a[1] + d[1] * mid) + tol
        if max(a[3] + d[3] * s0, a[3] + d[3] * s1) > limit:
            return False
    return True


def normal_route(q_from, points) -> bool:
    """출발 자세(rad)에서 points를 차례로 잇는 길 전체가 정상 범위와 연동을 지키는지 본다."""
    seq = [q_from, *points]
    return len(seq) > 1 and all(interlock_segment_ok(a, b) for a, b in zip(seq, seq[1:]))


def six_axis_ok(q_rad) -> bool:
    """여섯 축 형상 규칙(명세 safety 13). J3가 j3_wrist_free_max_deg보다 크면 J5·J6는 0°여야 한다.

    큰 접힘 연동은 J5 0°에서 계산한 경계라 화면을 돌린 자세를 보지 못한다. STEP 메시 격자 검사에서
    J3 > 0°이면 J5·J6를 조금만 돌려도 화면이 기둥·긴 팔과 닿는 자세가 있어, 그 구간은 손목을 0°로만 둔다.
    J3 ≤ 0°는 격자·무작위 표본에서 J5·J6 전 범위가 닿지 않았다(근거: D06-3 여섯 축 형상 검사).
    """
    if len(q_rad) != 6:
        return False
    j3, j5, j6 = (math.degrees(float(q_rad[k])) for k in (2, 4, 5))
    if j3 <= INTERLOCK["j3_wrist_free_max_deg"]:
        return True
    return abs(j5) <= INTERLOCK["tol_deg"] and abs(j6) <= INTERLOCK["tol_deg"]


def six_axis_segment_ok(q_from, q_to) -> bool:
    """관절 공간 직선 구간이 여섯 축 형상 규칙을 지키는지. J3가 경계를 넘는 부분이 있으면 양 끝 J5·J6가 0°여야 한다."""
    lim, tol = INTERLOCK["j3_wrist_free_max_deg"], INTERLOCK["tol_deg"]
    if max(math.degrees(q_from[2]), math.degrees(q_to[2])) <= lim:
        return True
    return all(abs(math.degrees(q[k])) <= tol for q in (q_from, q_to) for k in (4, 5))


def gap_violation(clearance: Clearances, previous: Clearances, dt: float) -> bool:
    """R-08·10. 등감속 정지 거리와 감지 지연을 반영해 접근을 예측한다."""
    if not math.isfinite(dt) or dt <= 0:
        return True
    for now, before, limit in (
        (clearance.item_m, previous.item_m, SAFETY["item_gap_m"]),
        (clearance.person_m, previous.person_m, SAFETY["person_gap_m"]),
    ):
        if not math.isfinite(now) or not math.isfinite(before):
            return True
        closing = max(0, (before - now) / dt)
        if now - closing * SAFETY["early_detect_s"] < limit:
            return True
    return False


def tof_nearest(readings_m, ages_s=None, faults=None) -> float:
    """화면 아래 거리 센서 값들(m, 없으면 None), 값의 나이(s), 고장 표시 → 가장 가까운 값(m).

    값 수가 설정(safety.tof_count)과 다르거나 하나라도 없음·유한하지 않음·0 이하이거나, 나이가
    safety.tof_max_age_s를 넘거나, 고장 표시가 참이면 nan이다. nan은 gap_violation에서 위반이라
    센서 값이 없으면 움직이지 않는다. 근거: D08 H-02, R-08.
    """
    values = list(readings_m)
    if len(values) != SAFETY["tof_count"]:
        return math.nan
    if ages_s is not None:
        ages = list(ages_s)
        if len(ages) != len(values) or any(a is None or not math.isfinite(a) or a < 0 or a > SAFETY["tof_max_age_s"] for a in ages):
            return math.nan
    if faults is not None:
        faults = list(faults)            # 반복자도 한 번만 읽는다
        if len(faults) != len(values) or any(faults):
            return math.nan
    for v in values:
        if v is None or not math.isfinite(v) or v <= 0:
            return math.nan
    return min(values)


def clearances(model, data) -> Clearances:
    """장면 상태 → 물건·책상, 사람 최단 거리

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).

    Returns:
        물건·책상, 사람 최단 거리.

    단위: m. 근거: R-08, R-10, D08.
    """
    raise NotImplementedError


def path_clearances(model, data, q_from, q_to) -> Clearances:
    """길의 시작·끝 관절각 → 길 전체 최소 간격

    Args:
        model: MuJoCo 모델(mujoco.MjModel).
        data: MuJoCo 상태(mujoco.MjData).
        q_from: 출발 관절각 6개(rad).
        q_to: 도착 관절각 6개(rad).

    Returns:
        길 전체 최소 간격.

    단위: rad → m. 근거: D06-5 경로 표.
    """
    raise NotImplementedError


def encoder_fault(q_command, q_encoder, limit_rad) -> bool:
    """명령 관절각, 엔코더 값, 임계(확인 필요) → 고장

    Args:
        q_command: 명령한 관절각 6개(rad, 중력 보상분 제외).
        q_encoder: 엔코더 관절각 6개(rad).
        limit_rad: 고장으로 볼 오차 임계(rad, 값 확인 필요).

    Returns:
        고장.

    단위: rad. 근거: D08 H-05.
    """
    raise NotImplementedError


# 회귀 모델 전용. r7의 평상시 명령에는 working_limits를 쓴다.
J2_SOFT_LIMIT_RAD = JOINT["j2_soft_limit_rad"]


def j2_within_soft_limit(q_goal) -> bool:
    return abs(float(q_goal[1])) <= J2_SOFT_LIMIT_RAD


class LoopWatchdog:
    """R-21 제안. 주 루프가 멈추면 구동기에 정지·유지를 요청한다."""

    STAGES = ("safety", "stop", "fsm", "control")

    def __init__(self, timeout_s=SAFETY["loop_timeout_s"], response_s=SAFETY["response_s"], t0=0.0):
        self.timeout_s = timeout_s
        self.response_s = response_s
        self.restart(t0)

    def kick(self, t, stages_done) -> None:
        self.poll(t)
        if self.trip_time is None and tuple(stages_done) == self.STAGES:
            self.last_kick = t

    def poll(self, t) -> None:
        if self.trip_time is None and t > self.last_kick + self.timeout_s:
            self.trip_time = self.last_kick + self.timeout_s

    def hold_requested(self, t) -> bool:
        self.poll(t)
        return self.trip_time is not None and t >= self.trip_time + self.response_s

    def restart(self, t) -> None:
        """원인 확인과 새 승인을 받은 뒤 호출한다."""
        self.trip_time, self.last_kick = None, t
