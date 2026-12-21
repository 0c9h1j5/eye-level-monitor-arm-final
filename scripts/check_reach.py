"""닿는지 계산(6일차 기구 설계, 11일차에 외형 4차로 교체). 작성 최현준.

모니터암 모델 파일을 장면(scenes/desk.xml)의 팔 자리에 넣고, 키프레임 5개마다
  시선 방향 = 사람 머리(person_user_head)가 향한 방향(+y 축)
  목표 기준 방향 = 시선이 위로 향하면(시선 각도 > 0, 기대기) 시선 방향, 수평이거나 아래로 향하면(앉기·서기·숙이기·거북목) 수평 방향
  목표 = 눈(user_eye) + 눈–화면 거리 × 기준 방향 (+ 숙이기는 화면을 40 mm 위로), 화면(monitor_screen_center) 면이 기준 방향에 수직
외형 4차 목표(TARGET): 앉기 530 mm, 숙이기 516 mm(화면 40 mm 위), 기대기 580 mm(시선 32°), 서기 599 mm, 거북목 507 mm.
이전(v3)의 일률 0.60 m는 쓰지 않는다. 확정 자세 관절각은 models/exterior_v4/overrides.json이고 keyframe에 들어 있다.

기본 실행은 확정 자세 그대로의 점검이다(역기구학 없음): 키프레임 관절각에서 눈–화면 거리·시선 벗어난 거리·화면 기울기·수직 오차와 간격을 잰다.
--ik는 옛 방식(시작점 여러 개 감쇠 최소제곱 + 간격 벌점 풀이)으로 같은 목표를 다시 풀어 닿는 해가 있는지·간격을 지키는지 본다(오래 걸림).

간격 조건: R-08 모니터·모니터암(받침과 J1 윗부분처럼 책상에 붙어 고정된 부분은 뺌)–책상면·책상 위 물건 40 mm,
  R-10 팔·모니터–사람 50 mm. 사람은 PERSON_BODIES(머리·목·몸통·팔·손·골반)만 본다. 책상 아래 다리(허벅지·정강이·발)는 R-10 대상(머리·몸·팔·손)이 아니라 뺀다.
  그 밖에 몸이 서로 뚫지 않는지도 본다: 겹침 0 mm(윗팔·앞팔·손목이 모니터 몸체와, 이어져 있지 않은 팔 부분끼리 겹치지 않음), 받침 0 mm(베이스·J1이 책상 위 물건과 겹치지 않음).

사용: uv run python scripts/check_reach.py [models/monitor_arm_v4.xml] [--ik]
"""
import sys
import json
import re
import tempfile
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
KEYS = ["sit", "lean", "recline", "stand", "head_forward"]
REFERENCE_KEYS = ("lean", "head_forward")   # 화면을 옮기지 않는 R-13 숙이기 경고·R-06 알림 자세(외형 4차는 다섯 자세에 넣어 푼다). 이동 목표가 아니라 참고점
J2_SOFT_LIMIT_RAD = json.loads((ROOT / "models/exterior_v4/overrides.json").read_text(encoding="utf8"))["j2_soft_limit"]["rad"]
# J2 소프트 한계(J1 기둥–위팔 틈 25 mm, 2026-12-15 적용): 이동 목표를 푸는 `check`는 J2를 ±이 값으로 줄여 푼다. 참고점과 모델의 관절 범위(±100°)는 그대로다
TARGET = {"sit": (0.530, 0.0), "lean": (0.516, 0.040),   # 숙이기 516 mm는 기준 방향(수평) 거리이고 화면은 그 위 40 mm라 3차원 거리는 518 mm
           "recline": (0.580, 0.0), "stand": (0.599, 0.0), "head_forward": (0.507, 0.0)}   # (기준 방향 눈–화면 거리 m, 화면 올림 m). 외형 4차 확정값
D_SCREEN = 0.60                        # 옛 일률 거리(v3). --ik의 기본 거리 인자로만 남김
POS_TOL, ROT_TOL = 1e-3, 1e-2          # 닿음 기준: 위치 1 mm, 자세 0.01 rad
LIMITS = {"R-08": 0.040, "R-10": 0.050, "겹침": 0.0, "받침": 0.0}   # 간격 기준(m)
NAMES = tuple(LIMITS)
REQ = ("R-08", "R-10")                 # 요구사항 간격. 여유 계산은 이 둘만 쓴다(겹침·받침은 몸이 뚫지 않는지 보는 조건)
PERSON_BODIES = ("person_user", "person_user_head")   # R-10 사람 몸 범위. check_scene.py도 같은 값을 쓴다. 다리(person_user_thigh·shin)는 책상 아래라 뺀다
ROT_W = 1.0                            # 간격을 지키며 푸는 벌점 풀이에서 자세 오차(rad)에 곱하는 길이(m). 결과는 자세 오차 ROT_TOL 안인 해만 쓴다
ITEMS = ["item_mug_geom", "item_laptop_geom", "item_speaker_geom", "item_keyboard_geom"]


def load_scene(model_path):
    """scenes/desk.xml의 팔 include를 model_path로 바꾼 장면을 읽는다."""
    text = (ROOT / "scenes/desk.xml").read_text(encoding="utf8")
    # 팔 include 한 줄(arm/monitor_arm.xml 또는 ../models/monitor_arm_v4.xml)을 model_path로 바꾼다
    pat = re.compile(r'<include file="[^"]*monitor_arm[^"]*\.xml"/>')
    assert len(pat.findall(text)) == 1, "desk.xml에서 팔 include를 찾지 못함"
    text = pat.sub(lambda _: f'<include file="{Path(model_path).resolve()}"/>', text)
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "scene_for_reach.xml"
        f.write_text(text, encoding="utf8")
        return mujoco.MjModel.from_xml_path(str(f))


class Reach:
    def __init__(self, model_path):
        self.m = m = load_scene(model_path)
        self.d = mujoco.MjData(m)
        self.key = {m.key(i).name: i for i in range(m.nkey)}
        self.site = m.site("monitor_screen_center").id
        self.eye = m.site("user_eye").id
        self.head = m.body("person_user_head").id
        self.lim = m.jnt_range[:6].copy()
        self.nq = 6
        gid = lambda n: m.geom(n).id
        under = set()
        root = m.body("arm_base").id
        for i in range(m.nbody):
            j = i
            while j != 0:
                if j == root:
                    under.add(i)
                    break
                j = m.body_parentid[j]
        self.robot = [g for g in range(m.ngeom) if m.geom_bodyid[g] in under and m.geom_contype[g] != 0]
        bname = lambda g: m.body(m.geom_bodyid[g]).name
        self.person = [g for g in range(m.ngeom) if bname(g) in PERSON_BODIES]
        # 모니터 몸체: 외형 4차는 충돌 형상(패널·뒤 혹), 옛 모델(v1·v3, 도달 범위 그림)은 monitor_body 하나
        names = [n for n in ("mm_panel", "mm_hump") if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) >= 0] or ["monitor_body"]
        self.monitor = [gid(n) for n in names]
        self.items = [gid(n) for n in ITEMS]
        self.under_mon = self.items + [gid("desk_top")]
        # R-08: 모니터와 모니터암의 움직이는 부분(J2 이후). 받침(arm_base)·J1은 책상에 붙어 고정이라 뺀다
        self.moving = [g for g in self.robot if bname(g) not in ("arm_base", "j1_link")]
        self.fixed = [g for g in self.robot if bname(g) in ("arm_base", "j1_link")]
        # 겹침 ①: 모니터와 이어져 있지 않은 팔 부분(어깨~손목 J5). 모니터 몸체와 겹치면 안 된다
        far = {"j1_link", "j2_link", "j3_link", "j4_wrist", "j5_wrist"}
        self.far_arm = [g for g in self.robot if bname(g) in far]
        # 겹침 ②: 부모-자식으로 이어져 있지 않은 팔 몸체끼리(모니터 제외). 관절 하나로 이어진 이웃은 원래 겹쳐 있어 뺀다
        arm = [g for g in self.robot if bname(g) != "monitor"]
        par = m.body_parentid
        adj = lambda a, b: m.geom_bodyid[a] == m.geom_bodyid[b] or par[m.geom_bodyid[a]] == m.geom_bodyid[b] or par[m.geom_bodyid[b]] == m.geom_bodyid[a]
        self.self_pairs = [(a, b) for i, a in enumerate(arm) for b in arm[i + 1:] if not adj(a, b)]

    # ---- 자세·목표 ----
    def set_person(self, key):
        d, m = self.d, self.m
        d.qpos[:] = m.key_qpos[self.key[key]]
        d.mocap_pos[:] = m.key_mpos[self.key[key]].reshape(-1, 3)
        d.mocap_quat[:] = m.key_mquat[self.key[key]].reshape(-1, 4)
        mujoco.mj_forward(m, d)
        return d.site_xpos[self.eye].copy()

    def gaze_dir(self):
        """현재 사람 머리(person_user_head)가 향한 시선 방향 단위벡터(로컬 +y)."""
        g = self.d.xmat[self.head].reshape(3, 3)[:, 1].copy()
        return g / np.linalg.norm(g)

    def aim_dir(self):
        """목표 기준 방향: 시선이 위로 향하면(기대기) 시선 방향, 수평이거나 아래로 향하면 수평 방향(시선의 수평 성분)."""
        g = self.gaze_dir()
        if g[2] > 1e-6:
            return g
        h = np.array([g[0], g[1], 0.0])
        return h / np.linalg.norm(h)

    @staticmethod
    def target_rot(eye, target):
        """화면(모니터 -y 면)이 기준 방향에 수직으로 눈을 보는 자세. 가로는 수평."""
        n = eye - target
        n = n / np.linalg.norm(n)
        y = -n
        x = np.cross(y, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        z = np.cross(x, y)
        return np.stack([x, y, z], axis=1)

    def screen_metrics(self, q, eye, gaze, aim):
        """해 q에서의 시선 각도, 화면 기울기(법선 수평 대비 각), 기준 방향 수직 오차(deg), 기준 선에서 벗어난 거리(mm), 눈–화면 거리(m).
        기준 방향 aim은 시선이 위로 향할 때만 시선, 아니면 수평이다(수평 기준이면 수직 오차 = 화면이 수직에서 기운 각, 벗어난 거리 = 화면 가운데 높이 − 눈 높이)."""
        d = self.d
        d.qpos[:6] = q
        mujoco.mj_kinematics(self.m, d)
        mujoco.mj_comPos(self.m, d)
        pos = d.site_xpos[self.site].copy()
        R = d.site_xmat[self.site].reshape(3, 3)
        gaze_deg = float(np.degrees(np.arctan2(gaze[2], np.hypot(gaze[0], gaze[1]))))
        n_front = -R[:, 1]   # 화면 앞면 법선(사용자 쪽)
        screen_tilt_deg = float(np.degrees(np.arctan2(n_front[2], np.hypot(n_front[0], n_front[1]))))
        perp_err_deg = float(np.degrees(np.arccos(np.clip(float(np.dot(n_front, -aim)), -1.0, 1.0))))
        rel = pos - eye
        x_gaze = np.cross(aim, [0.0, 0.0, 1.0])
        x_gaze /= np.linalg.norm(x_gaze)
        gaze_up = np.cross(x_gaze, aim)
        gaze_offset_mm = float(np.dot(rel, gaze_up) * 1000.0)
        actual_dist_m = float(np.linalg.norm(rel))
        return {
            "gaze_deg": gaze_deg,
            "basis": "시선" if aim[2] > 1e-6 else "수평",
            "screen_tilt_deg": screen_tilt_deg,
            "perp_err_deg": perp_err_deg,
            "gaze_offset_mm": gaze_offset_mm,
            "actual_dist_m": actual_dist_m,
        }

    # ---- 역기구학 ----
    def _err(self, q, target, Rt):
        d = self.d
        d.qpos[:6] = q
        mujoco.mj_kinematics(self.m, d)
        mujoco.mj_comPos(self.m, d)
        R = d.site_xmat[self.site].reshape(3, 3)
        self.last_angle = float(np.arccos(np.clip((np.trace(R.T @ Rt) - 1) / 2, -1.0, 1.0)))   # 두 자세 사이 각(rad). 180° 뒤집힘도 잡는다
        return target - d.site_xpos[self.site], 0.5 * sum(np.cross(R[:, i], Rt[:, i]) for i in range(3))

    def solve(self, q0, target, Rt, iters=300, lam=0.05):
        m, d = self.m, self.d
        q = q0.copy()
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            ep, er = self._err(q, target, Rt)
            if np.linalg.norm(ep) < 1e-5 and np.linalg.norm(er) < 1e-4:
                break
            mujoco.mj_jacSite(m, d, jp, jr, self.site)
            J = np.vstack([jp[:, :6], jr[:, :6]])
            e = np.concatenate([ep, er])
            dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
            q = np.clip(q + np.clip(dq, -0.2, 0.2), self.lim[:, 0], self.lim[:, 1])
        ep, er = self._err(q, target, Rt)
        return q, float(np.linalg.norm(ep)), self.last_angle

    # ---- 간격 ----
    def _min(self, ga, gb):
        m, d = self.m, self.d
        best = 9.0
        for a in ga:
            for b in gb:
                best = min(best, mujoco.mj_geomDistance(m, d, a, b, 0.5, None))
        return best

    def clearances(self, q):
        """간격(m) 5개. 사람 자세는 set_person으로 놓은 것을 쓴다."""
        self.d.qpos[:6] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        selfmin = min((mujoco.mj_geomDistance(self.m, self.d, a, b, 0.5, None) for a, b in self.self_pairs), default=9.0)
        return {"R-08": self._min(self.moving, self.under_mon),
                "R-10": self._min(self.robot, self.person),
                "겹침": min(self._min(self.far_arm, self.monitor), selfmin),
                "받침": self._min(self.fixed, self.items)}

    @staticmethod
    def violation(c):
        """기준에 모자란 만큼(m, 양수). 어긴 것이 없으면 0."""
        return {k: LIMITS[k] - v for k, v in c.items() if v < LIMITS[k]}

    # ---- 간격을 지키며 목표에 가장 가까운 해(벌점 가우스-뉴턴) ----
    def solve_clear(self, q0, target, Rt, iters=120, lam=0.02, extra=0.001):
        lim = np.array([LIMITS[k] + extra for k in NAMES])

        def resid(q):
            ep, er = self._err(q, target, Rt)
            c = self.clearances(q)
            pen = np.array([max(0.0, lim[i] - c[k]) for i, k in enumerate(NAMES)])
            return np.concatenate([ep, ROT_W * er, 10.0 * pen])

        q = q0.copy()
        r = resid(q)
        for _ in range(iters):
            J = np.zeros((len(r), 6))
            for j in range(6):
                dq = np.zeros(6)
                dq[j] = 1e-4
                J[:, j] = (resid(np.clip(q + dq, self.lim[:, 0], self.lim[:, 1])) - r) / 1e-4
            step = -np.linalg.solve(J.T @ J + lam ** 2 * np.eye(6), J.T @ r)
            q2 = np.clip(q + np.clip(step, -0.15, 0.15), self.lim[:, 0], self.lim[:, 1])
            r2 = resid(q2)
            if r2 @ r2 < r @ r:
                q, r = q2, r2
                lam = max(lam * 0.7, 1e-3)
            else:
                lam = min(lam * 3, 1.0)
            if np.linalg.norm(r) < 1e-6:
                break
        return q

    # ---- 목표 하나 ----
    def attempt(self, eye, dist, seeds, rng_seed=0, q_key=None, penalty_tries=0, gaze=None, up=0.0):
        """눈에서 기준 방향(gaze 인자, 없으면 aim_dir())으로 dist 떨어진 목표에 닿는 해를 찾는다. (valid: 간격까지 지키는 (q, 간격) 또는 None, reached: 닿지만 간격을 어긴 해 목록)"""
        g = self.aim_dir() if gaze is None else gaze
        target = eye + dist * g
        Rt = self.target_rot(eye, target)
        target = target + np.array([0.0, 0.0, up])     # 숙이기: 화면을 눈높이보다 위로(자세는 그대로 수직)
        rng = np.random.default_rng(rng_seed)
        starts = ([q_key] if q_key is not None else []) + [rng.uniform(self.lim[:, 0], self.lim[:, 1]) for _ in range(seeds)]
        reached, valid = [], []
        for s in starts:
            q, ep, ang = self.solve(s, target, Rt)
            if ep < POS_TOL and ang < ROT_TOL:
                c = self.clearances(q)
                v = self.violation(c)
                reached.append((q, c, v))
                if not v:
                    valid.append((q, c))
        for s in starts[:penalty_tries] if not valid else []:     # 닿는 해가 간격을 어길 때만: 간격 벌점 풀이로 한 번 더 찾는다
            q = self.solve_clear(s, target, Rt)
            ep, _ = self._err(q, target, Rt)
            if np.linalg.norm(ep) < POS_TOL and self.last_angle < ROT_TOL and not self.violation(self.clearances(q)):
                valid.append((q, self.clearances(q)))
        slack = lambda c: min(c[k] - LIMITS[k] for k in REQ)
        best = max(valid, key=lambda t: slack(t[1])) if valid else None
        return target, Rt, best, reached

    def refine(self, q, c, target, Rt):
        """닿는 채로 간격 여유(요구 간격 셋의 가장 빠듯한 남는 양)가 더 커지는 쪽으로 벌점 풀이를 해 본다."""
        slack = lambda cc: min(cc[k] - LIMITS[k] for k in REQ)
        for extra in (0.005, 0.01, 0.02, 0.03, 0.05, 0.08, 0.12):
            q2 = self.solve_clear(q, target, Rt, extra=extra)
            ep, _ = self._err(q2, target, Rt)
            c2 = self.clearances(q2)
            if np.linalg.norm(ep) < POS_TOL and self.last_angle < ROT_TOL and not self.violation(c2) and slack(c2) > slack(c):
                q, c = q2, c2
        return q, c

    def check(self, key, dist=None, seeds=60):
        """한 키프레임 목표. 이동 목표(참고점이 아닌 자세)는 J2를 소프트 한계 ±J2_SOFT_LIMIT_RAD로 줄여 푼다. 결과는 `_check`와 같다."""
        saved = self.lim[1].copy()
        if key not in REFERENCE_KEYS:
            self.lim[1] = (-J2_SOFT_LIMIT_RAD, J2_SOFT_LIMIT_RAD)
        try:
            return self._check(key, dist, seeds)
        finally:
            self.lim[1] = saved

    def _check(self, key, dist=None, seeds=60):
        """한 키프레임 목표. 결과 딕셔너리: status(닿음·간격 위반·모자람), clear(간격 m), short(눈–화면 거리를 이만큼(m) 줄이면 닿음), q."""
        dist, up = (dist, 0.0) if dist is not None else TARGET[key]
        eye = self.set_person(key)
        gaze = self.gaze_dir()
        aim = self.aim_dir()
        q_key = self.m.key_qpos[self.key[key]][:6].copy()
        target, Rt, best, reached = self.attempt(eye, dist, seeds, q_key=q_key, penalty_tries=6, gaze=aim, up=up)
        out = {"key": key, "target": target, "eye": eye, "gaze": gaze, "aim": aim, "reference": key in REFERENCE_KEYS, "short": 0.0, "dist": dist}
        if best is not None:
            q, c = self.refine(*best, target, Rt)
            out.update(status="닿음", q=q, clear=c)
            out.update(self.screen_metrics(q, eye, gaze, aim))
            return out
        if reached:                      # 닿기는 하나 간격을 어김: 가장 덜 어기는 해
            q, c, v = min(reached, key=lambda t: max(t[2].values()))
            out.update(status="간격 위반", q=q, clear=c, viol=v)
        else:                            # 닿는 해가 없다: 가장 가까운 해(위치 오차 최소)의 간격을 적는다
            ep_best, q = 9.0, q_key
            rng = np.random.default_rng(1)
            for s in [q_key] + [rng.uniform(self.lim[:, 0], self.lim[:, 1]) for _ in range(20)]:
                q2, ep, _ = self.solve(s, target, Rt)
                if ep < ep_best:
                    ep_best, q = ep, q2
            out.update(status="모자람", q=q, clear=self.clearances(q))
        out.update(self.screen_metrics(q, eye, gaze, aim))
        # 눈–화면 거리를 줄여 간격을 지키며 닿는 가장 먼 거리를 찾는다(25 mm 간격으로 내려가다 처음 되는 곳에서 2 mm까지 이분)
        def ok(dd):
            return self.attempt(eye, dd, 24, rng_seed=2, q_key=q_key, gaze=aim, up=up)[2] is not None
        lo = None
        dd = dist
        while dd > 0.10:
            dd -= 0.025
            if ok(dd):
                lo = dd
                break
        if lo is None:
            out["short"] = dist - 0.10          # 눈에서 0.10 m까지도 안 됨(아래 값은 하한)
            out["short_floor"] = True
        else:
            hi = lo + 0.025
            while hi - lo > 0.002:
                mid = (lo + hi) / 2
                if ok(mid):
                    lo = mid
                else:
                    hi = mid
            out["short"] = dist - lo
        return out


def fmt(res):
    c = res["clear"]
    gaps = " ".join(f"{k} {c[k]*1000:.1f}" for k in NAMES)
    s = res["status"]
    mm = res["short"] * 1000
    ge = "이상 " if res.get("short_floor") else ""
    if s == "닿음":
        detail = f"닿음(눈–화면 {res['dist']:.2f} m, 간격 지키는 최대 거리 {res['dist']:.2f} m 이상)"
    elif s == "간격 위반":
        v = ", ".join(f"{k} {c[k]*1000:.1f} mm(기준 {LIMITS[k]*1000:.0f})" for k in res["viol"])
        detail = f"간격 위반 {v} · 눈–화면 거리를 {ge}{mm:.0f} mm 줄여야 지킴(간격 지키는 최대 눈–화면 거리 {res['dist'] - res['short']:.3f} m)"
    else:
        detail = f"모자람 {ge}{mm:.0f} mm(눈–화면 거리를 이만큼 줄여야 닿음, 최대 거리 {res['dist'] - res['short']:.3f} m)"
    angles = f"{res['basis']}기준{'(참고점)' if res['reference'] else ''} 시선 {res['gaze_deg']:+.1f}° 화면기울기 {res['screen_tilt_deg']:+.1f}° 수직오차 {res['perp_err_deg']:.2f}°"
    return f"{res['key']:<13} 목표 y {res['target'][1]:+.3f} z {res['target'][2]:.3f} | {angles} | {detail} | 간격(mm) {gaps}"


def check_pose(r, key):
    """확정 자세(keyframe 관절각) 그대로의 점검: 눈–화면 거리(m), 시선 벗어난 거리(mm), 화면 기울기·수직 오차(°), 간격(m)."""
    eye = r.set_person(key)
    gaze, aim = r.gaze_dir(), r.aim_dir()
    q = r.m.key_qpos[r.key[key]][:6].copy()
    out = r.screen_metrics(q, eye, gaze, aim)
    out.update(key=key, q=q, clear=r.clearances(q), eye=eye)
    return out


def main(argv):
    args = [a for a in argv if not a.startswith("--")]
    model = args[0] if args else str(ROOT / "models/monitor_arm_v4.xml")
    r = Reach(model)
    if "--ik" in argv:
        for k in KEYS:
            print(fmt(r.check(k)))
        return None
    results = []
    for k in KEYS:
        o = check_pose(r, k)
        dist, up = TARGET[k]
        gaps = " ".join(f"{n} {o['clear'][n] * 1000:.1f}" for n in NAMES)
        print(f"{k:<13} 눈–화면 {o['actual_dist_m'] * 1000:.0f} mm(목표 {np.hypot(dist, up) * 1000:.0f}) · {o['basis']}기준 시선 {o['gaze_deg']:+.1f}° 화면기울기 {o['screen_tilt_deg']:+.1f}° 수직오차 {o['perp_err_deg']:.2f}° "
              f"기준선 벗어남 {o['gaze_offset_mm']:+.1f} mm(목표 {up * 1000:+.0f}) | 간격(mm) {gaps}")
        results.append(o)
    bad = {o["key"]: sorted(r.violation(o["clear"])) for o in results if r.violation(o["clear"])}
    print("간격 위반:", bad or "없음")
    return results


if __name__ == "__main__":
    main(sys.argv[1:])
