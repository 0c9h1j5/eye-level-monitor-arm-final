"""시뮬레이터 연결 자리.

실물로 가면 이 폴더만 로봇 드라이버로 바꾼다(강의 10일차 표준 구조). MuJoCo를 직접 쓰는 코드는 이 층에 둔다.
지금은 정지 토크 모델(StopTorqueModel)만 있다. 통합 실행의 장면 연결은 run.py가 쓴다.
"""
from __future__ import annotations

import json
import math
from functools import lru_cache
from threading import local
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

from eye_level_arm.config import load_config

ROOT = Path(__file__).resolve().parents[3]
CONFIG = load_config()


class StopTorqueModel:
    """최종 외형 질량·관성(models/final/inertia_exterior.json)과 관절표로 만든 역동역학 모델.

    ratio(q, v)는 관절각 q(rad)·속도 v(rad/s)에서 정지 감속(safety.stop_decel_s)으로 멈출 때
    J2·J3·J4 필요 토크 × drive.torque_margin ÷ drive.current_limit_nm을 돌려준다(D06-4 정지 감속).
    """

    def __init__(self):
        bodies = json.loads((ROOT / "models/final/inertia_exterior.json").read_text(encoding="utf-8"))["bodies"]
        joints = np.loadtxt(ROOT / "models/final/monitor_arm_joints.txt", skiprows=5, max_rows=6, usecols=range(1, 7))
        self._iref = np.array(json.loads((ROOT / "models/gh1/return_routes.json").read_text(encoding="utf-8"))["IREF_kgm2"])
        xml, prev = "<mujoco><worldbody><body>", np.zeros(3)
        for j, b in enumerate(bodies):
            if j:
                v = joints[j - 1, :3]
                xml += f'<body pos="{" ".join(map(str, (v - prev) / 1000))}"><joint axis="{b["joint"]}" armature="{self._iref[j - 1]}"/>'
                prev = v
            xml += ET.tostring(ET.Element("inertial", b["inertia"]), encoding="unicode")
        xml += "</body>" * 7 + "</worldbody></mujoco>"
        self._m = mujoco.MjModel.from_xml_string(xml)
        self._d = mujoco.MjData(self._m)
        drive = CONFIG["drive"]
        self._limit = np.asarray(drive["current_limit_nm"], float)
        self._margin = drive["torque_margin"]
        self._decel = CONFIG["safety"]["stop_decel_s"]

    def torque(self, q, v, a):
        d = self._d
        d.qpos[:] = q; d.qvel[:] = v; d.qacc[:] = a
        mujoco.mj_inverse(self._m, d)
        return d.qfrc_inverse.copy()   # 반사 관성은 armature로 들어 있다

    def ratio(self, q, v):
        q, v = np.asarray(q, float), np.asarray(v, float)
        tau = self.torque(q, v, -v / self._decel)
        return np.abs(tau[1:4]) * self._margin / self._limit


class ArmSim:
    """통합 실행용 최소 MuJoCo 장면: 책상 판, 최종 외형 팔(관절표·질량·관성, 위치 서보), 화면 판, 사용자 눈(모캡).

    메시 외형·사람 몸·물건은 넣지 않았다(장면 MJCF가 최종 높이로 바뀌면 그쪽으로 옮긴다). 중력은 켜고 각 링크에
    중력 보상(gravcomp)을 둬 서보는 동적 추종만 맡는다. 관절 토크·처짐을 실물처럼 재는 모델이 아니다.
    """

    def __init__(self, q0_rad, dt=None):
        bodies = json.loads((ROOT / "models/final/inertia_exterior.json").read_text(encoding="utf-8"))["bodies"]
        joints = np.loadtxt(ROOT / "models/final/monitor_arm_joints.txt", skiprows=5, max_rows=6, usecols=range(1, 7))
        iref = json.loads((ROOT / "models/gh1/return_routes.json").read_text(encoding="utf-8"))["IREF_kgm2"]
        dt = dt or CONFIG["cycle"]["step_ms"] / 1000
        xml = (f'<mujoco><option timestep="{dt}" integrator="implicitfast"/><worldbody>'
               '<geom name="desk" type="box" size="0.75 0.35 0.015" pos="0 -0.21598 -0.0095" rgba="0.8 0.7 0.55 1"/>'
               '<body name="eye" mocap="true" pos="0 -0.76 0.48"><site name="eye" size="0.012" rgba="0.1 0.1 0.1 1"/></body>'
               '<body name="base">')
        prev = np.zeros(3)
        for j, b in enumerate(bodies):
            if j:
                v = joints[j - 1, :3] / 1000
                xml += (f'<body name="link{j}" pos="{" ".join(map(str, v - prev))}" gravcomp="1">'
                        f'<joint name="j{j}" axis="{b["joint"]}" armature="{iref[j - 1]}" damping="0.5"/>')
                prev = v
            xml += ET.tostring(ET.Element("inertial", b["inertia"]), encoding="unicode")
        xml += ('<geom type="box" size="0.306 0.0095 0.182" pos="0 -0.043 0" rgba="0.95 0.95 0.95 1" contype="0" conaffinity="0"/>'
                '<site name="panel" pos="0 -0.0529 0" size="0.01"/>')
        xml += "</body>" * 7 + "</worldbody><actuator>"
        for k, kp in zip(range(1, 7), (300, 3000, 2000, 400, 100, 60)):
            xml += f'<position joint="j{k}" kp="{kp}" kv="{kp / 10}"/>'
        xml += "</actuator></mujoco>"
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.data.qpos[:] = q0_rad
        self.data.ctrl[:] = q0_rad
        mujoco.mj_forward(self.model, self.data)
        self._panel = self.model.site("panel").id

    def set_eye(self, eye_m):
        self.data.mocap_pos[0] = eye_m

    def step(self, q_cmd):
        self.data.ctrl[:] = q_cmd
        mujoco.mj_step(self.model, self.data)

    @property
    def q(self):
        return self.data.qpos.copy()

    @property
    def qd(self):
        return self.data.qvel.copy()

    def screen(self):
        """화면 가운데(m)와 사람 쪽 법선(단위벡터). 지금 관절각으로 위치를 다시 계산해 각도와 같은 시각의 값을 준다."""
        mujoco.mj_kinematics(self.model, self.data)
        c = self.data.site_xpos[self._panel].copy()
        n = -self.data.site_xmat[self._panel].reshape(3, 3)[:, 1]
        return c, n


# 한 스레드 안에서만 역동역학 버퍼를 재사용한다.

_local = local()
_LIMIT = np.array(CONFIG["drive"]["static_limit_nm"])
_MARGIN = CONFIG["drive"]["torque_margin"]


@lru_cache(maxsize=32768)
def _gravity(q):
    if not hasattr(_local, "model"):
        _local.model = StopTorqueModel()
    return np.abs(_local.model.torque(q, 0., 0.))


def static_ok(q, margin=_MARGIN):
    return len(q) == 6 and all(map(math.isfinite, q)) and bool(np.all(_gravity(tuple(q)) * margin <= _LIMIT))


@lru_cache(maxsize=8192)
def _bounded(a, b, depth=0):
    # 중력 토크는 질량별 위치에너지의 관절각 편미분이다. 각 회전행렬 및 그 도함수의
    # 연산자 노름 ≤ 1. 이동 질량 < 8 kg, 축부터 질량중심까지 사슬 길이 < 1 m.
    # 진행률에 대한 2차 미분의 상계는 80·(Σ|Δq|)², 선형 보간 오차는 그 1/8.
    peak = np.maximum(_gravity(a), _gravity(b))
    if not np.all(peak * _MARGIN <= _LIMIT):
        return False
    bound = 10 * sum(abs(x-y) for x, y in zip(a, b)) ** 2
    if np.all((peak + bound) * _MARGIN <= _LIMIT):
        return True
    if depth >= 22:
        return False
    mid = tuple((x+y)/2 for x, y in zip(a, b))
    return _bounded(a, mid, depth+1) and _bounded(mid, b, depth+1)


def static_segment_ok(a, b):
    return static_ok(a) and static_ok(b) and _bounded(tuple(a), tuple(b))
