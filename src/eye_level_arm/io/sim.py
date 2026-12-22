"""시뮬레이터 연결 자리.

실물로 가면 이 폴더만 로봇 드라이버로 바꾼다(강의 10일차 표준 구조). MuJoCo를 직접 쓰는 코드는 이 층에 둔다.
지금은 정지 토크 모델(StopTorqueModel)만 있다. 통합 실행의 장면 연결은 run.py가 쓴다.
"""
from __future__ import annotations

import json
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
