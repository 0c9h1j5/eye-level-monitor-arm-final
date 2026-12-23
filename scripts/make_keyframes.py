"""scenes/desk.xml의 keyframe 5개를 외형 4차 자세로 다시 만든다(손으로 고치지 않는다).

사용: uv run python scripts/make_keyframes.py [--check]
- 팔 관절각 qpos = models/exterior_v4/overrides.json의 pose_q_rad(sit·lean·recline·stand·head_forward, 외형 4차 확정 자세).
- 물건 freejoint 4개(순서 mug·laptop·speaker·keyboard)는 장면 값 그대로.
- ctrl = 관절각 + 중력 피드포워드(토크/kp). 구동기가 position이고 gravcomp가 없어, 장면 모니터(5.0 kg)와 모델 J2·J3 스프링을 넣은 정적 토크를 ctrl에 미리 더해 정지 처짐을 0으로 만든다.
- 사람(mocap): 눈 위치는 외형 4차 값(앉기 y -0.45 z 1.20, 숙이기 -0.31 1.13, 기대기 -0.81 0.90, 서기 -0.45 1.56, 거북목 -0.39 1.19).
  앉기·숙이기·서기·거북목은 8~9일차 장면의 값 그대로(눈 위치가 4차와 같다). 기대기만 새로 계산: 눈 -0.81·0.90, 시선 위 32°(외형 4차), 몸통 58°(골반이 의자 앉는 면 위에 놓이는 각).
  기대기 허벅지는 수평에서 25° 들어 무릎(허벅지 끝 윗면)이 책상 상판 아랫면(z 0.69)에 닿는 자세다. 이전 58°는 무릎이 상판을 뚫었다.
  기대기 등받이는 RECLINE_BACK_SLIDE_M만큼 몸통을 따라 내려 윗변이 목에 닿지 않게 한다. 기대기 의자는 앉는 면을 RECLINE_CHAIR_DROP_M만큼 낮춘다(엉덩이가 앞으로 미끄러져 낮게 기댄 자세. 골반·몸통이 앉는 면을 뚫지 않게).
  의자는 몸체 하나라 받침까지 함께 내려가 바닥 아래로 들어간다(보기용 근사, 사람·팔 거리 계산에는 의자를 쓰지 않는다).
--check: 파일을 쓰지 않고 지금 desk.xml의 keyframe이 이 스크립트 결과와 같은지만 본다(0 = 같음).
"""
import json
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
SCENE = ROOT / "scenes/desk.xml"
OVERRIDES = ROOT / "models/exterior_v4/overrides.json"
KEYS = ["sit", "lean", "recline", "stand", "head_forward"]
KP = np.array([400, 400, 400, 200, 200, 200], float)
ITEMS = "0.2 0.1 0.78 1 0 0 0 -0.45 0.03 0.73 1 0 0 0 0.55 0.2 0.795 1 0 0 0 0 -0.15 0.735 1 0 0 0"
EYE_IN_HEAD = np.array([0.0, 0.085, 0.20])      # user_eye 위치(머리 몸체 좌표)
NECK_IN_PELVIS = np.array([0.0, -0.035, 0.48])  # 머리 몸체(목 아래) 위치(골반 좌표)
BACK_IN_PELVIS = np.array([0.0, -0.09, -0.035])  # 의자 등받이 몸체 위치(골반 좌표)
RECLINE_EYE, RECLINE_GAZE_DEG, RECLINE_TRUNK_DEG = np.array([0.0, -0.81, 0.90]), 32.0, 58.0
RECLINE_THIGH_DEG = 25.0        # 무릎이 상판 아랫면에 닿는 허벅지 각(정전 복귀 사람 거리 계산과 같은 값)
RECLINE_CHAIR_DROP_M = 0.10     # 기대기 의자 앉는 면 높이를 낮추는 양(골반·몸통·허벅지가 앉는 면을 뚫지 않는 최소값보다 조금 크게)
RECLINE_BACK_SLIDE_M = 0.03     # 기대기 등받이를 몸통 방향으로 내리는 양(기운 등받이 윗변이 목을 뚫지 않게)

# 8~9일차 장면의 사람·의자 값(mpos 6개 × 3, mquat 6개 × 4). 순서 chair, chair_back, person_user, person_user_head, person_user_thigh, person_user_shin
OLD = {
    "sit": ("0 0 0 0 -0.59 0.485 0 -0.5 0.52 0 -0.535 1 0 -0.5 0.52 0 -0.1 0.52", "1 0 0 0 1 0 0 0 1 0 0 0 1 0 0 0 1 0 0 0 1 0 0 0"),
    "lean": ("0 0 0 0 -0.59 0.485 0 -0.50423 0.48636 0 -0.42844 0.9478 0 -0.5 0.52 0 -0.1 0.52",
             "1 0 0 0 1 0 0 0 0.99144 -0.13053 0 0 0.99619 -0.08716 0 0 1 0 0 0 1 0 0 0"),
    "stand": ("0 -0.6 0 0 -1.19 0.485 0 -0.5 0.88 0 -0.535 1.36 0 -0.5 0.88 0 -0.5 0.52",
              "1 0 0 0 1 0 0 0 1 0 0 0 1 0 0 0 0.70711 -0.70711 0 0 1 0 0 0"),
    "head_forward": ("0 0 0 0 -0.59 0.485 0 -0.5 0.52 0 -0.52387 1.01881 0 -0.5 0.52 0 -0.1 0.52",
                     "1 0 0 0 1 0 0 0 1 0 0 0 0.99144 -0.13053 0 0 1 0 0 0 1 0 0 0"),
}


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def qx(a):
    return [np.cos(a / 2), np.sin(a / 2), 0.0, 0.0]


def recline_person():
    """기대기 사람: 머리는 시선 위 32°로 눈이 (0, -0.81, 0.90), 몸통은 58°, 골반은 의자 앉는 면 위(z 0.46). 의자는 앉기와 같은 자리, 등받이는 몸통과 함께 기운다."""
    g, t = np.radians(RECLINE_GAZE_DEG), np.radians(RECLINE_TRUNK_DEG)
    head = RECLINE_EYE - rx(g) @ EYE_IN_HEAD
    pelvis = head - rx(t) @ NECK_IN_PELVIS
    back = pelvis + rx(t) @ (BACK_IN_PELVIS - np.array([0.0, 0.0, RECLINE_BACK_SLIDE_M]))
    f = lambda v: " ".join(f"{x:.5g}" for x in v)
    shin = pelvis + np.array([0, 0.4, 0])
    mpos = [[0, 0, -RECLINE_CHAIR_DROP_M], back, pelvis, head, pelvis, shin]
    mquat = [[1, 0, 0, 0], qx(t), qx(t), qx(g), qx(np.radians(RECLINE_THIGH_DEG)), [1, 0, 0, 0]]
    return " ".join(f(v) for v in mpos), " ".join(f(v) for v in mquat)


def person(key):
    return recline_person() if key == "recline" else OLD[key]


def build():
    text = SCENE.read_text(encoding="utf8")
    base = re.sub(r"<keyframe>.*?</keyframe>|<keyframe/>", "<keyframe/>", text, flags=re.S)
    tmp = SCENE.with_name("_desk_tmp.xml")
    tmp.write_text(base, encoding="utf8")
    try:
        m = mujoco.MjModel.from_xml_path(str(tmp))
    finally:
        tmp.unlink()
    d = mujoco.MjData(m)
    q = {k: np.array(v) for k, v in json.loads(OVERRIDES.read_text(encoding="utf8"))["pose_q_rad"].items()}
    out = ["<keyframe>"]
    for k in KEYS:
        d.qpos[:] = 0
        d.qpos[:6] = q[k]
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        tau = (d.qfrc_bias[:6] - d.qfrc_passive[:6])
        ctrl = q[k] + tau / KP
        mpos, mquat = person(k)
        f = lambda v: " ".join(f"{x:.4f}" for x in v)
        out.append(f'    <key name="{k}" qpos="{f(q[k])} {ITEMS}" ctrl="{f(ctrl)}"\n         mpos="{mpos}"\n         mquat="{mquat}"/>')
    out.append("  </keyframe>")
    comment = ("<!-- keyframe 5개: 0 sit 1 lean 2 recline 3 stand 4 head_forward. scripts/make_keyframes.py가 만든다(손으로 고치지 않는다).\n"
               "       qpos = 모니터암 관절 6개(models/exterior_v4/overrides.json의 외형 4차 자세) + 물건 freejoint 4개(위치 3 + 쿼터니언 4, 순서 mug·laptop·speaker·keyboard)\n"
               "       ctrl = 관절각 + 중력 피드포워드(토크/kp, 장면 모니터 5 kg·모델 J2·J3 스프링). mpos·mquat 순서 = chair, chair_back, person_user, person_user_head, person_user_thigh, person_user_shin -->\n  ")
    new = re.sub(r"<!-- keyframe 5개[^>]*?-->\s*<keyframe/>|<keyframe/>", lambda _: comment + "\n  ".join(out), base, count=1, flags=re.S)
    return text, new


def main(argv):
    old, new = build()
    if "--check" in argv:
        return 0 if old == new else 1
    SCENE.write_text(new, encoding="utf8")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
