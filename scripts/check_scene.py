"""D07 장면 확인 코드. 작성 최현준.

사용: uv run python scripts/check_scene.py [scenes/desk.xml]
첫 줄 기대 출력: 4 3.15 1 2 5.0   (물건 수, 질량 합 kg, 사람 대역 수, 카메라 수(cam_base·cam_monitor), 모니터 질량 kg)
"""
import sys

import mujoco
import numpy as np

from check_reach import PERSON_BODIES   # R-10 사람 몸 범위(머리·목·몸통·팔·손·골반, 다리 제외). check_reach.py와 같은 값

path = sys.argv[1] if len(sys.argv) > 1 else "scenes/desk.xml"
m = mujoco.MjModel.from_xml_path(path)                      # 1 장면 읽기(문법 오류면 여기서 멈춤)

ITEMS = {"item_mug": 0.35, "item_laptop": 1.40, "item_speaker": 0.80, "item_keyboard": 0.60}
PEOPLE = {"person_user"}
CAMS = {"cam_base", "cam_monitor"}   # 외형 4차: 받침 카메라 + 모니터 위 카메라 2대(D07, D06-4)
SITES = {"user_eye", "user_shoulder_l", "user_shoulder_r", "monitor_screen_center"}
KEYS = ["sit", "lean", "recline", "stand", "head_forward"]

bodies = {m.body(i).name for i in range(m.nbody)}
cams = {m.camera(i).name for i in range(m.ncam)}
sites = {m.site(i).name for i in range(m.nsite)}

# 2 개수·질량 합·사람·카메라·모니터를 한 줄로
print(len(ITEMS.keys() & bodies),
      round(sum(m.body(n).mass[0] for n in ITEMS if n in bodies), 2),
      len(PEOPLE & bodies), len(CAMS & cams),
      round(m.body("monitor").mass[0], 1) if "monitor" in bodies else None)

# 3 이름·질량·자유 관절·표시점·keyframe·시간 간격
for name, kg in ITEMS.items():
    assert name in bodies, f"{name} 없음"
    assert abs(m.body(name).mass[0] - kg) < 1e-6, f"{name} 질량 {m.body(name).mass[0]} ≠ {kg}"
    assert m.body(name).jntnum[0] == 1 and m.jnt_type[m.body(name).jntadr[0]] == mujoco.mjtJoint.mjJNT_FREE, f"{name}에 freejoint 없음"
for name in ["person_user", "person_user_head", "monitor"]:
    assert name in bodies, f"{name} 없음"
assert abs(m.body("monitor").mass[0] - 5.0) < 1e-6, f"monitor 질량 {m.body('monitor').mass[0]} ≠ 5.0"
assert CAMS <= cams, f"카메라 없음: {CAMS - cams}"
corners = [s for s in sites if s.startswith("monitor_corner_")]
assert SITES <= sites and len(corners) == 4, f"표시점 없음: {SITES - sites}, 모서리 {len(corners)}개"
keys = [m.key(i).name for i in range(m.nkey)]
assert keys[:5] == KEYS, f"keyframe 이름·순서 {keys} ≠ {KEYS}"
assert abs(m.opt.timestep - 0.002) < 1e-9, f"timestep {m.opt.timestep} ≠ 0.002"

# 4 앉기(sit)로 1초(500걸음) 진행: 물건이 튀지 않고 모니터가 처지지 않는지(매 걸음 확인)
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)
start = {n: d.body(n).xpos.copy() for n in ITEMS}
screen0 = d.site("monitor_screen_center").xpos.copy()
worst_item, worst_screen = 0.0, 0.0
for _ in range(500):
    mujoco.mj_step(m, d)
    worst_item = max(worst_item, max(float(np.linalg.norm(d.body(n).xpos - start[n])) for n in ITEMS))
    worst_screen = max(worst_screen, float(np.linalg.norm(d.site("monitor_screen_center").xpos - screen0)))
assert worst_item < 0.001, f"물건이 최대 {worst_item*1000:.2f} mm 움직임"
assert worst_screen < 0.002, f"화면 가운데가 최대 {worst_screen*1000:.2f} mm 움직임"
print(f"안정: 1초 동안 물건 최대 이동 {worst_item*1000:.2f} mm, 화면 가운데 최대 이동 {worst_screen*1000:.2f} mm")

# 5 keyframe 5개가 모두 열리는지, 자세별 눈·어깨 위치
for i, k in enumerate(KEYS):
    mujoco.mj_resetDataKeyframe(m, d, i)
    mujoco.mj_forward(m, d)
    eye = d.site("user_eye").xpos
    sh = (d.site("user_shoulder_l").xpos + d.site("user_shoulder_r").xpos) / 2
    print(f"{k}: 눈 y {eye[1]:+.2f} z {eye[2]:.2f}, 어깨 y {sh[1]:+.2f} z {sh[2]:.2f}")
    assert d.ncon == 0, f"{k}: 처음부터 접촉 {d.ncon}개 " + str([(m.geom(c.geom1).name, m.geom(c.geom2).name) for c in d.contact])
print("처음 접촉: 5개 자세 모두 0개(모니터암·모니터가 책상·물건·사람과 겹쳐 시작하지 않음)")

# 6 앉기 자세의 간격(m): 모니터 아래 끝–머그, 모니터암·모니터–사람
mujoco.mj_resetDataKeyframe(m, d, 0)
mujoco.mj_forward(m, d)


def min_dist(body_a_names, body_b_names):
    """두 몸체 묶음의 geom 사이 최단 거리(m)."""
    ga = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in body_a_names]
    gb = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in body_b_names]
    best = float("inf")
    for a in ga:
        for b in gb:
            best = min(best, mujoco.mj_geomDistance(m, d, a, b, 1.0, None))
    return best


ROBOT_ROOT = "arm_base"  # 모니터암(외형 4차)의 맨 위 몸체 이름. 모니터는 그 아래에 달린다
root = m.body(ROBOT_ROOT).id


def under_root(i):
    while i != 0:
        if i == root:
            return True
        i = m.body_parentid[i]
    return False


robot = {m.body(i).name for i in range(m.nbody) if under_root(i)}
assert "monitor" in robot, "monitor가 모니터암(arm_base) 아래에 달려 있지 않음"
print(f"간격: 모니터–머그 {min_dist({'monitor_mount'}, {'item_mug'})*1000:.0f} mm, "
      f"모니터암·모니터–사람 {min_dist(robot, set(PERSON_BODIES))*1000:.0f} mm")
