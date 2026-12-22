"""받침 앞 카메라와 화면 위 카메라가 무엇을 보는지 광선으로 확인한다(D06-4 ② 센서, D08 H-02).

최종 확인 장면 scenes/desk_final.xml에서 팔 자세(쉬기·앉기·기대기·서기)와 사람 자세(앉기·기대기·서기)를 바꿔 가며
카메라 위치에서 눈·목·어깨·들어 올린 손, 쉬는 자세 화면 밑 물건까지 광선을 쏴 가림을 보고,
렌즈 축에 대한 각도로 시야 안팎을 판정한다. 렌즈 자리·기울기·시야는 config/arm.toml [base_camera]에서 읽는다.
시야(가로 120°·세로 90°)는 형번이 정해지기 전의 가정이다.
장면 MJCF가 받침을 높이기 전(J2 174 mm)이면 설정 scene_arm_raise_mm만큼 기둥 위 팔 전체를 올려 계산한다
(받침 쐐기 메시는 그대로라 렌즈 바로 앞의 받침 가림은 근사다).

실행: uv run python scripts/check_base_lens.py
"""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from eye_level_arm.config import load_config  # noqa: E402

SCENE = ROOT / "scenes/desk_final.xml"
CAM = load_config()["base_camera"]
DESK_TOP_Z = 0.72                    # scenes/desk.xml 책상 윗면(m)
CHEST_LOCAL = np.array([0.0, 0.09, 0.10])   # 가슴: 몸통 상자 앞면(+y 0.09 m), 몸통 중심에서 위 0.10 m
HANDS = {"손(가슴 높이)": np.array([0.0, 0.20, -0.10]),   # 내민 손 가정: 오른쪽 어깨에서 몸 앞(+y) 0.20 m, 아래 0.10 m
         "손(어깨 위)": np.array([0.0, 0.20, 0.10])}     # 같은 자리에서 어깨보다 0.10 m 위
SLACK_M = 0.03                       # 목표 점 바로 앞 3 cm 안의 맞음은 목표 자체로 본다
PERSON_BODIES = {"person_user", "person_user_head"}


def _name(m, obj, i):
    return mujoco.mj_id2name(m, obj, i) or ""


def look(m, d, origin, axis_up_deg, target, own=()):
    """origin → target 광선. (가림 여부, 가린 몸체, 렌즈 축에서 좌우·위아래 각도)"""
    v = target - origin
    dist = np.linalg.norm(v)
    gid = np.zeros(1, dtype=np.int32)
    hit = mujoco.mj_ray(m, d, origin, v / dist, None, 1, -1, gid)
    body = _name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[gid[0]]) if gid[0] >= 0 else ""
    blocked = 0 <= hit < dist - SLACK_M and body not in own
    az = math.degrees(math.atan2(v[0], -v[1]))            # 사용자 쪽(−y)이 0°
    up = math.degrees(math.atan2(v[2], math.hypot(v[0], v[1])))
    return blocked, body, az, up - axis_up_deg


def in_view(az, el):
    return abs(az) <= CAM["hfov_deg"] / 2 and abs(el) <= CAM["vfov_deg"] / 2


def verdict(blocked, body, az, el):
    if not in_view(az, el):
        return "시야 밖"
    return f"가림({body})" if blocked else "보임"


def load_scene():
    """장면을 읽고, 필요하면 기둥(column) 몸체를 위로 올린다."""
    spec = mujoco.MjSpec.from_file(str(SCENE))
    raise_m = CAM.get("scene_arm_raise_mm", 0) / 1000
    if raise_m:
        col = spec.body("column")
        col.pos = [col.pos[0], col.pos[1], col.pos[2] + raise_m]
    m = spec.compile()
    return m, mujoco.MjData(m)


def set_pose(m, d, arm_key, person_key):
    mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, arm_key))
    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, person_key)
    d.mocap_pos[:] = m.key_mpos[j].reshape(-1, 3)
    d.mocap_quat[:] = m.key_mquat[j].reshape(-1, 4)
    mujoco.mj_forward(m, d)


def main():
    m, d = load_scene()
    mujoco.mj_forward(m, d)
    print(f"장면 {SCENE.name}, 기둥 위 팔 올림 {CAM.get('scene_arm_raise_mm', 0)} mm, 렌즈 책상 위 "
          f"{(CAM['height_mm'] - 5.5):.1f} mm, 위 {CAM['tilt_up_deg']}°")
    base = d.body("arm_base").xpos.copy()
    lens = base + np.array([0.0, -CAM["forward_mm"], CAM["height_mm"]]) / 1000

    print("[1] 화면 위 카메라: 렌즈 축 위아래 각도와 눈까지 각(°)")
    for arm, person in (("sit", "sit"), ("rest", "sit"), ("rest", "recline"), ("rest", "stand")):
        set_pose(m, d, arm, person)
        cam = d.cam("screen_cam")
        axis = -cam.xmat.reshape(3, 3)[:, 2]
        v = d.site("user_eye").xpos - cam.xpos
        ang = math.degrees(math.acos(np.dot(v, axis) / np.linalg.norm(v)))
        half = m.cam_fovy[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "screen_cam")] / 2
        print(f"  팔 {arm:7s} 사람 {person:7s} 축 {math.degrees(math.asin(axis[2])):+6.1f}  눈까지 {ang:6.1f}  "
              f"({'시야 안' if ang <= half else '시야 밖'}, 장면 세로 시야 반각 {half:.0f})")

    print("[2] 받침 앞 카메라: 쉬는 자세 팔에서 사람 부위(판정, 좌우°, 축 기준 위아래°)")
    for person in ("sit", "recline", "stand"):
        set_pose(m, d, "rest", person)
        parts = {
            "눈": d.site("user_eye").xpos,
            "목": d.geom("user_neck").xpos,
            "오른 어깨": d.site("user_shoulder_r").xpos,
            "가슴": d.geom("user_torso").xpos + d.geom("user_torso").xmat.reshape(3, 3) @ CHEST_LOCAL,
        }
        for k, off in HANDS.items():
            parts[k] = d.site("user_shoulder_r").xpos + off
        row = []
        for k, p in parts.items():
            b, body, az, el = look(m, d, lens, CAM["tilt_up_deg"], p.copy(), PERSON_BODIES)
            row.append(f"{k} {verdict(b, body, az, el)} ({az:+.0f}, {el:+.0f})")
        print(f"  사람 {person:7s} " + " / ".join(row))

    print("[3] 받침 앞 카메라: 쉬는 자세 화면 밑 물건(높이 mm, 좌우 x m, 받침 앞 y m)")
    set_pose(m, d, "rest", "sit")
    for h in (0.06, 0.10, 0.12):
        for x in (0.0, 0.15, 0.30):
            cells = []
            for y in (0.10, 0.20, 0.30, 0.45):
                p = base + np.array([x, -0.077 - y, 0.0])
                p[2] = DESK_TOP_Z + h
                b, body, az, el = look(m, d, lens, CAM["tilt_up_deg"], p)
                cells.append(f"y {y:.2f}: {verdict(b, body, az, el)} ({az:+.0f}°)")
            print(f"  높이 {h * 1000:.0f}  x {x:.2f}  " + " | ".join(cells))


if __name__ == "__main__":
    main()
