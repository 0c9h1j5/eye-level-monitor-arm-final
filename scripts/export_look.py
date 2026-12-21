"""외형 전용 모델(blender/build_scene_look.py)용 몸체 좌표계와 도달 거리 수치를 내보낸다. 작성 최현준.

models/monitor_arm_v3.xml과 scenes/desk.xml은 읽기만 한다(바꾸지 않는다). 5개 자세의 관절각은
blender/scene_v3_poses.json의 q_rad를 그대로 쓰고, 몸체 위치·회전을 MuJoCo로 다시 계산해 blender/look_frames.json에 쓴다.
같이 우리 모델의 도달 거리를 재서 공개된 값(747 mm)과 비교할 숫자를 출력한다.

사용: uv run python scripts/export_look.py
"""
import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
BODIES = ("arm_base", "j1_link", "j2_link", "j3_link", "j4_wrist", "j5_wrist", "monitor_mount", "monitor")


def main():
    m = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
    d = mujoco.MjData(m)
    poses = json.loads((ROOT / "blender/scene_v3_poses.json").read_text(encoding="utf8"))["poses"]
    jid = [m.joint(n).id for n in ("j1_base_yaw", "j2_shoulder_pitch", "j3_elbow_pitch", "j4_wrist_yaw", "j5_wrist_pitch", "j6_pivot_roll")]
    out = {"poses": {}}
    for p in poses:
        for j, q in zip(jid, p["q_rad"]):
            d.qpos[m.jnt_qposadr[j]] = q
        mujoco.mj_forward(m, d)
        out["poses"][p["name"]] = {
            b: {"pos": d.body(b).xpos.tolist(), "xmat": d.body(b).xmat.reshape(3, 3).tolist()} for b in BODIES
        }
    # 도달 거리: J1 축(베이스 세로축)에서 화면 가운데·J6 중심까지 수평 거리의 최대, 관절 범위 안에서 무작위 표본 20만 개
    rng = np.random.default_rng(0)
    lo = m.jnt_range[jid, 0]
    hi = m.jnt_range[jid, 1]
    base = d.body("arm_base").xpos.copy()
    sid = m.site("monitor_screen_center").id
    best = {"screen_horizontal": 0.0, "screen_3d": 0.0, "j6_3d_from_j2": 0.0}
    for _ in range(200000):
        q = rng.uniform(lo, hi)
        for j, v in zip(jid, q):
            d.qpos[m.jnt_qposadr[j]] = v
        mujoco.mj_kinematics(m, d)
        s = d.site_xpos[sid] - base
        best["screen_horizontal"] = max(best["screen_horizontal"], float(np.hypot(s[0], s[1])))
        best["screen_3d"] = max(best["screen_3d"], float(np.linalg.norm(s)))
        sh = d.body("j2_link").xpos
        best["j6_3d_from_j2"] = max(best["j6_3d_from_j2"], float(np.linalg.norm(d.body("monitor_mount").xpos - sh)))
    d.qpos[:] = 0
    mujoco.mj_kinematics(m, d)
    link = {
        "j1_to_j2_z_m": float(d.body("j2_link").xpos[2] - d.body("j1_link").xpos[2]),
        "upper_link_m": float(np.linalg.norm(d.body("j3_link").xpos - d.body("j2_link").xpos)),
        "forearm_m": float(np.linalg.norm(d.body("j4_wrist").xpos - d.body("j3_link").xpos)),
        "j5_to_j6_m": float(np.linalg.norm(d.body("monitor_mount").xpos - d.body("j5_wrist").xpos)),
        "shoulder_height_above_desk_m": float(d.body("j2_link").xpos[2] - base[2]),
    }
    out["reach"] = {"max_over_joint_ranges_m": best, "links_m": link, "published_reach_m": 0.747}
    (ROOT / "blender/look_frames.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf8")
    print(json.dumps(out["reach"], ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
