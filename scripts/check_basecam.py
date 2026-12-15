"""베이스 카메라(cam_base, 외형 4차: 받침 앞 사선 면 안, 위 15°·수평 110°)와 ToF 센서 확인(D06-4 PR-B). 작성 최현준.

장면 keyframe 5개마다
 1. cam_base에서 눈 2점(user_eyeball_l·r)과 어깨 2점(user_shoulder_l·r)까지 mj_ray를 쏴, 처음 닿는 것이 사람 몸이면 "보임",
    팔·모니터·물건 등이면 "가려짐"으로 센다(사람 자기 몸에 가려지는 것은 보임으로 본다: 옆에서 봐도 반대쪽 어깨는 앞에서 보이는 위치다).
 2. 네 점이 카메라 시야(fovy, 화면 비율 기본 640×480) 안에 드는 여유 각도를 잰다.
 3. 물건 ToF(tof_item)의 값을 읽는다. 뒤 ToF(tof_wall)는 벽 없는 책상이 기본 전제라 맞는 것이 없어 -1이 나오고 비교하지 않는다.
사용: uv run python scripts/check_basecam.py [scenes/desk.xml] [가로 픽셀 세로 픽셀]
종료 코드 0 = 5개 자세 모두 가려짐 없음·시야 안, 1 = 하나라도 어긋남.
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
KEYS = ["sit", "lean", "recline", "stand", "head_forward"]


def person_geoms(m):
    return {g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith("person_user")}


def targets(d):
    """보이는지 볼 네 점(월드 좌표)."""
    return {"눈L": d.geom("user_eyeball_l").xpos.copy(), "눈R": d.geom("user_eyeball_r").xpos.copy(),
            "어깨L": d.site("user_shoulder_l").xpos.copy(), "어깨R": d.site("user_shoulder_r").xpos.copy()}


def visible(m, d, cam_pos, point, person):
    """cam_pos에서 point로 쏜 광선이 처음 닿는 geom이 사람이면 (True, None), 아니면 (False, geom 이름)."""
    v = point - cam_pos
    gid = np.zeros(1, dtype=np.int32)
    mujoco.mj_ray(m, d, cam_pos, v / np.linalg.norm(v), None, 1, m.body("arm_base").id, gid)   # 렌즈는 받침 앞면 안에 있어 받침 자신은 뺀다
    if gid[0] in person:
        return True, None
    return False, (m.geom(gid[0]).name if gid[0] >= 0 else "없음")


def fov_margin(m, d, cam_id, point, w, h):
    """시야 가장자리까지 남은 각도(°). 음수면 밖, 카메라 뒤면 -90."""
    half_v = np.radians(m.cam_fovy[cam_id]) / 2
    half_h = np.arctan(np.tan(half_v) * w / h)
    R = d.cam_xmat[cam_id].reshape(3, 3)
    v = R.T @ (point - d.cam_xpos[cam_id])
    depth = -v[2]
    if depth <= 0:
        return -90.0
    ah, av = np.arctan2(v[0], depth), np.arctan2(v[1], depth)
    return float(np.degrees(min(half_h - abs(ah), half_v - abs(av))))


def tof_readings(m, d):
    """(뒤 ToF 값, 물건 ToF 값). 값이 -1이면 맞은 것이 없음. 벽이 없어 뒤 ToF는 늘 -1이다."""
    return float(d.sensor("tof_wall").data[0]), float(d.sensor("tof_item").data[0])


def main(argv):
    args = [a for a in argv if not a.startswith("--")]
    path = args[0] if args else str(ROOT / "scenes/desk.xml")
    w, h = (int(args[1]), int(args[2])) if len(args) > 2 else (640, 480)
    m = mujoco.MjModel.from_xml_path(path)
    d = mujoco.MjData(m)
    cam = m.camera("cam_base").id
    person = person_geoms(m)
    print(f"cam_base fovy {m.cam_fovy[cam]:.0f}° · 화면 {w}×{h}")
    worst, blocked = 99.0, 0
    for i, k in enumerate(KEYS):
        mujoco.mj_resetDataKeyframe(m, d, i)
        mujoco.mj_forward(m, d)
        cpos = d.cam_xpos[cam].copy()
        parts = []
        for name, p in targets(d).items():
            ok, by = visible(m, d, cpos, p, person)
            mg = fov_margin(m, d, cam, p, w, h)
            worst = min(worst, mg)
            blocked += (not ok)
            parts.append(f"{name} {'보임' if ok else '가려짐(' + by + ')'} 여유 {mg:+.1f}°")
        print(f"{k:<13} " + " | ".join(parts))
        back, item = tof_readings(m, d)
        print(f"{'':<13} ToF 뒤 {'맞은 것 없음' if back < 0 else f'{back * 1000:.0f} mm'} · 물건 {'맞은 것 없음' if item < 0 else f'{item * 1000:.0f} mm'}")
    ok = blocked == 0 and worst > 0
    print(f"가려짐 {blocked}점 · 시야 최소 여유 {worst:+.1f}° → " + ("5개 자세 모두 눈·어깨가 보임" if ok else "어긋남 있음"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
