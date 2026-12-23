"""D06-4 PR-B 시험(외형 4차로 다시 씀): 장면이 v4 팔을 쓰는지, keyframe이 overrides.json 확정 자세인지, 카메라 2대·센서(cam_base·cam_monitor·ToF·엔코더·토크 추정)가 맞는 값을 내는지."""
import json
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_basecam as cb  # noqa: E402

SCENE = str(ROOT / "scenes/desk.xml")
KEYS = ["sit", "lean", "recline", "stand", "head_forward"]


@pytest.fixture(scope="module")
def model():
    return mujoco.MjModel.from_xml_path(SCENE)


def test_scene_uses_v4_arm_and_no_gravcomp(model):
    m = model
    assert np.allclose(m.body("arm_base").pos, [0.0, 0.174, 0.72])          # J1: 책상 앞쪽 가장자리 쪽으로 옮긴 v4 위치(옛 v3 -0.45, 0.27)
    assert float(np.abs(m.body_gravcomp).sum()) == 0.0
    assert "monitor_cam_housing" not in {m.geom(i).name for i in range(m.ngeom)}
    assert "cam_webcam" not in {m.camera(i).name for i in range(m.ncam)}
    assert {m.camera(i).name for i in range(m.ncam) if m.camera(i).name.startswith("cam_")} == {"cam_base", "cam_monitor"}     # 카메라 2대(view_arm은 보기용): 받침 + 모니터 위(v3 기둥 카메라 cam_post는 없다)


def test_v4_link_lengths_and_joint_limits(model):
    m = model
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)                                                               # 0 자세(팔이 곧게 선 모양)
    assert d.body("j3_link").xpos[2] - d.body("j2_link").xpos[2] == pytest.approx(0.385, abs=1e-4)   # 위팔 385 mm(v3 450)
    assert d.body("j5_wrist").xpos[2] - d.body("j3_link").xpos[2] == pytest.approx(0.302, abs=1e-4)  # 아래팔 302 mm(v3 300)
    deg = np.degrees
    lim = {m.joint(i).name: tuple(round(float(deg(x))) if abs(deg(x) - round(deg(x))) < 0.01 else round(float(deg(x)), 1)
                                  for x in m.jnt_range[i]) for i in range(6)}
    assert lim == {"j1_base_yaw": (-170, 170), "j2_shoulder_pitch": (-100, 100), "j3_elbow_pitch": (-150, 150),
                   "j4_wrist_roll": (-175, 175), "j5_wrist_pitch": (-100, 14.5), "j6_screen_roll": (-175, 175)}


def test_no_clamp_mark_and_no_wall(model):
    """클램프 표식(v3 clamp_mark·clamp_site)은 없다: 받침(280 mm)이 클램프 판을 포함한다. 장면에 뒷벽은 없다(벽 없는 책상이 기본 전제)."""
    names = {model.geom(i).name for i in range(model.ngeom)}
    assert "clamp_mark" not in names
    assert not any("wall" in n for n in names)


def test_keyframes_are_exterior_v4_poses(model):
    poses = json.load(open(ROOT / "models/exterior_v4/overrides.json"))["pose_q_rad"]
    assert set(poses) >= set(KEYS)
    for k in KEYS:
        i = model.key(k).id
        assert np.allclose(model.key_qpos[i][:6], poses[k], atol=1e-4), k
    # 눈–화면 거리(m): 확정 값 sit 0.53 · lean 0.516 · recline 0.58 · stand 0.599 · head_forward 0.507
    d = mujoco.MjData(model)
    for k, e in (("sit", 0.530), ("lean", 0.516), ("recline", 0.580), ("stand", 0.599), ("head_forward", 0.507)):
        mujoco.mj_resetDataKeyframe(model, d, model.key(k).id)
        mujoco.mj_forward(model, d)
        dist = float(np.linalg.norm(d.site("monitor_screen_center").xpos - d.site("user_eye").xpos))
        assert dist == pytest.approx(e, abs=0.006), (k, dist)


def test_make_keyframes_check_passes():
    """scripts/make_keyframes.py --check: scenes/desk.xml의 keyframe이 overrides.json과 같은 값으로 만들어졌는지."""
    out = subprocess.run([sys.executable, str(ROOT / "scripts/make_keyframes.py"), "--check"], cwd=ROOT, capture_output=True, text=True)
    assert out.returncode == 0, out.stdout[-500:] + out.stderr[-500:]


def test_exterior_v4_reference_models_share_kinematics():
    """우리 모델(monitor_arm_v4.xml)과 외형 4차 원본 외형 전용 모델(monitor_arm_exterior_v4.xml)은 같은 관절각에서 화면 가운데가 같다."""
    mine = mujoco.MjModel.from_xml_path(str(ROOT / "models/monitor_arm_v4.xml"))
    ref = mujoco.MjModel.from_xml_path(str(ROOT / "models/monitor_arm_exterior_v4.xml"))
    poses = json.load(open(ROOT / "models/exterior_v4/overrides.json"))["pose_q_rad"]
    a, b = mujoco.MjData(mine), mujoco.MjData(ref)
    for k in KEYS:
        a.qpos[:6] = b.qpos[:6] = poses[k]
        mujoco.mj_forward(mine, a)
        mujoco.mj_forward(ref, b)
        assert np.allclose(a.site("monitor_screen_center").xpos, b.site("ext_screen_center").xpos, atol=1e-4), k


@pytest.mark.parametrize("key", KEYS)
def test_pose_holds_without_gravcomp(model, key):
    """gravcomp가 없어도 ctrl의 중력 피드포워드로 1 s 동안 화면이 2 mm 넘게 움직이지 않고 구동기가 한도에 닿지 않는다."""
    m, d = model, mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    mujoco.mj_forward(m, d)
    p0 = d.site("monitor_screen_center").xpos.copy()
    worst, force = 0.0, 0.0
    for _ in range(500):
        mujoco.mj_step(m, d)
        worst = max(worst, float(np.linalg.norm(d.site("monitor_screen_center").xpos - p0)))
        force = max(force, float(np.max(np.abs(d.actuator_force[:6]) / m.actuator_forcerange[:6, 1])))
    assert worst < 0.002, worst
    assert force < 0.99, force


@pytest.mark.parametrize("key", KEYS)
@pytest.mark.parametrize("kg", [5.0])
def test_static_torque_within_actuator_limit_all_keys(model, key, kg):
    """장면 모니터 5 kg에서 5개 keyframe 모두 정적 토크가 구동기 한도 안(head_forward 거울 해는 J2가 한도의 6배라 바꿨다). 7 kg는 사용자가 나사로 springref를 다시 맞춘 상태가 전제라 여기선 보지 않는다(check_torque.py)."""
    m, d = model, mujoco.MjData(model)
    mass0 = m.body_mass[m.body("monitor").id]
    try:
        m.body_mass[m.body("monitor").id] = kg
        mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
        mujoco.mj_forward(m, d)
        ratio = np.abs((d.qfrc_bias - d.qfrc_passive)[:6]) / m.actuator_forcerange[:6, 1]
    finally:
        m.body_mass[m.body("monitor").id] = mass0
    assert np.all(ratio < 1.0), (key, kg, np.round(ratio, 2))


def test_head_forward_keeps_clearances_and_distance():
    """head_forward 확정 자세는 R-08(물건)·R-10(사람)·겹침을 지키고 눈–화면 507 mm다."""
    import check_reach as cr
    R = cr.Reach(str(ROOT / "models/monitor_arm_v4.xml"))
    q = np.array(json.load(open(ROOT / "models/exterior_v4/overrides.json"))["pose_q_rad"]["head_forward"])
    eye = R.set_person("head_forward")
    c = R.clearances(q)
    assert c["R-08"] >= cr.LIMITS["R-08"] and c["R-10"] >= cr.LIMITS["R-10"] and c["겹침"] >= 0
    d = R.d
    d.qpos[:6] = q
    mujoco.mj_forward(R.m, d)
    assert np.linalg.norm(d.site_xpos[R.site] - eye) == pytest.approx(0.507, abs=0.006)


def test_sensors_exist_with_noise(model):
    m = model
    for n in [f"enc_j{i}" for i in range(1, 7)] + [f"trq_j{i}" for i in range(1, 7)] + ["tof_item"]:
        assert m.sensor(n).id >= 0
        assert m.sensor_noise[m.sensor(n).id] > 0, n
    # 토크 추정 잡음 = 구동기 한도의 5%(임시)
    for i in range(6):
        assert m.sensor_noise[m.sensor(f"trq_j{i + 1}").id] == pytest.approx(0.05 * m.actuator_forcerange[i, 1], rel=0.02)


def test_tof_sensors_are_not_on_monitor_body(model):
    m = model
    for s in ("tof_item_site",):
        assert m.body(m.site_bodyid[m.site(s).id]).name == "monitor_mount"
    assert m.body("monitor").id >= 0
    assert not any(m.site_bodyid[i] == m.body("monitor").id and "tof" in m.site(i).name for i in range(m.nsite))
    assert m.body(m.cam_bodyid[m.camera("cam_base").id]).name == "arm_base"


def test_no_back_tof_after_r09_deleted(model):
    """뒤 ToF(tof_wall)는 R-09 삭제와 함께 뺐다. ToF는 물건용 1개만 남는다."""
    m = model
    assert [m.sensor(i).name for i in range(m.nsensor) if "tof" in m.sensor(i).name] == ["tof_item"]
    assert not any("tof_wall" in m.site(i).name for i in range(m.nsite))


def test_tof_item_sees_desk_in_sit(model):
    m, d = model, mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(m, d, m.key("sit").id)
    mujoco.mj_forward(m, d)
    site = d.site("tof_item_site")
    z = site.xmat.reshape(3, 3)[:, 2]
    assert z[1] < 0 and z[2] < 0                       # 앞(-y)·아래(-z)
    gid = np.zeros(1, dtype=np.int32)
    dist = mujoco.mj_ray(m, d, site.xpos.copy(), z.copy(), None, 1, m.body("monitor_mount").id, gid)
    assert d.sensor("tof_item").data[0] == pytest.approx(dist, abs=1e-6)
    assert 0.1 < dist < 0.8                            # 책상 면·물건에 닿는다


def test_basecam_sees_eyes_except_stand_at_v4(capsys):
    """받침 카메라(위 15°, 가로 110°)는 sit·lean·recline·head_forward에서 눈이 보인다. stand의 눈은 -1.1°로 시야 밖이다(미충족, 외형 4차 원본 safety.md와 같은 결과).
    기대기 어깨 두 점은 키보드에 가린다. 기대기 허벅지가 상판을 뚫던 장면에서는 광선이 허벅지에 먼저 닿아 "보임"으로 셌다(장면 고침 뒤 다시 잰 값)."""
    rc = cb.main([SCENE])
    out = capsys.readouterr().out
    assert rc == 1                                       # 어긋남 있음
    assert "stand         눈L 보임 여유 -1.1°" in out
    assert out.count("눈L 보임 여유 +") == 4 and "가려짐 2점" in out
    assert "어깨L 가려짐(item_keyboard_geom)" in out


def test_check_scene_still_passes():
    out = subprocess.run([sys.executable, str(ROOT / "scripts/check_scene.py")], cwd=ROOT, capture_output=True, text=True)
    assert out.returncode == 0, out.stderr[-500:]
    assert out.stdout.splitlines()[0] == "4 3.15 1 2 5.0"   # 확인 값: check_scene.py 첫 줄(카메라 2대: cam_base·cam_monitor)
