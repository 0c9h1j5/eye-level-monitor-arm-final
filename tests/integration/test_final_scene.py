"""최종 외형 확인 장면(scenes/desk_final.xml)이 최종 높이이고, 관절표·설정과 같은지 본다(D06-3, D07)."""
from pathlib import Path

import mujoco
import numpy as np
import pytest

from eye_level_arm.config import load_config

ROOT = Path(__file__).resolve().parents[2]
CFG = load_config()
DESK_TOP_M, DESK_MODEL_MM = 0.72, 5.5
TABLE = np.loadtxt(ROOT / "models/final/monitor_arm_joints.txt", skiprows=5, max_rows=6, usecols=range(1, 9))


@pytest.fixture(scope="module")
def scene():
    m = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk_final.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)                     # 관절 0°
    return m, d


def set_key(m, d, key):
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    mujoco.mj_forward(m, d)


def test_joints_match_final_table(scene):
    m, d = scene
    base = d.body("arm_base").xpos
    for i, row in enumerate(TABLE):
        j = m.joint(f"J{i + 1}")
        assert np.allclose((d.xanchor[j.id] - base) * 1000, row[:3], atol=0.02), j.name
        assert np.allclose(d.xaxis[j.id], row[3:6], atol=1e-6), j.name
        assert np.allclose(np.degrees(j.range), row[6:8], atol=1e-3), j.name


def test_shoulder_is_233_5_mm_above_desk_and_raised_once(scene):
    m, d = scene
    assert (d.body("link1").xpos[2] - DESK_TOP_M) * 1000 == pytest.approx(233.5, abs=0.01)
    assert "scene_arm_raise_mm" not in CFG["base_camera"]     # 옛 높이 장면용 65 mm 보정이 남으면 두 번 더해진다


@pytest.mark.parametrize("key,pose", [("sit", "sit"), ("recline", "recline"), ("stand", "scene_stand")])
def test_keyframes_use_config_poses(scene, key, pose):
    m, _ = scene
    assert np.allclose(np.degrees(m.key_qpos[m.key(key).id][:6]), CFG["pose_deg"][pose], atol=1e-3)


def test_base_camera_matches_config(scene):
    m, d = scene
    cam, c = CFG["base_camera"], m.camera("cam_base")
    mujoco.mj_resetData(m, d)
    mujoco.mj_forward(m, d)
    rel = (d.cam("cam_base").xpos - d.body("arm_base").xpos) * 1000
    assert np.allclose(rel, [0, -cam["forward_mm"], cam["height_mm"]], atol=0.05)
    view = -d.cam("cam_base").xmat.reshape(3, 3)[:, 2]
    assert np.degrees(np.arcsin(view[2])) == pytest.approx(cam["tilt_up_deg"], abs=0.05) and view[1] < 0
    w, h = m.cam_resolution[c.id]
    assert c.fovy[0] == cam["vfov_deg"]
    assert 2 * np.degrees(np.arctan(np.tan(np.radians(c.fovy[0] / 2)) * w / h)) == pytest.approx(cam["hfov_deg"], abs=0.1)


def test_two_distance_sensors_look_down_from_screen_bottom(scene):
    m, d = scene
    mujoco.mj_resetData(m, d)
    mujoco.mj_forward(m, d)
    base = d.body("arm_base").xpos
    for i, x in ((1, -153.0), (2, 153.0)):
        cam = d.cam(f"tof_item_{i}_cam")
        assert np.allclose((cam.xpos - base) * 1000, [x, -378.5, 436.3], atol=0.02)
        assert np.allclose(-cam.xmat.reshape(3, 3)[:, 2], [0, 0, -1], atol=1e-9)
        assert m.camera(f"tof_item_{i}_cam").fovy[0] == 60
        assert m.sensor(f"tof_item_{i}_zones").dim[0] == 64
    assert CFG["safety"]["tof_count"] == 2


def test_distance_sensor_reads_keyboard_height_in_sit(scene):
    m, d = scene
    set_key(m, d, "sit")
    for i in (1, 2):
        s = d.site(f"tof_item_{i}_site")
        z = s.xmat.reshape(3, 3)[:, 2]
        got = d.sensor(f"tof_item_{i}").data[0]
        end = s.xpos + got * z
        assert 0.02 < got < 3.5 and end[2] >= DESK_TOP_M - 1e-3       # 책상 윗면이나 그 위 물건에 닿는다


@pytest.mark.parametrize("key,gaze,tilt_ok", [("sit", 0.0, True), ("recline", 32.0, True), ("stand", 0.0, True)])
def test_postures_measured_in_scene(scene, key, gaze, tilt_ok):
    """R-01·R-02는 세 자세 모두 지키고, 서기도 R-14를 지킨다."""
    m, d = scene
    set_key(m, d, key)
    v = d.site("panel_front").xpos - d.site("user_eye").xpos
    g = np.radians(gaze)
    line = np.array([0, np.cos(g), np.sin(g)])
    err = np.linalg.norm(v - (v @ line) * line + [0,0,.05 if key=="stand" else 0]) * 1000
    n = -d.body("monitor").xmat.reshape(3, 3)[:, 1]          # 화면 앞면 법선
    tilt = np.degrees(np.arctan2(-n[2], -n[1])) - gaze       # +는 화면이 아래를 보는 쪽
    assert 0.5 <= np.linalg.norm(v) <= 0.7 and err <= 30
    assert (abs(tilt) <= 10) == tilt_ok, tilt
    if key == "stand":
        assert tilt == pytest.approx(-.5, abs=0.01)
