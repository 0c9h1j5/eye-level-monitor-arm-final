"""외형 4차(exterior v4) 정렬 시험: 모델·scripts의 값이 docs/reference/history/exterior_v4_alignment_history.md의 표와 같다.

원본(별도 작업 트리의 외형 4차 docs/reference/exterior_v4/*.md, models/exterior_v4/)은 읽기만 했고 models/exterior_v4/는 그 복사본이다.
못 맞추는 값(J2 70% 규칙, stand 눈 시야 -1.1°, 현 센서 0.60 s 감지)은 실패 그대로 못 박았다.
"""
import json
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_reach as cr  # noqa: E402
import check_torque as ct  # noqa: E402

OVR = json.loads((ROOT / "models/exterior_v4/overrides.json").read_text(encoding="utf8"))
MODEL = str(ROOT / "models/monitor_arm_v4.xml")


def test_no_v3_model_or_scene_reference_left_in_scripts_and_tests():
    here = Path(__file__).name
    hits = []
    for p in list((ROOT / "scripts").glob("*.py")) + list((ROOT / "tests").glob("*.py")):
        # 옛 후보 탐색·Blender 내보내기·옛 비교 그림은 v3 구조(shoulder·elbow 점)에 묶인 기록용이라 갱신하지 않았다(alignment 문서 "미갱신")
        if p.name in (here, "v2_candidates.py", "v3_candidates.py", "export_blender.py", "export_look.py", "plot_reach.py"):
            continue
        if "monitor_arm_v3.xml" in p.read_text(encoding="utf8"):
            hits.append(p.name)
    assert hits == []


def test_pose_names_and_count():
    assert list(ct.poses()) == ["sit", "lean", "recline", "stand", "head_forward"]
    assert set(OVR["pose_q_rad"]) >= set(ct.poses())


def test_joint_limits_match_exterior_v4():
    m = mujoco.MjModel.from_xml_path(MODEL)
    ref = {"j1_base_yaw": 170, "j2_shoulder_pitch": 100, "j3_elbow_pitch": 150, "j4_wrist_roll": 175, "j6_screen_roll": 175}
    for name, deg in ref.items():
        assert np.degrees(m.jnt_range[m.joint(name).id]) == pytest.approx([-deg, deg], abs=0.01), name
    assert tuple(m.jnt_range[m.joint("j5_wrist_pitch").id]) == pytest.approx(tuple(OVR["joint_range_rad"]["j5_wrist_pitch"]), abs=1e-4)
    assert np.degrees(m.jnt_range[4][1]) == pytest.approx(14.5, abs=0.01)         # J5 위 한계 +14.5°


def test_target_distances_and_lean_up_offset():
    assert cr.TARGET["sit"][0] == pytest.approx(0.530)
    assert cr.TARGET["lean"][0] == pytest.approx(0.516, abs=0.003) or cr.TARGET["lean"][0] == pytest.approx(0.518, abs=0.003)
    assert cr.TARGET["recline"][0] == pytest.approx(0.580)                         # 옛 650에서 줄었다
    assert cr.TARGET["stand"][0] == pytest.approx(0.599, abs=0.001)
    assert cr.TARGET["head_forward"][0] == pytest.approx(0.507, abs=0.001)
    assert OVR["lean_screen_up_mm"] == 40


def test_actuator_forcerange_and_motor_rule():
    m = mujoco.MjModel.from_xml_path(MODEL)
    assert np.allclose(m.actuator_forcerange[:6, 1], [1.9, 41.7, 19.2, 6.3, 12.4, 0.5], atol=0.05)   # 설계 토크 1.35배 반영
    assert ct.RULE == 0.7 and ct.MARGIN == 1.35 and ct.MAX_KG == 7.0 and ct.T_STOP == 0.6


def test_balance_springs_on_j2_j3():
    m = mujoco.MjModel.from_xml_path(MODEL)
    assert m.jnt_stiffness[1] == pytest.approx(32.6, abs=0.01) and m.jnt_stiffness[2] == pytest.approx(9.92, abs=0.01)
    assert m.jnt_stiffness[[0, 3, 4, 5]].tolist() == [0.0] * 4


def test_check_reach_default_runs_fk_check_with_no_clearance_violation():
    out = subprocess.run([sys.executable, str(ROOT / "scripts/check_reach.py")], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    assert "간격 위반: 없음" in out
    for k, v in (("sit", "530"), ("recline", "580"), ("stand", "599"), ("head_forward", "507")):
        assert f"눈–화면 {v} mm" in out, k


def test_check_paths_all_moves_pass_and_stop_distances():
    """모든 이동이 간격·겹침을 지키고(벽 없는 전제), 정지 거리와 감지 0.60 s 미충족을 표기한다."""
    out = subprocess.run([sys.executable, str(ROOT / "scripts/check_paths.py")], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    assert out.count("| 통과 |") == 21 and "위반" not in out.split("가장 빠른 점")[0]
    assert "현 센서로는 미충족" in out
    assert "가장 빠른 점 0.548 m/s" in out and "164.3 mm(0.6 s)" in out and "273.8 mm(1.0 s)" in out
