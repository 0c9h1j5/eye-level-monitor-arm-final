"""R-13·17: 사람만 숙이고 팔은 앉기 명령을 유지한다. PC 출력은 요청까지 본다."""
from pathlib import Path
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.config import load_config
from eye_level_arm.interfaces import Observation, PersonState, PostureEvents
from eye_level_arm.perception.posture import LeanDetector


def person(y, t=0.0, palm=False, z=1.0):
    return PersonState(True, t, (0, 0, z + 0.2), (0, 1, 0), (-0.2, y, z), (0.2, y, z),
                       palm, False, False, False)


def test_lean_limits_follow_config():
    # R-13: 앉은 어깨가 앞으로 80 mm 넘게 나온 채 3초 지나면 화면을 유지하고 팝업과 경고음으로 알린다.
    # 앉은 높이보다 150 mm 넘게 높으면 제외하는 조건은 제안이다.
    posture = load_config()["posture"]
    assert LeanDetector.FORWARD_M == posture["lean_forward_m"] == 0.080
    assert LeanDetector.HOLD_S == posture["lean_hold_s"] == 3.0
    assert LeanDetector.SEATED_Z_ABOVE == posture["seated_z_above_m"] == 0.150


def test_threshold_and_interrupted_lean():
    detector = LeanDetector(person(-0.50))
    for t, y in [(0, -0.42), (3, -0.42), (4, -0.419), (6.9, -0.419),
                 (7, -0.50), (8, -0.419), (10.9, -0.419)]:
        assert not detector.update(person(y), t)
    assert detector.update(person(-0.419), 11)
    assert not detector.update(person(-0.50), 11.1)


def test_standing_forward_80mm_for_3s_gives_no_warning():
    """서서(어깨 높이 1.36 m, 등록한 앉은 높이 1.00 m) 80 mm 넘게 앞으로 기울여도 숙이기가 아니다. 같은 움직임을 앉아서 하면 경고가 난다."""
    seated = person(-0.50)
    standing = LeanDetector(seated)
    sitting = LeanDetector(seated)
    stand_warns, sit_warns = [], []
    for step in range(0, 61):                      # 10 Hz, 6 s 동안 어깨가 앞으로 120 mm
        t = step / 10
        stand_warns.append(standing.update(person(-0.38, z=1.36), t))
        sit_warns.append(sitting.update(person(-0.38, z=1.00), t))
    assert not any(stand_warns)
    assert sit_warns[29] is False and sit_warns[30] is True and all(sit_warns[30:])
    f = Fsm()
    f.state = "S1"
    cmds = [f.step(observe(person(-0.38, t=s / 10, z=1.36), standing.update(person(-0.38, z=1.36), s / 10))) for s in range(61, 100)]
    assert all(not c.message and not c.warning_sound for c in cmds)


def test_standing_plus_360mm_forward_100mm_3s_gives_no_warning():
    d = LeanDetector(person(-0.50))
    assert not any(d.update(person(-0.40, z=1.36), t / 10) for t in range(0, 61))


def test_seated_minus_150mm_forward_100mm_3s_warns():
    d = LeanDetector(person(-0.50))
    res = [d.update(person(-0.40, z=1.0 - 0.150), t / 10) for t in range(0, 61)]
    assert not any(res[:30]) and all(res[30:])


def test_no_lower_height_limit():
    d = LeanDetector(person(-0.50))
    assert any(d.update(person(-0.40, z=0.50), t / 10) for t in range(0, 61))


def test_recline_gives_no_warning():
    # 기대기: 어깨가 뒤로(y -0.318 쪽) 가고 낮아진다. 앞으로 나온 것이 아니므로 경고 없음.
    d = LeanDetector(person(-0.50))
    assert not any(d.update(person(-0.70, z=0.715), t / 10) for t in range(0, 61))


def test_upper_limit_boundary_and_standing_up_midway_resets_timer():
    lim = LeanDetector.SEATED_Z_ABOVE
    assert lim == 0.150
    d = LeanDetector(person(-0.50))
    assert not d.update(person(-0.38, z=1.0), 0)
    assert not d.update(person(-0.38, z=1.0), 2.9)
    assert not d.update(person(-0.38, z=1.0 + lim + 0.01), 3.0)     # 일어서면 시간이 사라진다
    assert not d.update(person(-0.38, z=1.0), 3.1)
    assert not d.update(person(-0.38, z=1.0), 6.0)                  # 3.1부터 다시 세어 2.9 s
    assert d.update(person(-0.38, z=1.0), 6.1)
    d2 = LeanDetector(person(-0.50))
    for t in (0, 1, 2, 3):                                           # 위 한계 딱 +150 mm는 앉은 상태
        res = d2.update(person(-0.38, z=1.0 + lim), t)
    assert res


def observe(p, lean, changed=False, **kw):
    return Observation(p.last_seen_s, p, PostureEvents(changed, False, False, lean),
                       last_heartbeat_s=p.last_seen_s, button=kw.get("button", False),
                       encoder_fault=False, gap_violation=False, gap_recovered=False,
                       plan=None, aligned=False)


def test_pending_palm_and_button_priority():
    f = Fsm()
    f.state = "S2"
    p = person(-0.38, 3, palm=True)
    cmd = f.step(observe(p, True, True))
    assert cmd.state == "S1" and cmd.action == "hold" and cmd.warning_sound
    assert f.step(observe(p, True, button=True)).state == "S9"


def test_mujoco_lean_warning():
    m = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("sit").id)
    mujoco.mj_forward(m, d)

    def read():
        p = person(0, d.time)
        p.shoulder_l = tuple(d.site("user_shoulder_l").xpos)
        p.shoulder_r = tuple(d.site("user_shoulder_r").xpos)
        return p

    detector = LeanDetector(read())
    f = Fsm()
    f.state = "S1"
    start = d.site("monitor_screen_center").xpos.copy()
    ctrl = d.ctrl.copy()
    worst = 0.0
    # lean의 팔 관절각·구동 명령을 불러오지 않고 사람 위치와 방향만 바꾼다.
    d.mocap_pos[:] = m.key("lean").mpos.reshape(-1, 3)
    d.mocap_quat[:] = m.key("lean").mquat.reshape(-1, 4)
    mujoco.mj_forward(m, d)
    requests = []
    for step in range(2001):
        if step % 50 == 0:
            p = read()
            lean = detector.update(p, d.time)
            p.palm_new = step == 1500
            cmd = f.step(observe(p, lean, changed=step >= 1500))
            assert (cmd.state, cmd.action, cmd.rest_deg) == ("S1", "hold", None)
            if cmd.message or cmd.warning_sound:
                requests.append((step, cmd.message, cmd.warning_sound))
        mujoco.mj_step(m, d)
        worst = max(worst, np.linalg.norm(d.site("monitor_screen_center").xpos - start))
    assert requests == [(1500, "자세가 불안정해요. 거북목·일자목이 될 수 있어요", True)]
    np.testing.assert_array_equal(d.ctrl, ctrl)
    assert worst < 0.002  # check_scene.py의 화면 유지 기준
    print(f"lean 3.0 s: popup=1 sound_request=1 hold, max drift={worst*1000:.3f} mm")
    for key in ("recline", "stand", "head_forward"):
        mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
        mujoco.mj_forward(m, d)
        assert not detector.update(read(), 0)
        assert not detector.update(read(), 3)
