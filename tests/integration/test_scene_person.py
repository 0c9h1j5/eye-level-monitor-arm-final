"""장면 사람 모형이 책상·의자를 뚫지 않는다(D07, 앉기·기대기·서기).

사람 몸 geom은 contype 4 / conaffinity 0이라 MuJoCo 접촉으로는 책상·의자와 겹쳐도 잡히지 않는다. 그래서 몸 geom과
책상·의자 geom 사이 거리를 직접 재서 1 mm 넘게 겹치지 않는지 본다(닿는 것은 허용).
"""
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]

SCENES = ["scenes/desk.xml", "scenes/desk_final.xml"]
PERSON = ("person_user", "person_user_head", "person_user_thigh", "person_user_shin")
TOL_M = 0.001


def gid_name(m, g):
    return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""


@pytest.mark.parametrize("scene", SCENES)
@pytest.mark.parametrize("key", ["sit", "recline", "stand"])
def test_person_does_not_pierce_desk_or_chair(scene, key):
    m = mujoco.MjModel.from_xml_path(str(ROOT / scene))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, key))
    mujoco.mj_forward(m, d)
    bodies = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b) for b in PERSON}
    person = [g for g in range(m.ngeom) if m.geom_bodyid[g] in bodies and m.geom_contype[g]]
    furniture = [g for g in range(m.ngeom) if gid_name(m, g).startswith(("desk_", "chair_"))]
    assert person and furniture
    pierced = [(gid_name(m, a), gid_name(m, b), round(dist * 1000, 1)) for a in person for b in furniture
               if (dist := mujoco.mj_geomDistance(m, d, a, b, 0.05, None)) < -TOL_M]
    assert pierced == []


def test_seated_chair_and_standing_body_translate_in_final_scene():
    # 앉기 계열은 의자까지 옮기고 기대기와 모든 회전은 유지한다.
    a = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
    b = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk_final.xml"))
    for key in ("sit", "lean", "recline", "stand", "head_forward"):
        ka, kb = (mujoco.mj_name2id(x, mujoco.mjtObj.mjOBJ_KEY, key) for x in (a, b))
        expected = a.key_mpos[ka].copy()
        if key == "stand":
            expected.reshape(-1, 3)[2:, 1:] += [-.14191, .00003]
            d = mujoco.MjData(b)
            mujoco.mj_resetDataKeyframe(b, d, kb)
            mujoco.mj_forward(b, d)
            eye = d.site("user_eye").xpos
            np.testing.assert_allclose([eye[1]-d.joint("J1").xanchor[1], eye[2]], [-.80789, 1.56003], atol=1e-7)
        elif key != "recline":
            expected.reshape(-1, 3)[:, 1:] += [-.09494, -.00135]
            if key == "sit":
                d = mujoco.MjData(b)
                mujoco.mj_resetDataKeyframe(b, d, kb)
                mujoco.mj_forward(b, d)
                eye = d.site("user_eye").xpos
                np.testing.assert_allclose([eye[1]-d.joint("J1").xanchor[1], eye[2]], [-.76092, 1.19865], atol=1e-7)
        np.testing.assert_allclose(expected, b.key_mpos[kb], atol=5.1e-6)
        assert np.allclose(a.key_mquat[ka], b.key_mquat[kb], atol=1e-4), key
