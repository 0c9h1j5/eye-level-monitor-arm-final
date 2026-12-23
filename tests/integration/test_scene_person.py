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


def test_final_scene_uses_the_same_person_as_desk_scene():
    # desk_final.xml의 사람·의자 mocap은 desk.xml 키프레임 값을 그대로 쓴다(scripts/final/build_mjcf.py)
    a = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
    b = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk_final.xml"))
    for key in ("sit", "lean", "recline", "stand", "head_forward"):
        ka, kb = (mujoco.mj_name2id(x, mujoco.mjtObj.mjOBJ_KEY, key) for x in (a, b))
        assert np.allclose(a.key_mpos[ka], b.key_mpos[kb], atol=1e-4), key
        assert np.allclose(a.key_mquat[ka], b.key_mquat[kb], atol=1e-4), key
