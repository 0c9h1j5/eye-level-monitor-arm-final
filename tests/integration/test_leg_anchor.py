"""다리 위치는 절대 높이 대신 재생한 어깨와 골반을 따른다."""
import csv
import io
from pathlib import Path
import sys
from zipfile import ZipFile

import numpy as np
import pytest

from eye_level_arm.run import Scenario
from eye_level_arm.safety.scene_gap import scene, nearest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"scripts"))
from eval_gap import place


@pytest.mark.parametrize("seed,height", [(200, 150), (229, 185)])
def test_leg_anchor(seed, height):
    m, d, moving, groups = scene(Scenario(seed=seed, height_cm=height).scale)
    with ZipFile(ROOT/f"logs/day13/review/episodes/run_{seed}.zip") as z:
        rows = list(csv.DictReader(io.StringIO(z.read("trace.csv").decode())))
    for index, previous in [(100, "sit"), (180, "sit"), (260, "recline"), (350, "recline")]:
        place(m, d, rows[index], previous)
        np.testing.assert_allclose(d.body("person_user_thigh").xpos, d.geom("user_pelvis").xpos)
        for side in "lr":
            g = d.geom("user_thigh_"+side)
            ends = g.xpos + np.outer([-1, 1], g.xmat.reshape(3, 3)[:, 2]) * m.geom(g.id).size[1]
            knee = d.body("person_user_shin").xpos
            assert min(np.linalg.norm(ends[:, 1:] - knee[1:], axis=1)) < 1e-8
        assert nearest(m, d, moving, groups["person"])[0] > 0
    if seed == 229:
        assert d.body("person_user_thigh").xpos[2] == pytest.approx(.97681, abs=.00001)
