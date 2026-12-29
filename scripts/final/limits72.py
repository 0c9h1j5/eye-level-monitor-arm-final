"""기구 한계 전수조합. uv run --no-project --python 3.12 --with python-fcl --with trimesh --with scipy --with pillow --with mujoco==4.1.0 python scripts/final/limits72.py"""

import itertools
import json
import pathlib
import sys
import tempfile

import fcl
import numpy as np
import trimesh
from collide import Checker
from kin import BODIES, JOINTS, REST, SOLIDS
from PIL import Image, ImageDraw, ImageFont

root = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "src"))
from eye_level_arm.safety.safety import front_margin_mm, interlock_ok, normal_goal

out = pathlib.Path("assets")
out.mkdir(exist_ok=True)
temp = tempfile.TemporaryDirectory()
mm = pathlib.Path(temp.name)
for b, origin in zip(BODIES, [(0, 0, 0)] + [j[2] for j in JOINTS]):
    for s in SOLIDS[b]:
        m = trimesh.load(root / "models/final/meshes" / (s + ".stl"), process=False)
        m.apply_scale(1000)
        m.apply_translation(origin)
        m.export(mm / (s + ".stl"))
C = Checker(mm)
allrows = []
for a in itertools.product(
    *[
        [lo, hi] + ([0] if i > 3 else [])
        for i, (_, _, _, lo, hi, _) in enumerate(JOINTS)
        if i
    ]
):
    q = [0, *a]
    allrows.append(dict(q=q, **C.check(q)))
assert len(allrows) == 72
for key in ["self_hits", "desk_hits"]:
    print(
        key,
        sum(bool(x[key]) for x in allrows),
        [x for x in allrows if x[key]][:2],
        flush=True,
    )
(out / "limits72.json").write_text(json.dumps(allrows, indent=2))
# 같은 72조합에서 J3의 양의 끝각만 운전 상한으로 바꿔 대조한다.
operating = []
for r in allrows:
    q = r["q"].copy()
    q[2] = min(q[2], 56.6)
    rad = np.radians(q)
    operating.append(
        dict(
            q=q,
            **C.check(q),
            interlock=bool(interlock_ok(rad)),
            normal_goal=bool(normal_goal(rad)),
            front_margin_mm=round(float(front_margin_mm(rad)), 3),
        )
    )
(out / "limits72_j3_56_6.json").write_text(json.dumps(operating, indent=2))

print(C.check(REST, True))


fontfile = (
    "/System/Library/Fonts/AppleSDGothicNeo.ttc"
    if sys.platform == "darwin"
    else "malgun.ttf"
)
im = Image.new("RGB", (1640, 990), "white")
pen = ImageDraw.Draw(im)


def label(x, y, s, n=28, c="#002b3b", a="lm"):
    pen.text(
        (x, y),
        s,
        font=ImageFont.truetype(
            fontfile, n, index=6 if sys.platform == "darwin" else 0
        ),
        fill=c,
        anchor=a,
    )


label(
    45,
    65,
    f"기구 한계 72조합에서 긴 팔과 화면은 {sum(bool(x['self_hits']) for x in allrows)}번, 화면과 책상은 {sum(bool(x['desk_hits']) for x in allrows)}번 겹쳤다",
    46,
)
label(
    45,
    130,
    "13일차 최종 높이    /    J1은 0°로 고정    /    행은 J2, J3, J4 순서이고 열은 J5, J6 순서다. 단위는 도다.",
)
label(55, 212, "J2       J3         J4")
for i, r in enumerate(allrows):
    row, col = divmod(i, 9)
    x = 405 + 140 * col
    y = 279 + 69 * row
    q = r["q"]
    if row == 0:
        label(x, 212, f"{q[4]:g}, {q[5]:g}", 25, a="mm")
    if col == 0:
        for pos, angle in zip([104, 212, 298], q[1:4]):
            label(pos, y, f"{angle:g}", 28, a="rm")
    word, color = (
        ("팔", "#ac392c")
        if r["self_hits"]
        else ("책상", "#155f89")
        if r["desk_hits"]
        else ("·", "#edf2f5")
    )
    pen.rectangle((x - 66, y - 31, x + 66, y + 31), fill=color)
    label(x, y, word, 28, "white" if word != "·" else "#66828e", "mm")
label(
    45,
    860,
    "점은 두 충돌이 모두 없었던 조합이다. 책상은 1,500 × 700 × 30 mm로 가정했다.",
)
label(
    45,
    925,
    "기구 끝각에는 운전 범위 밖의 각도도 포함한다. 실제 운전에서는 J3를 -85°에서 +56.6°로 제한한다.",
)
im.save(out / "e_collision_check.png")


def single(s):
    tri = trimesh.load(mm / (s + ".stl"))
    b = fcl.BVHModel()
    b.beginModel(len(tri.vertices), len(tri.faces))
    b.addSubModel(np.asarray(tri.vertices), np.asarray(tri.faces, dtype=np.int32))
    b.endModel()
    return fcl.CollisionObject(b)


column = single("J1_Column")
pad = single("J1_RestPad")
data = []
for j3, limit in [(58.5, -5.5), (56.6, 0)]:
    for j4 in np.arange(-43, limit + 0.1, 0.5):
        q = [0, 20, j3, j4, 0, 0]
        ob = C.objects(q)
        gaps = {
            key: round(
                float(
                    fcl.distance(
                        ob["monitor"], body, fcl.DistanceRequest(), fcl.DistanceResult()
                    )
                ),
                4,
            )
            for key, body in [
                ("column", column),
                ("pad", pad),
                ("base", ob["base"]),
                ("desk", C.desk),
            ]
        }
        data.append(dict(j3=j3, j4=j4, **gaps))
    print(j3, {k: min((x[k], x["j4"]) for x in data if x["j3"] == j3) for k in gaps})
(out / "gaps_mm.json").write_text(json.dumps(data, indent=2))
