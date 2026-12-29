"""Write the final-height MJCF (arm + desk scene) and body-local meshes in repository layout.
Usage: python build_mjcf.py <raw_mesh_dir(model frame, mm)> <repo_dir> [out_root=repo_dir]
Writes <out_root>/models/final/{monitor_arm.xml, meshes/, mass_estimate.json} and <out_root>/scenes/desk_final.xml.
Body masses are carried over from <repo_dir>/models/final/mass_estimate.json (estimate, not measured); the inertia is that
mass spread evenly over the new mesh volume. Pose angles: config/arm.toml [pose_deg]. Person/chair: scenes/desk.xml keyframes."""
import json, re, sys, tomllib
from pathlib import Path
import numpy as np
import trimesh
sys.path.insert(0, str(Path(__file__).parent))
from kin import JOINTS, BODIES, SOLIDS, REST, WORK, CLAMP_INNER_Y, DESK_Z, PANEL_FRONT, CAMERA_PT

RAW, REPO = Path(sys.argv[1]), Path(sys.argv[2])
ROOT = Path(sys.argv[3]) if len(sys.argv) > 3 else REPO
OUT = ROOT / "models/final"
(OUT / "meshes").mkdir(parents=True, exist_ok=True); (ROOT / "scenes").mkdir(exist_ok=True)
CFG = tomllib.loads((REPO / "config/arm.toml").read_text(encoding="utf-8"))
RHO_AL, WALL_M = 2700.0, 0.002

CMF = {  # rgba, docs/cmf.md 최종 색
    "graphite": "0.415686 0.427451 0.443137 1", "silver": "0.768627 0.780392 0.792157 1",
    "white": "0.925 0.928 0.925 1", "matte_black": "0.090196 0.094118 0.101961 1",
    "rubber": "0.090196 0.094118 0.101961 1", "steel": "0.725 0.745 0.765 1", "screen": "0.035 0.037 0.04 1", "glass": "0.106 0.114 0.122 1",
    "black": "0.02 0.022 0.025 1"}
GLOSSY = ("screen", "glass", "black")
PARTS = {
    "white": ["Base_Cam_LED"],
    "graphite": ["Base_Wedge", "Base_Perforated_Deck", "J1_Column", "Link1", "Link2", "Monitor_Shell"],
    "silver": ["Cap_J2_R", "Cap_J2_L", "Cap_J3_R", "Cap_J3_L", "Cap_J4_R", "Cap_J4_L", "Wrist", "J5_Gimbal"],
    "matte_black": ["J1_RestPad", "Base_Plinth", "Base_Clamp", "Clamp_Knob"],
    "rubber": ["Base_Rubber"],
    "steel": ["Clamp_Bolt_1", "Clamp_Bolt_2", "Clamp_Bolt_3"], "screen": ["Monitor_Panel"], "black": ["Base_Cam_Lens"],
    "glass": ["Monitor_Camera", "Monitor_ToF_1", "Monitor_ToF_2", "Base_Cam_Glass"]}
COLOR = {s: c for c, ss in PARTS.items() for s in ss}

origin = {"base": np.zeros(3)}
for (nm, axis, org, *_), b in zip(JOINTS, BODIES[1:]):
    origin[b] = np.asarray(org, float)

# masses: carried over unchanged (2 mm aluminium shell estimate, total about 11.07 kg incl. 2.5 kg screen)
area = {b: sum(trimesh.load(RAW / f"{s}.stl").area for s in SOLIDS[b]) * 1e-6 for b in BODIES}
mass = json.loads((REPO / "models/final/mass_estimate.json").read_text(encoding="utf-8"))["mass_kg"]
MASS_NOTE = ("body masses carried over from the low-base MJCF (2 mm aluminium shell estimate, total about 11.07 kg incl. 2.5 kg screen); "
             "raised base/column and parts added to the mesh set do not add mass; inertia = that mass spread evenly over the final-height mesh")

inertial = {}
for b in BODIES:
    meshes = []
    for s in SOLIDS[b]:
        m = trimesh.load(RAW / f"{s}.stl")
        m.apply_translation(-origin[b]); m.apply_scale(0.001)
        m.export(OUT / "meshes" / f"{s}.stl")
        meshes.append(m)
    mm = trimesh.util.concatenate(meshes); mm.density = mass[b] / mm.volume
    I = mm.moment_inertia; c = mm.center_mass
    inertial[b] = (c, I)


def inert_xml(b):
    c, I = inertial[b]
    return (f'<inertial pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" mass="{mass[b]:.4f}" '
            f'fullinertia="{I[0,0]:.6g} {I[1,1]:.6g} {I[2,2]:.6g} {I[0,1]:.6g} {I[0,2]:.6g} {I[1,2]:.6g}"/>')


def geoms(b, ind):
    return "\n".join(f'{ind}<geom name="{s}" type="mesh" mesh="{s}" material="{COLOR[s]}"/>' for s in SOLIDS[b])


assets = "\n".join(f'    <mesh name="{s}" file="{s}.stl"/>' for b in BODIES for s in SOLIDS[b])
mats = "\n".join(f'    <material name="{n}" rgba="{v}" specular="{0.5 if n in GLOSSY else 0.25}" shininess="{0.6 if n in GLOSSY else 0.3}"/>' for n, v in CMF.items())
base_pos = np.array([0, 0.35 - CLAMP_INNER_Y / 1000, 0.72 - DESK_Z / 1000])
vec = lambda v: " ".join(f"{x:.5f}" for x in v)
# sensors: positions/directions from monitor_arm_joints.txt, base camera field of view from config/arm.toml (assumed, part not chosen)
jt = (REPO / "models/final/monitor_arm_joints.txt").read_text(encoding="utf-8")
nums = lambda pat: [float(x) for x in re.search(pat, jt).groups()]
N = r"\s+(-?[\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)"
lens, view = nums(r"centre on the front slope face" + N), nums(r"view direction \(face normal\)" + N)
up = np.cross([-1.0, 0, 0], view)   # image right = -x (camera faces the user), image up = right x view
BC = CFG["base_camera"]
res_w = round(1000 * np.tan(np.radians(BC["hfov_deg"] / 2)) / np.tan(np.radians(BC["vfov_deg"] / 2)))
base_cam = (f'      <!-- 받침 앞 카메라(D06-4). 시야 {BC["hfov_deg"]}° x {BC["vfov_deg"]}°는 형번 미정이라 가정값(config/arm.toml [base_camera]) -->\n'
            f'      <camera name="cam_base" pos="{vec(np.array(lens) / 1000)}" xyaxes="-1 0 0 {vec(up)}" fovy="{BC["vfov_deg"]}" resolution="{res_w} 1000"/>\n')
tof = {i: np.array(nums(rf"Monitor_ToF_{i}\s+window outer face centre" + N)) for i in (1, 2)}
body_xml, ind, closing = "", "    ", []
body_xml += f'{ind}<body name="arm_base" childclass="arm" pos="{base_pos[0]:.5f} {base_pos[1]:.5f} {base_pos[2]:.5f}">\n{ind}  {inert_xml("base")}\n{geoms("base", ind + "  ")}\n{base_cam}'
prev = np.zeros(3); ind += "  "
for (nm, axis, org, lo, hi, rest), b in zip(JOINTS, BODIES[1:]):
    p = (origin[b] - prev) / 1000; prev = origin[b]
    body_xml += (f'{ind}<body name="{b}" pos="{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}">\n'
                 f'{ind}  <joint name="{nm}" axis="{axis[0]} {axis[1]} {axis[2]}" range="{np.radians(lo):.6f} {np.radians(hi):.6f}" damping="2" armature="0.05"/>\n'
                 f'{ind}  {inert_xml(b)}\n{geoms(b, ind + "  ")}\n')
    if b == "monitor":
        pf = (PANEL_FRONT - origin[b]) / 1000; cp = (CAMERA_PT - origin[b]) / 1000
        body_xml += (f'{ind}  <site name="panel_front" pos="{pf[0]:.5f} {pf[1]:.5f} {pf[2]:.5f}" size="0.006" rgba="0 0 0 0"/>\n'
                     f'{ind}  <site name="camera" pos="{cp[0]:.5f} {cp[1]:.5f} {cp[2]:.5f}" size="0.004" rgba="0 0 0 0"/>\n'
                     f'{ind}  <camera name="screen_cam" pos="{cp[0]:.5f} {cp[1]-0.002:.5f} {cp[2]:.5f}" xyaxes="-1 0 0 0 -0.3090169944 0.9510565163" fovy="70"/>\n'
                     f'{ind}  <!-- 화면 아래 거리 센서 2개(VL53L7CX, 60° x 60°, 8 x 8 구역). site의 +z와 카메라 시선이 화면 아래쪽 -->\n')
        for i, p in tof.items():
            tp = vec((p - origin[b]) / 1000)
            body_xml += (f'{ind}  <site name="tof_item_{i}_site" pos="{tp}" zaxis="0 0 -1" size="0.003" rgba="0 0 0 0"/>\n'
                         f'{ind}  <camera name="tof_item_{i}_cam" pos="{tp}" xyaxes="1 0 0 0 1 0" fovy="60" resolution="8 8"/>\n')
    ind += "  "
for _ in range(7):
    ind = ind[:-2]; body_xml += f"{ind}</body>\n"
acts = "\n".join(f'    <position name="a_{nm}" joint="{nm}" kp="{kp}" kv="{kv}" ctrlrange="{np.radians(lo):.6f} {np.radians(hi):.6f}"/>'
                 for (nm, _, _, lo, hi, _), kp, kv in zip(JOINTS, (60, 400, 300, 80, 20, 20), (6, 40, 30, 8, 2, 2)))
arm = f'''<mujoco model="monitor_arm">
  <!-- 최종 외형 모델(models/final/monitor_arm.step을 형상 그대로 메시화, J2 축 239 mm = 책상 위 233.5 mm). 단위 m·kg·rad. 관절 축·범위·쉬는 자세: models/final/monitor_arm_joints.txt.
       장면에는 scenes/desk_final.xml처럼 <include file="../models/final/monitor_arm.xml"/>로 넣는다(메시 경로는 scenes/ 기준).
       질량: 받침을 높이기 전 MJCF 값 그대로(2 mm 알루미늄 외피 근사, 합 약 11.07 kg, 화면 2.5 kg 포함). 관성은 최종 높이 메시에 같은 질량을 고르게 나눠 다시 계산. 실측 아님.
       접촉: 팔 메시는 접촉 계산을 끄고(contype 0) 간섭은 별도 삼각형 메시 검사(FCL)로 본다. 색: docs/cmf.md 최종 색. -->
  <compiler angle="radian" meshdir="../models/final/meshes" autolimits="true"/>
  <default>
    <default class="arm">
      <geom contype="0" conaffinity="0" group="1"/>
    </default>
  </default>
  <asset>
{mats}
{assets}
  </asset>
  <worldbody>
{body_xml}  </worldbody>
  <actuator>
{acts}
  </actuator>
  <sensor>
    <!-- 거리 센서: 이름만 = 가운데 광선 1개, _zones = 8 x 8 구역(구역 가운데 광선 64개, m, 닿는 것이 없으면 -1, 3.5 m보다 멀면 3.5). 잡음은 넣지 않음 -->
    <rangefinder name="tof_item_1" site="tof_item_1_site" cutoff="3.5"/>
    <rangefinder name="tof_item_2" site="tof_item_2_site" cutoff="3.5"/>
    <rangefinder name="tof_item_1_zones" camera="tof_item_1_cam" cutoff="3.5"/>
    <rangefinder name="tof_item_2_zones" camera="tof_item_2_cam" cutoff="3.5"/>
  </sensor>
</mujoco>
'''
(OUT / "monitor_arm.xml").write_bytes(arm.encode("utf-8"))

# scene: desk.xml stage (desk, chair, items, user mannequin) + arm. Pose angles from config, person/chair mocap from desk.xml keyframes
import mujoco
src = REPO / "scenes/desk.xml"
desk = src.read_text(encoding="utf-8")
desk = re.sub(r"<!--[^>]*모니터암 v4[^>]*-->\s*<include[^>]*/>", '<include file="../models/final/monitor_arm.xml"/>', desk)
desk = re.sub(r"\s*<!-- keyframe 5개.*?</keyframe>", "", desk, flags=re.S)
old = REPO / "scenes/desk_final.xml"            # header comment and layout stay as they are in the repository scene
head_old, head_new = (re.match(r".*?<compiler", t, re.S).group(0) for t in (old.read_text(encoding="utf-8"), desk))
desk = desk.replace(head_new, head_old)
assert "../models/final/monitor_arm.xml" in desk and "<keyframe>" not in desk
items = "0.2 0.1 0.78 1 0 0 0 -0.45 0.03 0.73 1 0 0 0 0.55 0.2 0.795 1 0 0 0 0 -0.15 0.735 1 0 0 0"
PD = CFG["pose_deg"]
m0 = mujoco.MjModel.from_xml_path(str(src)); keys = []
for kname, person, qd in (("sit", "sit", PD["sit"]), ("lean", "lean", PD["sit"]), ("recline", "recline", PD["recline"]), ("stand", "stand", PD["scene_stand"]),
                          ("head_forward", "head_forward", PD["sit"]), ("rest", "sit", REST), ("work", "sit", WORK)):
    kid = m0.key(person).id; q = " ".join(f"{np.radians(v):.10f}" if kname in ("sit", "lean", "head_forward", "stand") else f"{np.radians(v):.5f}" for v in qd)
    fmt = lambda a: " ".join(f"{v:.5f}" for v in a)
    if person == "stand":
        m0.key_mpos[kid].reshape(-1, 3)[2:, 1:] += [-0.14191, 0.00003]
    elif person in ("sit", "lean", "head_forward"):
        m0.key_mpos[kid].reshape(-1, 3)[:, 1:] += [-0.09494, -0.00135]
    keys.append(f'    <key name="{kname}" qpos="{q} {items}" ctrl="{q}" mpos="{fmt(m0.key_mpos[kid].ravel())}" mquat="{fmt(m0.key_mquat[kid].ravel())}"/>')
note = ("관절각: 앉기(-35, 47, -8)와 서기는 장면 기준(config/arm.toml [pose_deg]). 서기는 이 장면의 눈 위치에 맞춘 scene_stand(-6, -42.5, 48)다. "
        "팔 높이는 최종 STEP(J2 축 책상 위 233.5 mm). scenes/desk.xml 기준 서기 인체 Y −141.91 mm, Z +0.03 mm, 앉기 인체·의자 Y −94.94 mm, Z −1.35 mm 이동")
desk = desk.replace("</mujoco>", f"  <!-- {note} -->\n  <keyframe>\n" + "\n".join(keys) + "\n  </keyframe>\n</mujoco>")
(ROOT / "scenes/desk_final.xml").write_bytes(desk.encode("utf-8"))
(OUT / "mass_estimate.json").write_bytes((json.dumps(dict(
    method=MASS_NOTE, area_m2=area, shell_kg={k: v * WALL_M * RHO_AL for k, v in area.items()}, mass_kg=mass,
    total_kg=sum(mass.values())), indent=1) + "\n").encode("utf-8"))
print({b: round(v, 3) for b, v in mass.items()}, "total", round(sum(mass.values()), 3))
