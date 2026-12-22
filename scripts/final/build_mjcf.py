"""Write the MJCF (arm + desk scene) with per-link meshes in body-local frames.
Usage: python build_mjcf.py <raw_mesh_dir(model frame, mm)> <repo_dir> <out_dir>"""
import json, re, sys
from pathlib import Path
import numpy as np
import trimesh
sys.path.insert(0, str(Path(__file__).parent))
from kin import VARIANT, JOINTS, BODIES, SOLIDS, REST, CLAMP_INNER_Y, DESK_Z, PANEL_FRONT, CAMERA_PT

RAW, REPO, OUT = (Path(a) for a in sys.argv[1:4])
(OUT / "meshes").mkdir(parents=True, exist_ok=True)
RHO_AL, WALL_M = 2700.0, 0.002
TOTAL_KG, SCREEN_KG = 11.067, 2.5          # final_spec 3절(계산 모델 G-H1), 화면 2.5 kg

CMF = {  # rgba, CMF A
    "white": "0.925 0.928 0.925 1", "sky": "0.525 0.796 0.922 1", "navy": "0.0 0.169 0.231 1",
    "orange": "1.0 0.541 0.122 1", "screen": "0.035 0.037 0.04 1"}
COLOR_A = {"Base_Wedge": "navy", "Base_Plinth": "navy", "Base_Clamp": "navy", "Base_Perforated_Deck": "navy",
           "J1_Column": "white", "J1_RestPad": "white", "Link1": "white", "Link2": "white", "Wrist": "white",
           "Cap_J2_R": "sky", "Cap_J2_L": "sky", "Cap_J3_R": "sky", "Cap_J3_L": "sky", "Cap_J4_R": "sky", "Cap_J4_L": "sky",
           "J5_Gimbal": "sky", "Monitor_Shell": "white", "Monitor_Panel": "screen", "Monitor_Camera": "orange"}

origin = {"base": np.zeros(3)}
for (nm, axis, org, *_), b in zip(JOINTS, BODIES[1:]):
    origin[b] = np.asarray(org, float)

# masses: 2 mm aluminium shell estimate, then non-screen parts scaled so the whole = 11.067 kg
area = {b: sum(trimesh.load(RAW / f"{s}.stl").area for s in SOLIDS[b]) * 1e-6 for b in BODIES}
shell = {b: area[b] * WALL_M * RHO_AL for b in BODIES}
shell_monitor_struct = shell["monitor"]
k = (TOTAL_KG - SCREEN_KG) / sum(v for b, v in shell.items() if b != "monitor")
mass = {b: (SCREEN_KG if b == "monitor" else shell[b] * k) for b in BODIES}
MASS_NOTE = "2 mm aluminium shell (2700 kg/m3) per body, non-screen bodies scaled by k so total = 11.067 kg (final_spec, G-H1); monitor = 2.5 kg"
if VARIANT != "previous":  # keep the previous-shape masses (argv[4]) and add only the skin (area difference x 2 mm x 2700 kg/m3)
    m14 = json.loads(Path(sys.argv[4]).read_text(encoding="utf-8"))
    mass = {b: (SCREEN_KG if b == "monitor" else m14["mass_kg"][b] + (area[b] - m14["area_m2"][b]) * WALL_M * RHO_AL) for b in BODIES}
    k = m14["k"]; MASS_NOTE = "previous-shape body masses + skin area difference x 2 mm x 2700 kg/m3"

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
    return "\n".join(f'{ind}<geom name="{s}" type="mesh" mesh="{s}" material="{COLOR_A[s]}"/>' for s in SOLIDS[b])


assets = "\n".join(f'    <mesh name="{s}" file="{s}.stl"/>' for b in BODIES for s in SOLIDS[b])
mats = "\n".join(f'    <material name="{n}" rgba="{v}" specular="{0.5 if n == "screen" else 0.25}" shininess="{0.6 if n == "screen" else 0.3}"/>' for n, v in CMF.items())
base_pos = np.array([0, 0.35 - CLAMP_INNER_Y / 1000, 0.72 - DESK_Z / 1000])
body_xml, ind, closing = "", "    ", []
body_xml += f'{ind}<body name="arm_base" childclass="arm" pos="{base_pos[0]:.5f} {base_pos[1]:.5f} {base_pos[2]:.5f}">\n{ind}  {inert_xml("base")}\n{geoms("base", ind + "  ")}\n'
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
                     f'{ind}  <camera name="screen_cam" pos="{cp[0]:.5f} {cp[1]-0.002:.5f} {cp[2]:.5f}" xyaxes="-1 0 0 0 0 1" fovy="70"/>\n')
    ind += "  "
for _ in range(7):
    ind = ind[:-2]; body_xml += f"{ind}</body>\n"
acts = "\n".join(f'    <position name="a_{nm}" joint="{nm}" kp="{kp}" kv="{kv}" ctrlrange="{np.radians(lo):.6f} {np.radians(hi):.6f}"/>'
                 for (nm, _, _, lo, hi, _), kp, kv in zip(JOINTS, (60, 400, 300, 80, 20, 20), (6, 40, 30, 8, 2, 2)))
arm = f'''<mujoco model="monitor_arm_{VARIANT}">
  <!-- 외형 모델 {VARIANT} (Fusion STEP 그대로 메시화). 단위 m·kg·rad. 관절 축·범위: joints_{VARIANT}_table.txt.
       질량: {MASS_NOTE}. 실측 아님.
       접촉: 팔 메시는 접촉 계산을 끄고(contype 0) 간섭은 별도 삼각형 메시 검사(FCL)로 본다. 색: CMF 안 A. -->
  <compiler angle="radian" meshdir="meshes" autolimits="true"/>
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
</mujoco>
'''
(OUT / f"monitor_arm_{VARIANT}.xml").write_text(arm, encoding="utf-8")

# scene: desk.xml stage (desk, chair, items, user mannequin) + arm, keyframes for the five user postures
desk = (REPO / "scenes/desk.xml").read_text(encoding="utf-8")
desk = re.sub(r"<!--[^>]*모니터암 v4[^>]*-->\s*<include[^>]*/>", f'<include file="monitor_arm_{VARIANT}.xml"/>', desk)
desk = re.sub(r"\s*<!-- keyframe 5개.*?</keyframe>", "", desk, flags=re.S)
desk = desk.replace('<mujoco model="desk_v0">', f'<mujoco model="desk_{VARIANT}">')
desk = desk.replace("D07 장면 v0(v0.2)", f"D07 장면(저장소 scenes/desk.xml의 책상·의자·물건·사람)에 외형 {VARIANT} 팔을 넣은 장면")
assert f"monitor_arm_{VARIANT}.xml" in desk and "<keyframe>" not in desk
RJ = OUT.parent / f"results_{VARIANT}.json"
res = json.loads(RJ.read_text(encoding="utf-8")) if RJ.exists() else None
keys = []
items = "0.2 0.1 0.78 1 0 0 0 -0.45 0.03 0.73 1 0 0 0 0.55 0.2 0.795 1 0 0 0 0 -0.15 0.735 1 0 0 0"
if res:
    P = res["poses"]["clamp_inner_134"]
    import mujoco
    m0 = mujoco.MjModel.from_xml_path(str(REPO / "scenes/desk.xml"))
    for kname in ("sit", "lean", "recline", "stand", "head_forward"):
        kid = m0.key(kname).id
        q = " ".join(f"{np.radians(v):.5f}" for v in P[kname]["q_deg"])
        keys.append(f'    <key name="{kname}" qpos="{q} {items}" ctrl="{q}" mpos="{" ".join(f"{v:.5f}" for v in m0.key_mpos[kid])}" mquat="{" ".join(f"{v:.5f}" for v in m0.key_mquat[kid])}"/>')
    kid = m0.key("sit").id
    for kname, qd in (("rest", REST), ("work", P["work"]["q_deg"])):
        q = " ".join(f"{np.radians(v):.5f}" for v in qd)
        keys.append(f'    <key name="{kname}" qpos="{q} {items}" ctrl="{q}" mpos="{" ".join(f"{v:.5f}" for v in m0.key_mpos[kid])}" mquat="{" ".join(f"{v:.5f}" for v in m0.key_mquat[kid])}"/>')
    desk = desk.replace("</mujoco>", f"  <!-- 관절각: results_{VARIANT}.json poses.clamp_inner_134 (R-01 먼저, 그다음 R-02 최소, 충돌 없는 후보). 사람·의자 mocap: 저장소 scenes/desk.xml 키프레임 -->\n  <keyframe>\n" + "\n".join(keys) + "\n  </keyframe>\n</mujoco>")
(OUT / f"scene_desk_{VARIANT}.xml").write_text(desk, encoding="utf-8")
(OUT / "mass_estimate.json").write_text(json.dumps(dict(
    method=MASS_NOTE,
    k=k, area_m2=area, shell_kg=shell, mass_kg=mass, total_kg=sum(mass.values())), indent=1), encoding="utf-8")
print({b: round(v, 3) for b, v in mass.items()}, "k", round(k, 2), "total", round(sum(mass.values()), 3))
