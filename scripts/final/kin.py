"""Kinematics of the final exterior model shared by analysis, MJCF export and Blender render.
Model frame = Fusion STEP frame (mm). +z up, monitor toward -y (user side), desk top z = 5.5.
Joint axes/origins: models/final/monitor_arm_joints.txt. Positive angle = right-hand rotation about the listed axis."""
import os
import numpy as np

VARIANT = os.environ.get("ARM_VARIANT", "final")  # final: rest J4 0 on the column pad; final_j3_operating: same with J3 upper limit +56.6 (operating limit); previous: rest J4 -43 (history)

# Final height: base +35 mm and column +30 mm, so J1 origin 89 -> 124 and J2..J6 +65 mm (models/final/monitor_arm_joints.txt).
# ARM_BASE=low rebuilds the earlier lower base (J2 174 mm, models/history/low_base_mjcf). The repository MJCF (models/final) is the final height.
LOW_BASE = os.environ.get("ARM_BASE") == "low"
J1_Z, DZ = (89, 0) if LOW_BASE else (124, 65)
JOINTS = [  # name, axis, origin (mm), lo, hi (deg), rest (deg)
    ("J1", (0, 0, 1), (0, 0, J1_Z), -170.0, 170.0, 0.0),
    ("J2", (1, 0, 0), (0, 0, 174 + DZ), -35.0, 20.0, 20.0),
    ("J3", (1, 0, 0), (0, 0, 539 + DZ), -164.2, 58.5, 56.6),
    ("J4", (1, 0, 0), (0, -235, 539 + DZ), -43.0, 48.0, -43.0),
    ("J5", (0, 0, 1), (0, -281, 572 + DZ), -93.0, 93.0, 0.0),
    ("J6", (0, 1, 0), (0, -333, 553 + DZ), -92.0, 92.0, 0.0),
]
if VARIANT in ("final", "final_j3_operating"):  # monitor_arm_joints.txt: same origins/ranges, rest J4 0 (screen on tilted pad)
    JOINTS[3] = ("J4", (1, 0, 0), (0, -235, 539 + DZ), -43.0, 48.0, 0.0)
if VARIANT == "final_j3_operating":  # J3 operating (software) limit +56.6 = rest value; mechanical range unchanged
    JOINTS[2] = ("J3", (1, 0, 0), (0, 0, 539 + DZ), -164.2, 56.6, 56.6)
SUFFIX = "" if VARIANT == "final" else f"_{VARIANT}"
BODIES = ["base", "column", "link1", "link2", "wrist", "gimbal", "monitor"]  # body k moves with J1..Jk
SOLIDS = {
    "base": ["Base_Wedge", "Base_Plinth", "Base_Clamp", "Base_Perforated_Deck", "Base_Rubber", "Clamp_Knob",
             "Clamp_Bolt_1", "Clamp_Bolt_2", "Clamp_Bolt_3", "Base_Cam_Glass", "Base_Cam_LED", "Base_Cam_Lens"],
    "column": ["J1_Column", "J1_RestPad"],
    "link1": ["Link1", "Cap_J2_R", "Cap_J2_L"],
    "link2": ["Link2", "Cap_J3_R", "Cap_J3_L"],
    "wrist": ["Wrist", "Cap_J4_R", "Cap_J4_L"],
    "gimbal": ["J5_Gimbal"],
    "monitor": ["Monitor_Shell", "Monitor_Panel", "Monitor_Camera", "Monitor_ToF_1", "Monitor_ToF_2"],
}
SOLID_BODY = {s: b for b, ss in SOLIDS.items() for s in ss}
REST = [j[5] for j in JOINTS]
WORK = [0.0, 10.0, 15.0, -25.0, 0.0, 0.0]          # Fusion capture work pose (screen vertical)
DESK_Z = 5.5                                         # desk top in model frame (mm)
CLAMP_INNER_Y, CLAMP_OUTER_Y = 134.017, 145.017      # desk back edge touches inner face (physical) / outer face
J6_ORIGIN = np.array(JOINTS[5][2], float)
PANEL_FRONT = J6_ORIGIN + np.array([0.0, -52.9, 0.0])   # panel front centre at zero pose (mm), J6 origin + 52.9 mm toward the user
CAMERA_PT = J6_ORIGIN + np.array([0.0, -53.5, 191.5])   # camera window centre, J6 origin + (0, -53.5, 191.5)


def rot(axis, deg):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    t = np.radians(deg); c, s = np.cos(t), np.sin(t); x, y, z = a
    return np.array([[c+x*x*(1-c), x*y*(1-c)-z*s, x*z*(1-c)+y*s],
                     [y*x*(1-c)+z*s, c+y*y*(1-c), y*z*(1-c)-x*s],
                     [z*x*(1-c)-y*s, z*y*(1-c)+x*s, c+z*z*(1-c)]])


def fk(q_deg):
    """Return {body: 4x4} world transforms (model frame, mm) mapping zero-pose coords to posed coords."""
    T = np.eye(4); out = {"base": T.copy()}
    for (name, axis, org, *_), q, body in zip(JOINTS, q_deg, BODIES[1:]):
        o = np.asarray(org, float)
        R = np.eye(4); R[:3, :3] = rot(axis, q); R[:3, 3] = o - R[:3, :3] @ o
        T = T @ R
        out[body] = T.copy()
    return out


def apply(T, p):
    p = np.atleast_2d(p)
    return (p @ T[:3, :3].T + T[:3, 3]).squeeze()


def screen_state(q_deg, ref=PANEL_FRONT):
    """Panel front centre (mm) and unit normal (pointing out of the screen toward the viewer)."""
    T = fk(q_deg)["monitor"]
    return apply(T, ref), T[:3, :3] @ np.array([0, -1.0, 0]), T[:3, :3] @ np.array([0, 0, 1.0])


def in_limits(q_deg):
    return all(lo - 1e-9 <= q <= hi + 1e-9 for q, (_, _, _, lo, hi, _) in zip(q_deg, JOINTS))
