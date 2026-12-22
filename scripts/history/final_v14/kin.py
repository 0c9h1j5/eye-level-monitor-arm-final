"""v14 kinematics shared by analysis, MJCF export and Blender render.
Model frame = Fusion v14 STEP frame (mm). +z up, monitor toward -y (user side), desk top z = 5.5.
Joint axes/origins: joints_v14_table.txt. Positive angle = right-hand rotation about the listed axis."""
import numpy as np

JOINTS = [  # name, axis, origin (mm), lo, hi (deg), rest (deg)
    ("J1", (0, 0, 1), (0, 0, 89), -170.0, 170.0, 0.0),
    ("J2", (1, 0, 0), (0, 0, 174), -35.0, 20.0, 20.0),
    ("J3", (1, 0, 0), (0, 0, 539), -164.2, 58.5, 56.6),
    ("J4", (1, 0, 0), (0, -235, 539), -43.0, 48.0, -43.0),
    ("J5", (0, 0, 1), (0, -281, 572), -93.0, 93.0, 0.0),
    ("J6", (0, 1, 0), (0, -333, 553), -92.0, 92.0, 0.0),
]
BODIES = ["base", "column", "link1", "link2", "wrist", "gimbal", "monitor"]  # body k moves with J1..Jk
SOLIDS = {
    "base": ["Base_Wedge", "Base_Plinth", "Base_Clamp", "Base_Perforated_Deck"],
    "column": ["J1_Column", "J1_RestPad"],
    "link1": ["Link1", "Cap_J2_R", "Cap_J2_L"],
    "link2": ["Link2", "Cap_J3_R", "Cap_J3_L"],
    "wrist": ["Wrist", "Cap_J4_R", "Cap_J4_L"],
    "gimbal": ["J5_Gimbal"],
    "monitor": ["Monitor_Shell", "Monitor_Panel", "Monitor_Camera"],
}
SOLID_BODY = {s: b for b, ss in SOLIDS.items() for s in ss}
REST = [j[5] for j in JOINTS]
WORK = [0.0, 10.0, 15.0, -25.0, 0.0, 0.0]          # Fusion capture work pose (screen vertical)
DESK_Z = 5.5                                         # desk top in model frame (mm)
CLAMP_INNER_Y, CLAMP_OUTER_Y = 134.017, 145.017      # desk back edge touches inner face (physical) / outer face
PANEL_FRONT = np.array([0.0, -385.9, 553.0])         # panel front centre at zero pose (mm), J6 origin + 52.9 mm
J6_ORIGIN = np.array([0.0, -333.0, 553.0])
CAMERA_PT = np.array([0.0, -386.5, 744.5])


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
