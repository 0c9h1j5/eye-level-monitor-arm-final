"""Orthographic-like overhead perspective test fixture. No scene coordinates in estimate()."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation

from eye_level_arm.run import CFG
from eye_level_arm.safety.scene_gap import BOXES, ROOT

from .vision import Camera

OVERHEAD = Camera(np.array([0.0, -0.22, 1.2]), np.diag([1.0, -1.0, -1.0]), 55)


JOINTS = np.loadtxt(
    ROOT / "models/final/monitor_arm_joints.txt", skiprows=5, max_rows=6, usecols=range(1, 7)
)
BOUNDS = np.asarray(list(BOXES.values())) / 1000
HALF = (BOUNDS[:, 1] - BOUNDS[:, 0]) / 2


def moving_boxes(path):
    """Batched FK of the six v1.0.2 exterior envelopes, using only encoder poses."""
    angles = np.asarray(path)
    axes = angles[:, :, None] * JOINTS[None, :, 3:]
    local = Rotation.from_rotvec(axes.reshape(-1, 3)).as_matrix().reshape(len(path), 6, 3, 3)
    offsets = np.diff(JOINTS[:, :3], axis=0, prepend=np.zeros((1, 3))) / 1000
    origins = np.zeros((len(path), 3))
    rotation = np.eye(3)
    for i, offset in enumerate(offsets):
        origins = origins + rotation @ offset
        rotation = rotation @ local[:, i]
        yield origins + rotation @ BOUNDS[i].mean(0), rotation, HALF[i]


@dataclass
class Map:
    plane: float
    boxes: list

    def clearance(self, q):
        return self.route_gap(q, [])

    def route_gap(self, q, points):
        path = [q]
        for target in points:
            count = max(1, int(np.ceil(np.sum(abs(np.subtract(target, q))) / 0.015)))
            path.extend(np.linspace(q, target, count + 1)[1:])
            q = target
        return self.sample_gap(path)

    def sample_gap(self, path):
        gap = np.inf
        for center, rot, half in moving_boxes(path):
            gap = min(gap, np.min(center[:, 2] - abs(rot[:, 2]) @ half - self.plane))
            for lo, hi in self.boxes:
                # Enclose occupancy in each link frame. Underestimate free space.
                local = np.einsum("ni,nij->nj", (lo + hi) / 2 - center, rot)
                d = abs(local) - half - (hi - lo) / 2 @ abs(rot)
                gap = min(gap, np.linalg.norm(np.maximum(d, 0), axis=1).min())
        return float(gap)

    def clear(self, q, points):
        return self.route_gap(q, points) >= CFG["safety"]["item_gap_m"] + 0.015


def estimate(depth, camera=OVERHEAD):
    if depth is None or depth.ndim != 2 or min(depth.shape) < 32:
        return None
    v, u = np.indices(depth.shape)
    cloud = camera.world(np.stack([u, v], axis=-1), depth, depth.shape)
    # Known calibrated workspace footprint. Unknown returns within it veto the frame.
    floor = camera.world(np.stack([u, v], axis=-1), camera.origin[2], depth.shape)
    roi = (abs(floor[:, :, 0]) < 0.66) & (abs(floor[:, :, 1] + 0.22) < 0.32)
    valid = np.isfinite(depth) & (depth > 0.12) & (depth < 1.4)
    if not roi.any() or not valid[roi].all():
        return None
    z = cloud[:, :, 2]
    height = float(np.median(z[roi]))
    if abs(height) > 0.04 or np.mean(abs(z[roi] - height) < 0.005) < 0.55:
        return None
    mask = roi & (z > height + 0.007)
    labels, n = ndimage.label(mask, np.ones((3, 3)))
    boxes = []
    for i in range(1, n + 1):
        points = cloud[labels == i]
        lo, hi = points.min(0), points.max(0)
        lo[2] = height
        boxes.append((lo - 0.006, hi + 0.006))
    return Map(height, boxes)


def render(objects):
    """Fixture inputs are only for scene generation, never returned to the detector."""
    xml = '<mujoco><worldbody><camera name="top" pos="0 -.22 1.2" fovy="55"/>'
    xml += '<geom type="box" size=".75 .35 .015" pos="0 -.21598 -.0095"/>'
    for kind, xyz, half in objects:
        xml += f'<geom type="{kind}" pos="{" ".join(map(str, xyz))}" size="{" ".join(map(str, half))}"/>'
    model = mujoco.MjModel.from_xml_string(xml + "</worldbody></mujoco>")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, height=240, width=320) as renderer:
        renderer.enable_depth_rendering()
        renderer.update_scene(data, camera="top")
        return renderer.render().copy()
