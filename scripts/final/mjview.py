"""MuJoCo rendering helpers for the desk scene."""
import numpy as np
import mujoco

NAVY = (0, 43, 59); SKY = (134, 203, 235); SKY700 = (53, 107, 130); ORANGE700 = (151, 76, 0); LIGHT = (204, 232, 246)


class View:
    def __init__(self, xml, w=1600, h=1200):
        self.m = mujoco.MjModel.from_xml_path(str(xml)); self.d = mujoco.MjData(self.m)
        m = self.m
        m.vis.global_.offwidth = max(w, 1920); m.vis.global_.offheight = max(h, 1200)
        m.vis.quality.offsamples = 8; m.vis.quality.shadowsize = 8192
        m.vis.headlight.ambient[:] = 0.35; m.vis.headlight.diffuse[:] = 0.45; m.vis.headlight.specular[:] = 0.1
        m.vis.map.znear = 0.01
        self.r = mujoco.Renderer(m, h, w); self.w, self.h = w, h
        self.cam = mujoco.MjvCamera(); self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.opt = mujoco.MjvOption()
        self.keys = {m.key(k).name: k for k in range(m.nkey)}
        self.arm_q = [m.jnt_qposadr[m.joint(f"J{i}").id] for i in range(1, 7)]
        self.saved_rgba = None

    def resize(self, w, h):
        self.r.close(); self.r = mujoco.Renderer(self.m, h, w); self.w, self.h = w, h

    def set(self, key="sit", q_deg=None):
        mujoco.mj_resetDataKeyframe(self.m, self.d, self.keys[key])
        if q_deg is not None:
            self.d.qpos[self.arm_q] = np.radians(q_deg)
        mujoco.mj_forward(self.m, self.d)

    def look(self, lookat, dist, az, el, ortho=False, fovy=None):
        self.cam.lookat[:] = lookat; self.cam.distance = dist; self.cam.azimuth = az; self.cam.elevation = el
        self.cam.orthographic = 1 if ortho else 0
        self.m.vis.global_.fovy = fovy if fovy else (1.2 if ortho else 40)

    def highlight(self, bodies, rgba):
        m = self.m
        if self.saved_rgba is None:
            self.saved_rgba = (m.geom_rgba.copy(), m.geom_matid.copy())
        for b in bodies:
            bid = m.body(b).id
            for g in range(m.ngeom):
                if m.geom_bodyid[g] == bid and m.geom_matid[g] >= 0 and m.mat(m.geom_matid[g]).name != "screen":
                    m.geom_matid[g] = -1; m.geom_rgba[g] = rgba

    def reset_colors(self):
        if self.saved_rgba is not None:
            self.m.geom_rgba[:], self.m.geom_matid[:] = self.saved_rgba; self.saved_rgba = None

    def render(self, extra=()):
        self.r.update_scene(self.d, self.cam, self.opt)
        sc = self.r.scene
        for kind, a, b, size, rgba in extra:
            if sc.ngeom >= sc.maxgeom:
                break
            g = sc.geoms[sc.ngeom]
            if kind == "line":
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array(rgba, np.float32))
                mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, size, np.asarray(a, float), np.asarray(b, float))
            else:
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([size, 0, 0]), np.asarray(a, float), np.eye(3).ravel(), np.array(rgba, np.float32))
            sc.ngeom += 1
        return self.r.render().copy()

    def site(self, name):
        return self.d.site_xpos[self.m.site(name).id].copy()
