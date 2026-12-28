"""Blender (Cycles) renders of the final exterior model. Geometry = STEP tessellation, unchanged.
Run: blender -b --python blender_render.py -- <mesh_dir> <results.json> <out_dir> [samples] [shot,shot,...]"""
import json, math, sys
import xml.etree.ElementTree as ET
from pathlib import Path
import bpy, bmesh
import numpy as np
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
from kin import fk, SOLIDS, SOLID_BODY, BODIES, JOINTS, REST, DESK_Z, CLAMP_INNER_Y, VARIANT

argv = sys.argv[sys.argv.index("--") + 1:]
MESH, RES, OUT = Path(argv[0]).resolve(), Path(argv[1]).resolve(), Path(argv[2]).resolve()
SAMPLES = int(argv[3]) if len(argv) > 3 else 256
ONLY = set(argv[4].split(",")) if len(argv) > 4 and argv[4] else None
OUT.mkdir(parents=True, exist_ok=True)
R = json.loads(RES.read_text(encoding="utf-8")); P = R["poses"]["clamp_inner_134"]
POSES = {"zero": [0.0] * 6, "rest": REST, "sit": P["sit"]["q_deg"], "stand": P["stand"]["q_deg"]}


def lin(hexs):
    c = [int(hexs[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c] + [1.0]


bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.render.engine = "CYCLES"
prefs = bpy.context.preferences.addons["cycles"].preferences
prefs.compute_device_type = "METAL" if sys.platform == "darwin" else "OPTIX"; prefs.get_devices()
for d in prefs.devices:
    d.use = d.type == prefs.compute_device_type
sc.cycles.device = "GPU"; sc.cycles.samples = SAMPLES; sc.cycles.use_denoising = True
sc.cycles.max_bounces = 8
sc.render.film_transparent = True
sc.view_settings.view_transform = "Standard"
try:
    sc.view_settings.look = "None"
except TypeError:
    pass
sc.view_settings.exposure = -1.05
sc.render.image_settings.file_format = "PNG"; sc.render.image_settings.color_mode = "RGBA"
sc.render.use_stamp = False
for attr in dir(sc.render):
    if attr.startswith("use_stamp_"):
        try:
            setattr(sc.render, attr, False)
        except Exception:
            pass


def node_mat(name, base, rough, metal=0.0, bump=0.0, emit=0.0, coat=0.0, bevel=0.0006):
    m = bpy.data.materials.new(name); m.use_nodes = True
    nt = m.node_tree; b = nt.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = base; b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    if name.startswith("Screen"):
        b.inputs["Specular IOR Level"].default_value = 0.3
    if coat:
        b.inputs["Coat Weight"].default_value = coat; b.inputs["Coat Roughness"].default_value = 0.08
    if emit:
        b.inputs["Emission Color"].default_value = base; b.inputs["Emission Strength"].default_value = emit
    nrm = None
    if bevel:
        bv = nt.nodes.new("ShaderNodeBevel"); bv.inputs["Radius"].default_value = bevel; bv.samples = 8; nrm = bv.outputs["Normal"]
    if bump:
        tc = nt.nodes.new("ShaderNodeTexCoord"); nz = nt.nodes.new("ShaderNodeTexNoise")
        nz.inputs["Scale"].default_value = 4000.0; nz.inputs["Detail"].default_value = 2.0
        nt.links.new(tc.outputs["Object"], nz.inputs["Vector"])
        bp = nt.nodes.new("ShaderNodeBump"); bp.inputs["Strength"].default_value = bump; bp.inputs["Distance"].default_value = 0.00002
        nt.links.new(nz.outputs["Fac"], bp.inputs["Height"])
        if nrm is not None:
            nt.links.new(nrm, bp.inputs["Normal"])
        nrm = bp.outputs["Normal"]
    if nrm is not None:
        nt.links.new(nrm, b.inputs["Normal"])
    return m


def brushed(name, hex_color, axis, roughness=0.36):
    """Model coordinates are mm. Stretch grain along the part or around the cap axis."""
    material = node_mat(name, lin(hex_color), roughness, metal=1.0)
    tree = material.node_tree
    nodes, link = tree.nodes, tree.links.new
    bs = nodes["Principled BSDF"]
    bs.inputs["Anisotropic"].default_value = 0.75
    coords = nodes.new("ShaderNodeTexCoord")
    if axis == "radial":
        tangent = nodes.new("ShaderNodeTangent")
        tangent.direction_type = "RADIAL"
        tangent.axis = "X"
        link(tangent.outputs[0], bs.inputs["Tangent"])
        center = nodes.new("ShaderNodeVectorMath")
        center.operation = "SUBTRACT"
        link(coords.outputs["Generated"], center.inputs[0])
        center.inputs[1].default_value = (0.5, 0.5, 0.5)
        radius = nodes.new("ShaderNodeVectorMath")
        radius.operation = "MULTIPLY"
        link(center.outputs[0], radius.inputs[0])
        radius.inputs[1].default_value = (0, 1, 1)
        length = nodes.new("ShaderNodeVectorMath")
        length.operation = "LENGTH"
        link(radius.outputs[0], length.inputs[0])
        grain, scale = length.outputs["Value"], 115.5
    else:
        tangent = nodes.new("ShaderNodeVectorTransform")
        tangent.vector_type = "VECTOR"
        tangent.convert_from = "OBJECT"
        tangent.convert_to = "WORLD"
        tangent.inputs["Vector"].default_value = tuple(float(i == axis) for i in "xyz")
        link(tangent.outputs[0], bs.inputs["Tangent"])
        stretch = nodes.new("ShaderNodeVectorMath")
        stretch.operation = "MULTIPLY"
        link(coords.outputs["Object"], stretch.inputs[0])
        stretch.inputs[1].default_value = tuple(0.0035 if i == axis else 1.5 for i in "xyz")
        grain, scale = stretch.outputs[0], 1.0
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = 3
    link(grain, noise.inputs["Vector"])
    variation = nodes.new("ShaderNodeMapRange")
    for key, value in (("From Min", 0.3), ("From Max", 0.7), ("To Min", roughness - 0.05), ("To Max", roughness + 0.08)):
        variation.inputs[key].default_value = value
    link(noise.outputs[0], variation.inputs["Value"])
    link(variation.outputs[0], bs.inputs["Roughness"])
    return material


model = ET.parse(HERE.parents[1] / "models/final/monitor_arm.xml")
CMF = {g.attrib["name"]: g.attrib["material"] for g in model.findall(".//geom[@mesh]")}
MAT = {
    "white": node_mat("Status_LED", lin("ECEDEC"), 0.45),
    "graphite": brushed("Graphite", "6A6D71", "x"),
    "silver": brushed("Silver", "C4C7CA", "x"),
    "matte_black": node_mat("Black_Matte", lin("17181A"), 0.45, 0.08, bump=0.15),
    "rubber": node_mat("Rubber", lin("17181A"), 0.8),
    "steel": node_mat("Steel", lin("B9BEC3"), 0.3, 0.9),
    "screen": node_mat("Screen_Black", lin("060708"), 0.2, bevel=0),
    "glass": node_mat("Sensor_Glass", lin("1B1D1F"), 0.1, bevel=0),
    "black": node_mat("Lens", lin("050606"), 0.1, bevel=0),
}

# Match the direction of brushing to the moving part, independently of pose.
grain = {
    "J1_Column": "z", "Link1": "z", "Link2": "y", "Monitor_Shell": "x",
    **{part: "radial" for part in CMF if part.startswith("Cap_")},
}
for part, axis in grain.items():
    MAT[part] = brushed(part, "C4C7CA" if CMF[part] == "silver" else "6A6D71", axis,
                        0.46 if part == "Monitor_Shell" else 0.36)

S = Matrix.Diagonal((0.001, 0.001, 0.001, 1.0))
objs, verts = {}, {}
for b in BODIES:
    for s in SOLIDS[b]:
        bpy.ops.wm.stl_import(filepath=str(MESH / f"{s}.stl"))
        o = bpy.context.selected_objects[0]; o.name = s
        me = o.data
        bm = bmesh.new(); bm.from_mesh(me); bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4); bm.to_mesh(me); bm.free()
        for p in me.polygons:
            p.use_smooth = True
        me.set_sharp_from_angle(angle=math.radians(35))
        me.materials.append(MAT.get(s, MAT[CMF[s]]))
        objs[s] = o
        vv = np.array([v.co[:] for v in me.vertices]); verts[s] = vv[:: max(1, len(vv) // 1500)]


def box(name, size, center, mat):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=center); o = bpy.context.active_object; o.name = name
    o.scale = size; o.data.materials.append(mat); return o


# desk (m): top z = DESK_Z, back edge at clamp inner face, 1500 x 700 x 30, legs 40 x 40
wood = bpy.data.materials.new("Desk_Oak"); wood.use_nodes = True; nt = wood.node_tree; bs = nt.nodes["Principled BSDF"]
tc = nt.nodes.new("ShaderNodeTexCoord"); mp = nt.nodes.new("ShaderNodeMapping"); mp.inputs["Scale"].default_value = (1.0, 40.0, 1.0)
wv = nt.nodes.new("ShaderNodeTexNoise"); wv.inputs["Scale"].default_value = 6.0; wv.inputs["Detail"].default_value = 8.0; wv.inputs["Distortion"].default_value = 0.6
cr = nt.nodes.new("ShaderNodeValToRGB"); cr.color_ramp.elements[0].color = lin("8A6A4E"); cr.color_ramp.elements[1].color = lin("AF9070")
nt.links.new(tc.outputs["Generated"], mp.inputs["Vector"]); nt.links.new(mp.outputs["Vector"], wv.inputs["Vector"])
nt.links.new(wv.outputs["Fac"], cr.inputs["Fac"]); nt.links.new(cr.outputs["Color"], bs.inputs["Base Color"])
bs.inputs["Roughness"].default_value = 0.55; bs.inputs["Coat Weight"].default_value = 0.08; bs.inputs["Coat Roughness"].default_value = 0.25
legm = node_mat("Desk_Leg_Graphite", lin("3A3D40"), 0.45, 0.6, bevel=0.001)
dk = 0.001
desk_top = DESK_Z * dk; back = CLAMP_INNER_Y * dk
box("Desk_Top", (1.5, 0.7, 0.03), (0, back - 0.35, desk_top - 0.015), wood)
for sx in (-1, 1):
    for y in (back - 0.04, back - 0.66):
        box("Desk_Leg", (0.04, 0.04, 0.69), (sx * 0.71, y, desk_top - 0.03 - 0.345), legm)
floor_z = desk_top - 0.72
bpy.ops.mesh.primitive_plane_add(size=40, location=(0, 0, floor_z)); fl = bpy.context.active_object; fl.name = "Floor"
fl.is_shadow_catcher = True

# world + lights
w = bpy.data.worlds.new("Studio"); sc.world = w; w.use_nodes = True
w.node_tree.nodes["Background"].inputs["Color"].default_value = (0.82, 0.84, 0.86, 1); w.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.3


def area(name, loc, target, size, power, color=(1, 1, 1)):
    ld = bpy.data.lights.new(name, "AREA"); ld.size = size; ld.energy = power; ld.color = color; ld.shape = "DISK"
    o = bpy.data.objects.new(name, ld); sc.collection.objects.link(o); o.location = loc
    d = Vector(target) - Vector(loc); o.rotation_euler = d.to_track_quat("-Z", "Y").to_euler(); return o


LIGHTS = [area("Key", (1.4, -2.4, 2.2), (0, -0.1, 0.35), 2.2, 420),
          area("Fill", (-2.4, -1.0, 1.2), (0, -0.1, 0.35), 2.5, 90, (0.95, 0.97, 1.0)),
          area("Rim", (-0.8, 2.4, 2.0), (0, 0, 0.4), 1.6, 300),
          area("Top", (0, -0.2, 3.2), (0, -0.1, 0.3), 3.0, 140)]

cam_data = bpy.data.cameras.new("Cam"); cam = bpy.data.objects.new("Cam", cam_data); sc.collection.objects.link(cam); sc.camera = cam
cam_data.sensor_fit = "VERTICAL"; cam_data.sensor_height = 24.0; cam_data.clip_start = 0.01


def set_pose(q):
    T = fk(q)
    for s, o in objs.items():
        o.matrix_world = S @ Matrix(T[SOLID_BODY[s]].tolist())
    return T


def world_points(T, solids, near=None, radius=None):
    pts = []
    for s in solids:
        M = T[SOLID_BODY[s]]; p = verts[s] @ M[:3, :3].T + M[:3, 3]
        if near is not None:
            p = p[np.linalg.norm(p - near, axis=1) < radius]
        pts.append(p)
    return np.vstack(pts) * 0.001


def frame(pts, direction, lens, aspect, margin=0.10, target=None):
    cam_data.lens = lens
    c = (pts.min(0) + pts.max(0)) / 2 if target is None else np.asarray(target)
    dvec = np.asarray(direction, float); dvec /= np.linalg.norm(dvec)
    tv = math.tan(math.atan(12.0 / lens)) * (1 - margin); th = tv * aspect
    fwd = Vector((-dvec).tolist()); q = fwd.to_track_quat("-Z", "Y"); Rm = q.to_matrix()
    right, up = np.array(Rm.col[0]), np.array(Rm.col[1])
    lo, hi = 0.05, 50.0
    for _ in range(60):
        dist = (lo + hi) / 2; pos = c + dvec * dist; rel = pts - pos
        z = rel @ np.array(fwd); x = rel @ right; y = rel @ up
        ok = np.all(z > 0.01) and np.all(np.abs(x / z) <= th) and np.all(np.abs(y / z) <= tv)
        hi, lo = (dist, lo) if ok else (hi, dist)
    pos = c + dvec * hi
    cam.location = Vector(pos.tolist()); cam.rotation_euler = q.to_euler()


def dir_from(az, el):
    a, e = math.radians(az), math.radians(el)
    return [math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]


ALL = [s for b in BODIES for s in SOLIDS[b]]
EXPOSURE = {"A_closeup_wrist": -1.75}
J = {n: np.asarray(o, float) for n, _, o, *_ in JOINTS}
# az measured from +x toward +y; monitor faces -y (user side)
# One render per view. Accept the old B filters as aliases for the A filenames.
ALIASES = {"B_front34": "A_front34", "B_side": "A_side"}
if ONLY:
    ONLY = {ALIASES.get(name, name) for name in ONLY}
SHOTS = [
    ("A_front34", "zero", dir_from(-35, 24), 70, None, None),
    ("A_back34", "zero", dir_from(125, 20), 70, None, None),
    ("A_side", "zero", dir_from(180, 4), 85, None, None),
    ("A_rest34", "rest", dir_from(-50, 22), 70, None, None),
    ("A_sit34", "sit", dir_from(-22, 12), 70, None, None),
    ("A_stand34", "stand", dir_from(-22, 10), 70, None, None),
    ("A_closeup_J2", "zero", dir_from(-40, 16), 100, "J2", 150),
    ("A_closeup_J3", "zero", dir_from(-35, 14), 100, "J3", 230),
    ("A_closeup_wrist", "zero", dir_from(135, 18), 100, "J5", 170),
]
for name, pose, d, lens, jn, rad in SHOTS:
    if ONLY and name not in ONLY:
        continue
    T = set_pose(POSES[pose])
    sc.view_settings.exposure = EXPOSURE.get(name, -1.05)
    if jn:
        k = [n for n, *_ in JOINTS].index(jn); Tj = T[["base"] + BODIES[1:]][k] if False else T[BODIES[k + 1]]
        centre = (Tj[:3, :3] @ J[jn] + Tj[:3, 3])
        pts = world_points(T, ALL, centre, rad)
        target = centre * 0.001
    else:
        pts = world_points(T, ALL); target = None
    for tag, (W, H) in (("16x9", (1920, 1080)), ("4x3", (1600, 1200))):
        sc.render.resolution_x, sc.render.resolution_y = W, H; sc.render.resolution_percentage = 100
        frame(pts, d, lens, W / H, margin=0.06 if jn else 0.10, target=target)
        sc.render.filepath = str(OUT / f"raw_{VARIANT}_{name}_{tag}.png")
        bpy.ops.render.render(write_still=True)
        print("rendered", name, tag, flush=True)
