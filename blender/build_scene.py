"""Blender 장면 생성·저장·렌더 스크립트(모니터암 v3). 작성 최현준.

blender/scene_v3_poses.json을 읽어 MuJoCo 좌표(z 위, m 단위) 그대로 Blender 장면을 만들고,
5개 자세(sit, lean, recline, stand, head_forward)를 시간축 키프레임(1~5 프레임)으로 배치한다.
blender/monitor_arm_v3.blend를 저장하고, EEVEE로 10장(자세 5개 x side/persp)과
한 장에 모은 docs/img/blender_v3_grid.png를 렌더한다.

사용:
  /opt/homebrew/bin/blender -b -P blender/build_scene.py
  /opt/homebrew/bin/blender -b -P blender/build_scene.py -- --no-render
"""
import argparse
import json
import math
import struct
import sys
import zlib
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_JSON = ROOT / "blender/scene_v3_poses.json"
DEFAULT_BLEND = ROOT / "blender/monitor_arm_v3.blend"
DEFAULT_IMG_DIR = ROOT / "docs/img"

# 간단한 5x7 비트맵 글꼴(그리드 라벨용, 외부 패키지 불필요)
FONT_5X7 = {
    " ": [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
    "+": [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
    "-": [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
    ",": [0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x08],
    "_": [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
    ".": [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
    "(": [0x04, 0x08, 0x10, 0x10, 0x10, 0x08, 0x04],
    ")": [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
    "/": [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
    "0": [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
    "1": [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
    "2": [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
    "3": [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
    "4": [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
    "5": [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
    "6": [0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E],
    "7": [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
    "8": [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
    "9": [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E],
    "A": [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
    "B": [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
    "C": [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
    "D": [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
    "E": [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
    "F": [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
    "G": [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
    "H": [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
    "I": [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
    "J": [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
    "K": [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
    "L": [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
    "M": [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
    "N": [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
    "O": [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
    "P": [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
    "Q": [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
    "R": [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
    "S": [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
    "T": [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
    "U": [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
    "V": [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
    "W": [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
    "X": [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
    "Y": [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
    "Z": [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
}


def parse_args():
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []
    p = argparse.ArgumentParser(description="MuJoCo JSON -> Blender v3 장면 생성 및 렌더")
    p.add_argument("--json", type=Path, default=DEFAULT_JSON)
    p.add_argument("--out-blend", type=Path, default=DEFAULT_BLEND)
    p.add_argument("--out-img-dir", type=Path, default=DEFAULT_IMG_DIR)
    p.add_argument("--no-render", action="store_true")
    p.add_argument("--samples", type=int, default=32)
    return p.parse_args(argv)


def find_node(node_tree, node_type):
    for node in node_tree.nodes:
        if node.type == node_type:
            return node
    return None


def make_material(
    name,
    color,
    roughness=0.5,
    metallic=0.0,
    alpha=1.0,
    emission_color=None,
    emission_strength=0.0,
    backface_culling=False,
):
    mat = bpy.data.materials.new(name=name)
    nt = mat.node_tree
    bsdf = find_node(nt, "BSDF_PRINCIPLED")
    if bsdf is None:
        nt.nodes.clear()
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

    bsdf.inputs["Base Color"].default_value = (color[0], color[1], color[2], 1.0)
    bsdf.inputs["Roughness"].default_value = roughness
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Alpha"].default_value = alpha
    if emission_color is not None and emission_strength > 0.0:
        bsdf.inputs["Emission Color"].default_value = (
            emission_color[0],
            emission_color[1],
            emission_color[2],
            1.0,
        )
        bsdf.inputs["Emission Strength"].default_value = emission_strength

    if alpha < 1.0:
        if hasattr(mat, "surface_render_method"):
            mat.surface_render_method = "BLENDED"
        mat.use_backface_culling = backface_culling
    return mat


def create_materials():
    return {
        "desk": make_material("mat_desk_wood", (0.40, 0.23, 0.10), roughness=0.62),
        "floor": make_material("mat_floor_light", (0.54, 0.55, 0.57), roughness=0.85),
        "arm_link": make_material("mat_arm_dark", (0.055, 0.065, 0.08), roughness=0.38, metallic=0.35),
        "arm_joint": make_material("mat_arm_joint", (0.14, 0.16, 0.20), roughness=0.32, metallic=0.55),
        "monitor_body": make_material("mat_monitor_black", (0.015, 0.015, 0.02), roughness=0.42),
        "monitor_screen": make_material(
            "mat_monitor_screen",
            (0.04, 0.22, 0.68),
            roughness=0.22,
            emission_color=(0.04, 0.22, 0.68),
            emission_strength=0.08,
        ),
        "sensor": make_material("mat_sensor_teal", (0.05, 0.55, 0.60), roughness=0.30, metallic=0.2, emission_color=(0.1, 0.9, 0.95), emission_strength=0.6),
        "spring": make_material("mat_spring_orange", (0.95, 0.45, 0.05), roughness=0.35, metallic=0.4, emission_color=(1.0, 0.5, 0.1), emission_strength=1.2),
        "ray_wall": make_material("mat_ray_wall", (0.1, 0.9, 1.0), emission_color=(0.1, 0.9, 1.0), emission_strength=6.0),
        "ray_item": make_material("mat_ray_item", (1.0, 0.85, 0.1), emission_color=(1.0, 0.85, 0.1), emission_strength=6.0),
        "person": make_material(
            "mat_person_translucent",
            (0.16, 0.36, 0.56),
            roughness=0.45,
            alpha=0.45,
            backface_culling=True,
        ),
        "person_face": make_material(
            "mat_person_face",
            (0.08, 0.12, 0.18),
            roughness=0.40,
            alpha=0.65,
            backface_culling=True,
        ),
        "chair": make_material("mat_chair", (0.12, 0.13, 0.16), roughness=0.72),
        "item_mug": make_material("mat_item_mug", (0.82, 0.81, 0.77), roughness=0.25),
        "item_laptop": make_material("mat_item_laptop", (0.36, 0.38, 0.42), roughness=0.35, metallic=0.60),
        "item_speaker": make_material("mat_item_speaker", (0.04, 0.04, 0.05), roughness=0.50),
        "item_keyboard": make_material("mat_item_keyboard", (0.13, 0.14, 0.16), roughness=0.55),
        "clamp_mark": make_material("mat_clamp_mark", (0.72, 0.14, 0.09), roughness=0.45),
    }


def pick_material_key(geom):
    name = geom["name"]
    body = geom["body"]
    if name == "floor":
        return "floor"
    if name == "clamp_mark":
        return "clamp_mark"
    if body == "desk":
        return "desk"
    if body.startswith("chair"):
        return "chair"
    if name == "monitor_body":
        return "monitor_body"
    if name == "monitor_screen":
        return "monitor_screen"
    if name in ("cam_post", "tof_item_bracket"):
        return "sensor"
    if body in ("arm_base", "j1_link", "j2_link", "j3_link", "j4_wrist", "j5_wrist", "monitor_mount"):
        if "housing" in name or "hub" in name:
            return "arm_joint"
        return "arm_link"
    if body.startswith("person_user"):
        if any(tok in name for tok in ("pupil", "eyeball", "nose")):
            return "person_face"
        return "person"
    if name == "item_mug_geom":
        return "item_mug"
    if name == "item_laptop_geom":
        return "item_laptop"
    if name == "item_speaker_geom":
        return "item_speaker"
    if name == "item_keyboard_geom":
        return "item_keyboard"
    return "arm_link"


def pick_collection_key(geom):
    body = geom["body"]
    if body in ("world", "desk"):
        return "Environment"
    if body.startswith("item_"):
        return "Desk_Items"
    if body.startswith("chair"):
        return "Chair"
    if body.startswith("person_user"):
        return "Person"
    if body == "monitor":
        return "Monitor"
    return "Monitor_Arm_v3"


def build_capsule_mesh(name, radius, half_length, segments=48, rings=12):
    """MuJoCo capsule(local z축, 원기둥 반길이 half_length + 양끝 반구 radius)을 정확한 치수로 만든다."""
    bm = bmesh.new()

    ring_verts = []
    # 아래 반구: phi in (-pi/2, 0], 극점 제외
    for i in range(1, rings + 1):
        phi = -0.5 * math.pi + (0.5 * math.pi) * (i / rings)
        r = radius * math.cos(phi)
        z = -half_length + radius * math.sin(phi)
        ring = []
        for s in range(segments):
            th = 2.0 * math.pi * s / segments
            ring.append(bm.verts.new((r * math.cos(th), r * math.sin(th), z)))
        ring_verts.append(ring)

    # 위 반구: phi in [0, pi/2), 극점 제외
    for i in range(0, rings):
        phi = (0.5 * math.pi) * (i / rings)
        r = radius * math.cos(phi)
        z = half_length + radius * math.sin(phi)
        ring = []
        for s in range(segments):
            th = 2.0 * math.pi * s / segments
            ring.append(bm.verts.new((r * math.cos(th), r * math.sin(th), z)))
        ring_verts.append(ring)

    bot_pole = bm.verts.new((0.0, 0.0, -half_length - radius))
    top_pole = bm.verts.new((0.0, 0.0, half_length + radius))

    # 아래 극점 삼각형
    first_ring = ring_verts[0]
    for s in range(segments):
        s_next = (s + 1) % segments
        bm.faces.new((bot_pole, first_ring[s_next], first_ring[s]))

    # 링 사이 사각형
    for r_idx in range(len(ring_verts) - 1):
        r0 = ring_verts[r_idx]
        r1 = ring_verts[r_idx + 1]
        for s in range(segments):
            s_next = (s + 1) % segments
            bm.faces.new((r0[s], r0[s_next], r1[s_next], r1[s]))

    # 위 극점 삼각형
    last_ring = ring_verts[-1]
    for s in range(segments):
        s_next = (s + 1) % segments
        bm.faces.new((last_ring[s], last_ring[s_next], top_pole))

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for poly in mesh.polygons:
        poly.use_smooth = True
    return mesh


def build_geom_mesh(geom, meshes_data):
    name = geom["name"]
    gtype = geom["type"]
    size = geom["size"]

    if gtype == "mesh":
        mdata = meshes_data[geom["mesh"]]
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(mdata["vertices"], [], mdata["faces"])
        mesh.update()
        return mesh

    if gtype == "capsule":
        return build_capsule_mesh(name, radius=size[0], half_length=size[1])

    bm = bmesh.new()
    if gtype == "box":
        bmesh.ops.create_cube(bm, size=1.0)
        sx, sy, sz = 2.0 * size[0], 2.0 * size[1], 2.0 * size[2]
        bmesh.ops.scale(bm, vec=(sx, sy, sz), verts=bm.verts)
        smooth_mode = "flat"
    elif gtype == "cylinder":
        bmesh.ops.create_cone(
            bm,
            cap_ends=True,
            cap_tris=False,
            segments=48,
            radius1=size[0],
            radius2=size[0],
            depth=2.0 * size[1],
        )
        smooth_mode = "cylinder"
    elif gtype == "sphere":
        bmesh.ops.create_uvsphere(bm, u_segments=48, v_segments=24, radius=size[0])
        smooth_mode = "smooth"
    elif gtype == "plane":
        sx = size[0] if size[0] > 0 else 4.0
        sy = size[1] if size[1] > 0 else 4.0
        v0 = bm.verts.new((-sx, -sy, 0.0))
        v1 = bm.verts.new((sx, -sy, 0.0))
        v2 = bm.verts.new((sx, sy, 0.0))
        v3 = bm.verts.new((-sx, sy, 0.0))
        bm.faces.new((v0, v1, v2, v3))
        smooth_mode = "flat"
    else:
        bm.free()
        raise ValueError(f"지원하지 않는 geom 종류: {gtype}")

    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()

    if smooth_mode == "smooth":
        for poly in mesh.polygons:
            poly.use_smooth = True
    elif smooth_mode == "cylinder":
        for poly in mesh.polygons:
            poly.use_smooth = abs(poly.normal.z) < 0.5
    return mesh


def set_constant_interpolation(obj):
    if not obj.animation_data or not obj.animation_data.action:
        return
    act = obj.animation_data.action
    if hasattr(act, "layers"):
        for layer in act.layers:
            for strip in layer.strips:
                for cb in strip.channelbags:
                    for fc in cb.fcurves:
                        for kp in fc.keyframe_points:
                            kp.interpolation = "CONSTANT"
    elif hasattr(act, "fcurves"):
        for fc in act.fcurves:
            for kp in fc.keyframe_points:
                kp.interpolation = "CONSTANT"


def point_at(obj, location, target):
    obj.location = Vector(location)
    direction = Vector(target) - Vector(location)
    obj.rotation_mode = "QUATERNION"
    obj.rotation_quaternion = direction.to_track_quat("-Z", "Y")


def setup_world_and_lights(scene, col):
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    bg = find_node(world.node_tree, "BACKGROUND")
    if bg is not None:
        bg.inputs["Color"].default_value = (0.58, 0.60, 0.63, 1.0)
        bg.inputs["Strength"].default_value = 0.28

    lights = [
        ("light_key", "AREA", (-1.8, -2.0, 2.7), (0.0, 0.0, 1.0), 175.0, 2.0, (1.0, 0.98, 0.95)),
        ("light_fill", "AREA", (2.4, -1.4, 2.2), (0.0, -0.1, 1.0), 85.0, 2.4, (0.94, 0.97, 1.0)),
        ("light_top", "AREA", (-0.3, 0.15, 2.8), (-0.1, 0.1, 0.9), 45.0, 1.6, (1.0, 1.0, 1.0)),
    ]
    for name, ltype, loc, target, energy, size, color in lights:
        ldata = bpy.data.lights.new(name=name, type=ltype)
        ldata.energy = energy
        ldata.color = color
        if ltype == "AREA":
            ldata.size = size
        lobj = bpy.data.objects.new(name=name, object_data=ldata)
        col.objects.link(lobj)
        point_at(lobj, loc, target)


def setup_cameras(col):
    # 옆(+x 쪽에서): 전체 자세(앉기~서기)와 간격이 한눈에 보이게
    cam_side_data = bpy.data.cameras.new("cam_side")
    cam_side_data.lens = 42.0
    cam_side_data.clip_start = 0.05
    cam_side_data.clip_end = 50.0
    cam_side = bpy.data.objects.new("cam_side", cam_side_data)
    col.objects.link(cam_side)
    point_at(cam_side, (4.20, -0.18, 1.02), (0.0, -0.18, 0.94))

    # 비스듬히(앞 왼쪽 위): -x(팔 쪽), -y(사용자 앞), +z(위)에서 팔·모니터·웹캠·사람을 함께 봄
    cam_persp_data = bpy.data.cameras.new("cam_persp")
    cam_persp_data.lens = 35.0
    cam_persp_data.clip_start = 0.05
    cam_persp_data.clip_end = 50.0
    cam_persp = bpy.data.objects.new("cam_persp", cam_persp_data)
    col.objects.link(cam_persp)
    point_at(cam_persp, (-2.50, -2.00, 2.15), (-0.06, -0.10, 1.06))

    # 가까이(앞 왼쪽): 팔 관절·기둥·ToF 받침·스프링 고리가 크게 보이게
    cam_close_data = bpy.data.cameras.new("cam_close")
    cam_close_data.lens = 40.0
    cam_close_data.clip_start = 0.05
    cam_close_data.clip_end = 50.0
    cam_close = bpy.data.objects.new("cam_close", cam_close_data)
    col.objects.link(cam_close)
    point_at(cam_close, (-1.55, -0.95, 1.55), (-0.20, 0.10, 1.05))

    return {"side": cam_side, "persp": cam_persp, "close": cam_close}


def write_png(path, rgb):
    """RGB uint8 배열(H, W, 3)을 PNG로 저장한다."""
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        body = tag + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b"")
    )
    Path(path).write_bytes(png)


def load_png_rgb_uint8(path):
    """Blender Image API로 PNG를 읽어 top-down (H, W, 3) uint8 배열로 돌려준다."""
    img = bpy.data.images.load(str(path), check_existing=False)
    w, h = img.size
    buf = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(buf)
    bpy.data.images.remove(img)
    arr = buf.reshape(h, w, 4)[::-1, :, :3]
    return np.clip(np.rint(arr * 255.0), 0, 255).astype(np.uint8)


def draw_text(canvas, x0, y0, text, color=(240, 244, 248), scale=2):
    h, w, _ = canvas.shape
    cx = x0
    for ch in text.upper():
        rows = FONT_5X7.get(ch, FONT_5X7[" "])
        for ry, bits in enumerate(rows):
            for rx in range(5):
                if bits & (1 << (4 - rx)):
                    py0 = y0 + ry * scale
                    px0 = cx + rx * scale
                    py1 = min(h, py0 + scale)
                    px1 = min(w, px0 + scale)
                    if py0 < h and px0 < w:
                        canvas[py0:py1, px0:px1] = color
        cx += 6 * scale


def build_grid_image(poses, img_dir, out_path):
    """5개 자세 x 2개 각도(persp, side)를 5행 2열 한 장으로 합친다."""
    tile_w, tile_h = 640, 360
    bar_h = 28
    pad = 12
    cols = 2
    rows = len(poses)

    grid_w = pad + cols * (tile_w + pad)
    grid_h = pad + rows * (bar_h + tile_h + pad)
    canvas = np.full((grid_h, grid_w, 3), 28, dtype=np.uint8)

    for r_idx, pose in enumerate(poses):
        pname = pose["name"]
        dist_mm = round(pose["dist_m"] * 1000.0)
        gaze_deg = round(pose.get("gaze_deg", 0.0))
        gaze_str = f"{gaze_deg:+d}DEG" if gaze_deg != 0 else "0DEG"
        basis_str = "GAZE" if pose.get("basis") == "시선" else "LEVEL"
        if pose.get("reference"):
            basis_str += " REF"
        for c_idx, view in enumerate(("persp", "side")):
            src = img_dir / f"blender_v3_{pname}_{view}.png"
            rgb = load_png_rgb_uint8(src)
            # 1280x720 -> 640x360 (2x2 평균 다운샘플)
            small = (
                rgb.reshape(tile_h, 2, tile_w, 2, 3)
                .astype(np.uint16)
                .mean(axis=(1, 3))
                .astype(np.uint8)
            )
            x0 = pad + c_idx * (tile_w + pad)
            y0 = pad + r_idx * (bar_h + tile_h + pad)
            canvas[y0 : y0 + bar_h, x0 : x0 + tile_w] = (42, 46, 54)
            label = f"{r_idx + 1}. {pname} - {view} ({dist_mm}mm, {gaze_str}, {basis_str})"
            draw_text(canvas, x0 + 10, y0 + 7, label, color=(238, 242, 248), scale=2)
            canvas[y0 + bar_h : y0 + bar_h + tile_h, x0 : x0 + tile_w] = small

    write_png(out_path, canvas)
    print(f"그리드 저장: {out_path} ({grid_w}x{grid_h})")


def key_transform(obj, transforms):
    """(frame, pos, quaternion, scale) 목록으로 상수 보간 키프레임을 넣는다. 모두 같으면 키프레임 없이 둔다."""
    obj.rotation_mode = "QUATERNION"
    first = transforms[0]
    static = all((p - first[1]).length < 1e-9 and r.rotation_difference(first[2]).angle < 1e-9 and (s - first[3]).length < 1e-9
                 for _, p, r, s in transforms[1:])
    if static:
        obj.location, obj.rotation_quaternion, obj.scale = first[1], first[2], first[3]
        return
    for frame, pos, rot, scl in transforms:
        obj.location, obj.rotation_quaternion, obj.scale = pos, rot, scl
        obj.keyframe_insert(data_path="location", frame=frame)
        obj.keyframe_insert(data_path="rotation_quaternion", frame=frame)
        obj.keyframe_insert(data_path="scale", frame=frame)
    set_constant_interpolation(obj)


def unit_cylinder_mesh(name, radius):
    """길이 1 m, local z축 방향 원기둥(가운데가 원점). 광선·기둥 표시에 scale z로 길이를 준다."""
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=16, radius1=radius, radius2=radius, depth=1.0)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def add_sensor_and_spring_objects(data, poses, collections, materials):
    """D06-4 PR-C: MuJoCo geom에 없는 표시물을 더한다. ToF 광선 2개(자세마다 길이·방향), 베이스 카메라 표시(원뿔), J2·J3 균형 스프링 고리(조절형 스프링 등가)."""
    col = collections["Sensors"]
    # ToF 광선
    for rname, mkey in (("tof_wall", "ray_wall"), ("tof_item", "ray_item")):
        obj = bpy.data.objects.new(f"ray_{rname}", unit_cylinder_mesh(f"ray_{rname}", 0.004))
        obj.data.materials.append(materials[mkey])
        col.objects.link(obj)
        trs = []
        for pose in poses:
            r = pose["sensors"]["rays"][rname]
            o, dvec, ln = Vector(r["origin"]), Vector(r["dir"]).normalized(), r["length"]
            rot = Vector((0.0, 0.0, 1.0)).rotation_difference(dvec)
            trs.append((pose["frame"], o + dvec * ln / 2.0, rot, Vector((1.0, 1.0, ln))))
        key_transform(obj, trs)
        # 광선 끝점 표시(작은 공)
        dot = bpy.data.objects.new(f"hit_{rname}", bpy.data.meshes.new(f"hit_{rname}"))
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=12, v_segments=8, radius=0.012)
        bm.to_mesh(dot.data)
        bm.free()
        dot.data.materials.append(materials[mkey])
        col.objects.link(dot)
        dot.rotation_mode = "QUATERNION"
        trs = []
        for pose in poses:
            r = pose["sensors"]["rays"][rname]
            trs.append((pose["frame"], Vector(r["origin"]) + Vector(r["dir"]).normalized() * r["length"], Matrix.Identity(3).to_quaternion(), Vector((1, 1, 1))))
        key_transform(dot, trs)
    # 베이스 카메라(고정): 원뿔 끝이 렌즈, 시선 방향(-z)으로 열린다
    cam = poses[0]["sensors"]["cam_base"]
    cone = bpy.data.objects.new("cam_base_marker", bpy.data.meshes.new("cam_base_marker"))
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=20, radius1=0.0, radius2=0.035, depth=0.06)
    bm.to_mesh(cone.data)
    bm.free()
    cone.data.materials.append(materials["sensor"])
    col.objects.link(cone)
    cm = Matrix(cam["xmat"])
    fwd = -cm.col[2]                     # 카메라는 -z를 본다
    cone.rotation_mode = "QUATERNION"
    cone.rotation_quaternion = Vector((0.0, 0.0, 1.0)).rotation_difference(fwd)   # 원뿔 +z(넓은 쪽)가 시선 방향
    cone.location = Vector(cam["pos"]) + fwd * 0.03
    # 균형 스프링 고리: J2·J3 하우징 geom과 같이 움직이는 주황 고리(스프링 등가, 실제 기구는 확인 필요)
    for gname in ("j2_housing", "j3_housing"):
        g = next(x for x in data["geoms"] if x["name"] == gname)
        radius = g["size"][0] + 0.016
        bm = bmesh.new()
        n_major, n_minor, minor = 40, 8, 0.007
        verts = []
        for i in range(n_major):
            a = 2 * math.pi * i / n_major
            ring = []
            for j in range(n_minor):
                b = 2 * math.pi * j / n_minor
                rr = radius + minor * math.cos(b)
                ring.append(bm.verts.new((rr * math.cos(a), rr * math.sin(a), minor * math.sin(b))))
            verts.append(ring)
        for i in range(n_major):
            for j in range(n_minor):
                bm.faces.new((verts[i][j], verts[(i + 1) % n_major][j], verts[(i + 1) % n_major][(j + 1) % n_minor], verts[i][(j + 1) % n_minor]))
        mesh = bpy.data.meshes.new(f"spring_{gname}")
        bm.to_mesh(mesh)
        bm.free()
        obj = bpy.data.objects.new(f"spring_{gname[:2]}", mesh)
        obj.data.materials.append(materials["spring"])
        col.objects.link(obj)
        trs, prev = [], None
        for pose in poses:
            tf = pose["geom_transforms"][gname]
            rot = Matrix(tf["xmat"]).to_quaternion()
            if prev is not None and rot.dot(prev) < 0.0:
                rot = -rot
            prev = rot
            trs.append((pose["frame"], Vector(tf["pos"]), rot, Vector((1, 1, 1))))
        key_transform(obj, trs)


def build_scene(args):
    data = json.loads(args.json.read_text(encoding="utf8"))
    geoms = data["geoms"]
    meshes_data = data.get("meshes", {})
    poses = data["poses"]

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0
    scene.frame_start = 1
    scene.frame_end = len(poses)

    # 컬렉션 정리
    collections = {}
    for cname in ("Environment", "Desk_Items", "Chair", "Person", "Monitor_Arm_v3", "Monitor", "Sensors", "Cameras_Lights"):
        col = bpy.data.collections.new(cname)
        scene.collection.children.link(col)
        collections[cname] = col

    materials = create_materials()
    setup_world_and_lights(scene, collections["Cameras_Lights"])
    cameras = setup_cameras(collections["Cameras_Lights"])
    scene.camera = cameras["persp"]

    # 타임라인 마커(자세 이름)
    for pose in poses:
        scene.timeline_markers.new(pose["name"], frame=pose["frame"])

    # 모든 geom 생성 및 키프레임 배치
    for geom in geoms:
        mesh = build_geom_mesh(geom, meshes_data)
        obj = bpy.data.objects.new(geom["name"], mesh)
        obj.rotation_mode = "QUATERNION"
        obj.data.materials.append(materials[pick_material_key(geom)])
        collections[pick_collection_key(geom)].objects.link(obj)

        # 자세별 변환 확인(정적 물체는 키프레임 생략)
        transforms = []
        prev_q = None
        for pose in poses:
            tf = pose["geom_transforms"][geom["name"]]
            pos = Vector(tf["pos"])
            rot = Matrix(tf["xmat"]).to_quaternion()
            if prev_q is not None and rot.dot(prev_q) < 0.0:
                rot = -rot
            prev_q = rot
            transforms.append((pose["frame"], pos, rot))

        is_static = all(
            (pos - transforms[0][1]).length < 1e-9
            and rot.rotation_difference(transforms[0][2]).angle < 1e-9
            for _, pos, rot in transforms[1:]
        )

        if is_static:
            obj.location = transforms[0][1]
            obj.rotation_quaternion = transforms[0][2]
        else:
            for frame, pos, rot in transforms:
                obj.location = pos
                obj.rotation_quaternion = rot
                obj.keyframe_insert(data_path="location", frame=frame)
                obj.keyframe_insert(data_path="rotation_quaternion", frame=frame)
            set_constant_interpolation(obj)

    add_sensor_and_spring_objects(data, poses, collections, materials)
    scene.frame_set(1)

    # 렌더 설정(EEVEE, 1280x720)
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    if hasattr(scene.eevee, "taa_render_samples"):
        scene.eevee.taa_render_samples = args.samples

    # .blend 저장(백업 .blend1 생성 방지)
    args.out_blend.parent.mkdir(parents=True, exist_ok=True)
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(args.out_blend))
    size_kb = args.out_blend.stat().st_size / 1024.0
    print(f".blend 저장 완료: {args.out_blend} ({size_kb:.1f} KB)")

    if args.no_render:
        return

    args.out_img_dir.mkdir(parents=True, exist_ok=True)
    for pose in poses:
        scene.frame_set(pose["frame"])
        for view_name, cam_obj in cameras.items():
            scene.camera = cam_obj
            out_png = args.out_img_dir / f"blender_v3_{pose['name']}_{view_name}.png"
            scene.render.filepath = str(out_png)
            bpy.ops.render.render(write_still=True)
            print(f"렌더 완료: {out_png}")

    # 기본 카메라를 persp, 1프레임(sit)으로 되돌림
    scene.camera = cameras["persp"]
    scene.frame_set(1)

    build_grid_image(poses, args.out_img_dir, args.out_img_dir / "blender_v3_grid.png")


if __name__ == "__main__":
    build_scene(parse_args())
