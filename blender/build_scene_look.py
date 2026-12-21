"""외형 전용 모델 v4(Look) 생성·렌더·내보내기. 작성 최현준.

2026-12-09 결정: 외형만 공개된 경쟁 제품 사진처럼(흰색·은색 가는 링크, 원통형 관절 덮개, 얇은 모니터) 다시 만든다.
계산에 쓰는 모델은 바꾸지 않는다: models/monitor_arm_v3.xml, scenes/*.xml은 읽지도 않고(관절각·몸체 좌표만 blender/look_frames.json에서 읽음),
충돌 형상·관절축·범위·질량·관성은 그대로다. 이 스크립트는 Blender 안에서 몸체 좌표계에 붙는 겉모습만 만든다.
형상(링크 굵기·관절 덮개·베이스·모니터 두께)은 공개 사진을 본 **우리의 추정**이며 그 제품의 도면을 옮긴 것이 아니다.
로고·제품 이름·상표는 넣지 않는다.

사용:
  uv run python scripts/export_look.py
  /opt/homebrew/bin/blender -b -P blender/build_scene_look.py
  /opt/homebrew/bin/blender -b -P blender/build_scene_look.py -- --no-render
"""
import argparse
import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build_scene as bs  # noqa: E402  (v3 장면 도구: 환경·사람·재질·글꼴을 그대로 쓴다)

ROOT = HERE.parent
IMG = ROOT / "docs/img/generated/build_scene_look"
V3_IMG = ROOT / "docs/img/generated/build_scene"  # 비교판이 읽는 v3 렌더(build_scene.py 출력)


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--no-render", action="store_true")
    p.add_argument("--samples", type=int, default=32)
    return p.parse_args(argv)


# ---------- 형상 도구(몸체 로컬 좌표: z 위) ----------
def _finish(bm, name, smooth=True):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    for poly in me.polygons:
        poly.use_smooth = smooth
    return me


def cone_mesh(name, r0, r1, z0, z1, sx=1.0, sy=1.0, seg=48):
    """z0→z1로 반지름이 r0→r1인 원뿔대. sx·sy로 단면을 눌러 타원으로(가는 링크)."""
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=seg, radius1=r0, radius2=r1, depth=z1 - z0)
    for v in bm.verts:
        v.co.x *= sx
        v.co.y *= sy
        v.co.z += (z0 + z1) / 2
    return _finish(bm, name)


def link_mesh(name, stations, seg=48):
    """stations = [(z, rx, ry, cy)] 목록으로 이은 매끈한 링크(단면 타원, 중심을 y로 cy만큼 옮겨 완만한 굽음)."""
    bm = bmesh.new()
    rings = []
    for z, rx, ry, cy in stations:
        ring = []
        for s in range(seg):
            th = 2 * math.pi * s / seg
            ring.append(bm.verts.new((rx * math.cos(th), cy + ry * math.sin(th), z)))
        rings.append(ring)
    for a, b in zip(rings[:-1], rings[1:]):
        for s in range(seg):
            n = (s + 1) % seg
            bm.faces.new((a[s], a[n], b[n], b[s]))
    bm.faces.new(rings[0][::-1])
    bm.faces.new(rings[-1])
    return _finish(bm, name)


def rbox_mesh(name, hx, hy, hz, r, center=(0, 0, 0), seg=6):
    """모서리를 둥글린 상자(반치수 hx·hy·hz, 모서리 반지름 r)."""
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=2.0)
    for v in bm.verts:
        v.co.x *= hx
        v.co.y *= hy
        v.co.z *= hz
    bmesh.ops.bevel(bm, geom=list(bm.edges), offset=r, segments=seg, affect="EDGES")
    for v in bm.verts:
        v.co += Vector(center)
    return _finish(bm, name)


def axis_cyl_mesh(name, r, half, axis, center=(0, 0, 0), seg=48):
    """축(x·y·z) 방향 원기둥, 길이 2*half. 관절 덮개."""
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=seg, radius1=r, radius2=r, depth=2 * half)
    rot = {"z": Matrix.Identity(3), "x": Matrix.Rotation(math.pi / 2, 3, "Y"), "y": Matrix.Rotation(math.pi / 2, 3, "X")}[axis]
    for v in bm.verts:
        v.co = rot @ v.co + Vector(center)
    return _finish(bm, name)


def look_materials():
    return {
        "shell": bs.make_material("look_white_shell", (0.90, 0.91, 0.93), roughness=0.30, metallic=0.05),
        "silver": bs.make_material("look_silver", (0.72, 0.74, 0.78), roughness=0.22, metallic=0.95),
        "dark": bs.make_material("look_graphite", (0.035, 0.037, 0.045), roughness=0.40, metallic=0.2),
        "pad": bs.make_material("look_light_pad", (0.80, 0.82, 0.85), roughness=0.5),
        "bezel": bs.make_material("look_bezel", (0.02, 0.02, 0.025), roughness=0.35),
        "screen": bs.make_material("look_screen_soft", (0.62, 0.66, 0.95), roughness=0.2,
                                   emission_color=(0.62, 0.64, 0.95), emission_strength=0.55),
        "clamp": bs.make_material("look_clamp_metal", (0.55, 0.57, 0.60), roughness=0.35, metallic=0.9),
    }


# ---------- 부품: (몸체, 이름, 메시, 재질) ----------
def parts(M):
    P = []

    def add(body, name, mesh, mat, loc=(0, 0, 0)):
        P.append((body, name, mesh, mat, loc))

    # 베이스(arm_base): 충돌 원기둥 r 0.065 · z 0.012~0.105 안에 들어가는 낮은 쐐기 느낌의 어두운 받침 + 흰 윗덮개
    add("arm_base", "look_base_body", cone_mesh("look_base_body", 0.066, 0.058, 0.0, 0.062), "dark")
    add("arm_base", "look_base_ring", cone_mesh("look_base_ring", 0.060, 0.060, 0.062, 0.078), "silver")
    add("arm_base", "look_base_cap", cone_mesh("look_base_cap", 0.056, 0.050, 0.078, 0.105), "shell")
    add("arm_base", "look_base_pad", axis_cyl_mesh("look_base_pad", 0.011, 0.002, "y", (0, -0.0625, 0.030)), "pad")
    # 책상 가장자리 클램프(공개 사실: 책상 클램프식. 모양은 추정): 위 받침판 + 뒤 기둥 + 아래 턱 + 조임 나사
    add("arm_base", "look_clamp_top", rbox_mesh("look_clamp_top", 0.045, 0.060, 0.004, 0.003, (0, 0.040, -0.004)), "clamp")
    add("arm_base", "look_clamp_spine", rbox_mesh("look_clamp_spine", 0.040, 0.010, 0.050, 0.004, (0, 0.082, -0.045)), "clamp")
    add("arm_base", "look_clamp_jaw", rbox_mesh("look_clamp_jaw", 0.040, 0.050, 0.005, 0.003, (0, 0.040, -0.088)), "clamp")
    add("arm_base", "look_clamp_screw", axis_cyl_mesh("look_clamp_screw", 0.007, 0.025, "z", (0, 0.040, -0.115)), "silver")
    add("arm_base", "look_clamp_knob", axis_cyl_mesh("look_clamp_knob", 0.020, 0.006, "z", (0, 0.040, -0.145)), "dark")

    # J1·어깨(j1_link): 회전 목(은색) + 흰 어깨 받침, J2 덮개(원통 x축, 은색 몸 + 흰 가운데 띠 + 어두운 마개)
    add("j1_link", "look_j1_hub", cone_mesh("look_j1_hub", 0.056, 0.050, 0.0, 0.028), "silver")
    add("j1_link", "look_shoulder_body", rbox_mesh("look_shoulder_body", 0.034, 0.038, 0.034, 0.016, (0, 0, 0.060)), "shell")
    add("j1_link", "look_j2_cap", axis_cyl_mesh("look_j2_cap", 0.052, 0.040, "x", (0, 0, 0.075)), "silver")
    add("j1_link", "look_j2_band", axis_cyl_mesh("look_j2_band", 0.054, 0.012, "x", (0, 0, 0.075)), "shell")
    add("j1_link", "look_j2_end_l", axis_cyl_mesh("look_j2_end_l", 0.046, 0.003, "x", (-0.043, 0, 0.075)), "dark")
    add("j1_link", "look_j2_end_r", axis_cyl_mesh("look_j2_end_r", 0.046, 0.003, "x", (0.043, 0, 0.075)), "dark")

    # 윗팔(j2_link): 아래가 굵고 위로 가늘어지는 타원 단면, 완만한 굽음(추정)
    up = [(0.040, 0.040, 0.034, 0.000), (0.120, 0.034, 0.030, 0.006), (0.250, 0.028, 0.026, 0.012), (0.370, 0.025, 0.024, 0.008), (0.430, 0.026, 0.026, 0.000)]
    add("j2_link", "look_upper_link", link_mesh("look_upper_link", up), "shell")
    add("j2_link", "look_upper_seam", cone_mesh("look_upper_seam", 0.030, 0.030, 0.055, 0.066, sy=0.9), "silver")

    # J3 팔꿈치(j3_link): 원통(x축) + 앞팔
    add("j3_link", "look_j3_cap", axis_cyl_mesh("look_j3_cap", 0.041, 0.034, "x"), "silver")
    add("j3_link", "look_j3_end_l", axis_cyl_mesh("look_j3_end_l", 0.035, 0.003, "x", (-0.036, 0, 0)), "dark")
    add("j3_link", "look_j3_end_r", axis_cyl_mesh("look_j3_end_r", 0.035, 0.003, "x", (0.036, 0, 0)), "dark")
    fo = [(0.040, 0.030, 0.027, 0.000), (0.130, 0.025, 0.023, 0.004), (0.240, 0.021, 0.020, 0.002), (0.285, 0.022, 0.022, 0.0)]
    add("j3_link", "look_forearm", link_mesh("look_forearm", fo), "shell")

    # J4·J5 손목(j4_wrist, j5_wrist)
    add("j4_wrist", "look_j4_cap", axis_cyl_mesh("look_j4_cap", 0.038, 0.030, "z", (0, 0, -0.040)), "silver")
    add("j5_wrist", "look_j5_cap", axis_cyl_mesh("look_j5_cap", 0.040, 0.032, "x"), "silver")
    add("j5_wrist", "look_j5_end_l", axis_cyl_mesh("look_j5_end_l", 0.034, 0.003, "x", (-0.034, 0, 0)), "dark")
    add("j5_wrist", "look_j5_end_r", axis_cyl_mesh("look_j5_end_r", 0.034, 0.003, "x", (0.034, 0, 0)), "dark")
    add("j5_wrist", "look_wrist_block", rbox_mesh("look_wrist_block", 0.026, 0.018, 0.046, 0.012, (0, -0.040, 0.020)), "shell")

    # J6·모니터 연결(monitor_mount): 은색 원통(y축)과 장착 접시
    add("monitor_mount", "look_j6_cap", axis_cyl_mesh("look_j6_cap", 0.040, 0.030, "y", (0, 0.0361, 0)), "silver")
    add("monitor_mount", "look_mount_plate", rbox_mesh("look_mount_plate", 0.052, 0.006, 0.052, 0.004, (0, -0.012, 0)), "dark")

    # 모니터(monitor 몸체 로컬: x 폭, y 앞(-y가 화면), z 높이). 충돌 상자 0.615 x 0.055 x 0.365는 그대로,
    # 겉모습은 얇은 판(두께 0.020) + 가운데 뒤 돌출부(장착부)로 한다. 화면 앞면 y = -0.0275
    hx, hz, yf = 0.3075, 0.1825, -0.0275
    add("monitor", "look_panel_back", rbox_mesh("look_panel_back", hx, 0.010, hz, 0.006, (0, yf + 0.010, 0)), "shell")
    add("monitor", "look_bezel", rbox_mesh("look_bezel", hx - 0.001, 0.0015, hz - 0.001, 0.0008, (0, yf + 0.0005, 0)), "bezel")
    add("monitor", "look_screen", rbox_mesh("look_screen", 0.2905, 0.0008, 0.1685, 0.0004, (0, yf - 0.0008, 0)), "screen")
    add("monitor", "look_back_pod", rbox_mesh("look_back_pod", 0.085, 0.0110, 0.085, 0.014, (0, yf + 0.0315, 0)), "shell")
    add("monitor", "look_top_sensor_bar", rbox_mesh("look_top_sensor_bar", 0.040, 0.007, 0.0045, 0.003, (0, yf + 0.008, hz + 0.0035)), "bezel")
    return P


def key_body(empty, frames):
    empty.rotation_mode = "QUATERNION"
    prev = None
    for frame, pos, xmat in frames:
        q = Matrix(xmat).to_quaternion()
        if prev is not None and q.dot(prev) < 0:
            q = -q
        prev = q
        empty.location = Vector(pos)
        empty.rotation_quaternion = q
        empty.keyframe_insert(data_path="location", frame=frame)
        empty.keyframe_insert(data_path="rotation_quaternion", frame=frame)
    bs.set_constant_interpolation(empty)


ARM_BODIES = ("arm_base", "j1_link", "j2_link", "j3_link", "j4_wrist", "j5_wrist", "monitor_mount", "monitor")
SKIP_GEOM_BODIES = set(ARM_BODIES)


def build(args):
    data = json.loads((ROOT / "blender/scene_v3_poses.json").read_text(encoding="utf8"))
    frames = json.loads((ROOT / "blender/look_frames.json").read_text(encoding="utf8"))
    poses = data["poses"]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.frame_start, scene.frame_end = 1, len(poses)
    cols = {}
    for cname in ("Environment", "Desk_Items", "Chair", "Person", "Monitor_Arm_Look", "Cameras_Lights"):
        c = bpy.data.collections.new(cname)
        scene.collection.children.link(c)
        cols[cname] = c
    mats = bs.create_materials()
    lm = look_materials()
    bs.setup_world_and_lights(scene, cols["Cameras_Lights"])
    cams = bs.setup_cameras(cols["Cameras_Lights"])
    scene.camera = cams["persp"]
    for pose in poses:
        scene.timeline_markers.new(pose["name"], frame=pose["frame"])

    # 환경·사람·책상 위 물건은 v3와 같다. 팔·모니터 충돌 geom(검은 상자 등)은 그리지 않고 아래 외형으로 바꾼다.
    for g in data["geoms"]:
        if g["body"] in SKIP_GEOM_BODIES or g["name"] == "clamp_mark":
            continue
        obj = bpy.data.objects.new(g["name"], bs.build_geom_mesh(g, data.get("meshes", {})))
        obj.data.materials.append(mats[bs.pick_material_key(g)])
        cols[bs.pick_collection_key(g)].objects.link(obj)
        tr, prev = [], None
        for pose in poses:
            t = pose["geom_transforms"][g["name"]]
            q = Matrix(t["xmat"]).to_quaternion()
            if prev is not None and q.dot(prev) < 0:
                q = -q
            prev = q
            tr.append((pose["frame"], Vector(t["pos"]), q, Vector((1, 1, 1))))
        bs.key_transform(obj, tr)

    empties = {}
    for b in ARM_BODIES:
        e = bpy.data.objects.new(f"look_frame_{b}", None)
        e.empty_display_size = 0.02
        cols["Monitor_Arm_Look"].objects.link(e)
        key_body(e, [(p["frame"], frames["poses"][p["name"]][b]["pos"], frames["poses"][p["name"]][b]["xmat"]) for p in poses])
        empties[b] = e
    for body, name, mesh, mat, loc in parts(lm):
        o = bpy.data.objects.new(name, mesh)
        o.data.materials.append(lm[mat])
        o.location = loc
        o.parent = empties[body]
        cols["Monitor_Arm_Look"].objects.link(o)

    scene.frame_set(1)
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x, scene.render.resolution_y = 1280, 720
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    if hasattr(scene.eevee, "taa_render_samples"):
        scene.eevee.taa_render_samples = args.samples
    out = ROOT / "blender/monitor_arm_look_v4.blend"
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(out))
    print("저장", out)
    export_models(poses, cols)
    if args.no_render:
        return
    IMG.mkdir(parents=True, exist_ok=True)
    for pose in poses:
        scene.frame_set(pose["frame"])
        for view, cam in cams.items():
            scene.camera = cam
            scene.render.filepath = str(IMG / f"blender_look_{pose['name']}_{view}.png")
            bpy.ops.render.render(write_still=True)
            print("렌더", scene.render.filepath)
    scene.camera = cams["persp"]
    scene.frame_set(1)
    build_sheets(poses)


def export_models(poses, cols):
    """모델링 프로그램으로 가져갈 수 있게 팔+모니터 외형(sit 자세)을 glTF(.glb)와 OBJ로 내보낸다(환경·사람 제외)."""
    scene = bpy.context.scene
    scene.frame_set(1)
    bpy.ops.object.select_all(action="DESELECT")
    n = 0
    for o in cols["Monitor_Arm_Look"].objects:
        if o.type == "MESH":
            o.select_set(True)
            n += 1
    out_dir = ROOT / "blender/export"
    out_dir.mkdir(exist_ok=True)
    bpy.ops.export_scene.gltf(filepath=str(out_dir / "monitor_arm_look_v4_sit.glb"), use_selection=True, export_format="GLB", export_apply=True)
    try:
        bpy.ops.wm.obj_export(filepath=str(out_dir / "monitor_arm_look_v4_sit.obj"), export_selected_objects=True, apply_modifiers=True)
    except Exception as e:  # noqa: BLE001
        print("OBJ 내보내기 실패:", e)
    print("내보냄", n, "개 메시 ->", out_dir)


def build_sheets(poses):
    """5개 자세 모음(blender_look_grid.png)과 비교판(blender_look_compare.png: v3 | 새 외형 | 공개 사진 참고 정보)."""
    tile_w, tile_h, bar, pad = 640, 360, 28, 12
    rows = len(poses)
    canvas = np.full((pad + rows * (bar + tile_h + pad), pad + 2 * (tile_w + pad), 3), 28, np.uint8)
    for r, pose in enumerate(poses):
        for c, view in enumerate(("persp", "side")):
            rgb = bs.load_png_rgb_uint8(IMG / f"blender_look_{pose['name']}_{view}.png")
            small = rgb.reshape(tile_h, 2, tile_w, 2, 3).astype(np.uint16).mean(axis=(1, 3)).astype(np.uint8)
            x0, y0 = pad + c * (tile_w + pad), pad + r * (bar + tile_h + pad)
            canvas[y0:y0 + bar, x0:x0 + tile_w] = (42, 46, 54)
            bs.draw_text(canvas, x0 + 10, y0 + 7, f"{r + 1}. {pose['name']} - {view} (LOOK V4)", scale=2)
            canvas[y0 + bar:y0 + bar + tile_h, x0:x0 + tile_w] = small
    bs.write_png(IMG / "blender_look_grid.png", canvas)

    # 비교판: 왼쪽 v3(회색 상자 팔), 가운데 새 외형, 오른쪽은 공개 참고 정보(글자만, 경쟁사 사진은 넣지 않는다)
    w, h = 640, 360
    sheet = np.full((pad + 2 * (bar + h + pad) + 150, pad + 3 * (w + pad), 3), 28, np.uint8)
    for r, (pname, view) in enumerate((("sit", "persp"), ("lean", "side"))):
        y0 = pad + r * (bar + h + pad)
        for c, (src, lab) in enumerate(((f"blender_v3_{pname}_{view}.png", "BEFORE V3"), (f"blender_look_{pname}_{view}.png", "AFTER LOOK V4"))):
            rgb = bs.load_png_rgb_uint8((V3_IMG if src.startswith("blender_v3_") else IMG) / src)
            small = rgb.reshape(h, 2, w, 2, 3).astype(np.uint16).mean(axis=(1, 3)).astype(np.uint8)
            x0 = pad + c * (w + pad)
            sheet[y0:y0 + bar, x0:x0 + w] = (42, 46, 54)
            bs.draw_text(sheet, x0 + 10, y0 + 7, f"{lab} - {pname} {view}", scale=2)
            sheet[y0 + bar:y0 + bar + h, x0:x0 + w] = small
    x0 = pad + 2 * (w + pad)
    lines = [
        "PUBLIC REFERENCE (LINK ONLY, NO PHOTO HERE)",
        "",
        "SOURCES - CNX-SOFTWARE.COM 2026/09/24",
        "TECHRADAR.COM 2026-10-08, HOMECRUX",
        "(SEE DOCS/D01-1_LOOK_REFERENCE.MD)",
        "",
        "PUBLISHED - 6 DOF, REACH 747 MM,",
        "27 IN 4K DISPLAY, DESK CLAMP,",
        "3.5 IN COMPANION DISPLAY",
        "",
        "OURS - SHOULDER TO J6 MAX 848 MM",
        "(+101 MM, +13.5 PCT), SCREEN 905 MM",
        "FROM J1 AXIS. KINEMATICS UNCHANGED.",
        "",
        "SHAPE IS OUR ESTIMATE, NOT A COPY.",
        "NO LOGOS OR BRAND NAMES.",
    ]
    sheet[pad:pad + 2 * (bar + h + pad) - pad, x0:x0 + w] = (36, 40, 48)
    for i, line in enumerate(lines):
        bs.draw_text(sheet, x0 + 14, pad + 16 + i * 36, line, scale=2, color=(238, 242, 248))
    sheet = sheet[: pad + 2 * (bar + h + pad)]
    bs.write_png(IMG / "blender_look_compare.png", sheet)
    print("비교판 저장")


if __name__ == "__main__":
    build(parse_args())
