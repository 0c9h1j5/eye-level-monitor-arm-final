"""MuJoCo 장면 + 모니터암 v3 자세별 geom 추출(Blender 입력용). 작성 최현준.

scenes/desk.xml에 models/monitor_arm_v3.xml을 넣고, scripts/check_reach.py와 같은 계산으로
5개 자세(sit, lean, recline, stand, head_forward)의 간격 지키는 최대 거리 해를 구한다.
각 자세에서 모든 geom의 위치·자세(3x3 회전행렬)·크기·종류(plane·box·cylinder·capsule·sphere·mesh)를
blender/scene_v3_poses.json으로 저장한다.

사용: uv run python scripts/export_blender.py [models/monitor_arm_v3.xml] [blender/scene_v3_poses.json]
"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_reach  # noqa: E402

GEOM_TYPES = {
    int(mujoco.mjtGeom.mjGEOM_PLANE): "plane",
    int(mujoco.mjtGeom.mjGEOM_BOX): "box",
    int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
    int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
    int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
    int(mujoco.mjtGeom.mjGEOM_MESH): "mesh",
}

TRACKED_BODIES = (
    "arm_base",
    "j1_link",
    "j2_link",
    "j3_link",
    "j4_wrist",
    "j5_wrist",
    "monitor_mount",
    "monitor",
)
TRACKED_SITES = (
    "shoulder",
    "tip",
    "monitor_screen_center",
    "monitor_corner_tl",
    "monitor_corner_tr",
    "monitor_corner_bl",
    "monitor_corner_br",
    "user_eye",
    "tof_item_site",
)


def solve_pose(reach, key):
    """check_reach.Reach.check(key)로 기준 방향(기대기만 시선, 나머지 수평) 간격 지키는 최대 거리 해(q, dist, clearances)를 구한다."""
    res = reach.check(key)
    if res["status"] == "닿음":
        return res, res["dist"], res["q"].copy(), dict(res["clear"])

    max_dist = res["dist"] - res["short"]
    eye = reach.set_person(key)
    gaze = reach.aim_dir()
    q_key = reach.m.key_qpos[reach.key[key]][:6].copy()
    target, Rt, best, _ = reach.attempt(eye, max_dist, 24, rng_seed=2, q_key=q_key, gaze=gaze)
    if best is None:
        raise RuntimeError(f"{key}: 간격 지키는 최대 거리({max_dist:.4f} m) 해를 찾지 못함")
    q_best, c_best = reach.refine(*best, target, Rt)
    return res, max_dist, q_best.copy(), dict(c_best)


def extract_meshes(m):
    """모델에 mesh geom이 있으면 정점·면 배열을 꺼낸다."""
    meshes = {}
    for mid in range(m.nmesh):
        name = m.mesh(mid).name
        vadr, vnum = int(m.mesh_vertadr[mid]), int(m.mesh_vertnum[mid])
        fadr, fnum = int(m.mesh_faceadr[mid]), int(m.mesh_facenum[mid])
        meshes[name] = {
            "vertices": m.mesh_vert[vadr : vadr + vnum].tolist(),
            "faces": m.mesh_face[fadr : fadr + fnum].tolist(),
        }
    return meshes


def extract_geom_defs(m):
    """모든 geom의 이름·소속 몸체·종류·크기·색·재질을 꺼낸다."""
    geoms = []
    for i in range(m.ngeom):
        gtype_id = int(m.geom_type[i])
        if gtype_id not in GEOM_TYPES:
            raise ValueError(f"지원하지 않는 geom 종류: id={i}, type={gtype_id}")
        gtype = GEOM_TYPES[gtype_id]
        matid = int(m.geom_matid[i])
        mat_name = m.material(matid).name if matid >= 0 else None
        rgba = (m.mat_rgba[matid] if matid >= 0 else m.geom_rgba[i]).tolist()
        mesh_name = m.mesh(int(m.geom_dataid[i])).name if gtype == "mesh" else None
        geoms.append({
            "id": i,
            "name": m.geom(i).name or f"geom_{i}",
            "body": m.body(int(m.geom_bodyid[i])).name,
            "type": gtype,
            "size": [float(x) for x in m.geom_size[i]],
            "rgba": [float(x) for x in rgba],
            "material": mat_name,
            "contype": int(m.geom_contype[i]),
            "conaffinity": int(m.geom_conaffinity[i]),
            "mesh": mesh_name,
        })
    return geoms


def export(model_path, out_path):
    model_path = Path(model_path)
    out_path = Path(out_path)
    reach = check_reach.Reach(str(model_path))
    m, d = reach.m, reach.d

    geoms = extract_geom_defs(m)
    meshes = extract_meshes(m)
    joint_names = [m.joint(i).name for i in range(6)]

    poses = []
    for frame_idx, key in enumerate(check_reach.KEYS, start=1):
        res, dist_m, q_rad, clearances = solve_pose(reach, key)
        # 사람 mocap·물건·팔 관절각을 모두 반영하고 정방향 기구학을 갱신한다
        eye = reach.set_person(key)
        gaze = reach.gaze_dir()
        aim = reach.aim_dir()
        d.qpos[:6] = q_rad
        mujoco.mj_forward(m, d)

        target = eye + dist_m * aim
        Rt = reach.target_rot(eye, target)
        ep, _ = reach._err(q_rad, target, Rt)
        pos_err = float(np.linalg.norm(ep))
        rot_err = float(reach.last_angle)
        viol = reach.violation(clearances)
        if pos_err >= check_reach.POS_TOL or rot_err >= check_reach.ROT_TOL or viol:
            raise RuntimeError(
                f"{key}: 검증 실패 pos_err={pos_err:.6f} rot_err={rot_err:.6f} viol={viol}"
            )
        metrics = reach.screen_metrics(q_rad, eye, gaze, aim)
        # _err/screen_metrics 뒤에도 전체 데이터(geom_xpos·geom_xmat·body·site)를 최신 상태로 맞춘다
        mujoco.mj_forward(m, d)

        transforms = {}
        for g in geoms:
            gid = g["id"]
            transforms[g["name"]] = {
                "pos": [float(x) for x in d.geom_xpos[gid]],
                "xmat": [[float(x) for x in row] for row in d.geom_xmat[gid].reshape(3, 3)],
            }

        body_origins = {
            bn: [float(x) for x in d.xpos[m.body(bn).id]]
            for bn in TRACKED_BODIES
        }
        sites = {
            sn: [float(x) for x in d.site_xpos[m.site(sn).id]]
            for sn in TRACKED_SITES
        }

        # 센서 표시용(PR-C): 베이스 카메라 위치·방향, ToF 광선(시작점·방향·읽은 거리, 맞은 것이 없으면 1.0 m로 그림)
        rays = {}
        for sname, site_name in (("tof_item", "tof_item_site"),):
            val = float(d.sensor(sname).data[0])
            sid = m.site(site_name).id
            rays[sname] = {
                "origin": [float(x) for x in d.site_xpos[sid]],
                "dir": [float(x) for x in d.site_xmat[sid].reshape(3, 3)[:, 2]],
                "length": val if val >= 0 else 1.0,
                "hit": val >= 0,
            }
        cid = m.camera("cam_base").id
        sensors = {
            "cam_base": {"pos": [float(x) for x in d.cam_xpos[cid]],
                          "xmat": [[float(x) for x in row] for row in d.cam_xmat[cid].reshape(3, 3)]},
            "rays": rays,
        }

        poses.append({
            "name": key,
            "frame": frame_idx,
            "status_060": res["status"],
            "dist_m": float(dist_m),
            "pos_err_m": pos_err,
            "rot_err_rad": rot_err,
            "gaze": [float(x) for x in gaze],
            "aim": [float(x) for x in aim],
            "basis": metrics["basis"],
            "reference": key in check_reach.REFERENCE_KEYS,
            "gaze_deg": metrics["gaze_deg"],
            "screen_tilt_deg": metrics["screen_tilt_deg"],
            "perp_err_deg": metrics["perp_err_deg"],
            "gaze_offset_mm": metrics["gaze_offset_mm"],
            "actual_dist_m": metrics["actual_dist_m"],
            "q_rad": [float(x) for x in q_rad],
            "q_deg": [float(x) for x in np.degrees(q_rad)],
            "eye": [float(x) for x in eye],
            "target": [float(x) for x in target],
            "clearances_m": {k: float(v) for k, v in clearances.items()},
            "body_origins": body_origins,
            "sites": sites,
            "sensors": sensors,
            "geom_transforms": transforms,
        })
        gaps = " ".join(f"{k} {clearances[k]*1000:.1f}" for k in check_reach.NAMES)
        print(
            f"[{frame_idx}] {key:<13} dist={dist_m:.4f} m | 시선 {metrics['gaze_deg']:+.1f}° "
            f"화면기울기 {metrics['screen_tilt_deg']:+.1f}° 수직오차 {metrics['perp_err_deg']:.2f}° "
            f"시선오차 {metrics['gaze_offset_mm']:+.2f}mm | 간격(mm) {gaps}"
        )

    try:
        rel_model = str(model_path.resolve().relative_to(ROOT))
    except ValueError:
        rel_model = str(model_path)

    payload = {
        "model": rel_model,
        "scene": "scenes/desk.xml",
        "mujoco_version": mujoco.__version__,
        "units": "meter",
        "up_axis": "+Z",
        "joint_names": joint_names,
        "meshes": meshes,
        "geoms": geoms,
        "poses": poses,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf8")
    print(f"저장 완료: {out_path} (geom {len(geoms)}개, 자세 {len(poses)}개)")


def main(argv):
    model_path = argv[0] if len(argv) >= 1 else str(ROOT / "models/monitor_arm_v3.xml")
    out_path = argv[1] if len(argv) >= 2 else str(ROOT / "blender/scene_v3_poses.json")
    export(model_path, out_path)


if __name__ == "__main__":
    main(sys.argv[1:])
