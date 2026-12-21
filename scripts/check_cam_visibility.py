"""카메라 2대(cam_base, cam_monitor)가 5자세에서 눈·양쪽 어깨를 보는지 실제 렌더(분할 렌더링)로 잰다. 작성 최현준.

방법: 자세마다 카메라 시점을 분할 렌더링(픽셀마다 맨 앞 geom id)해, 눈 2점(user_eyeball_l·r)과 어깨 2점(user_shoulder_l·r)이
화면에 찍히는 자리 둘레 반지름 25 mm 원판의 픽셀을 센다. 점보다 카메라에 가까운 곳(깊이 20 mm 넘게 앞)에서 사람 몸(person_user*)이 아닌 물체(팔·모니터·책상·물건 등)가
맨 앞으로 찍힌 픽셀을 가림으로 센다(점 뒤의 바닥·몸 가장자리 밖 배경은 가림이 아니다). 점이 화면 밖이면 시야 밖이다.
가림 비율 = 원판 픽셀 중 가림 픽셀의 비율. 카메라 위치는 바꾸지 않고 재기만 한다.
화면 비율은 D06-4 사양대로다: cam_base 수평 110° × 수직 약 77.6°(16:9), cam_monitor 78° × 50°.
화면 전체 구조물 비율(--frame): 분할 렌더에서 화면 전체 픽셀 중 맨 앞이 팔(받침·링크·손목)인 픽셀, 모니터(몸체·VESA 판·모니터 위 카메라 몸체)인 픽셀의 비율을
눈·어깨 둘레 값과 따로 낸다. 책상·물건·의자·바닥·사람·배경은 구조물이 아니다. 카메라가 달린 자기 몸체도 시야에 들어오면 센다.
사용: uv run python scripts/check_cam_visibility.py [--md] [--frame]   (--md이면 문서에 붙일 표를 낸다)
종료 코드는 항상 0이다(측정만 한다).
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
KEYS = ["sit", "lean", "recline", "stand", "head_forward"]
SIZES = {"cam_base": (1280, 720), "cam_monitor": (1280, 737)}   # 가로×세로, 수평·수직 화각 비율에 맞춘다(110°×77.6°, 78°×50°)
DISC_M = 0.025                                                    # 점 둘레에서 보는 반지름
LANDMARKS = ["눈L", "눈R", "어깨L", "어깨R"]


def landmark_points(d):
    return {"눈L": d.geom("user_eyeball_l").xpos.copy(), "눈R": d.geom("user_eyeball_r").xpos.copy(),
            "어깨L": d.site("user_shoulder_l").xpos.copy(), "어깨R": d.site("user_shoulder_r").xpos.copy()}


def project(m, d, cam, p, w, h):
    """월드 점 p를 화면 픽셀(x, y)과 깊이(m)로. 카메라 뒤면 깊이 <= 0."""
    R = d.cam_xmat[cam].reshape(3, 3)
    v = R.T @ (p - d.cam_xpos[cam])
    depth = -v[2]
    if depth <= 1e-6:
        return None, depth
    f = 0.5 * h / np.tan(np.radians(m.cam_fovy[cam]) / 2)
    return (w / 2 + f * v[0] / depth, h / 2 - f * v[1] / depth), depth, f


def measure(m, d, renderer, cam, name, person_ids, w, h):
    renderer.disable_depth_rendering()
    renderer.enable_segmentation_rendering()
    renderer.update_scene(d, camera=name)
    seg = renderer.render()[:, :, 0]                       # 맨 앞 geom id(없으면 -1)
    renderer.disable_segmentation_rendering()
    renderer.enable_depth_rendering()
    renderer.update_scene(d, camera=name)
    depth_img = renderer.render()                          # 카메라 앞 평면까지 거리(m)
    renderer.disable_depth_rendering()
    out = {}
    for lm, p in landmark_points(d).items():
        res = project(m, d, cam, p, w, h)
        if res[0] is None:
            out[lm] = ("시야 밖", None, 0.0)
            continue
        (cx, cy), depth, f = res
        r = max(1.0, f * DISC_M / depth)
        ys, xs = np.mgrid[0:h, 0:w]
        # 원판 후보 범위만 본다
        x0, x1, y0, y1 = int(max(0, cx - r - 1)), int(min(w, cx + r + 2)), int(max(0, cy - r - 1)), int(min(h, cy + r + 2))
        if x0 >= x1 or y0 >= y1:
            out[lm] = ("시야 밖", None, 0.0)
            continue
        yy, xx = ys[y0:y1, x0:x1], xs[y0:y1, x0:x1]
        disc = (xx - cx) ** 2 + (yy - cy) ** 2 <= r * r
        total = np.pi * r * r
        inside = int(disc.sum())
        frac_in = min(1.0, inside / total)
        if frac_in < 0.5:
            out[lm] = ("시야 밖", None, frac_in)
            continue
        ids = seg[y0:y1, x0:x1][disc]
        dep = depth_img[y0:y1, x0:x1][disc]
        blocked = (ids >= 0) & ~np.isin(ids, list(person_ids)) & (dep < depth - 0.02)
        names = {}
        for g in ids[blocked]:
            nm = m.geom(int(g)).name or f"geom{int(g)}"
            names[nm] = names.get(nm, 0) + 1
        top = max(names, key=names.get) if names else None
        out[lm] = ("보임" if blocked.mean() == 0 else "가림", top, float(blocked.mean()), frac_in)
    return out


ARM_BODIES = {"arm_base", "j1_link", "j2_link", "j3_link", "j4_wrist", "j5_wrist"}
MONITOR_BODIES = {"monitor_mount", "monitor", "top_camera"}


def frame_ratios(m, d, renderer, name):
    """화면 전체 픽셀 중 맨 앞이 팔·모니터인 비율(%)."""
    renderer.enable_segmentation_rendering()
    renderer.update_scene(d, camera=name)
    seg = renderer.render()[:, :, 0]
    renderer.disable_segmentation_rendering()
    arm = mon = 0
    for g in np.unique(seg[seg >= 0]):
        n = int((seg == g).sum())
        b = m.body(m.geom_bodyid[g]).name
        if b in ARM_BODIES:
            arm += n
        elif b in MONITOR_BODIES:
            mon += n
    total = seg.size
    return 100 * arm / total, 100 * mon / total


def frame_table(m, d):
    print("| 카메라 | 자세 | 팔 | 모니터 | 구조물 합 |")
    print("|---|---|---|---|---|")
    for cname in ("cam_base", "cam_monitor"):
        w, h = SIZES[cname]
        with mujoco.Renderer(m, h, w) as r:
            for i, k in enumerate(KEYS):
                mujoco.mj_resetDataKeyframe(m, d, i)
                mujoco.mj_forward(m, d)
                a, mo = frame_ratios(m, d, r, cname)
                print(f"| {cname} | {k} | {a:.1f}% | {mo:.1f}% | {a + mo:.1f}% |")


def main(argv):
    if "--frame" in argv:
        mm = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
        frame_table(mm, mujoco.MjData(mm))
        return 0
    md = "--md" in argv
    m = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
    d = mujoco.MjData(m)
    person_ids = {g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith("person_user")}
    rows = []
    for cname in ("cam_base", "cam_monitor"):
        w, h = SIZES[cname]
        cam = m.camera(cname).id
        hv = np.degrees(2 * np.arctan(np.tan(np.radians(m.cam_fovy[cam]) / 2) * w / h))
        print(f"{cname}: 수직 {m.cam_fovy[cam]:.1f}° · 수평 {hv:.1f}° · 화면 {w}×{h}")
        with mujoco.Renderer(m, h, w) as r:
            for i, k in enumerate(KEYS):
                mujoco.mj_resetDataKeyframe(m, d, i)
                mujoco.mj_forward(m, d)
                res = measure(m, d, r, cam, cname, person_ids, w, h)
                rows.append((cname, k, res))
                cells = []
                for lm in LANDMARKS:
                    t = res[lm]
                    if t[0] == "시야 밖":
                        cells.append(f"{lm} 시야 밖")
                    else:
                        cells.append(f"{lm} {t[0]} 가림 {t[2] * 100:.0f}%" + (f"({t[1]})" if t[1] else ""))
                print(f"  {k:<13} " + " | ".join(cells))
    if md:
        print()
        print("| 카메라 | 자세 | 눈 L | 눈 R | 어깨 L | 어깨 R |")
        print("|---|---|---|---|---|---|")
        for cname, k, res in rows:
            def cell(t):
                if t[0] == "시야 밖":
                    return "시야 밖"
                return "보임 · 가림 0%" if t[0] == "보임" else f"가림 {t[2] * 100:.0f}% ({t[1]})"
            print(f"| {cname} | {k} | " + " | ".join(cell(res[lm]) for lm in LANDMARKS) + " |")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
