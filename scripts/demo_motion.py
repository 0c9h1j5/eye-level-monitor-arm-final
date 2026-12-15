"""모니터암 움직임 데모(보기용. 판정·요구사항 아님).

사람 자세 sit → lean → sit → recline → sit → stand → sit 를 따라, 화면 가운데가 눈에서 +y로 0.60 m,
눈 높이에 오고 화면이 눈을 보도록 모니터암 관절각을 역기구학(감쇠 최소제곱)으로 풀어 움직인다.
사람은 keyframe 값 사이를 1초 동안 옮기고, 그다음 모니터암이 4초 동안 minimum jerk로 옮겨 간다.
모니터 아래 끝이 책상 물건 위 40 mm 안으로 들어가는 목표면 그 위 40 mm에서 멈추고 "아래에 물건이 있어요"를 띄운다(R-08 모양만).
장면(keyframe 값)은 바꾸지 않는다.

사용: uv run python scripts/demo_motion.py [--no-video] [--no-gravity-ff]
  --no-gravity-ff: 중력 보상(ctrl에 중력 토크/kp를 더함)을 끄고 ctrl = 목표 각도만 준다(처짐 전후 비교용)
결과: 표를 출력하고 docs/media/demo_motion_{back,arm}.{mp4,gif}를 만든다.
"""
import subprocess
import sys
from pathlib import Path

import imageio_ffmpeg
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
MEDIA = ROOT / "docs/media"
W, H = 640, 480
FPS = 20            # mp4. GIF는 그 절반(10 fps)
GIF_W = 480
D_SCREEN = 0.60     # 눈–화면 거리(m)
ITEM_MARGIN = 0.04  # 모니터 아래 끝–물건 윗면 최소 간격(m)
ORDER = ["sit", "lean", "sit", "recline", "sit", "stand", "sit"]
PERSON_T, ARM_T, HOLD_T = 1.0, 4.0, 0.5
MSG = "아래에 물건이 있어요"

m = mujoco.MjModel.from_xml_path(str(ROOT / "scenes/desk.xml"))
d = mujoco.MjData(m)
ik = mujoco.MjData(m)
KEYS = {m.key(i).name: i for i in range(m.nkey)}
SITE = m.site("monitor_screen_center").id
EYE = m.site("user_eye").id
LIM = m.jnt_range[:6].copy()
ITEMS = ["item_mug_geom", "item_laptop_geom", "item_speaker_geom", "item_keyboard_geom"]
GID = lambda n: m.geom(n).id


def body_under(root_name):
    root = m.body(root_name).id
    out = set()
    for i in range(m.nbody):
        j = i
        while j != 0:
            if j == root:
                out.add(i)
                break
            j = m.body_parentid[j]
    return out


ROBOT_BODIES = body_under("arm_base")
ROBOT_GEOMS = [g for g in range(m.ngeom) if m.geom_bodyid[g] in ROBOT_BODIES and m.geom_contype[g] != 0]
PERSON_GEOMS = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith("person_user")]
GROUPS = {"사람": PERSON_GEOMS, "물건": [GID(n) for n in ITEMS]}


def min_dist(data, geoms_a, geoms_b):
    best = 9.0
    for a in geoms_a:
        for b in geoms_b:
            best = min(best, mujoco.mj_geomDistance(m, data, a, b, 1.0, None))
    return best


def eye_at(name):
    """keyframe 자세의 눈 위치(m)."""
    ik.qpos[:] = m.key_qpos[KEYS[name]]
    ik.mocap_pos[:] = m.key_mpos[KEYS[name]].reshape(-1, 3)
    ik.mocap_quat[:] = m.key_mquat[KEYS[name]].reshape(-1, 4)
    mujoco.mj_forward(m, ik)
    return ik.site_xpos[EYE].copy()


def target_rot(eye, target):
    """화면(모니터 -y 면)이 눈을 보는 자세. 위쪽은 +z."""
    n = eye - target
    n /= np.linalg.norm(n)
    y = -n                       # 모니터 로컬 y(두께 방향)는 화면 바깥의 반대
    x = np.cross(y, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    z = np.cross(x, y)
    return np.stack([x, y, z], axis=1)


def solve_ik(q0, target, Rt, iters=300, lam=0.05):
    """감쇠 최소제곱 역기구학. 화면 가운데를 target에, 모니터 자세를 Rt에."""
    q = q0.copy()
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    for _ in range(iters):
        ik.qpos[:6] = q
        mujoco.mj_forward(m, ik)
        R = ik.site_xmat[SITE].reshape(3, 3)
        e = np.concatenate([target - ik.site_xpos[SITE],
                            0.5 * sum(np.cross(R[:, i], Rt[:, i]) for i in range(3))])
        if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
            break
        mujoco.mj_jacSite(m, ik, jp, jr, SITE)
        J = np.vstack([jp[:, :6], jr[:, :6]])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
        q = np.clip(q + np.clip(dq, -0.2, 0.2), LIM[:, 0], LIM[:, 1])
    ik.qpos[:6] = q
    mujoco.mj_forward(m, ik)
    return q


def item_gap(q):
    """모니터 아래 끝(모니터 몸체)과 책상 물건 사이 최단 거리."""
    ik.qpos[:6] = q
    mujoco.mj_forward(m, ik)
    return min_dist(ik, [GID("monitor_body")], GROUPS["물건"])


def clearances(q):
    """사람 간격(m). 사람 자세는 ik 데이터에 놓인 것을 쓴다."""
    ik.qpos[:6] = q
    mujoco.mj_forward(m, ik)
    return min_dist(ik, ROBOT_GEOMS, GROUPS["사람"])


def best_ik(q_prev, target, Rt, rng):
    """여러 시작점에서 역기구학을 풀어, 사람 100 mm 넘게 떨어지는 해 중 q_prev와 가장 가까운 것."""
    seeds = [q_prev] + [np.clip(q_prev + rng.normal(0, 0.7, 6), LIM[:, 0], LIM[:, 1]) for _ in range(40)]
    best, best_cost = None, 1e9
    for sd in seeds:
        q = solve_ik(sd, target, Rt)
        if np.linalg.norm(target - ik.site_xpos[SITE]) > 1e-3:
            continue
        if clearances(q) < 0.10:
            continue
        cost = np.linalg.norm(q - q_prev)
        if cost < best_cost:
            best, best_cost = q, cost
    if best is None:
        raise RuntimeError(f"조건을 지키는 모니터암 관절각을 찾지 못함: 목표 {target.round(3)}")
    return best


def plan(name, q_prev, eye, rng):
    """한 자세의 모니터암 관절각과 화면 글자(msg).

    - 모니터 아래 끝이 물건 위 40 mm 안으로 들어가면 목표를 올려 그 위 40 mm에서 멈춘다(msg = 물건 경고, R-08 모양).
    """
    eye_at(name)  # ik 데이터에 사람 자세를 놓는다
    msg = ""
    target = eye + np.array([0.0, D_SCREEN, 0.0])
    q = best_ik(q_prev, target, target_rot(eye, target), rng)
    if item_gap(q) < ITEM_MARGIN:
        msg = MSG
        lo, hi = 0.0, 0.5            # 목표 높이를 올려 간격이 40 mm가 되는 점을 찾는다
        for _ in range(25):
            mid = (lo + hi) / 2
            t2 = target + np.array([0, 0, mid])
            q2 = solve_ik(q, t2, target_rot(eye, t2))
            if item_gap(q2) < ITEM_MARGIN:
                lo = mid
            else:
                hi = mid
        t2 = target + np.array([0, 0, hi])
        q = solve_ik(q, t2, target_rot(eye, t2))
    return q, msg


def minjerk(s):
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def nlerp(a, b, s):
    sign = np.where(np.sum(a * b, axis=-1, keepdims=True) >= 0, 1.0, -1.0)
    q = (1 - s) * a + s * sign * b
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


# ---- 중력 보상(피드포워드) ----
# v4 모델도 gravcomp가 없고 구동기가 position(kp)이라 ctrl = 목표 각도만 주면 중력 때문에 처진다(sit에서 화면이 약 12 mm).
# 목표 각도 q에서 정지했을 때의 중력·스프링 토크 τ = qfrc_bias − qfrc_passive를 구해 ctrl = q + τ/kp로 더한다(구동기 한도로 자름).
# --no-gravity-ff를 주면 이전 동작(ctrl = q)으로 돌려 전후를 비교할 수 있다. 실제 제어(8일차)에서 적분·중력 보상으로 바뀔 임시 방식이다.
GRAVITY_FF = "--no-gravity-ff" not in sys.argv
KP = m.actuator_gainprm[:6, 0].copy()
FMAX = m.actuator_forcerange[:6, 1].copy()
gff = mujoco.MjData(m)


def gravity_ctrl(q):
    """목표 각도 q(6개)에서 중력·스프링을 이기는 ctrl."""
    if not GRAVITY_FF:
        return q
    gff.qpos[:] = d.qpos
    gff.qvel[:] = 0
    gff.qpos[:6] = q
    mujoco.mj_forward(m, gff)
    tau = (gff.qfrc_bias - gff.qfrc_passive)[:6]
    return q + np.clip(tau, -FMAX, FMAX) / KP


# ---- 자세마다 모니터암 목표를 먼저 푼다 ----
q_cur = m.key_qpos[KEYS["sit"]][:6].copy()
rng_ik = np.random.default_rng(0)
plans = []
for name in ORDER:
    q_cur, warn = plan(name, q_cur, eye_at(name), rng_ik)
    plans.append((name, q_cur.copy(), warn))

try:
    FONT = ImageFont.truetype("/System/Library/Fonts/AppleSDGothicNeo.ttc", 20)
    FONT_BIG = ImageFont.truetype("/System/Library/Fonts/AppleSDGothicNeo.ttc", 30)
except OSError:
    FONT = FONT_BIG = ImageFont.load_default()

opt = mujoco.MjvOption()
back_cam = mujoco.MjvCamera()
back_cam.type = mujoco.mjtCamera.mjCAMERA_FREE
back_cam.lookat[:] = [0.0, -0.20, 1.00]
back_cam.distance, back_cam.azimuth, back_cam.elevation = 3.0, 145.0, -18.0


def overlay(img, title, msg):
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im)
    dr.rectangle([0, 0, W, 34], fill=(20, 20, 24))
    dr.text((10, 5), title, font=FONT, fill=(255, 255, 255))
    if msg:
        tw = dr.textlength(msg, font=FONT_BIG)
        dr.rectangle([(W - tw) / 2 - 12, H - 70, (W + tw) / 2 + 12, H - 24], fill=(200, 40, 30))
        dr.text(((W - tw) / 2, H - 66), msg, font=FONT_BIG, fill=(255, 255, 255))
    return np.asarray(im)


make_video = "--no-video" not in sys.argv
frames = {"back": [], "arm": []}
rend = mujoco.Renderer(m, H, W) if make_video else None

# ---- 시뮬레이션 ----
mujoco.mj_resetDataKeyframe(m, d, KEYS["sit"])
mujoco.mj_forward(m, d)
closest = {k: 9.0 for k in GROUPS}
rows = []
sags = []
steps_per_frame = round(1 / FPS / m.opt.timestep)
step = 0


def run_segment(label, k_from, k_to, q_from, q_to, warn):
    """사람 1초 이동 → 모니터암 4초 minimum jerk 이동 → 0.5초 유지."""
    global step
    a, b = KEYS[ORDER[k_from]], KEYS[ORDER[k_to]]
    mpos_a, mpos_b = m.key_mpos[a].reshape(-1, 3), m.key_mpos[b].reshape(-1, 3)
    mq_a, mq_b = m.key_mquat[a].reshape(-1, 4), m.key_mquat[b].reshape(-1, 4)
    total = PERSON_T + ARM_T + HOLD_T
    n = round(total / m.opt.timestep)
    for i in range(n):
        t = i * m.opt.timestep
        sp = min(t / PERSON_T, 1.0)
        d.mocap_pos[:] = (1 - sp) * mpos_a + sp * mpos_b
        d.mocap_quat[:] = nlerp(mq_a, mq_b, sp)
        sa = min(max((t - PERSON_T) / ARM_T, 0.0), 1.0)
        d.ctrl[:6] = gravity_ctrl(q_from + (q_to - q_from) * minjerk(sa))
        mujoco.mj_step(m, d)
        step += 1
        if step % 10 == 0:
            for g_name, gs in GROUPS.items():
                closest[g_name] = min(closest[g_name], min_dist(d, ROBOT_GEOMS, gs))
        if make_video and step % steps_per_frame == 0:
            dist = np.linalg.norm(d.site_xpos[SITE] - d.site_xpos[EYE])
            herr = (d.site_xpos[SITE][2] - d.site_xpos[EYE][2]) * 1000
            title = f"{label}   눈–화면 {dist:.3f} m   높이 오차 {herr:+.1f} mm"
            msg = warn if t >= PERSON_T else ""
            for view in ("back", "arm"):
                if view == "arm":
                    rend.update_scene(d, camera="view_arm", scene_option=opt)
                else:
                    rend.update_scene(d, camera=back_cam, scene_option=opt)
                frames[view].append(overlay(rend.render(), title, msg))
    mujoco.mj_forward(m, d)
    dist = float(np.linalg.norm(d.site_xpos[SITE] - d.site_xpos[EYE]))
    herr = float((d.site_xpos[SITE][2] - d.site_xpos[EYE][2]) * 1000)
    # 처짐 = 목표 각도 q_to에서 기구학으로 계산한 화면 가운데와 실제 화면 가운데의 거리(mm)
    gff.qpos[:] = d.qpos
    gff.qpos[:6] = q_to
    mujoco.mj_kinematics(m, gff)
    sag = float(np.linalg.norm(d.site_xpos[SITE] - gff.site_xpos[SITE]) * 1000)
    sags.append(sag)
    rows.append((ORDER[k_to], dist, herr, warn, min_dist(d, [GID("monitor_body")], GROUPS["물건"]), sag))


# 처음 0.5초는 그대로 둔다(첫 구간에 포함하지 않고 sit 상태를 한 번 보여 줌)
for k in range(len(ORDER) - 1):
    name_to, q_to, warn = plans[k + 1]
    run_segment(f"{ORDER[k]} → {name_to}", k, k + 1, plans[k][1], q_to, warn)

print("자세별 결과(자세 도착 뒤 0.5초 유지한 값)")
print("| 자세 | 눈–화면 거리(m) | 높이 오차(mm) | 모니터 아래 끝–물건(mm) | 처짐(mm) | 화면 글자 |")
print("|---|---|---|---|---|---|")
for name, dist, herr, warn, gap, sag in rows:
    print(f"| {name} | {dist:.3f} | {herr:+.1f} | {gap*1000:.1f} | {sag:.2f} | {warn or '-'} |")
print(f"중력 보상 {'켬' if GRAVITY_FF else '끔(--no-gravity-ff)'} · 처짐 최대 {max(sags):.2f} mm · 평균 {sum(sags)/len(sags):.2f} mm")
print("움직이는 동안 모니터암·모니터와 가장 가까웠던 거리")
for g_name, v in closest.items():
    print(f"- {g_name}: {v*1000:.1f} mm")

if make_video:
    MEDIA.mkdir(parents=True, exist_ok=True)
    ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    for view, fr in frames.items():
        mp4 = MEDIA / f"demo_motion_{view}.mp4"
        p = subprocess.Popen([ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                              "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264",
                              "-pix_fmt", "yuv420p", "-crf", "24", str(mp4)], stdin=subprocess.PIPE)
        for f in fr:
            p.stdin.write(np.ascontiguousarray(f).tobytes())
        p.stdin.close()
        p.wait()
        gif = [Image.fromarray(f).resize((GIF_W, GIF_W * H // W), Image.LANCZOS).quantize(128)
               for f in fr[:: FPS // 10]]
        gif[0].save(MEDIA / f"demo_motion_{view}.gif", save_all=True, append_images=gif[1:],
                    duration=100, loop=0, optimize=True)
        print("저장:", mp4, "및 GIF", len(fr), "프레임")
