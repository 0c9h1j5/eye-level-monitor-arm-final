import sys, numpy as np
sys.path.insert(0, "scripts")
import analysis as A
from kin import CLAMP_INNER_Y
sc = A.eyes_from_scene(); off = A.scene_offset(CLAMP_INNER_Y)
sit = np.array([-35, 47.8, -22.5]); V = np.array([22, 32, 16.]); Acc = np.array([8.8, 12.8, 6.4])
def tmin(d): d = np.abs(d); return np.max(np.maximum(2*d/V, 2*np.sqrt(d/Acc)), axis=-1)
for nm in ("stand", "recline"):
    eye = (np.asarray(sc[nm]["eye"]) - off) * 1000
    c = A.planar_candidates(eye, A.GAZE[nm], A.PANEL_FRONT)
    T = tmin(c[:, :3] - sit)
    for lim in (0.5, 5, 10, 30):
        ok = c[:, 3] <= c[:, 3].min() + lim
        i = np.argmin(np.where(ok, T, 1e9))
        print(nm, "err<=best+", lim, "-> min time %.2f s" % T[i], c[i].round(2))
    ok = T <= 5.0
    if ok.any():
        i = np.argmin(np.where(ok, c[:, 3], 1e9)); print(nm, "best err within 5 s:", c[i].round(2), T[i].round(2))
    else:
        print(nm, "no candidate reachable in 5 s")
rest = np.array([20, 56.6, -43]); print("rest->sit", tmin(sit - rest))
eye_s = (np.asarray(sc["sit"]["eye"]) - off) * 1000
cs = A.planar_candidates(eye_s, 0.0, A.PANEL_FRONT); cs = cs[cs[:, 3] <= 30]
print("sit cands err<=30:", len(cs))
for nm, tol in (("recline", 30), ("stand", 5)):
    eye = (np.asarray(sc[nm]["eye"]) - off) * 1000
    c = A.planar_candidates(eye, A.GAZE[nm], A.PANEL_FRONT); c = c[c[:, 3] <= c[:, 3].min() + tol]
    best = (1e9, None)
    for k in range(0, len(cs), 200):
        T = tmin(cs[k:k+200, None, :3] - c[None, :, :3])
        i = np.unravel_index(np.argmin(T), T.shape)
        if T[i] < best[0]: best = (T[i], (cs[k+i[0]].round(1), c[i[1]].round(1)))
    print(nm, "best pair time %.2f" % best[0], best[1])
