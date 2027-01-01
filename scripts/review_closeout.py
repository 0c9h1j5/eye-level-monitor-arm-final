"""Offline Windows verification only. The scorer never writes to the replay."""

import argparse
import csv
import importlib.util
import json
from pathlib import Path

import mujoco
import numpy as np

from eye_level_arm.io.sim import ArmSim
from eye_level_arm.review.depth import estimate, render
from eye_level_arm.review.loop import Replay
from eye_level_arm.run import CFG, DT

ROOT = Path(__file__).resolve().parents[1]
STOP = CFG["motion"]["stopped_deg_s"]
ARRIVE = CFG["motion"]["arrival_deg"]


class Recorded(Replay):
    """Record pre-integration feedback and the command issued at that instant."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.samples = []
        self.goal = None

    def tick(self, t, *args, **kwargs):
        assert abs(self.sim.data.time - t) < 1e-9
        q, v = self.sim.q, self.sim.qd
        center = self.sim.screen()[0] * 1000
        action = super().tick(t, *args, **kwargs)
        if self.started and self.plan is not None and self.goal is None:
            self.goal = np.array(self.plan.q_goal)
        self.samples.append(
            (
                round(t, 6),
                self.fsm.state,
                action,
                q,
                v,
                center,
                self.executor.q_cmd.copy(),
                self.started,
                self.executor.busy(t),
            )
        )
        return action


def fixture(path):
    # Execute the original fixture in its own module. Only the recorder differs.
    spec = importlib.util.spec_from_file_location("case_source", ROOT / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    instances = []

    def make(*args, **kwargs):
        instances.append(Recorded(*args, **kwargs))
        return instances[-1]

    module.Replay = make
    return module, instances


def position(q):
    return ArmSim(q).screen()[0] * 1000


def retry(case, out):
    f, instances = fixture("tests/integration/test_depth_veto.py")
    f.test_retry_retreat_after_clear_and_second_palm(case)
    (arm,) = instances
    start = 2700
    assert len(arm.samples) == 3001 and arm.samples[start][:3] == (
        5.4,
        "S10",
        "retreat",
    )
    old = (ROOT / "logs/v110/retry/final.txt").read_text(encoding="utf8")
    line = next(
        x
        for x in old.split("retry " + case + "\n")[1].splitlines()
        if x.startswith("6.0 ")
    )
    _, state, _, q, v, c, *_ = arm.samples[-1]
    assert state == "S10" and str(np.degrees(q).round(7).tolist()) in line
    assert (
        str(c.round(7).tolist()) in line
        and abs(max(abs(np.degrees(v))) - float(line.split()[-1])) < 1e-9
    )
    # Continue holding the same palm. No new edge, no stop or mode change.
    for k in range(3001, 4751):
        t = k * DT
        frame = None
        if k % 50 == 0:
            stamp = round(t - 0.04, 6)
            frame = f.Frame(
                stamp, f.Features([f.PALM], f.UV), f.DEPTH, f.DESK, stamp, stamp
            )
        arm.tick(t, frame)
    rows = arm.samples
    times, states, actions, qs, vs, cs, cmds, started, busy = zip(*rows)
    q, v, c, cmd = np.degrees(qs), np.degrees(vs), np.array(cs), np.degrees(cmds)
    target = np.degrees(arm.goal)
    goal = position(arm.goal)
    speed = np.max(abs(v), axis=1)
    err = np.max(abs(q - target), axis=1)
    with (out / (case + ".csv")).open("x", newline="") as fp:
        w = csv.writer(fp)
        w.writerow(
            [
                "t_s",
                "state",
                "action",
                "started",
                "busy",
                *[
                    f"{key}{i}"
                    for key in ("goal_deg", "command_deg", "q_deg", "vel_deg_s")
                    for i in range(1, 7)
                ],
                "x_mm",
                "y_mm",
                "z_mm",
                "stopped",
                "arrived",
            ]
        )
        for i in range(len(rows)):
            w.writerow(
                [
                    times[i],
                    states[i],
                    actions[i],
                    started[i],
                    busy[i],
                    *target,
                    *cmd[i],
                    *q[i],
                    *v[i],
                    *c[i],
                    speed[i] < STOP,
                    err[i] < ARRIVE,
                ]
            )
    end = next((i for i in range(start, len(rows)) if actions[i] != "retreat"), None)
    assert end is not None, "no retreat end within observation window"
    stop = next((i for i in range(end, len(rows)) if speed[i] < STOP), None)
    assert stop is not None, "no stopped sample"

    def snapshot(i):
        return dict(
            t=times[i],
            state=states[i],
            action=actions[i],
            q_deg=q[i].tolist(),
            v_deg_s=v[i].tolist(),
            y_mm=c[i, 1],
            max_error_deg=err[i],
            max_speed=speed[i],
            cmd_error_deg=max(abs(cmd[i] - target)),
        )

    restart = any(
        a != "hold" or s or b
        for a, s, b in zip(actions[end:], started[end:], busy[end:])
    )
    result = dict(
        case=case,
        events=arm.events,
        goal_deg=target.tolist(),
        goal_mm=goal.tolist(),
        goal_dy_mm=goal[1] - c[start, 1],
        actual_dy_mm=c[-1, 1] - c[start, 1],
        peak_deg_s=np.max(abs(v[start:]), axis=0).tolist(),
        start=snapshot(start),
        prefix=snapshot(3000),
        hold=snapshot(end),
        before_stop=snapshot(stop - 1),
        stopped=snapshot(stop),
        last=snapshot(-1),
        hold_s=times[-1] - times[stop],
        after_stop_j2_deg=q[-1, 1] - q[stop, 1],
        after_stop_mm=np.linalg.norm(np.diff(c[stop:], axis=0), axis=1).sum(),
        last_second_peak_deg_s=max(speed[-501:]),
        last_second_drift_deg=np.ptp(q[-501:], axis=0).max(),
        command_variation_deg=np.ptp(cmd[end:], axis=0).max(),
        restart=restart,
        speed_rebound=bool(np.any(speed[stop:] >= STOP)),
        max_hold_error_deg=max(err[stop:]),
    )
    result["verified"] = bool(
        times[end] == 7.4
        and states[end] == "S1"
        and all(a == "retreat" for a in actions[start:end])
        and not restart
        and not result["speed_rebound"]
        and result["hold_s"] >= 1
        and max(err[stop:]) < ARRIVE
        and max(abs(cmd[-1] - target)) < ARRIVE
        and result["actual_dy_mm"] > 0
        and np.linalg.norm(c[-1] - goal) < 1
        and result["command_variation_deg"] < 1e-8
    )
    return result


def axis_gap(delta, axes, half, fixed):
    """Signed maximum separating-axis gap in metres, not Euclidean distance."""
    basis = np.eye(3)
    cross = np.cross(basis[:, None, :], axes.T[None, :, :]).reshape(-1, 3)
    length = np.linalg.norm(cross, axis=1)
    use = length > 1e-10
    u = np.vstack((basis, axes.T, cross[use] / length[use, None]))
    return np.max(abs(u @ delta) - abs(u @ axes) @ half - abs(u) @ fixed)


class Geometry:
    """Score two solid boxes after replay, without loading a sensor estimate."""

    def __init__(self, xyz, half):
        self.arm = ArmSim(np.zeros(6))
        m = self.arm.model
        ids = np.flatnonzero(m.geom_bodyid == m.body("link6").id)
        assert len(ids) == 1 and m.geom_type[ids[0]] == mujoco.mjtGeom.mjGEOM_BOX
        self.panel = int(ids[0])
        self.half = m.geom_size[self.panel].copy()
        self.xyz = np.array(xyz)
        self.fixed = np.array(half)

        def vec(v):
            return " ".join(map(str, v))

        self.m = mujoco.MjModel.from_xml_string(f"""<mujoco><worldbody>
          <geom name="item" type="box" pos="{vec(xyz)}" size="{vec(half)}"/>
          <body mocap="true"><geom name="panel" type="box" size="{vec(self.half)}"/></body>
          </worldbody></mujoco>""")
        self.d = mujoco.MjData(self.m)

    def distance(self, center, axes):
        self.d.mocap_pos[0] = center
        mujoco.mju_mat2Quat(self.d.mocap_quat[0], axes.ravel())
        mujoco.mj_forward(self.m, self.d)
        sat = axis_gap(center - self.xyz, axes, self.half, self.fixed)
        raw = mujoco.mj_geomDistance(self.m, self.d, 0, 1, 2.0, None)
        assert np.isfinite(raw) and np.isfinite(sat)
        if abs(sat) > 1e-8:
            assert (raw < 0) == (sat < 0), (raw, sat)
        assert raw >= sat - 1e-7 or sat < 0, (raw, sat)
        return 1000 * sat, 1000 * raw

    def score(self, q):
        a = self.arm
        a.data.qpos[:] = q
        mujoco.mj_forward(a.model, a.data)
        center = a.data.geom_xpos[self.panel].copy()
        axes = a.data.geom_xmat[self.panel].reshape(3, 3).copy()
        return center, axes, self.distance(center, axes)


def reference_checks():
    g = Geometry([0, 0, 0], [0.07, 0.07, 0.215])
    for offset in (0.02, 0.0, -0.005):
        sat, dist = g.distance(np.array([0, g.half[1] + 0.07 + offset, 0]), np.eye(3))
        assert abs(sat - offset * 1000) < 1e-6 and abs(dist - offset * 1000) < 1e-6, (
            offset,
            sat,
            dist,
        )
    # A positive control at a rotated pose detects incorrect frame conversion.
    axes = np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]])
    sat, dist = g.distance(np.array([0, 0.07 + g.half[2] + 0.012, 0]), axes)
    assert abs(sat - 12) < 1e-6 and abs(dist - 12) < 1e-6


def intrusions(out):
    source, instances = fixture("scripts/review_trials.py")
    old = json.loads((ROOT / "logs/v110/review.json").read_text(encoding="utf8"))
    previous = [old["runs"][3], old["independent"], *old["veto"]]
    table = estimate(render(source.OBJECTS))
    results = []
    for case, onset, y in (("object", 1.46, -0.19), ("late", 1.71, -0.31)):
        item = ("box", [0.0, y, 0.22], [0.07, 0.07, 0.215])
        if case == "object":
            assert item == source.INTRUDER
        blocked = estimate(render([item]))
        for fast in (False, True):
            # Camera receives only rendered depth. No score is available until all ticks finish.
            row = source.trial(case, table, blocked, fast)
            arm = instances.pop()
            prior = next(o for o in previous if o["case"] == case and o["fast"] == fast)
            for key in (
                "onset",
                "command",
                "stopped",
                "pre_mm",
                "braking_mm",
                "extra_mm",
                "pre_gap_mm",
                "braking_gap_mm",
            ):
                assert abs(row[key] - prior[key]) < 1e-7, (
                    case,
                    fast,
                    key,
                    row[key],
                    prior[key],
                )
            assert abs(row["onset"] - onset) < 1e-9
            # Separate scene: instant appearance, static until 2.400 s, then absent.
            g = Geometry(*item[1:])
            records = []
            with (out / (case + ("_fast" if fast else "_main") + ".csv")).open(
                "x", newline=""
            ) as fp:
                w = csv.writer(fp)
                w.writerow(
                    [
                        "t_s",
                        *[f"q{i}_rad" for i in range(1, 7)],
                        "x_m",
                        "y_m",
                        "z_m",
                        *[f"R{i}{j}" for i in range(3) for j in range(3)],
                        "box_x_m",
                        "box_y_m",
                        "box_z_m",
                        "sat_mm",
                        "geom_mm",
                        "gap_mm",
                    ]
                )
                for t, _, _, q, *_ in arm.samples:
                    if onset <= t < 2.4:
                        center, axes, (sat, raw) = g.score(q)
                        gap = max(0.0, raw)
                        w.writerow(
                            [t, *q, *center, *axes.ravel(), *g.xyz, sat, raw, gap]
                        )
                        records.append((t, sat, raw, gap))
            assert len(records) == round((2.4 - onset) / DT)

            def interval(a, b):
                values = [r for r in records if a <= r[0] <= b]
                overlaps = [r[0] for r in values if r[1] < -1e-5]
                return dict(
                    count=len(values),
                    min_mm=min(r[3] for r in values),
                    min_sat_mm=min(r[1] for r in values),
                    max_sat_mm=max(r[1] for r in values),
                    overlap_samples=len(overlaps),
                    first_overlap=overlaps[0] if overlaps else None,
                    near_zero_samples=sum(bool(abs(r[1]) <= 1e-5) for r in values),
                )

            results.append(
                dict(
                    case=case,
                    fast=fast,
                    onset=onset,
                    item=item,
                    panel_half_m=g.half.tolist(),
                    command=row["command"],
                    stopped=row["stopped"],
                    pre_mm=row["pre_mm"],
                    braking_mm=row["braking_mm"],
                    sensor_pre_gap_mm=row["pre_gap_mm"],
                    sensor_braking_gap_mm=row["braking_gap_mm"],
                    pre=interval(onset, row["command"]),
                    braking=interval(row["command"], row["stopped"]),
                    present=interval(onset, 2.398),
                )
            )
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    args = ap.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    reference_checks()
    results = intrusions(out)
    (out / "intrusions.json").write_text(json.dumps(results, indent=2))
    retries = [retry(case, out) for case in ("blocked", "stale")]
    (out / "retries.json").write_text(json.dumps(retries, indent=2))
    assert all(r["verified"] and r["hold"]["cmd_error_deg"] < 1e-9 for r in retries)
    print("Verified two retry paths, four depth runs and four geometry checks.")


if __name__ == "__main__":
    main()
