"""Clocked offline fusion -> v1.0.2 FSM -> route -> simulator, without Scenario."""

from dataclasses import dataclass, replace

import numpy as np

from eye_level_arm.interfaces import Observation, SelfCheck
from eye_level_arm.run import (
    CFG,
    REST,
    Executor,
    Fsm,
    StopTorqueModel,
    Tracking,
    alignment_checks,
    alignment_error,
    can_keep_standing,
    plan_move,
    plan_retreat,
    segment_ok,
)

from .depth import Map
from .servo import Servo
from .vision import BASE, Features, Mount, Signals, locate


@dataclass
class Frame:
    t: float
    rgb: Features
    registered_depth: np.ndarray | None
    occupancy: Map | None
    depth_t: float
    map_t: float
    capture_q: np.ndarray | None = None
    encoder_t: float | None = None
    source: str = "base"


class Replay:
    def __init__(self, q=REST, mode="existing", *, standing=None):
        self.standing = standing
        self.comparing = False
        self.human_gap = None
        self.servo = Servo(q, mode)
        self.sim = self.servo.sim
        self.executor = Executor(q)
        self.model = StopTorqueModel()
        self.fsm = Fsm(stop_ratio=self.model.ratio)
        self.signals = Signals()
        self.mount = Mount()
        self.tracking = self.last = self.plan = self.person = None
        self.aligned = None
        self.valid = self.finishing = False
        self.gap = None
        self.drop = 0.0
        self.started = False
        self.recline_goal = None
        self.waiting = False
        self.events = []
        self.last_alert = -np.inf
        self.alert_map = None
        self.route_stop = False
        self.last_command = None
        self.requests = []
        self.reason = "waiting"

    def clear(self, points):
        return (
            self.map.clear(self.sim.q, points)
            and (self.alert_map is None or self.alert_map.clear(self.sim.q, points))
            and self.human.route_gap(self.sim.q, points)
            >= CFG["safety"]["person_gap_m"] + 0.015
        )

    def ingest(self, t, f, button):
        times = np.array([f.t, f.depth_t, f.map_t])
        valid = (
            np.isfinite(times).all()
            and np.all((t - times >= -1e-9) & (t - times <= 0.15))
            and np.ptp(times) <= 0.035
            and (self.last is None or np.all(times > self.last))
        )
        if valid:
            self.last = times
        camera = BASE
        if f.source == "screen":
            valid = (
                valid
                and f.capture_q is not None
                and np.shape(f.capture_q) == (6,)
                and np.isfinite(f.capture_q).all()
                and f.encoder_t is not None
                and abs(f.encoder_t - f.t) <= 0.005
            )
            if valid:
                camera = self.mount.screen(f.capture_q)
        elif f.source != "base":
            valid = False
        result = locate(f.t, f.rgb, f.registered_depth, camera) if valid else None
        self.reason = "clock" if not valid else "person" if result is None else "map"
        self.gap = None
        if result and f.occupancy is not None:
            p = result[0]
            landmarks = np.array([p.eye, p.shoulder_l, p.shoulder_r])
            self.human = Map(-np.inf, [(landmarks.min(0), landmarks.max(0))])
            points = (
                [] if self.plan is None else [*self.plan.waypoints, self.plan.q_goal]
            )
            self.gap = f.occupancy.route_gap(self.sim.q, points)
            # Compare capture times, never arrival order. A delayed RGB-D frame
            # cannot erase an obstacle seen by a newer asynchronous depth view.
            if f.map_t > self.last_alert:
                self.alert_map = None
            if self.alert_map is not None:
                self.gap = min(self.gap, self.alert_map.route_gap(self.sim.q, points))
            self.reason = (
                "clear"
                if self.gap >= CFG["safety"]["item_gap_m"] + 0.015
                else "blocked"
            )
            self.human_gap = self.human.route_gap(self.sim.q, points)
            if self.human_gap < CFG["safety"]["person_gap_m"] + 0.015:
                self.reason = "proximity"
        self.valid = self.reason == "clear"
        palm, fist = self.signals.update(f.t, f.rgb.hands, self.valid, button)
        if self.valid:
            self.person, self.raw = result
            self.map = f.occupancy
            if self.tracking is None:
                # No preloaded user coordinates. Use only a visible first measurement.
                self.tracking = Tracking(self.person, self.standing)
                self.tracking.seated_z = self.person.eye[2]
            self.posture = self.tracking.update(
                self.person,
                t,
                self.sim.q,
                command=self.executor.q_cmd,
                ratio=self.model.ratio,
                following=self.started,
            )
        return palm, fist

    def tick(self, t, frame=None, button=False, follow_off=False, *, depth_alert=None):
        ex = self.executor
        palm, fist = (False, False) if frame is None else self.ingest(t, frame, button)
        if self.last is None or t - min(self.last) > 0.15 + 1e-9:
            self.valid = False
            self.reason = "timeout"
        # Asynchronous depth can veto motion, never authorize it or refresh RGB.
        if depth_alert is not None:
            stamp, occupancy = depth_alert
            route = (
                [] if self.plan is None else [*self.plan.waypoints, self.plan.q_goal]
            )
            fresh = (
                np.isfinite(stamp)
                and 0 <= t - stamp <= 0.15
                and stamp > self.last_alert
                and (self.last is None or stamp > self.last[2])
            )
            if fresh:
                self.last_alert = stamp
                if occupancy is not None:
                    # Retain even if the current pose is clear: the next plan
                    # (including a retreat) may cross this map on this very tick.
                    self.alert_map = occupancy
            if (
                not fresh
                or occupancy is None
                or self.last is None
                or not occupancy.clear(self.sim.q, route)
            ):
                self.valid = False
                self.reason = "depth_veto"
        # Planning runs after the FSM. Deliver its veto on the next step even
        # when a fresh main frame arrives before the FSM sees the stop.
        if self.route_stop:
            self.route_stop = False
            self.valid = False
            self.reason = "route_stop"
        if not self.valid or button or follow_off:
            self.signals.reset()
            palm = False
        if self.person is None:
            self.servo.step(ex.command(t), hold=True)
            return "hold"
        stopped = bool(
            np.max(abs(np.degrees(self.sim.qd))) < CFG["motion"]["stopped_deg_s"]
        )
        person = replace(
            self.person, palm_new=palm and stopped and not ex.busy(t), fist_new=fist
        )
        events, moving, held, direction, closing = self.posture
        if stopped and not ex.running(t):
            self.finishing = False
        stored = self.tracking.stored
        measured = list(person.eye)
        if (
            stored
            and person.gaze[2] <= 0
            and abs(measured[2] - stored[0][2])
            <= CFG["standing"]["observation_noise_m"]
        ):
            measured[2] = stored[0][2]
        measured = tuple(measured)
        same = False
        if (
            self.comparing
            and self.plan
            and not moving
            and held >= CFG["follow"]["approach_hold_s"]
        ):
            self.comparing = False
            correction = plan_move(
                self.plan.q_from, measured, person.gaze, segment_ok, self.model.ratio
            )
            if correction.result == "ok" and correction.drop_mm:
                same = can_keep_standing(
                    self.plan.q_goal, measured, correction.drop_mm, correction.q_goal
                )
                if same and self.drop != correction.drop_mm:
                    self.drop = correction.drop_mm
                    self.aligned = None
        dist, err, _ = alignment_error(*self.sim.screen(), measured, person.gaze)
        aligned = self.valid and all(alignment_checks(dist, err + self.drop))
        self.aligned = (
            (t if self.aligned is None else self.aligned) if aligned else None
        )
        at_recline = (
            self.recline_goal is not None
            and stopped
            and not ex.busy(t)
            and np.max(abs(np.degrees(self.sim.q - self.recline_goal)))
            < CFG["motion"]["arrival_deg"]
        )
        obs = Observation(
            t,
            person,
            events,
            t,
            button or not self.valid,
            False,
            False,
            False,
            self.plan,
            self.aligned is not None and t - self.aligned >= CFG["alignment"]["hold_s"],
            checks=SelfCheck(True, True, True),
            registered=self.valid,
            stopped=stopped,
            at_recline=at_recline,
            q_now=tuple(self.sim.q),
            posture_moving=moving,
            posture_held_s=held,
            move_toward_person=direction,
            person_closing=closing,
            follow_off=follow_off,
            finishing=self.finishing,
            same_standing_target=same,
        )
        previous = self.fsm.state
        cmd = self.last_command = self.fsm.step(obs)
        if previous == "S2" and cmd.state == "S1":
            self.tracking.monitor.suppress(person)
            events.posture_changed = False
        action = cmd.action
        if not self.valid or button or fist or follow_off:
            action = "hold"
        if cmd.state != "S3" or not self.valid or button or fist or follow_off:
            self.waiting = self.comparing = False
        if action == "plan":
            ex.stop(t)
            self.started = self.finishing = False
            self.aligned = self.plan = None
            self.comparing = cmd.target == "stored"
            self.target = stored if self.comparing else (measured, person.gaze)
            self.requests.append(
                dict(t=round(t, 6), target="stored" if self.comparing else "measured")
            )
            self.waiting = self.target is not None
            if not self.waiting:
                self.valid = False
                self.reason = "unregistered"
        if self.waiting:
            if stopped and not ex.busy(t):
                self.waiting = False
                plan = plan_move(ex.q_cmd, *self.target, segment_ok, self.model.ratio)
                if plan.result == "ok" and self.clear([*plan.waypoints, plan.q_goal]):
                    self.requests[-1].update(
                        planned=round(t, 6),
                        goal_deg=np.degrees(plan.q_goal).round(6).tolist(),
                    )
                    self.plan = plan
                    self.drop = plan.drop_mm
                else:
                    self.valid = False
                    self.route_stop = True
                    self.reason = "route"
        elif action == "move" and self.plan is not None:
            if not self.started:
                self.recline_goal = (
                    np.asarray(self.plan.q_goal) if self.target[1][2] > 0.3 else None
                )
                self.requests[-1]["started"] = round(t, 6)
                ex.start(self.plan, t)
                self.started = True
        elif action == "retreat":
            if self.recline_goal is not None and not ex.busy(t) and stopped:
                plan = plan_retreat(ex.q_cmd, self.model.ratio)
                if (
                    plan.result == "ok"
                    and sum(plan.durations_s) <= CFG["motion"]["retreat_s"] + 1e-9
                    and self.clear([*plan.waypoints, plan.q_goal])
                ):
                    plan.durations_s = (CFG["motion"]["retreat_s"],)
                    self.plan = plan
                    ex.start(plan, t)
                    # A veto leaves the arm at recline, eligible for a fresh request.
                    self.recline_goal = None
                    self.started = True
                    self.finishing = False
                else:
                    action = "hold"
                    self.valid = False
                    self.route_stop = True
                    self.reason = "retreat"
        else:
            if (
                not self.valid
                or button
                or fist
                or follow_off
                or cmd.state not in ("S1", "S2")
                or not obs.reserve_ok
                or closing
                or events.absent
                or events.head_forward
                or events.shoulder_forward
                or cmd.warning_sound
            ):
                self.finishing = False
            elif (
                previous == "S10"
                and cmd.state == "S1"
                and ex.route is not None
                and t >= ex.route[3] + sum(ex.route[2])
            ):
                # A normal retreat ends on this tick. Commit the final setpoint
                # before stop clears the route. One ULP covers (5.1 - 3.1) < 2.
                # Executor.command clamps elapsed time to the approved duration.
                ex.command(np.nextafter(t, np.inf))
            elif cmd.finish_move and self.plan is not None:
                self.tracking.monitor.set_reference(person)
                events.posture_changed = False
                self.finishing = ex.running(t) or not stopped
            if not self.finishing:
                ex.stop(t)
                self.started = False
                self.plan = None
        if (
            not self.events
            or self.events[-1][1:3] != [cmd.state, action]
            or palm
            or fist
        ):
            self.events.append(
                [round(t, 4), cmd.state, action, self.reason, palm, fist]
            )
        self.servo.step(ex.command(t), hold=not self.started)
        return action
