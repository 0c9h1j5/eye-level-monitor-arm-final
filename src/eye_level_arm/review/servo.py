"""Position actuator comparison using identical MuJoCo dynamics and implicit damping."""

import numpy as np

from eye_level_arm.io.sim import ArmSim
from eye_level_arm.run import CFG, DT
from eye_level_arm.safety.safety import mechanical_ok


class Servo:
    def __init__(self, q, mode="existing"):
        self.sim = ArmSim(q)
        m = self.sim.model
        self.limit = np.array(CFG["drive"]["static_limit_nm"])
        m.actuator_forcelimited[:] = 1
        m.actuator_forcerange[:] = np.column_stack((-self.limit, self.limit))
        self.kp = m.actuator_gainprm[:, 0].copy()
        self.ki = np.zeros(6)
        if mode != "existing":
            if mode not in ("P", "PD", "PID"):
                raise ValueError(mode)
            # Replace the native bias coefficient, never stack torque on the position servo.
            m.actuator_biasprm[:, 2] = 0 if mode == "P" else -0.055 * self.kp
            if mode == "PID":
                self.ki = 0.4 * self.kp
        self.kd = -m.actuator_biasprm[:, 2].copy()
        self.reset()

    def reset(self):
        self.integral = np.zeros(6)

    def step(self, target, hold=False):
        if hold:
            self.reset()
        else:
            error = target - self.sim.q
            trial = self.integral + DT * error
            u = self.kp * error - self.kd * self.sim.qd + self.ki * trial
            allow = (abs(u) < self.limit) | (error * u < 0)
            self.integral[allow] = trial[allow]
        self.sim.step(target + self.ki * self.integral / self.kp)


def compare():
    start = np.radians(CFG["pose_deg"]["sit"])
    delta = np.radians([0, 2, -2, 1, 0, 0])
    rows = []
    for mode in ("existing", "P", "PD", "PID"):
        servo = Servo(start, mode)
        for phase in ("step", "return"):
            servo.reset()
            target = start + delta if phase == "step" else start
            sign = np.sign(target - servo.sim.q)
            errors, torque, mechanical = [], [], []
            for k in range(round(3 / DT)):
                servo.step(target)
                errors.append(np.degrees(servo.sim.q - target))
                torque.append(servo.sim.data.actuator_force.copy())
                mechanical.append(mechanical_ok(servo.sim.q))
            e = np.array(errors)
            bad = np.flatnonzero(abs(e).max(1) > 0.05)
            settled = (bad[-1] + 2) * DT if len(bad) else DT
            rows.append(
                dict(
                    mode=mode,
                    phase=phase,
                    overshoot_deg=float(np.maximum(e * sign, 0).max()),
                    residual_deg=float(abs(e[-1]).max()),
                    settled_s=float(settled) if settled <= 3 else None,
                    ripple_deg=float(np.ptp(e[-250:], axis=0).max()),
                    outside_samples=len(mechanical) - sum(map(bool, mechanical)),
                    peak_nm=np.max(np.abs(torque), axis=0).tolist(),
                    peak_error_trace_deg=np.max(abs(e[::10]), axis=1).round(6).tolist(),
                )
            )
    return rows
