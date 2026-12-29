"""J3 운전 하한 밖의 시작 격자마다 첫 승인 목표를 기록한다."""
import csv
import itertools
import math
import sys

from eye_level_arm.control.motion import trapezoid_duration
from eye_level_arm.decision.fsm import Fsm
from eye_level_arm.interfaces import MovePlan
from eye_level_arm.io.sim import StopTorqueModel
from eye_level_arm.safety.safety import JOINT, front_margin_mm


def main():
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(["j2", "j3", "j4", "front_mm", "approved_j3"])
    f = Fsm(stop_ratio=StopTorqueModel().ratio)
    for b, c, d in itertools.product((-35, -20, -10, 0, 10, 20), (-164, -140, -120, -100, -86),
                                     (-43, -20, 0, 10, 35, 48)):
        start = tuple(map(math.radians, (0, b, c, d, 0, 0)))
        for target in (-85, -80, -60, -40, -20, 0):
            goal = tuple(map(math.radians, (0, b, target, d, 0, 0)))
            duration = trapezoid_duration(start, goal, JOINT["recovery_speed_scale"])
            plan = MovePlan("ok", goal, q_from=start, durations_s=(duration,))
            if f._plan_safe(plan, start):
                break
        else:
            target = ""
        out.writerow((b, c, d, round(front_margin_mm(start), 4), target))


if __name__ == "__main__":
    main()
