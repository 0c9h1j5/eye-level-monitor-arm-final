"""D07 앉기 눈 위치별 자동 전환 시간. uv run python scripts/final/check_sit_grid.py"""
import csv
import itertools
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from eye_level_arm.control import ik
from eye_level_arm.control.motion import plan_move, route_command
from eye_level_arm.run import CFG, EYES, StopTorqueModel, segment_ok


def entry(plan, eye, standing):
    """수평 시선에서 거리와 높이가 끝까지 기준 안에 드는 첫 5 ms 표본."""
    al = CFG["alignment"]
    total = sum(plan.durations_s)
    # 끝점이 기준 안에서 정지하므로 유지 확인 1초는 진입 시각에 더하지 않는다.
    first = None
    for t in reversed(np.arange(0, total + .005, .005)):
        q = route_command(plan.q_from, (*plan.waypoints, plan.q_goal), plan.durations_s, t)
        y, z, _ = ik.panel(q)
        if (abs((z-eye[2])*1000 + (plan.drop_mm if standing else 0)) > al["error_mm"] or
                not al["min_m"] <= np.hypot(y-eye[1], z-eye[2]) <= al["max_m"]):
            break
        first = t
    if first is None:
        raise ValueError("끝점 기준 미달")
    # 격자는 서기 인식 목표 0.5초를 쓴다. 대표 장면의 시드 0 모의 인식은 0.3초다.
    return round(first + .1 + (.5 if standing else 0), 3)


def main():
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(["dy_mm", "dz_mm", "j2_deg", "j3_deg", "j4_deg", "to_stand_s", "to_sit_s",
                  "stand_j2_deg", "stand_j3_deg", "stand_j4_deg"])
    model = StopTorqueModel()
    stand = tuple(np.radians(CFG["pose_deg"]["scene_stand"]))
    for dy, dz in itertools.product(range(-50, 51, 10), range(-20, 21, 10)):
        eye = tuple(EYES["sit"][0] + np.array([0, dy, dz])/1000)
        # 역방향은 모든 위치에서 같은 장면 서기 기준각으로 시작한다.
        sit = plan_move(stand, eye, EYES["sit"][1], segment_ok, model.ratio)
        if sit.result != "ok":
            raise ValueError((dy, dz, sit.result))
        up = plan_move(sit.q_goal, *EYES["stand"], segment_ok, model.ratio, direct=True)
        if up.result != "ok":
            raise ValueError((dy, dz, up.result))
        out.writerow([dy, dz, *np.degrees(sit.q_goal[1:4]).round(5),
                      entry(up, EYES["stand"][0], True), entry(sit, eye, False),
                      *np.degrees(up.q_goal[1:4]).round(5)])


if __name__ == "__main__":
    main()
