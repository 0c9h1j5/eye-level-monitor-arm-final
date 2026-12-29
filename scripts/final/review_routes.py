"""기존 정전 230개와 세로 4개 중 순차 복귀가 기한을 넘기거나 세로인 출발."""
import numpy as np
from check_descent_bank import portrait_starts, power
from eye_level_arm.control.motion import return_points, trapezoid_duration
from eye_level_arm.run import REST, descent_segment_ok, CFG


OFFSET_J2_DEG = 18


def review_starts():
    yield from portrait_starts()
    for i in power.valid_routes():
        q = power.waypoints(power.ROUTES["routes"][i])[0]
        points = return_points(q, REST, descent_segment_ok, combined=False)
        if points is not None:
            t = sum(trapezoid_duration(a,b,descent=True) for a,b in zip((q,*points),points))
            if t + CFG["power"]["pad_hold_s"] > CFG["power"]["descent_s"]:
                yield str(i), q


def offset_starts():
    """J3 55.4°에서 외접 상자로 머그컵 간격이 부족한 출발을 보수적으로 선별."""
    from eval_gap import scene, nearest
    from eye_level_arm.safety.safety import normal_goal, six_axis_ok
    import mujoco as mj
    m,d,moving,groups = scene()
    for i in power.valid_routes():
        q = power.waypoints(power.ROUTES["routes"][i])[0]
        if not (normal_goal(q,returning=True) and six_axis_ok(q)):
            continue
        d.qpos[:6] = (q[0],REST[1],np.radians(CFG["power"]["o4_stage_deg"]),*REST[3:])
        mj.mj_forward(m,d)
        if nearest(m,d,moving,groups["item"])[0] < CFG["safety"]["item_gap_m"]:
            yield str(i), q


def export(folder):
    """검사한 출발각에 대해 연동, 시간, 충돌, 간격, 토크, 전원을 모두 통과해야 채택한다."""
    import csv
    import sys
    from eye_level_arm.control.motion import candidate_descent
    from eye_level_arm.run import StopTorqueModel
    selected = {}
    model = StopTorqueModel()
    for tag, starts, angle in (("combined", review_starts(), CFG["rest"]["j2_deg"]),
                               ("offset", offset_starts(), OFFSET_J2_DEG)):
        poses = dict(starts)
        with (folder/f"{tag}.csv").open() as f:
            rows = list(csv.reader(f))
        if len(poses) != len(rows) or {r[0] for r in rows} != poses.keys():
            raise ValueError(f"{tag} 표본 누락 또는 중복")
        bank = (folder/f"{tag}_bank.txt").read_text().splitlines()
        if len(bank) != 6 or not all(f"통과 {len(rows)} / {len(rows)} " in bank[i] for i in (1,2,4,5)):
            raise ValueError(f"{tag} 전원 검사 미통과")
        for name,mode,t,item,person,hit,stop,static,obj,valid in rows:
            q = poses[name]
            p = candidate_descent(q, REST, descent_segment_ok, model.ratio, combined=True,
                             stage_j2=np.radians(angle))
            if mode != tag or p.result != "ok" or not abs(float(t)-sum(p.durations_s)) < 1e-5:
                raise ValueError(f"{name} 재계산 경로 불일치")
            if (int(valid) and not int(hit) and float(static)<=1
                    and float(stop)<=CFG["drive"]["stop_ratio_max"]
                    and float(item)>=1000*CFG["safety"]["item_gap_m"]
                    and float(person)>=1000*CFG["safety"]["person_gap_m"]):
                selected[name] = [*np.round(np.degrees(q),9),angle]
    expected = dict(review_starts()) | dict(offset_starts())
    if selected.keys()!=expected.keys():
        raise ValueError(f"검사 미통과 {expected.keys()-selected.keys()}")
    out = csv.writer(sys.stdout,lineterminator="\n")
    out.writerow(["j1","j2","j3","j4","j5","j6","stage_j2"])
    out.writerows(selected[key] for key in sorted(selected))


if __name__ == "__main__":
    import sys
    from pathlib import Path
    export(Path(sys.argv[1]))
