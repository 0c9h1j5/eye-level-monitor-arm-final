"""출발각을 반올림하지 않는다. FCL과 전원 검산은 같은 후보를 차례로 사용한다."""
from pathlib import Path
import csv
import math
import sys
import numpy as np

from check_descent_bank import power, portrait_starts, REST, descent_segment_ok, StopTorqueModel
from eye_level_arm.control.motion import verified_returns, plan_descent, rechecked_returns
from eye_level_arm.run import CFG
from eye_level_arm.safety.safety import normal_goal, six_axis_ok


def originals():
    yield from portrait_starts()
    for i in power.valid_routes():
        q = power.waypoints(power.ROUTES["routes"][i])[0]
        if normal_goal(q,returning=True) and six_axis_ok(q):
            yield str(i), tuple(q)


def variants(limits=False):
    for name,q in originals():
        stage = verified_returns().get(tuple(q))
        if stage is not None:
            v = list(q)
            v[4] += math.radians(-.001 if v[4]>0 else .001)
            yield "near_"+name, tuple(v), True, stage, None
        elif name == "185":
            yield name, q, True, REST[1], math.radians(10)
        elif name != "113":
            yield name, q, False, REST[1], None
    yield "yaw",tuple(np.radians([150,0,0,0,0,0])),False,REST[1],None
    yield "fold",tuple(np.radians([0,-35,0,35,90,0])),True,REST[1],None
    if limits:
        for sign in (-1,1):
            q = tuple(np.radians([0,10,0,0,sign*CFG["joint"]["j5_limit_deg"],0]))
            yield f"limit_{sign}",q,False,REST[1],None


def decimals():
    """도 단위 재입력으로 달라진 출발만 오프라인에서 생성한다."""
    for name, q, _, stage, _ in variants():
        if name.startswith("near_"):
            value = tuple(np.radians(np.round(np.degrees(q), 3)))
            if value != q:
                yield "decimal_" + name, value, True, stage, None


def validate(folder):
    # 결합 경로 48개는 이전 검산에 이미 포함됐다. 이 표는 나머지와 추가 실험만 다룬다.
    with (folder/"candidates.csv").open() as f:
        checks = list(csv.reader(f))
    if len(checks)!=105 or len({r[0] for r in checks})!=105:
        raise ValueError("기존 순차 57개와 J5 변동 48개 필요")
    rows = {r[0]:r[1:] for r in checks}
    for name in ("113","185"):
        if not float(rows.pop(name)[2]) < CFG["safety"]["person_gap_m"]*1000:
            raise ValueError("이전 사람 간격 위반 미재현")
    for tag in ("diagnose","outside","limits"):
        with (folder/f"{tag}.csv").open() as f:
            for name,*values in csv.reader(f):
                if not name.endswith("_start"):
                    rows[name] = values
    bank = (folder/"supplement.txt").read_text().splitlines()
    if len(bank)!=6 or not all("통과 106 / 106 " in bank[i] for i in (1,2,4,5)):
        raise ValueError("복귀 전원 검사 미통과")
    limits = (folder/"limits_bank.txt").read_text().splitlines()
    if len(limits)!=6 or not all("통과 2 / 2 " in limits[i] for i in (1,2,4,5)):
        raise ValueError("손목 경계 전원 검사 미통과")
    model = StopTorqueModel()
    if len(rows)!=108:
        raise ValueError("검사 표본 누락")
    for name,q,combined,stage,first in variants(limits=True):
        t,item,person,hit,stop,static,_,valid = rows.pop(name)
        p = plan_descent(q,REST,descent_segment_ok,model.ratio)
        if not (rechecked_returns().get(q)==(combined,stage,first)
                and p.result=="ok" and abs(sum(p.durations_s)-float(t)) < 1e-5
                and int(valid)==1 and int(hit)==0 and float(static)<=1
                and float(stop)<=CFG["drive"]["stop_ratio_max"]
                and float(item)>=CFG["safety"]["item_gap_m"]*1000
                and float(person)>=CFG["safety"]["person_gap_m"]*1000):
            raise ValueError(f"{name} 복귀 검증 실패")


def validate_decimals(folder):
    from eye_level_arm.control.motion import candidate_descent
    with (folder/"exact.csv").open() as f:
        checks = list(csv.reader(f))
    rows = {row[0]:row[1:] for row in checks}
    bank = (folder/"decimal_bank.txt").read_text().splitlines()
    if (len(checks)!=20 or len(rows)!=20 or len(bank)!=6
            or not all("통과 20 / 20 " in bank[i] for i in (1,2,4,5))):
        raise ValueError("재입력 20건의 간격·전원 검사 필요")
    model = StopTorqueModel()
    for name,q,combined,stage,_ in decimals():
        t,item,person,hit,stop,static,_,valid = rows.pop(name)
        p = candidate_descent(q,REST,descent_segment_ok,model.ratio,combined=combined,stage_j2=stage)
        if not (p.result=="ok" and abs(sum(p.durations_s)-float(t)) < 1e-5
                and int(valid)==1 and int(hit)==0 and float(static)<=1
                and float(stop)<=CFG["drive"]["stop_ratio_max"]
                and float(item)>=CFG["safety"]["item_gap_m"]*1000
                and float(person)>=CFG["safety"]["person_gap_m"]*1000):
            raise ValueError(f"{name} 재입력 검증 실패")
    if rows:
        raise ValueError("재입력 목록 불일치")


def export(entries):
    writer = csv.writer(sys.stdout,lineterminator="\n")
    writer.writerow(["start","j1_rad","j2_rad","j3_rad","j4_rad","j5_rad","j6_rad","combined","stage_j2_rad","first_j2_rad"])
    for name,q,combined,stage,first in entries:
        writer.writerow([name,*q,int(combined),stage,first])


if __name__ == "__main__":
    if "--decimal" in sys.argv:
        validate_decimals(Path(sys.argv[1]))
        export(decimals())
    else:
        validate(Path(sys.argv[1]))
        export(variants(limits=True))
