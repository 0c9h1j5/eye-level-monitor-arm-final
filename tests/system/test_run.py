"""통합 실행 한 장면(python -m eye_level_arm.run)을 끝까지 돌리고 같은 기록에서 R-01·02·03·11·15를 채점한다.

사람 입력(눈 위치·손바닥·자세 변화·생존 신호)은 시뮬레이션 값이다. 실패도 그대로 기록에 남는다.
"""
import csv

from eye_level_arm.run import run


def test_one_scene_runs_end_to_end_and_scores(tmp_path):
    rows = {r["item"]: r for r in run(tmp_path)}
    for name in ("앉기(손바닥 승인부터)", "기대기(따라가기, 1 s 유지 뒤 출발부터)", "서기(따라가기, 일어서기 시작부터)"):
        r = rows[name]
        assert (r["R01"], r["R02"], r["R03"]) == (1, 1, 1), r
        assert r["entry_s"] is not None and r["entry_s"] + 0.1 <= 6.0
    stop = rows["이동 중 연결 끊김 정지(R-11·18)"]
    assert stop["R03"] == 1 and stop["entry_s"] <= 1.0
    assert rows["쉬는 자세 도착(외장 전원 하강)"]["R03"] == 1
    assert [r for k, r in rows.items() if k.startswith("2.5 kg")][0]["R03"] == 1
    # 기록 파일: 상태 변화(JSONL), 궤적, 채점표
    assert (tmp_path / "events.jsonl").read_text(encoding="utf-8").count('"state"') >= 8
    with open(tmp_path / "score.csv", encoding="utf-8") as f:
        assert len(list(csv.DictReader(f))) == 6
