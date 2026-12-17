"""D03 판정 규칙 시험: R-01·R-02(기준선에서 벗어난 거리)·R-03, 충돌 0, 안전 중단, 접촉 없는 간격 위반. 작성 최현준.

간격(40·30·50 mm)과 경로 전체의 충돌은 장면 시뮬레이션 시험에서 따로 재고, 그 결과(간격 위반 여부)를 판정 입력으로 받는다.
height_err_mm는 R-02 오차(시선이 위로 기울면 시선 선 기준, 그 밖에는 화면 가운데 높이 − 눈 높이)를 입력으로 받는다.
"""
from eye_level_arm.logging.judge import judge_episode


def run(**kw):
    base = dict(eye_screen_m=0.60, height_err_mm=0.0, settle_s=3.0,
                collisions=0, safety_stop=False, clearance_violation=False)
    base.update(kw)
    return judge_episode(**base)


def test_normal_is_success():
    assert run() == "success"


def test_distance_edges_are_success():  # R-01 0.50~0.70 m, 경계 포함
    assert run(eye_screen_m=0.50) == "success"
    assert run(eye_screen_m=0.70) == "success"


def test_distance_outside_is_fail():  # R-01
    assert run(eye_screen_m=0.49) == "fail"
    assert run(eye_screen_m=0.71) == "fail"


def test_height_edges_are_success():  # R-02 -30~+30 mm, 경계 포함
    assert run(height_err_mm=30.0) == "success"
    assert run(height_err_mm=-30.0) == "success"


def test_height_outside_is_fail():  # R-02 양쪽 모두
    assert run(height_err_mm=31.0) == "fail"
    assert run(height_err_mm=-31.0) == "fail"


def test_settle_edge_is_success():  # R-03 5.0초 이내
    assert run(settle_s=5.0) == "success"


def test_settle_over_is_fail():  # R-03
    assert run(settle_s=5.1) == "fail"


def test_collision_is_fail():  # 충돌 0
    assert run(collisions=1) == "fail"


def test_safety_stop_without_collision():  # 안전 중단: R-01~R-03은 판정하지 않음
    assert run(safety_stop=True, height_err_mm=200.0, settle_s=12.0) == "safety_stop"


def test_safety_stop_with_collision_is_fail():  # 안전 중단이어도 충돌은 실패
    assert run(safety_stop=True, collisions=1) == "fail"


def test_negative_settle_is_fail():  # R-03 맞춘 시간은 0 이상
    assert run(settle_s=-0.1) == "fail"


def test_clearance_violation_without_contact_is_fail():  # 물건과 간격 20 mm(R-08 기준 40 mm 위반), 접촉 0, 나머지는 모두 기준 안
    assert run(eye_screen_m=0.60, height_err_mm=0.0, settle_s=3.0, collisions=0,
               clearance_violation=True) == "fail"
