"""정지 감속 사양(D06-4 정지 감속, D08 H-14). 100·150·200 ms 비교 결과 150 ms를 쓴다."""
import numpy as np
import pytest

from eye_level_arm.config import load_config
from eye_level_arm.control.motion import stop_velocity

CFG = load_config()
SAFETY = CFG["safety"]
DECEL = SAFETY["stop_decel_s"]


def test_stop_deceleration_is_150_ms():
    assert DECEL == 0.15


def test_stop_ramp_is_linear_and_ends_at_decel_time():
    v0 = np.radians(CFG["joint"]["cmd_speed_deg_s"])
    np.testing.assert_allclose(stop_velocity(v0, 0.0), v0)
    np.testing.assert_allclose(stop_velocity(v0, DECEL / 2), v0 / 2)
    np.testing.assert_allclose(stop_velocity(v0, DECEL), 0)
    np.testing.assert_allclose(stop_velocity(v0, 1.0), 0)
    t = np.linspace(0, DECEL, 1501)
    travel = np.trapezoid([stop_velocity(v0, x) for x in t], t, axis=0)
    np.testing.assert_allclose(travel, v0 * DECEL / 2, rtol=1e-6)    # 감속 중 각도 = 시작 속도 × 감속 시간 ÷ 2


def test_stop_fits_gap_prediction_and_near_zone():
    # 간격 예측: 감지 지연 + 감속 절반이 일찍 감지 시간 0.60 s 안이면 정지 뒤에도 40·50 mm가 남는다
    assert SAFETY["detection_delay_max_s"] + DECEL / 2 <= SAFETY["early_detect_s"]
    # 근접 구역(D03 R-08): 65.87 mm 안 0.24 m/s, 전환 22 ms + 계측 5 ms(D08 H-03) 뒤 감속해도 책상 40 mm 앞에서 멈춘다
    near_m, near_speed, switch_s = 0.06587, 0.24, 0.027
    assert near_speed * (switch_s + DECEL / 2) <= near_m - SAFETY["item_gap_m"]
    assert near_speed * (switch_s + 0.20 / 2) > near_m - SAFETY["item_gap_m"]    # 200 ms면 못 맞춘다


@pytest.mark.parametrize("decel", [0.10, 0.15, 0.20])
def test_decel_argument_overrides_config(decel):
    assert stop_velocity([1.0], decel / 2, decel_s=decel)[0] == pytest.approx(0.5)
    assert stop_velocity([1.0], decel, decel_s=decel)[0] == 0
