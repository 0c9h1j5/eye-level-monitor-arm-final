"""D03 판정 함수: 시험 한 번의 결과를 성공·실패·안전 중단으로 가른다.

R-01(거리), R-02(시선이 위로 기울면 시선 선에서 벗어난 거리, 그 밖에는 화면 가운데 높이 − 눈 높이),
R-03(맞춘 시간)과 충돌 0을 본다.
간격(40·50 mm)과 경로 전체의 충돌은 여기서 재지 않는다. 장면 시뮬레이션이 시험 내내
잰 결과(충돌 수, 간격을 한 번이라도 어겼는지)를 입력으로 받아 판정에 합친다.
"""


from eye_level_arm.config import load_config

LIMIT = load_config()["alignment"]


def alignment_checks(eye_screen_m, height_err_mm):
    """R-01과 R-02의 독립 판정. 충돌·간격을 측정하지 않은 실행에도 쓴다."""
    return (LIMIT["min_m"] <= eye_screen_m <= LIMIT["max_m"],
            abs(height_err_mm) <= LIMIT["error_mm"])


def within_deadline(settle_s):
    """R-03의 기한을 적용하는 이동에만 쓴다."""
    return 0.0 <= settle_s <= LIMIT["deadline_s"]


def judge_episode(eye_screen_m, height_err_mm, settle_s, collisions,
                  safety_stop=False, clearance_violation=False):
    """시험 한 번을 판정해 "success", "fail", "safety_stop" 중 하나를 돌려준다.

    - height_err_mm: R-02 오차(mm): 시선이 위로 기울면 화면 가운데가 시선 선에서 벗어난 거리, 그 밖에는 화면 가운데 높이 − 눈 높이.
    - 충돌이 있으면(collisions != 0) 언제나 "fail".
    - clearance_violation이 True면(시험 중 간격 R-08 40 mm·R-10 50 mm를 한 번이라도
      어겼으면. 접촉이 없어도) 언제나 "fail". 안전 중단이어도 마찬가지다.
    - safety_stop이 True면 R-01~R-03은 보지 않고 "safety_stop"을 돌려준다.
    - 아니면 R-01(0.50~0.70 m), R-02(-30~+30 mm), R-03(0 이상 6.0초 이내)을
      모두 지켜야 "success", 하나라도 어기면 "fail".
    """
    if collisions != 0 or clearance_violation:
        return "fail"
    if safety_stop:
        return "safety_stop"
    ok = all(alignment_checks(eye_screen_m, height_err_mm)) and within_deadline(settle_s)
    return "success" if ok else "fail"


def first_stable_entry(times, ok, hold_s=None):
    """시각 목록과 기준 안 여부 → 처음 들어와 hold_s(기본 1 s) 동안 계속 기준 안인 구간의 들어온 시각, 없으면 None.

    R-03: 기준에 들어온 뒤 1 s 유지되면 처음 들어온 시점을 쓴다.
    """
    hold_s = LIMIT["hold_s"] if hold_s is None else hold_s
    start = None
    for t, good in zip(times, ok):
        if good:
            start = t if start is None else start
            if t - start >= hold_s - 1e-9:
                return start
        else:
            start = None
    return None
