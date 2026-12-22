"""PC 프로그램 자리: 팔이 보낸 문구를 팝업으로 띄우고 살아 있다는 신호를 보낸다. 통합 실행에서는 화면 대신 기록으로 남긴다."""
from __future__ import annotations

SHOWN: list = []


def show_popup(kind, text) -> None:
    """종류(제안·알림·경고·설치), 문구 → 팝업. 시뮬레이션에서는 SHOWN 목록에 남긴다(R-17)."""
    SHOWN.append((kind, text))


def heartbeat(t, stop_input_ok=True) -> dict:
    """시각 → 팔에 보낼 생존 신호. 정지 입력 장치 상태를 함께 싣는다(R-18, 명세 decision_fsm 23)."""
    return {"t": float(t), "stop_input_ok": bool(stop_input_ok)}
