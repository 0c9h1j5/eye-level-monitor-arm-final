# 명세 점검 — io/notify

[명세](./io_notify.md) · D03 R-17·18 · 2026-12-17

| 규칙 | 확인한 코드 | 시험 | 결과 |
|---|---|---|---|
| 초기 점검 1 | show_popup, heartbeat | 없음 | 문구와 시각을 받는 함수 입구만 확인했다. 팝업과 신호 전송은 미구현이다. |
| 현재 2 | show_popup, heartbeat | test_run.py | 통합 실행에서 사용 |
