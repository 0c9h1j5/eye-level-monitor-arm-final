"""PC 프로그램의 USB 생존 신호 수신 모델. 수신 시각은 보드가 찍는다."""
import math


class PCLink:
    def __init__(self):
        self.last_heartbeat_s: float | None = None

    def receive(self, t: float) -> None:
        if math.isfinite(t) and (self.last_heartbeat_s is None or t > self.last_heartbeat_s):
            self.last_heartbeat_s = t
