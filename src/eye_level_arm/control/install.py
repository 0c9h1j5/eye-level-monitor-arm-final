"""일체형 출하 장착 후 기동 점검(R-16)."""
from eye_level_arm.interfaces import SelfCheck


def ready(checks: SelfCheck | None) -> bool:
    return bool(checks and checks.drives_ok and checks.reserve_ok and checks.rest_contact)
