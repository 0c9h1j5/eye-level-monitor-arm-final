"""이벤트와 시험 결과를 남긴다(D06-5 상태 변화, D06 인터페이스 ⑧). 결과는 results/·logs/에 쓰고 시드 0 데모만 보관한다."""
from __future__ import annotations

import csv
import json
from pathlib import Path


def log_event(path, t, event) -> None:
    """시각(s), 이벤트(dict) → JSON 한 줄을 덧붙인다."""
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open("a", encoding="utf-8") as f:
        f.write(json.dumps({"t": round(float(t), 4), **event}, ensure_ascii=False) + "\n")


def write_result(path, row) -> None:
    """시험 값(dict) → CSV 한 줄. 파일이 없으면 머리줄을 먼저 쓴다."""
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    new = not p.exists() or p.stat().st_size == 0
    with p.open("a", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row), lineterminator="\n")
        if new:
            w.writeheader()
        w.writerow(row)
