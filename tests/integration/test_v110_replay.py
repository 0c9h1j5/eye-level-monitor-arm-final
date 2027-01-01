import importlib.util
from pathlib import Path

import numpy as np

from eye_level_arm.review.vision import Features, Hand

path = Path(__file__).parents[2] / "scripts" / "review_replay.py"
spec = importlib.util.spec_from_file_location("review_replay", path)
replay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(replay)


def test_video_without_paired_depth_never_moves(tmp_path):
    records = [(i / 10, Features([Hand("Open_Palm", 0.99, 4)]), (360, 640)) for i in range(10)]
    report = replay.synchronized(records, tmp_path)
    assert not report["events"]
    assert np.max(abs(np.asarray(report["speed_deg_s"]))) < 1e-6
    assert report["stopped"] is None
