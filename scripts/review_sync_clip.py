"""Rebase only the first real sample of each input at the next scheduled frame."""

import json

from review_rgb import root, v
from review_rgb_path import path
from review_trials import PALM


def sync():
    native = json.loads((root / "native.json").read_text())
    output = {}
    for key, a, b in [
        ("palm", 10.8, 20.4),
        ("moving", 17.1, 20.4),
        ("second_palm", 26.6, 32.4),
    ]:
        pre = [
            (k / 10, [PALM] if key == "moving" and 4 <= k < 11 else [])
            for k in range(12)
        ]
        real = [
            (x["t"], [v.Hand(**h) for h in x["hands"]])
            for x in native["rows"]
            if a <= x["t"] < b
        ]
        start = real[0][0]
        seq = [(t - start + 1.2, h) for t, h in real]
        result = path(pre + seq)
        result.update(
            start=start,
            original_first_arrival=1.24 + start - a,
            period=1 / native["fps"],
        )
        output[key] = result
        print(key, result["events"][:7], result.get("stop"))
    (root / "sync.json").write_text(json.dumps(output, default=float))


if __name__ == "__main__":
    sync()
