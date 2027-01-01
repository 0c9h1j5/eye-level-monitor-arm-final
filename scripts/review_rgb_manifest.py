"""Read-only retrospective file hashes. No inference or media decoding."""

from datetime import datetime, timezone
from hashlib import sha256
from pathlib import Path
import json
import sys

from review_assets import EXPECTED

base = Path("results/d22")
assets = Path("results/assets")
models = ["gesture.task", "face.task", "pose.task"]


def digest(p):
    with p.open("rb") as stream:
        h = sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
        return h.hexdigest()


def build():
    calls = []
    paths = {Path("scripts/review_assets.py"), Path("scripts/review_trials.py")}
    paths.update(Path("src/eye_level_arm/review").glob("*.py"))
    paths.update(assets / name for name in models)
    for name in models:
        assert digest(assets / name) == EXPECTED[name]

    def call(cmd, inputs, outputs, conditions, tasks=()):
        source = Path("scripts") / cmd.split()[0]
        deps = [source]
        if source.name != "review_rgb.py":
            deps += [Path("scripts/review_rgb.py")]
        if source.name in ("review_hand_clip.py", "review_sync_clip.py"):
            deps += [Path("scripts/review_rgb_path.py")]
        inputs = [*inputs, *(assets / task for task in tasks)]
        outputs = [base / (name + ".json") for name in outputs]
        paths.update([*deps, *inputs, *outputs])
        calls.append(
            dict(
                command="python scripts/" + cmd,
                conditions=conditions,
                scripts=[p.as_posix() for p in deps],
                inputs=[p.as_posix() for p in inputs],
                outputs=[p.as_posix() for p in outputs],
            )
        )

    for group in (["game", "news", "abc", "coffee"], ["squat"], ["cafe"]):
        files = []
        for n in group:
            path = assets / (n + (".mp4" if n == "cafe" else ".webm"))
            assert (
                digest(path) == json.loads((base / (n + ".json")).read_text())["sha256"]
            )
            files.append(path)
        call(
            "review_rgb.py " + " ".join(group),
            files,
            group,
            "Full frame, nominal 10 Hz, no depth",
            models,
        )
    call("review_rgb_path.py", [], ["eye"], "Synthetic fixture, pre-tick 4500, 9.000 s")
    for native in (False, True):
        call(
            "review_hand_clip.py" + (" --native" if native else ""),
            [assets / "game.webm"],
            ["native" if native else "hand"],
            "Fixed ROI 9-40 s, " + ("native fps" if native else "nominal 10 Hz"),
            models[:1],
        )
    call(
        "review_sync_clip.py",
        [base / "native.json"],
        ["sync"],
        "First recorded input at sim 1.200 s; 40 ms delay",
    )
    call(
        "review_mixed.py",
        [assets / "abc.webm"],
        ["mixed"],
        "First valid sample fixed, 45 deg, 0.78 m synthetic depth, post 4501 ticks, 9.002 s",
        models,
    )
    hashes = {p.as_posix(): digest(p) for p in sorted(paths)}
    for c in calls:
        files = {p: hashes[p] for k in ("scripts", "inputs", "outputs") for p in c[k]}
        c["snapshot_sha256"] = sha256(
            json.dumps(
                [c["command"], c["conditions"], files],
                sort_keys=True,
                separators=(",", ":"),
            ).encode()
        ).hexdigest()
    return dict(
        collected_utc=datetime.now(timezone.utc).isoformat(),
        runtime_base="46bd9c251ae3754436dfc6bc7450f372189e45b6",
        evidence_commit="d8a54b2bf98e83469e10d984cd08a67af53ba1ec",
        scope="Retrospective hashes of surviving Windows files only. Commands normalized from run notes. Earlier script variants were not hashed at execution.",
        sha256=hashes,
        calls=calls,
    )


if __name__ == "__main__":
    with Path(sys.argv[1]).open("x", encoding="utf8", newline="\n") as output:
        json.dump(build(), output, indent=2)
        output.write("\n")
