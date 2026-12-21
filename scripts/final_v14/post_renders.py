"""Composite transparent Blender renders (with shadow-catcher shadows) on a soft studio background; strips metadata."""
import sys
from pathlib import Path
import numpy as np
from PIL import Image
src, dst = Path(sys.argv[1]), Path(sys.argv[2]); dst.mkdir(parents=True, exist_ok=True)
for p in sorted(src.glob("raw_*.png")):
    im = Image.open(p).convert("RGBA"); W, H = im.size
    yy, xx = np.mgrid[0:H, 0:W]
    r = np.hypot((xx - W * 0.5) / W, (yy - H * 0.42) / H)
    top, bot = np.array([246, 247, 249.0]), np.array([226, 229, 233.0])
    t = np.clip(r / 0.75, 0, 1)[..., None]
    bg = top * (1 - t) + bot * t
    fg = np.asarray(im).astype(float); a = fg[..., 3:4] / 255
    out = fg[..., :3] * a + bg * (1 - a)
    Image.fromarray(np.clip(out, 0, 255).astype(np.uint8)).save(dst / p.name.replace("raw_", ""), optimize=True)
    print(p.name)
