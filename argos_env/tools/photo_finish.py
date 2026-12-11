#!/usr/bin/env python3
"""Camera-like finish for a rendered still: luminance-dependent sensor grain and lens vignetting.

  python tools/photo_finish.py title.png title_final.jpg [--grain 0.022] [--vignette 0.28] [--seed 0]
"""
import argparse

import numpy as np
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument("inp")
ap.add_argument("out")
ap.add_argument("--grain", type=float, default=0.022, help="noise std in the shadows (0-1 scale)")
ap.add_argument("--vignette", type=float, default=0.28, help="light falloff at the corners")
ap.add_argument("--seed", type=int, default=0)
a = ap.parse_args()

img = np.asarray(Image.open(a.inp).convert("RGB")).astype(np.float32) / 255.0
h, w, _ = img.shape
y, x = np.mgrid[0:h, 0:w]
r = np.hypot(x - w / 2, y - h / 2) / np.hypot(w / 2, h / 2)  # 0 at the center, 1 in the corners
img *= (1.0 - a.vignette * r ** 2.5)[..., None]
rng = np.random.default_rng(a.seed)
lum = img.mean(axis=2, keepdims=True)
# shot noise grows with signal, read noise dominates in the dark; slightly coloured like a real sensor
sigma = a.grain * (0.55 + 0.45 * np.sqrt(np.clip(lum, 0, 1)))
mono = rng.normal(0, 1, (h, w, 1))
chroma = rng.normal(0, 0.35, (h, w, 3))
img = np.clip(img + sigma * (mono + chroma), 0, 1)
out = Image.fromarray((img * 255 + 0.5).astype(np.uint8))
out.save(a.out, quality=93, subsampling=0) if a.out.lower().endswith((".jpg", ".jpeg")) else out.save(a.out)
print("wrote", a.out, out.size)
