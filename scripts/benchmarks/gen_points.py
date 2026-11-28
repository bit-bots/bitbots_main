import sys

import numpy as np
from PIL import Image

img = np.asarray(Image.open(sys.argv[1]).convert("L")).astype(float)
h, w = img.shape
truth = (-1.0, 0.6, 0.4)
pts = []
for i in range(-250, 251):
    for j in range(-250, 251):
        x, y = i * 0.02, j * 0.02
        px, py = round(x * 100 + w / 2), round(y * 100 + h / 2)
        if not (0 <= px < w and 0 <= py < h) or (100 - img[py, px]) / 100 <= 0.9 or (i + j) % 3:
            continue
        dx, dy = x - truth[0], y - truth[1]
        if np.hypot(dx, dy) >= 2.5:
            continue
        a, r = np.arctan2(dy, dx) - truth[2], np.hypot(dx, dy)
        pts.append((r * np.cos(a), r * np.sin(a), 0.0))
np.save(sys.argv[2], np.array(pts, dtype=np.float32))
print(len(pts), "points")
