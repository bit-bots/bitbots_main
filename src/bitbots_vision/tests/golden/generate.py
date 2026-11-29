"""Generates tests/golden/resize.json: bilinear resizes computed by OpenCV (cv2.resize, INTER_LINEAR) as reference
for the reimplementation. Run from the repository root: pixi run python src/bitbots_vision/tests/golden/generate.py"""

import json
from pathlib import Path

import cv2
import numpy as np

cv2.setNumThreads(1)
rng = np.random.default_rng(42)
cases = []
for src_w, src_h, dst_w, dst_h in [(37, 23, 16, 11), (13, 7, 40, 30), (32, 24, 24, 24), (20, 20, 7, 13)]:
    img = rng.integers(0, 256, (src_h, src_w, 3), dtype=np.uint8)
    out = cv2.resize(img, (dst_w, dst_h))
    cases.append(
        {
            "kind": "bgr",
            "src": [src_w, src_h],
            "dst": [dst_w, dst_h],
            "input": img.ravel().tolist(),
            "output": out.ravel().tolist(),
        }
    )
for src_w, src_h, dst_w, dst_h in [(9, 7, 50, 40), (12, 12, 40, 30)]:
    img = rng.random((src_h, src_w), dtype=np.float32)
    out = cv2.resize(img, (dst_w, dst_h), interpolation=cv2.INTER_LINEAR)
    cases.append(
        {
            "kind": "f32",
            "src": [src_w, src_h],
            "dst": [dst_w, dst_h],
            "input": img.ravel().tolist(),
            "output": out.ravel().tolist(),
        }
    )
Path(__file__).with_name("resize.json").write_text(json.dumps({"opencv": cv2.__version__, "cases": cases}))
