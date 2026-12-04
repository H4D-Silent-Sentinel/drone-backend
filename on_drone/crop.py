"""Second detection pass at full resolution around where the locked drone should be.

YOLO sees the whole frame shrunk to its 640 px input, so a drone 5 px wide in a 1280 px frame is
2.5 px to the model, and lost. Cutting a 640 px window out of the full-resolution frame around the
predicted position (FlightLoop.predict_box) and running the model on that shows it the drone at
native size: twice the pixels, roughly twice the detection range.
"""
from __future__ import annotations

import math


def crop_window(cx: float, cy: float, frame_w: int, frame_h: int, size: int = 640) -> tuple[int, int, int, int]:
    """(x0, y0, x1, y1) of a size x size window centred on (cx, cy), kept inside the frame."""
    w, h = min(size, frame_w), min(size, frame_h)
    x0 = int(min(max(cx - w / 2, 0), frame_w - w))
    y0 = int(min(max(cy - h / 2, 0), frame_h - h))
    return x0, y0, x0 + w, y0 + h


def pick_in_crop(dets: list[dict], x0: int, y0: int, pred: tuple[float, float, float, float],
                 labels=("drone",)) -> dict | None:
    """The crop detection that is the predicted drone: boxes moved back to full-frame pixels, the one
    nearest the prediction inside its gate, about the expected size. dets: {"box", "conf", "label"}."""
    cx, cy, gate, span = pred
    best, best_d = None, None
    for d in dets:
        if labels and d.get("label") not in labels:
            continue
        x1, y1, x2, y2 = d["box"]
        box = [x1 + x0, y1 + y0, x2 + x0, y2 + y0]
        dist = math.hypot((box[0] + box[2]) / 2 - cx, (box[1] + box[3]) / 2 - cy)
        size = max(box[2] - box[0], box[3] - box[1])
        if dist > gate or (span > 0 and not 0.5 <= size / max(span, 1.0) <= 2.0):
            continue
        if best_d is None or dist < best_d:
            best, best_d = {**d, "box": box}, dist
    return best
