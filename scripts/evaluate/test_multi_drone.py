"""Multi-drone test: several drones in view at once, on a real held-out clip.

Drones cut from the labeled DUT test photos (never trained on) are blended onto every frame of a held-out
tracking clip, each flying its own straight path (some paths cross), at 20-90 px. The clip's real drone
counts too. Scores, per number of extra drones:
  found        share of drone boxes the model found (IoU >= 0.3)
  id_switches  times a drone's tracker ID changed while it was being tracked
  false_boxes  boxes on nothing, per frame
  count_right  share of frames where the number of boxes equals the number of drones
Caveat: pasted drones come from the same dataset as training and are blended in, so this is optimistic.

Run: .venv/bin/python scripts/evaluate/test_multi_drone.py --model runs/train/dut_v3_n960/weights/best.pt
"""
import argparse
import json
import random
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[2]
DUT = Path.home() / "yolo-datasets/dut-anti-uav/yolo"


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - ix * iy
    return ix * iy / u if u > 0 else 0


def load_sprites(n, rng):
    labs = sorted((DUT / "labels/test").glob("*.txt"))
    rng.shuffle(labs)
    out = []
    for lab in labs:
        lines = [l.split() for l in lab.read_text().splitlines() if l.strip()]
        if len(lines) != 1:
            continue
        img = cv2.imread(str(DUT / "images/test" / f"{lab.stem}.jpg"))
        if img is None:
            continue
        H, W = img.shape[:2]
        _, cx, cy, bw, bh = map(float, lines[0])
        bw, bh = bw * W, bh * H
        if max(bw, bh) < 25:
            continue
        pad = 0.4 * max(bw, bh)
        x1, y1 = int(max(0, cx * W - bw / 2 - pad)), int(max(0, cy * H - bh / 2 - pad))
        x2, y2 = int(min(W, cx * W + bw / 2 + pad)), int(min(H, cy * H + bh / 2 + pad))
        crop = img[y1:y2, x1:x2]
        box = (cx * W - bw / 2 - x1, cy * H - bh / 2 - y1, cx * W + bw / 2 - x1, cy * H + bh / 2 - y1)
        out.append((crop, box))
        if len(out) >= n:
            break
    return out


def paste(frame, crop, box, cx, cy, size):
    """Blend a drone crop so its drone box has longer side `size`, centred at (cx, cy). Returns the drone box."""
    s = size / max(box[2] - box[0], box[3] - box[1])
    c = cv2.resize(crop, (max(2, int(crop.shape[1] * s)), max(2, int(crop.shape[0] * s))))
    h, w = c.shape[:2]
    bx = [v * s for v in box]
    ox, oy = int(cx - (bx[0] + bx[2]) / 2), int(cy - (bx[1] + bx[3]) / 2)
    H, W = frame.shape[:2]
    x1, y1, x2, y2 = max(0, ox), max(0, oy), min(W, ox + w), min(H, oy + h)
    if x2 <= x1 or y2 <= y1:
        return None
    m = np.zeros((h, w), np.float32)  # keep only a tight oval around the drone so little of the old sky comes along
    ecx, ecy = int((bx[0] + bx[2]) / 2), int((bx[1] + bx[3]) / 2)
    cv2.ellipse(m, (ecx, ecy), (max(1, int((bx[2] - bx[0]) * 0.62)), max(1, int((bx[3] - bx[1]) * 0.62))), 0, 0, 360, 1.0, -1)
    m = cv2.GaussianBlur(m, (0, 0), max(1.0, 0.06 * size))[..., None]
    src = c[y1 - oy:y2 - oy, x1 - ox:x2 - ox].astype(np.float32)
    a = m[y1 - oy:y2 - oy, x1 - ox:x2 - ox]
    dst = frame[y1:y2, x1:x2].astype(np.float32)
    frame[y1:y2, x1:x2] = (a * src + (1 - a) * dst).astype(np.uint8)
    b = [ox + bx[0], oy + bx[1], ox + bx[2], oy + bx[3]]
    if b[0] < 0 or b[1] < 0 or b[2] > W or b[3] > H:
        return None  # only score drones fully in frame
    return b


def run(model, tracker, clip, extra, frames, seed, conf, imgsz):
    rng = random.Random(seed)
    sprites = load_sprites(extra, rng)
    gt = json.loads((ROOT / "runs/review/gt" / f"dut__{clip}.json").read_text())["gt"]
    cap = cv2.VideoCapture(str(ROOT / "footage/dut" / f"{clip}.mp4"))
    W, H = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    paths = []
    for k in range(extra):  # straight lines across the frame; alternate directions so paths cross
        y0, y1 = rng.uniform(0.15, 0.85) * H, rng.uniform(0.15, 0.85) * H
        x0, x1 = (0.05 * W, 0.95 * W) if k % 2 == 0 else (0.95 * W, 0.05 * W)
        paths.append((x0, y0, x1, y1, rng.uniform(20, 90), rng.uniform(0, 0.3)))
    model.predictor = None
    n_gt = found = false = count_right = n_frames = 0
    last_id = {}
    switches = 0
    for i in range(frames):
        ok, f = cap.read()
        if not ok:
            break
        t = i / max(frames - 1, 1)
        boxes_gt = {}
        g = gt[i] if i < len(gt) else None
        if g:
            boxes_gt["real"] = [g[0] * W, g[1] * H, g[2] * W, g[3] * H]
        for k, (x0, y0, x1, y1, size, start) in enumerate(paths):
            u = (t + start) % 1.0
            b = paste(f, *sprites[k % len(sprites)], x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, size)
            if b:
                boxes_gt[k] = b
        r = model.track(f, persist=True, conf=conf, imgsz=imgsz, device="mps", tracker=tracker, verbose=False)[0]
        pred = r.boxes.xyxy.tolist()
        ids = [int(v) for v in r.boxes.id.tolist()] if r.boxes.id is not None else [None] * len(pred)
        used = set()
        for key, gb in boxes_gt.items():  # greedy match, best IoU first
            best, bj = 0.3, None
            for j, pb in enumerate(pred):
                if j not in used and iou(gb, pb) >= best:
                    best, bj = iou(gb, pb), j
            n_gt += 1
            if bj is not None:
                used.add(bj); found += 1
                if ids[bj] is not None:
                    if key in last_id and last_id[key] != ids[bj]:
                        switches += 1
                    last_id[key] = ids[bj]
        false += len(pred) - len(used)
        count_right += len(pred) == len(boxes_gt)
        n_frames += 1
    cap.release()
    return {"clip": clip, "extra_drones": extra, "tracker": Path(tracker).stem, "frames": n_frames,
            "drone_boxes": n_gt, "found_pct": round(100 * found / max(n_gt, 1), 1), "id_switches": switches,
            "false_boxes_per_frame": round(false / max(n_frames, 1), 3),
            "count_right_pct": round(100 * count_right / max(n_frames, 1), 1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(ROOT / "runs/train/dut_v3_n960/weights/best.pt"))
    ap.add_argument("--clip", default="video10")
    ap.add_argument("--extras", default="0,2,4,8")
    ap.add_argument("--frames", type=int, default=600)
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--imgsz", type=int, default=960)
    ap.add_argument("--out", default=str(ROOT / "runs/multi_drone_test.json"))
    a = ap.parse_args()
    model = YOLO(a.model)
    rows = []
    for extra in map(int, a.extras.split(",")):
        for tr in ("bytetrack.yaml", str(ROOT / "botsort_motion.yaml")):
            row = run(model, tr, a.clip, extra, a.frames, 7, a.conf, a.imgsz)
            rows.append(row)
            print(row, flush=True)
    Path(a.out).write_text(json.dumps({"model": a.model, "rows": rows}, indent=1))


if __name__ == "__main__":
    main()
