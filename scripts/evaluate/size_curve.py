"""How a detector does on air-to-air footage, by the drone's size in the model's input.

Runs a model the way the chaser runs it (imgsz 640) on Det-Fly frames it never trained on and
writes one row per frame: frame id, the drone's span in model-input pixels, whether it was found
at the tracker's threshold, its confidence, and false alarms. sim/city.py reads the result to
make the simulated detector behave like the real one.

    python scripts/evaluate/size_curve.py --model runs/train/dut_v3_n960/weights/best.pt \
        --images ~/yolo-datasets/det-fly/valid/images ~/yolo-datasets/det-fly/test/images \
        --out runs/size_curve/v3.json
"""
import argparse, json, re, sys
from pathlib import Path


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    i = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i
    return i / u if u > 0 else 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--images", nargs="+", required=True)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--conf", type=float, default=0.25, help="the tracker's threshold (feed.py)")
    ap.add_argument("--device", default="cpu", help="cpu keeps the GPU free for training")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    from ultralytics import YOLO
    from PIL import Image
    model = YOLO(a.model)
    files = []
    for d in map(lambda x: Path(x).expanduser(), a.images):  # folders of images, or YOLO list files
        files += [Path(x) for x in d.read_text().split()] if d.suffix == ".txt" else list(d.glob("*.jpg"))
    files.sort()
    rows = []
    for k, f in enumerate(files):
        lab = f.parent.parent / "labels" / (f.stem + ".txt")  # Roboflow: split/images, split/labels
        if not lab.exists():  # YOLO: images/split, labels/split
            lab = f.parent.parent.parent / "labels" / f.parent.name / (f.stem + ".txt")
        w, h = Image.open(f).size
        scale = a.imgsz / max(w, h)  # model-input pixels per image pixel
        gts = []
        for line in lab.read_text().split("\n") if lab.exists() else []:
            p = line.split()
            if len(p) == 5:
                cx, cy, bw, bh = (float(v) for v in p[1:])
                gts.append([(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h])
        r = model.predict(str(f), imgsz=a.imgsz, conf=0.05, device=a.device, verbose=False)[0]
        preds = [(b.xyxy[0].tolist(), float(b.conf)) for b in r.boxes]
        used = set()
        m = re.match(r"(\d+)", f.name)
        for g in gts:
            best, bi = 0.0, None
            for i, (pb, c) in enumerate(preds):
                v = iou(g, pb)
                if v > best and i not in used:
                    best, bi = v, i
            conf = preds[bi][1] if bi is not None and best >= 0.2 else 0.0
            if conf:
                used.add(bi)
            rows.append({"id": int(m.group(1)) if m else k, "span": max(g[2] - g[0], g[3] - g[1]) * scale,
                         "conf": round(conf, 3), "hit": conf >= a.conf,
                         "fp": sum(1 for i, (pb, c) in enumerate(preds) if c >= a.conf and i not in used)})
        if k % 500 == 0:
            print(f"{k}/{len(files)}", flush=True)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps({"model": a.model, "imgsz": a.imgsz, "conf": a.conf, "rows": rows}))
    bins = [0, 4, 8, 16, 32, 64, 1e9]
    for lo, hi in zip(bins, bins[1:]):
        b = [r for r in rows if lo <= r["span"] < hi]
        if b:
            print(f"{lo:>3}-{hi if hi < 1e9 else '':<3} px  n={len(b):5d}  found {sum(r['hit'] for r in b) / len(b):.0%}")


if __name__ == "__main__":
    sys.exit(main())
