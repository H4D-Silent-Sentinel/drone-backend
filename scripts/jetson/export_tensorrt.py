"""Export the YOLO weights to a TensorRT engine on the Jetson (run it ON the Jetson).

YOLO on the CPU-only test VM ran at about 9 fps; a TensorRT FP16 engine on the
Orin Nano's GPU is typically several times faster, which shortens the time to
first lock and keeps tracking through fast motion.

  python scripts/jetson/export_tensorrt.py                       # newest weights in runs/train
  python scripts/jetson/export_tensorrt.py --weights runs/train/dut_v4_n960/weights/best.pt --imgsz 960

The engine is written next to the weights (best.engine). on_drone picks it up
automatically when it exists (or pass --weights path/to/best.engine). An engine is
tied to the GPU and TensorRT version it was built with: rebuild after a JetPack update.
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))


def main() -> None:
    from on_drone.feed import _weights

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--weights", help="weights to export (default: newest in runs/train)")
    ap.add_argument("--imgsz", type=int, default=960, help="input size the weights were trained at")
    ap.add_argument("--fp32", action="store_true", help="full precision (slower; FP16 is the default)")
    a = ap.parse_args()
    weights = a.weights or _weights(pt_only=True)
    from ultralytics import YOLO
    out = YOLO(weights).export(format="engine", imgsz=a.imgsz, half=not a.fp32, device=0)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
