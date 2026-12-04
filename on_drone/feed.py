"""Camera, YOLO, and VLM on the drone. The operator only picks a camera and displays this.

Each processed frame's locked target (see on_drone/target_lock.py) goes to the
flight loop (on_drone/flight_loop.py), which flies on it; this feed shows what
the loop is doing. Without a flight loop it only displays suggested sticks.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse
from urllib.request import urlopen

from on_drone.control.pursuit import PursuitController, TrackObservation, estimate_range

ROOT = Path(__file__).resolve().parents[1]


def list_cameras() -> list[dict]:
    try:
        out = subprocess.run(
            ["ffmpeg", "-hide_banner", "-f", "avfoundation", "-list_devices", "true", "-i", ""],
            capture_output=True, text=True, timeout=8,
        ).stderr
        names = [
            n.strip() for _, n in __import__("re").findall(r"\[(\d+)\] (.+)", out.split("video devices:")[1].split("audio devices:")[0])
            if "Desk View" not in n and not n.startswith("Capture screen")
        ]
    except (OSError, IndexError, subprocess.TimeoutExpired):
        names = []
    if not names:
        names = ["Camera 0"]
    return [{"index": i, "name": name} for i, name in enumerate(names)]


def pick_confirmed(targets: list[dict]) -> dict | None:
    return next((t for t in targets if (t.get("verification") or {}).get("status") == "confirmed"), None)


def sticks_for(pursuit: PursuitController, confirmed: dict | None, frame_w: int, frame_h: int, dt: float = 0.033) -> dict:
    neutral = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "throttle": 0.0}
    if not confirmed or frame_w <= 0 or frame_h <= 0:
        pursuit.reset()
        return {"mode": "manual", "reason": "unconfirmed" if confirmed is None else "lost", "sticks": neutral, "bbox": None}
    x1, y1, x2, y2 = confirmed["box"]
    obs = TrackObservation(x1=x1, y1=y1, x2=x2, y2=y2, frame_w=frame_w, frame_h=frame_h, conf=float(confirmed.get("conf") or 0), track_id=confirmed.get("id"))
    cmd = pursuit.step(obs, dt)
    width, height = max(frame_w, 1), max(frame_h, 1)
    return {
        "mode": "autonomous",
        "reason": "confirmed",
        "sticks": {"roll": round(cmd.roll, 4), "pitch": round(cmd.pitch, 4), "yaw": round(cmd.yaw, 4), "throttle": round(cmd.throttle, 4)},
        "bbox": [round(x1 / width, 4), round(y1 / height, 4), round((x2 - x1) / width, 4), round((y2 - y1) / height, 4)],
        "estimate": pursuit.estimate(),
    }


def _range(t, frame_w: int, frame_h: int, pursuit: PursuitController) -> float | None:
    rng = estimate_range(TrackObservation(x1=t.x1, y1=t.y1, x2=t.x2, y2=t.y2, frame_w=frame_w, frame_h=frame_h),
                         pursuit.cfg)
    return None if rng is None else round(rng, 1)


def _weights(pt_only: bool = False) -> str:
    """Newest trained weights; a TensorRT engine next to them (scripts/jetson/export_tensorrt.py)
    is preferred, since it runs several times faster on the Jetson's GPU."""
    for rel in ("runs/train/dut_v4_n960/weights/best.pt", "runs/train/dut_v3_n960/weights/best.pt", "yolo11n.pt"):
        path = ROOT / rel
        if path.exists():
            engine = path.with_suffix(".engine")
            return str(engine) if engine.exists() and not pt_only else str(path)
    return "yolo11n.pt"


def _source_label(source) -> str:
    return f"camera:{source}" if isinstance(source, int) else f"file:{Path(source).name}"


def _empty(source) -> dict:
    return {
        "error": None, "status": "SEARCHING", "fps": 0, "source_fps": 0, "frames": 0, "pos": 0, "total": 0,
        "locked_pct": 0, "current_lock_s": 0, "longest_lock_s": 0, "reacquisitions": 0,
        "targets": [], "primary": None, "candidate": None, "trail": [], "conf_hist": [], "phone": None,
        "verification": {"enabled": True, "status": "pending"},
        "settings": {"verify": True, "paused": False, "source": _source_label(source), "tracker": "motion", "model": "drone"},
        "pursuit": {"mode": "manual", "reason": "lost", "sticks": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "throttle": 0.0}, "bbox": None},
    }


class Feed:
    def __init__(self, source: int | str | None = None, flight=None, lock=None, verify: bool = True,
                 weights: str | None = None) -> None:
        self.source = source
        self.flight = flight  # FlightLoop, or None to only display suggested sticks
        self.lock = lock
        self.verify = verify
        self.weights = weights
        self.done = threading.Event()  # set when a video file ends
        self._restart = True
        self._jpeg = b""
        self._incoming: bytes | None = None
        self._ready = threading.Event()
        self._state = _empty(0 if source is None else source)
        self._lock = threading.Lock()

    def offer_jpeg(self, jpeg: bytes) -> None:
        """Frame from the standalone app, which already asked for camera permission."""
        with self._lock:
            self._incoming = jpeg
        self._ready.set()

    def set_source(self, index: int) -> None:
        with self._lock:
            self.source = index
            self._restart = True
            self._state = {**self._state, "settings": {**self._state["settings"], "source": _source_label(index)}}

    def snapshot(self) -> tuple[bytes, dict]:
        with self._lock:
            return self._jpeg, self._state

    def _crop_pass(self, model, frame, targets: list[dict], lock, w: int, h: int, now: float) -> None:
        """The locked drone isn't in this frame's detections (too small at the model's 640 px input, or
        missed): look again at full resolution around where it should be. A hit keeps the lock's ID
        and its VLM status (it is the same drone, found where it was predicted)."""
        if lock.locked_id is None or any(t.get("id") == lock.locked_id for t in targets):
            return
        pred = self.flight.predict_box(w, h, now)
        if pred is None:
            return
        from on_drone.crop import crop_window, pick_in_crop
        x0, y0, x1, y1 = crop_window(pred[0], pred[1], w, h)
        try:
            res = model.predict(frame[y0:y1, x0:x1], imgsz=640, conf=0.2, verbose=False)[0]
        except Exception:  # noqa: BLE001 - a failed extra pass must never stop the feed
            return
        names = getattr(res, "names", {}) or {}
        dets = []
        for b in getattr(res, "boxes", None) or []:
            xyxy = [float(v) for v in b.xyxy[0].tolist()]
            dets.append({"box": xyxy, "conf": float(b.conf[0]), "label": str(names.get(int(b.cls[0]), "drone"))})
        hit = pick_in_crop(dets, x0, y0, pred)
        if hit is not None:
            status = lock._last_status or "unverified"
            targets.append({"id": lock.locked_id, "conf": hit["conf"], "label": hit["label"], "box": hit["box"],
                            "verification": {"status": status}, "crop": True})

    def ensure_vlm(self) -> None:
        health = os.environ.get("VLM_URL", "http://127.0.0.1:8002/verify").rsplit("/", 1)[0] + "/health"
        try:
            urlopen(health, timeout=0.3).close()
            return
        except OSError:
            pass
        env = os.environ.copy()
        env["HF_HOME"] = str(ROOT / ".venv" / "huggingface")
        env["PYTHONPATH"] = str(ROOT) + os.pathsep + env.get("PYTHONPATH", "")
        subprocess.Popen([sys.executable, "-m", "visual_tracker.vlm_server"], cwd=ROOT, env=env)

    def run(self) -> None:
        import cv2
        from ultralytics import YOLO

        from on_drone.target_lock import TargetLock
        from on_drone.vision.tracker import _tracks_from_result

        verifier = None
        if self.verify:
            from visual_tracker.drone_verifier import DroneVerifier
            self.ensure_vlm()
            verifier = DroneVerifier()
        lock = self.lock or TargetLock(require_verified=self.verify)
        if verifier is not None:
            lock.recheck = verifier.recheck  # one rejection on a locked drone: look again at once
        model = YOLO(self.weights or _weights())
        pursuit = PursuitController()  # display-only suggestions when there is no flight loop
        cap = None
        opened = None
        previous = time.monotonic()
        file_fps = None
        while True:
            with self._lock:
                source, restart, incoming = self.source, self._restart, self._incoming
                self._restart = False
                self._incoming = None
            if incoming:
                frame = cv2.imdecode(__import__("numpy").frombuffer(incoming, dtype="uint8"), cv2.IMREAD_COLOR)
                ok = frame is not None
            elif source is None:
                self._ready.wait(0.5)
                self._ready.clear()
                continue
            else:
                if cap is None or restart or opened != source:
                    if cap is not None:
                        cap.release()
                    cap = cv2.VideoCapture(source)
                    opened = source
                    file_fps = cap.get(cv2.CAP_PROP_FPS) if isinstance(source, str) else None
                    if verifier:
                        verifier.reset()
                    lock.reset()
                    pursuit.reset()
                ok, frame = cap.read()
                if not ok and isinstance(source, str):  # end of the video file
                    if self.flight is not None:
                        self.flight.offer(None)
                    self.done.set()
                    return
            now = time.monotonic()
            dt = min(0.2, max(1e-3, now - previous))
            previous = now
            if not ok:
                time.sleep(0.05)
                continue
            result = model.track(frame, persist=True, conf=0.25, verbose=False, tracker="bytetrack.yaml")[0]
            _w, _h, tracks = _tracks_from_result(result)
            h, w = frame.shape[:2]
            targets = [{"id": t.track_id, "conf": t.conf, "label": t.label, "box": [t.x1, t.y1, t.x2, t.y2],
                        "range_m": _range(t, w, h, pursuit)} for t in tracks]
            if verifier:
                verifier.update(frame, targets)
            else:
                for target in targets:
                    target["verification"] = {"status": "unverified", "error": "VLM check off (--no-verify)"}
            cue_match = None
            if self.flight is not None:
                cue_match = lambda t, w=w, h=h: self.flight.cue_match(t, w, h)  # noqa: E731
                lock.predict = lambda w=w, h=h, now=now: self.flight.predict_box(w, h, now)  # noqa: E731
                self._crop_pass(model, frame, targets, lock, w, h, now)
            locked = lock.update(targets, now, cue_match=cue_match)
            if self.flight is not None:
                obs = None
                if locked is not None:
                    x1, y1, x2, y2 = locked["box"]
                    obs = TrackObservation(x1=x1, y1=y1, x2=x2, y2=y2, frame_w=w, frame_h=h,
                                           conf=float(locked.get("conf") or 0), track_id=locked.get("id"))
                self.flight.offer(obs, locked, now)
                pursuit_state = {**self.flight.state(), "locked_id": lock.locked_id, "lock_by": lock.reason,
                                 "bbox": None if locked is None else [round(locked["box"][0] / w, 4),
                                                                       round(locked["box"][1] / h, 4),
                                                                       round((locked["box"][2] - locked["box"][0]) / w, 4),
                                                                       round((locked["box"][3] - locked["box"][1]) / h, 4)]}
            else:
                pursuit_state = sticks_for(pursuit, locked, w, h, dt)
            out = frame.copy()
            for target in targets:
                x1, y1, x2, y2 = [int(v) for v in target["box"]]
                cv2.rectangle(out, (x1, y1), (x2, y2), (185, 197, 108) if target is locked else (160, 160, 160), 2)
            encoded, buf = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            state = _empty(0 if source is None else source)
            state.update({
                "status": "LOCKED" if locked else ("REVIEWING" if targets else "SEARCHING"),
                "fps": round(1 / dt, 1), "source_fps": round(file_fps or 1 / dt, 1),
                "targets": targets[:5], "primary": locked, "candidate": targets[0] if targets else None,
                "verification": {"enabled": self.verify,
                                 **((locked or targets[0] if targets else {}).get("verification") or {})},
                "pursuit": pursuit_state,
            })
            state["settings"]["verify"] = self.verify
            with self._lock:
                if encoded:
                    self._jpeg = buf.tobytes()
                self._state = state
            if file_fps:  # play a recorded clip no faster than it was filmed
                time.sleep(max(0.0, 1.0 / file_fps - (time.monotonic() - now)))


def serve(feed: Feed, port: int = 8090) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            return

        def do_GET(self):  # noqa: N802
            path = urlparse(self.path).path
            if path == "/cameras":
                body, ctype = json.dumps(list_cameras()).encode(), "application/json"
            elif path == "/camera":
                index = int(parse_qs(urlparse(self.path).query).get("index", ["0"])[0])
                feed.set_source(index)
                body, ctype = b'{"ok":true}', "application/json"
            elif path == "/state.json":
                body, ctype = json.dumps(feed.snapshot()[1]).encode(), "application/json"
            elif path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        jpg, _state = feed.snapshot()
                        if jpg:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError):
                    return
                return
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):  # noqa: N802
            if urlparse(self.path).path != "/frame":
                self.send_error(404)
                return
            try:
                n = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self.send_error(400)
                return
            body = self.rfile.read(n) if n else b""
            if not body.startswith(b"\xff\xd8"):
                self.send_error(415)
                return
            feed.offer_jpeg(body)
            out = b'{"ok":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(out)))
            self.end_headers()
            self.wfile.write(out)

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Drone backend: {server.server_address[1]}", flush=True)
    return server
