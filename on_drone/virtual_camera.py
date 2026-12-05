"""Detections from a simulated camera, over UDP, in place of the real camera + YOLO + VLM.

The demo's world process (scripts/sitl/view.py --demo) knows where the chaser is (from
ArduPilot's simulator) and where the target is, works out what the chaser's camera would
see (frame, buildings in the way, YOLO misses, VLM verdicts), and sends one message per
camera frame:

  {"v": 1, "type": "detections", "w": 1280, "h": 720, "targets": [
      {"id": 3, "conf": 0.84, "label": "drone", "box": [x1, y1, x2, y2],
       "verification": {"status": "confirmed"}}]}

From here on it is the real code: TargetLock decides what to lock (VLM vote, ROAREE cue
match), and the FlightLoop flies on it. After each frame the lock state goes back to the
sender: {"type": "lock", "locked_id": 3, "lock_by": "vlm", "mode": ..., "reason": ...}.

  python -m on_drone.main --backend mavlink --device tcp:127.0.0.1:5762 --source udp:47015 ...
"""
from __future__ import annotations

import json
import socket

from on_drone.control.pursuit import TrackObservation
from on_drone.target_lock import TargetLock


def run_virtual(loop, port: int, lock: TargetLock | None = None, log=print, rate: float = 30.0) -> None:
    lock = lock or TargetLock()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.settimeout(0.5)
    log(f"virtual camera: detections on udp/{port}")
    loop.start(rate)
    heard = False
    while True:
        try:
            data, addr = sock.recvfrom(65535)
        except socket.timeout:
            if heard:
                loop.offer(None)
            continue
        try:
            msg = json.loads(data)
        except ValueError:
            continue
        if msg.get("type") != "detections":
            continue
        if not heard:
            log(f"virtual camera: frames from {addr[0]}:{addr[1]}")
            heard = True
        w, h = float(msg.get("w", 1280)), float(msg.get("h", 720))
        now = loop.clock()
        targets = msg.get("targets") or []
        lock.predict = lambda: loop.predict_box(w, h, now)
        locked = lock.update(targets, now, cue_match=lambda t: loop.cue_match(t, w, h))
        obs = None
        if locked is not None:
            x1, y1, x2, y2 = locked["box"]
            obs = TrackObservation(x1=x1, y1=y1, x2=x2, y2=y2, frame_w=w, frame_h=h,
                                   conf=float(locked.get("conf") or 0), track_id=locked.get("id"))
        loop.offer(obs, locked, now)
        est = loop.pursuit.estimate()
        pred = loop.predict_box(w, h, now)
        cue = loop.cues.get(loop.cue_id, now) or loop.cues.last_known(loop.cue_id, loop.last_known_s, now)
        reply = {"type": "lock", "locked_id": lock.locked_id, "in_view": locked is not None,
                 "lock_by": lock.reason, "mode": loop.mode.value, "reason": loop.reason,
                 "range_m": est.get("range_m"), "source": est.get("source"), "routing": loop.routing,
                 # why it flies the way it does (for the demo's log)
                 "limited": loop.limited, "cmd": [round(loop.cmd.pitch, 2), round(loop.cmd.roll, 2),
                                                  round(loop.cmd.yaw, 2), round(loop.cmd.throttle, 2)],
                 "bearing_deg": est.get("bearing_deg"), "cue_id": loop.cue_id,
                 "cue_ll": None if cue is None else list(cue.position(now)[:2]),
                 # where the next frame's full-resolution crop should look (the world models the crop pass)
                 "crop": None if pred is None or lock.locked_id is None else [round(pred[0]), round(pred[1])],
                 "handovers": lock.handovers}
        try:
            sock.sendto(json.dumps(reply).encode(), addr)
        except OSError:
            pass
