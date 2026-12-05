"""Watch ArduPilot's simulator (SITL) in a browser: your drone in a virtual city, from
above and through its camera, with a virtual target drone to chase.

Run it next to `fly.py` and `tango sitl`, then open http://127.0.0.1:8095:

  python scripts/sitl/fly.py            # terminal 1: the simulated quad
  tango sitl                            # terminal 2: the Tango's sticks into the sim
  python scripts/sitl/view.py           # terminal 3: this view

It reads position and attitude over MAVLink from SITL's spare port (TCP 5763), so it
changes nothing about the flight. The buildings are drawn around where the drone first
gets a GPS fix (it starts on a street corner). They are only visual: ArduPilot's physics
does not know about them, so the view flags when you fly through one.

--demo turns it into the world of the full-system demo (scripts/demo/full_demo.py): the
target flies the demo route once and lands, its true position goes to ROAREE's city demo
(udp/47030) so the radar, acoustic nodes and camera post can sense it, and what the
chaser's camera would see goes to the chaser (udp/47015, `on_drone.main --source udp:47015`).
"""
from __future__ import annotations

import argparse
import json
import math
import random
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from on_drone.geo import offset_m  # noqa: E402
from on_drone.sim.city import (Building, CameraSim, Mover, VlmSim, YoloSim, blocked, street_grid,  # noqa: E402
                               street_route)
from on_drone.sim.demo_world import BASE, write_world  # noqa: E402

TARGET_SIZE = 0.35


class State:
    def __init__(self, target: Mover, buildings, demo: bool, base=BASE):
        self.lock = threading.Lock()
        self.base = base
        self.target, self.buildings, self.demo = target, buildings, demo
        self.origin = None
        self.pos = None  # city e, n, up
        self.heading = self.pitch = self.roll = 0.0
        self.vel = (0.0, 0.0, 0.0)
        self.mode, self.armed, self.t0 = "?", False, time.time()
        self.last_msg = 0.0
        self.started = not demo  # the demo target waits for the chaser's GPS fix
        self.chaser: dict = {}  # last lock report from the chaser
        self.chaser_t = 0.0
        self.target_id = None  # the simulated YOLO's id for the target
        self.visible = False
        self.external = None  # (e, n, up, wall time): a target someone flies elsewhere (Tai's Range)

    def frame(self) -> dict | None:
        with self.lock:
            if self.pos is None:
                return None
            inside = any(b.contains(self.pos) for b in self.buildings)
            ch = self.chaser if time.time() - self.chaser_t < 1.0 else {}
            locked = ch.get("locked_id") is not None and ch.get("locked_id") == self.target_id
            mode = ch.get("mode") or ("autonomous" if self.mode == "GUIDED" else "manual")
            reason = (ch.get("reason") or "").replace("_", " ")
            reason = f"{reason} · FC {self.mode}" if reason else f"FC {self.mode}"
            return {
                "t": round(time.time() - self.t0, 1),
                "chaser": [*(round(v, 2) for v in self.pos), round(self.heading, 1),
                           round(self.pitch, 2), round(self.roll, 2)],
                "target": [round(v, 2) for v in self.target.pos], "bird": None,
                "visible": self.visible, "lock": "target" if locked else None, "lock_by": ch.get("lock_by"),
                "mode": mode, "reason": reason + ("" if self.armed else " · disarmed"),
                "range_est": ch.get("range_m"), "speed": round(math.hypot(*self.vel[:2]), 1),
                "inside": inside, "routing": bool(ch.get("routing")), "source": ch.get("source"), "cue": None,
                "stale": time.time() - self.last_msg > 2.0,
                "landed": getattr(self.target, "done", False),
                "debug": {k: ch.get(k) for k in ("limited", "cmd", "bearing_deg", "cue_id", "cue_ll", "range_m")},
            }


def read_mavlink(url: str, st: State) -> None:
    from pymavlink import mavutil
    while True:
        try:
            m = mavutil.mavlink_connection(url, source_system=250, autoreconnect=True)
            m.wait_heartbeat(timeout=30)
            for msg_id in (33, 30):  # GLOBAL_POSITION_INT, ATTITUDE at 20 Hz
                m.mav.command_long_send(m.target_system, m.target_component, 511, 0, msg_id, 50_000, 0, 0, 0, 0, 0)
            while True:
                msg = m.recv_match(type=["GLOBAL_POSITION_INT", "ATTITUDE", "HEARTBEAT"], blocking=True, timeout=5)
                if msg is None:
                    continue
                with st.lock:
                    st.last_msg = time.time()
                    kind = msg.get_type()
                    if kind == "GLOBAL_POSITION_INT" and msg.lat != 0:
                        lat, lon = msg.lat / 1e7, msg.lon / 1e7
                        if st.origin is None:
                            st.origin = (lat, lon)
                        e, n = offset_m(*st.origin, lat, lon)
                        st.pos = (e + st.base[0], n + st.base[1], msg.relative_alt / 1000.0)
                        st.vel = (msg.vy / 100.0, msg.vx / 100.0, -msg.vz / 100.0)
                    elif kind == "ATTITUDE":
                        st.pitch, st.roll = math.degrees(msg.pitch), math.degrees(msg.roll)
                        st.heading = math.degrees(msg.yaw) % 360.0
                    elif kind == "HEARTBEAT" and msg.type != 6:  # not a GCS
                        st.mode = mavutil.mode_string_v10(msg)
                        st.armed = bool(msg.base_mode & 128)
        except Exception as e:  # SITL restarted or not up yet
            print(f"MAVLink: {e}; retrying", file=sys.stderr)
            time.sleep(2)


def move_target(st: State, speed: float, start_delay: float) -> None:
    last, fix_t = time.time(), None
    while True:
        time.sleep(0.05)
        now = time.time()
        with st.lock:
            ext = st.external
            if ext is not None and now - ext[3] < 1.5:  # someone else is flying the target
                dt = max(1e-3, now - last)
                old = st.target.pos
                st.target.pos = list(ext[:3])
                st.target.vel = tuple((a - b) / dt for a, b in zip(st.target.pos, old))
                st.started = True
                last = now
                continue
            if not st.started and st.pos is not None:
                fix_t = fix_t or now
                if now - fix_t >= start_delay:
                    st.started = True
                    print("target: on its way in", flush=True)
            if st.started and speed > 0:
                st.target.step(now - last)
        last = now


def world_feeds(st: State, cam: CameraSim, truth_to, chaser_to, seed: int) -> None:
    """Truth to ROAREE's city demo at 10 Hz; camera frames to the chaser at 15 Hz."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    rng = random.Random(seed)
    yolo, vlm = YoloSim(rng), VlmSim(rng)
    t0, k = time.time(), 0
    landed_said = False
    while True:
        time.sleep(1 / 30)
        now = time.time()
        while True:  # lock reports from the chaser
            try:
                data, _ = sock.recvfrom(65535)
                rep = json.loads(data)
                if rep.get("type") == "lock":
                    with st.lock:
                        st.chaser, st.chaser_t = rep, now
            except (BlockingIOError, ValueError):
                break
            except OSError:
                break
        with st.lock:
            if st.pos is None:
                continue
            tpos, pos = list(st.target.pos), list(st.pos)
            fc = SimpleNamespace(pos=pos, pose=lambda: SimpleNamespace(heading_deg=st.heading, pitch_deg=st.pitch,
                                                                       roll_deg=st.roll))
            started, landed = st.started, getattr(st.target, "done", False)
            vel = st.target.vel
        if landed and not landed_said:
            print(f"target: landed at e={tpos[0]:.0f} n={tpos[1]:.0f}", flush=True)
            landed_said = True
        t = now - t0
        if truth_to and k % 3 == 0 and started:
            msg = {"type": "truth", "t": now, "e": tpos[0], "n": tpos[1], "u": tpos[2],
                   "ve": vel[0], "vn": vel[1], "vu": vel[2], "landed": landed}
            sock.sendto(json.dumps(msg).encode(), truth_to)
        if k % 2 == 0:
            p = cam.project(fc, tpos, TARGET_SIZE)
            hidden = blocked(pos, tpos, st.buildings)
            with st.lock:
                st.visible = p is not None and not hidden and p[1] >= 2
        if chaser_to and k % 2 == 0:
            dets = []
            with st.lock:
                crop = (st.chaser.get("crop") if now - st.chaser_t < 1.0 else None)
            if p is not None and not hidden and started:
                inside = crop is not None and math.hypot((p[0][0] + p[0][2]) / 2 - crop[0],
                                                         (p[0][1] + p[0][3]) / 2 - crop[1]) <= 320
                d = yolo.detect("target", p, t, 0.85, crop=inside)
                if d:
                    dets.append(d)
            vlm.update(dets, t)
            with st.lock:
                st.target_id = yolo.ids.get("target", (None, 0))[0]
            out = [{k2: v for k2, v in d.items() if not k2.startswith("_")} for d in dets]
            msg = {"v": 1, "type": "detections", "w": cam.width, "h": cam.height, "targets": out}
            sock.sendto(json.dumps(msg).encode(), chaser_to)
        k += 1


def page(buildings, hfov: float, tilt: float, demo: bool, style=None, title=None, gimbal=False) -> bytes:
    data = {"live": True, "title": title or ("Full-system demo: chaser" if demo else "ArduPilot SITL, live"),
            "subtitle": ("ArduPilot simulator · simulated camera · ROAREE cues" if demo
                         else "fly with the Tango · buildings are visual only"),
            "world": {"buildings": [[b.x0, b.y0, b.x1, b.y1, b.h] for b in buildings],
                      "hfov_deg": hfov, "tilt_deg": tilt, "target_size": TARGET_SIZE, "gimbal": gimbal,
                      **({"style": style} if style else {})}}
    html = (ROOT / "on_drone/sim/viewer.html").read_text()
    return html.replace("__DATA__", json.dumps(data)).encode()


def addr(text: str | None):
    if not text:
        return None
    host, _, port = text.rpartition(":")
    return host or "127.0.0.1", int(port)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mavlink", default="tcp:127.0.0.1:5763")
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--target-speed", type=float, default=None, help="m/s; 0 parks the target (default 5, demo 7)")
    ap.add_argument("--target-alt", type=float, default=20.0)
    ap.add_argument("--hfov", type=float, default=78.0)
    ap.add_argument("--camera-tilt", type=float, default=0.0, help="degrees, up is positive")
    ap.add_argument("--gimbal-pitch", action="store_true", help="camera on a pitch-stabilised mount")
    ap.add_argument("--seed", type=int, default=1, help="which random city")
    ap.add_argument("--demo", action="store_true", help="full-system demo world (see above)")
    ap.add_argument("--world-out", default=str(ROOT / "sim_out/world.json"), help="--demo: where to write the world")
    ap.add_argument("--world", help="--demo: use this world file (from full_demo.py) instead of making one")
    ap.add_argument("--city", default="grid", choices=["grid", "erbil", "nyc", "dc", "doha"],
                    help="--demo: grid, or one of Tai's Range cities")
    ap.add_argument("--truth-to", default="127.0.0.1:47030", help="--demo: ROAREE city demo truth port")
    ap.add_argument("--chaser-to", default="127.0.0.1:47015", help="--demo: chaser virtual camera port")
    ap.add_argument("--start-delay", type=float, default=20.0,
                    help="--demo: seconds after the chaser's GPS fix before the target sets off")
    a = ap.parse_args()

    base, w = BASE, None
    if a.demo:
        if a.world:
            w = json.loads(Path(a.world).read_text())
        else:
            Path(a.world_out).parent.mkdir(parents=True, exist_ok=True)
            w = write_world(a.world_out, a.seed, a.city)
            print(f"world: {a.world_out}", flush=True)
        buildings = [Building(*b) for b in w["boxes"]]
        base = tuple(w["base"])
        speed = 7.0 if a.target_speed is None else a.target_speed
        target = Mover([tuple(p) for p in w["route"]], speed_mps=max(speed, 0.1), loop=False)
        print(f"{w['name']}", flush=True)
    else:
        buildings = street_grid(seed=a.seed)
        speed = 5.0 if a.target_speed is None else a.target_speed
        target = Mover(street_route(alt_m=a.target_alt), speed_mps=max(speed, 0.1))
    st = State(target, buildings, a.demo, base)
    cam = CameraSim(hfov_deg=a.hfov, tilt_deg=a.camera_tilt, gimbal_pitch=a.gimbal_pitch)
    threading.Thread(target=read_mavlink, args=(a.mavlink, st), daemon=True).start()
    threading.Thread(target=move_target, args=(st, speed, a.start_delay if a.demo else 0.0), daemon=True).start()
    threading.Thread(target=world_feeds, daemon=True, args=(
        st, cam, addr(a.truth_to) if a.demo else None, addr(a.chaser_to) if a.demo else None, a.seed)).start()
    body = page(buildings, a.hfov, a.camera_tilt, a.demo, style=(w or {}).get("style"),
                title=None if not w else f"Chaser: {w['name'].split(': ', 1)[-1]}", gimbal=a.gimbal_pitch)

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith("/state.json"):
                out, kind = json.dumps(st.frame()).encode(), "application/json"
            elif self.path in ("/", "/index.html"):
                out, kind = body, "text/html; charset=utf-8"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(out)

        def do_POST(self):
            """POST /target {"e", "n", "up"}: the target is wherever someone else flies it (Tai's Range),
            for as long as positions keep coming (1.5 s without one hands it back to the route)."""
            if not self.path.startswith("/target"):
                self.send_error(404)
                return
            try:
                m = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                pos = (float(m["e"]), float(m["n"]), max(0.0, float(m.get("up", 0.0))))
            except (ValueError, KeyError, TypeError):
                self.send_error(400)
                return
            with st.lock:
                st.external = (*pos, time.time())
            self.send_response(204)
            self.end_headers()

        def log_message(self, *args):
            pass

    print(f"view: http://127.0.0.1:{a.port}  (reading {a.mavlink})", flush=True)
    ThreadingHTTPServer(("127.0.0.1", a.port), Handler).serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
