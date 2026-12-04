"""Watch ArduPilot's simulator (SITL) in a browser: your drone in a virtual city, from
above and through its camera, with a virtual target drone to chase.

Run it next to `fly.py` and `tango sitl`, then open http://127.0.0.1:8095:

  python scripts/sitl/fly.py            # terminal 1: the simulated quad
  tango sitl                            # terminal 2: the Tango's sticks into the sim
  python scripts/sitl/view.py           # terminal 3: this view

It reads position and attitude over MAVLink from SITL's spare port (TCP 5763), so it
changes nothing about the flight. The buildings are drawn around where the drone first
gets a GPS fix (it starts on a street corner). They are only visual: ArduPilot's physics
does not know about them, so the view flags when you fly through one. The target flies
the same street route as in the closed-loop sim; `--target-speed 0` parks it.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from on_drone.geo import offset_m  # noqa: E402
from on_drone.sim.city import Mover, blocked, street_grid, street_route  # noqa: E402

START = (10.0, 10.0)  # where the drone's first fix sits in the city: a street intersection


class State:
    def __init__(self, target: Mover, buildings):
        self.lock = threading.Lock()
        self.target, self.buildings = target, buildings
        self.origin = None
        self.pos = None  # city e, n, up
        self.heading = self.pitch = self.roll = 0.0
        self.vel = (0.0, 0.0, 0.0)
        self.mode, self.armed, self.t0 = "?", False, time.time()
        self.last_msg = 0.0

    def frame(self) -> dict | None:
        with self.lock:
            if self.pos is None:
                return None
            inside = any(b.contains(self.pos) for b in self.buildings)
            return {
                "t": round(time.time() - self.t0, 1),
                "chaser": [*(round(v, 2) for v in self.pos), round(self.heading, 1),
                           round(self.pitch, 2), round(self.roll, 2)],
                "target": [round(v, 2) for v in self.target.pos], "bird": None,
                "visible": not blocked(self.pos, self.target.pos, self.buildings), "lock": None, "mode": "manual" if self.mode != "GUIDED" else "autonomous",
                "reason": f"FC {self.mode}" + ("" if self.armed else " · disarmed"),
                "range_est": None, "speed": round(math.hypot(*self.vel[:2]), 1),
                "inside": inside, "routing": False, "source": None, "cue": None,
                "stale": time.time() - self.last_msg > 2.0,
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
                        st.pos = (e + START[0], n + START[1], msg.relative_alt / 1000.0)
                        st.vel = (msg.vy / 100.0, msg.vx / 100.0, -msg.vz / 100.0)
                        if msg.hdg != 65535:
                            st.heading = msg.hdg / 100.0
                    elif kind == "ATTITUDE":
                        st.pitch, st.roll = math.degrees(msg.pitch), math.degrees(msg.roll)
                        st.heading = math.degrees(msg.yaw) % 360.0
                    elif kind == "HEARTBEAT" and msg.type != 6:  # not a GCS
                        st.mode = mavutil.mode_string_v10(msg)
                        st.armed = bool(msg.base_mode & 128)
        except Exception as e:  # SITL restarted or not up yet
            print(f"MAVLink: {e}; retrying", file=sys.stderr)
            time.sleep(2)


def move_target(st: State, speed: float) -> None:
    last = time.time()
    while True:
        time.sleep(0.05)
        now = time.time()
        if speed > 0:
            with st.lock:
                st.target.step(now - last)
        last = now


def page(buildings, hfov: float, tilt: float) -> bytes:
    data = {"live": True, "title": "ArduPilot SITL, live",
            "subtitle": "fly with the Tango · buildings are visual only",
            "world": {"buildings": [[b.x0, b.y0, b.x1, b.y1, b.h] for b in buildings],
                      "hfov_deg": hfov, "tilt_deg": tilt, "target_size": 0.35}}
    html = (ROOT / "on_drone/sim/viewer.html").read_text()
    return html.replace("__DATA__", json.dumps(data)).encode()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mavlink", default="tcp:127.0.0.1:5763")
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--target-speed", type=float, default=5.0, help="m/s; 0 parks the target")
    ap.add_argument("--target-alt", type=float, default=20.0)
    ap.add_argument("--hfov", type=float, default=78.0)
    ap.add_argument("--camera-tilt", type=float, default=0.0, help="degrees, up is positive")
    ap.add_argument("--seed", type=int, default=1, help="which random city")
    a = ap.parse_args()

    buildings = street_grid(seed=a.seed)
    st = State(Mover(street_route(alt_m=a.target_alt), speed_mps=max(a.target_speed, 0.1)), buildings)
    threading.Thread(target=read_mavlink, args=(a.mavlink, st), daemon=True).start()
    threading.Thread(target=move_target, args=(st, a.target_speed), daemon=True).start()
    body = page(buildings, a.hfov, a.camera_tilt)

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

        def log_message(self, *args):
            pass

    print(f"view: http://127.0.0.1:{a.port}  (reading {a.mavlink})")
    ThreadingHTTPServer(("127.0.0.1", a.port), Handler).serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
