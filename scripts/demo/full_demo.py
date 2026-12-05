"""The full-system demo, one command: C2 + radar + acoustic nodes + an autonomous chaser.

  python scripts/demo/full_demo.py            # Erbil; opens one page: C2 dashboard + chaser view
  python scripts/demo/full_demo.py --city nyc # Tai's Range cities: erbil, nyc, dc, doha
  python scripts/demo/full_demo.py --tango    # you hold the Tango (run `tango sitl` too)

What runs (all on this machine, nothing transmitted):

  ArduPilot simulator (SITL) ── the chaser's flight controller and physics, real firmware
  world (scripts/sitl/view.py --demo) ── the street grid and the target drone; what the
        chaser's camera would see; the chaser view
  ROAREE city demo (roaree: python -m sentinel_c2.city_demo) ── the real C2 and dashboard,
        with simulated radar, acoustic nodes and camera post sensing
        the same target through the same buildings
  chaser (on_drone.main --source udp:47015) ── the real on-drone program: launches on its own
        when ROAREE tracks a drone within --auto-launch, flies to the cue, locks with the
        camera, follows through the streets

The target comes in from the east above the rooftops, drops into the streets, turns corners
behind the buildings, and lands. At the end the run is scored on the metrics the team
committed to: share of time tracked, time to reacquire, position error, and whether we
found where it landed. Results go to sim_out/demo/summary.json; logs to sim_out/demo/.

Without --tango a stand-in radio holds the mode switch at GUIDED (autonomous allowed).
With --tango, run `tango sitl` and put the switch high to let the chaser launch; flip it
low or push a stick any time to take over.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import subprocess
import sys
import tempfile
import time
import urllib.request
import webbrowser
from types import SimpleNamespace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/sitl"))
sys.path.insert(0, str(ROOT))
from launch_test import StoppableGround  # noqa: E402
from takeover_test import FC_PARAMS, HIGH, LOW, Tango  # noqa: E402

from on_drone.sim.demo_world import write_world  # noqa: E402

OUT = ROOT / "sim_out/demo"
VISUAL_PORT, CUE_PORT = 47040, 47041  # the demo's own C2 ports, so a real ROAREE or tracker can keep 47010/47011


def get(url: str):
    try:
        with urllib.request.urlopen(url, timeout=0.5) as r:
            return json.loads(r.read())
    except Exception:  # noqa: BLE001
        return None


def start(name: str, cmd: list[str], cwd: Path) -> subprocess.Popen:
    log = open(OUT / f"{name}.log", "w")
    p = subprocess.Popen(cmd, cwd=cwd, stdout=log, stderr=subprocess.STDOUT)
    p.demo_name = name
    return p


def port_free(port: int, kind=None) -> bool:
    import socket
    s = socket.socket(socket.AF_INET, kind or socket.SOCK_STREAM)
    try:
        s.bind(("127.0.0.1", port))
        return True
    except OSError:
        return False
    finally:
        s.close()


class Score:
    """Scores the run from the C2's and the world's own state, sampled twice a second."""

    def __init__(self):
        self.samples = []
        self.t_go = self.t_launch = self.t_first_lock = self.t_landed = None
        self.hidden_since = None
        self.reacquire = []
        self.prev_locked = False
        self.land_pt = None
        self.last_track = None

    def sample(self, t: float, c2: dict | None, w: dict | None, armed: bool):
        truth = (c2 or {}).get("truth")
        if truth and self.t_go is None:
            self.t_go = t
        if self.t_go is None or w is None:
            return
        if armed and self.t_launch is None:
            self.t_launch = t
        tracks = [x for x in (c2 or {}).get("tracks", []) if x["confirmed"]]
        fresh = [x for x in tracks if x["fresh"]]
        err = None
        if truth and tracks:
            best = min(tracks, key=lambda x: math.hypot(x["e"] - truth["e"], x["n"] - truth["n"]))
            err = math.hypot(best["e"] - truth["e"], best["n"] - truth["n"])
            self.last_track = (best["e"], best["n"])
        locked = w.get("lock") == "target"
        if locked and self.t_first_lock is None:
            self.t_first_lock = t
        if self.t_first_lock is not None:  # reacquire: time from losing the camera lock to getting it back
            if self.prev_locked and not locked:
                self.hidden_since = t
            if locked and self.hidden_since is not None:
                self.reacquire.append(t - self.hidden_since)
                self.hidden_since = None
        self.prev_locked = locked
        landed = bool(truth and truth.get("landed"))
        if landed and self.t_landed is None:
            self.t_landed, self.land_pt = t, (truth["e"], truth["n"])
        tgt = w.get("target")
        ch = w.get("chaser")
        self.samples.append({"t": round(t - self.t_go, 1), "flying": not landed, "c2_fresh": bool(fresh),
                             "target": tgt, "chaser_to_target_m": None if not (tgt and ch) else round(math.dist(ch[:3], tgt), 1),
                             "chaser_reason": w.get("reason"), "c2_tracks": len(tracks),
                             "debug": w.get("debug"), "routing": w.get("routing"), "visible": w.get("visible"),
                             "c2_track_pos": [[round(x["e"], 1), round(x["n"], 1)] for x in tracks],
                             "c2_err_m": err, "armed": armed, "locked": locked,
                             "chaser": w.get("chaser"), "seen_by": fresh[0]["seen_by"] if fresh else []})

    def summary(self) -> dict:
        fly = [s for s in self.samples if s["flying"]]
        air = [s for s in fly if s["armed"]]
        errs = [s["c2_err_m"] for s in fly if s["c2_err_m"] is not None and s["c2_fresh"]]
        by = {}
        for s in fly:
            for k in s["seen_by"]:
                by[k] = by.get(k, 0) + 1
        out = {
            "target flight s": len(fly) / 2,
            "C2 tracked (share of target flight)": round(sum(s["c2_fresh"] for s in fly) / max(1, len(fly)), 3),
            "C2 position error median m": round(statistics.median(errs), 1) if errs else None,
            "held by sensor (share of target flight)": {k: round(v / max(1, len(fly)), 3) for k, v in sorted(by.items())},
            "chaser launched after s": None if self.t_launch is None else round(self.t_launch - self.t_go, 1),
            "camera first lock after s": None if self.t_first_lock is None else round(self.t_first_lock - self.t_go, 1),
            "camera locked (share of chaser airborne, target flying)": round(
                sum(s["locked"] for s in air) / max(1, len(air)), 3),
            "camera lock lost then regained": len(self.reacquire),
            "reacquire median s": round(statistics.median(self.reacquire), 1) if self.reacquire else None,
            "still lost at end": self.hidden_since is not None,
        }
        if self.land_pt:
            ch = self.samples[-1]["chaser"]
            out["landing found: C2 last track to landing point m"] = (
                None if self.last_track is None else round(math.dist(self.last_track, self.land_pt), 1))
            out["landing found: chaser to landing point m"] = (
                None if not ch else round(math.dist(ch[:2], self.land_pt), 1))
        return out


def range_feed(c2: dict | None, w: dict | None, world: dict) -> dict:
    """The live picture in Tai's Range scene frame (three.js: x east, y up, z south; meters from
    the HQ's center), for his page to draw. See docs/range-bridge.md."""
    sc = lambda e, n, up=0.0: {"x": round(e, 2), "y": round(up, 2), "z": round(-n, 2)}  # noqa: E731
    out = {"v": 1, "t": time.time(), "city": world.get("city"), "c2": None, "tracks": [], "chaser": None,
           "target_truth": None, "sensors": []}
    if c2:
        out["c2"] = c2["verdict"]["title"]
        for t in c2.get("tracks", []):
            out["tracks"].append({"id": t["id"], **sc(t["e"], t["n"], world.get("cruise_alt_m", 20)),
                                  "sigma_m": round(t["sigma_m"], 1), "confirmed": t["confirmed"], "fresh": t["fresh"],
                                  "seen_by": t["seen_by"], "speed_mps": round(t["speed_mps"], 1)})
        for x in c2.get("sensors", []):
            if x.get("e") is not None and x["kind"] in ("node", "camera", "radar"):
                out["sensors"].append({"id": x["id"], "kind": x["kind"], "status": x["status"], **sc(x["e"], x["n"])})
    if w:
        e, n, up, hdg, pitch, roll = w["chaser"]
        out["chaser"] = {**sc(e, n, up), "heading_deg": hdg, "pitch_deg": pitch, "roll_deg": roll,
                         "mode": w.get("mode"), "reason": w.get("reason"), "camera": "locked" if w.get("lock") == "target"
                         else "searching", "range_est_m": w.get("range_est"), "hfov_deg": 78}
        out["target_truth"] = {**sc(*w["target"]), "landed": bool(w.get("landed"))}
    return out


def serve_page(port: int, c2_url: str, view_url: str, city: str, status: dict, world: dict | None = None) -> None:
    """One address for the whole demo: the C2 dashboard and the chaser view side by side.
    Also the bridge to Tai's Range: GET /range.json, POST /range/target."""
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    body = ((ROOT / "scripts/demo/demo_page.html").read_text()
            .replace("__C2__", c2_url).replace("__VIEW__", view_url).replace("__CITY__", city).encode())

    class H(BaseHTTPRequestHandler):
        def _cors(self):  # Tai's page (https://trzaidi.github.io) calls this from the browser
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Access-Control-Allow-Private-Network", "true")

        def do_OPTIONS(self):
            self.send_response(204)
            self._cors()
            self.end_headers()

        def do_GET(self):
            if self.path.startswith("/status.json"):
                out, kind = json.dumps(status).encode(), "application/json"
            elif self.path.startswith("/range.json"):
                feed = range_feed(get(c2_url + "state.json"), get(view_url + "state.json"), world or {})
                out, kind = json.dumps(feed).encode(), "application/json"
            else:
                out, kind = body, "text/html; charset=utf-8"
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self._cors()
            self.end_headers()
            self.wfile.write(out)

        def do_POST(self):
            """POST /range/target {"x", "y", "z"} in his scene frame: the drone someone flies in his
            Range becomes the target our sensors and chaser go after."""
            if not self.path.startswith("/range/target"):
                self.send_error(404)
                return
            try:
                m = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                fwd = json.dumps({"e": float(m["x"]), "n": -float(m["z"]), "up": float(m.get("y", 0))}).encode()
                urllib.request.urlopen(urllib.request.Request(view_url + "target", data=fwd, method="POST",
                                                              headers={"Content-Type": "application/json"}), timeout=0.5)
                code = 204
            except Exception:  # noqa: BLE001
                code = 400
            self.send_response(code)
            self._cors()
            self.end_headers()

        def log_message(self, *args):
            pass
    srv = ThreadingHTTPServer(("127.0.0.1", port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--arducopter", default=str(Path.home() / "ardupilot/build/sitl/bin/arducopter"))
    ap.add_argument("--defaults", default=str(Path.home() / "ardupilot/Tools/autotest/default_params/copter.parm"))
    ap.add_argument("--roaree", default=str(ROOT.parent / "roaree"), help="roaree checkout")
    ap.add_argument("--roaree-python", default=None, help="python with roaree + sentinel installed "
                    "(default: the roaree checkout's .venv)")
    ap.add_argument("--tango", action="store_true", help="you hold the radio (run `tango sitl`)")
    ap.add_argument("--auto-launch", type=float, default=400.0, help="launch when a C2 track is this close, m")
    ap.add_argument("--max-speed", type=float, default=15.0,
                    help="chaser m/s (the target flies 7; a racing-class quad does 20+)")
    ap.add_argument("--seed", type=int, default=1, help="grid city only")
    ap.add_argument("--city", default="erbil", choices=["erbil", "nyc", "dc", "doha", "grid"],
                    help="Tai's Range cities (erbil, nyc, dc, doha) or the closed-loop sim's grid")
    ap.add_argument("--start-delay", type=float, default=20.0, help="s after the GPS fix before the target sets off")
    ap.add_argument("--after-landing", type=float, default=25.0, help="keep running this long after it lands, s")
    ap.add_argument("--max-seconds", type=float, default=600.0)
    ap.add_argument("--no-open", action="store_true", help="don't open the browser pages")
    ap.add_argument("--vision-only", action="store_true",
                    help="the C2 hands the drone to the chaser, which then follows on its camera alone")
    ap.add_argument("--fixed-camera", action="store_true",
                    help="camera fixed to the airframe instead of on a pitch gimbal (to compare)")
    ap.add_argument("--tak", action="store_true",
                    help="put the C2's picture on ATAK/iTAK (ROAREE's TAK server, port 8087, and the ATAK mesh)")
    ap.add_argument("--tak-ssl", action="store_true",
                    help="with --tak: also SSL on 8089 for iTAK (needs `python -m sentinel_c2 tak-certs` in roaree)")
    ap.add_argument("--c2-arg", action="append", default=[], metavar="ARG",
                    help="extra option for ROAREE's city demo (repeatable), e.g. --c2-arg=--tak-affiliation=hostile")
    ap.add_argument("--instance", type=int, default=0,
                    help="run a second copy alongside another simulator: 1 shifts every port up (SITL +10, "
                         "pages +1, C2 ports +100); --tango needs instance 0")
    a = ap.parse_args()
    for f in (a.arducopter, a.defaults):
        if not Path(f).exists():
            sys.exit(f"not found: {f}\nbuild ArduPilot first (see docs/on-drone.md, 'Simulator')")
    py_c2 = a.roaree_python or str(Path(a.roaree) / ".venv/bin/python")
    if not Path(py_c2).exists():
        sys.exit(f"no python for ROAREE at {py_c2}; pass --roaree-python")
    global OUT
    I = a.instance
    if I:
        OUT = OUT.with_name(f"demo-{I}")
    OUT.mkdir(parents=True, exist_ok=True)
    P = SimpleNamespace(sitl=5760 + 10 * I, rc=5501 + 10 * I, c2_ui=8090 + I, view=8095 + I, page=8100 + I,
                        visual=VISUAL_PORT + 100 * I, cue=CUE_PORT + 100 * I, radar=47012 + 100 * I,
                        operator=47013 + 100 * I, camera=47015 + 100 * I, truth=47030 + 100 * I,
                        tango_fly=47014 + 100 * I)
    import socket
    U = socket.SOCK_DGRAM
    busy = [f"{k} {p}" for k, p, kind in (("tcp", P.c2_ui, None), ("tcp", P.view, None), ("tcp", P.page, None),
                                          ("tcp", P.sitl, None), ("udp", P.visual, U), ("udp", P.cue, U),
                                          ("udp", P.radar, U), ("udp", P.operator, U), ("udp", P.camera, U),
                                          ("udp", P.truth, U), ("udp", P.tango_fly, U)) if not port_free(p, kind)]
    if busy:
        sys.exit(f"ports in use: {', '.join(busy)}. Stop whatever holds them (an earlier demo, ROAREE's own "
                 "dashboard, a simulator) and run again; `lsof -nP -i :PORT` shows who.")
    tak_args = (["--tak"] if a.tak or a.tak_ssl else []) + (["--tak-ssl"] if a.tak_ssl else [])
    if tak_args and I:
        sys.exit("--tak runs one TAK server (ports 8087/8089); use it with instance 0 only")
    if a.tak_ssl and not (Path(a.roaree) / "tak-certs" / "server.pem").exists():
        sys.exit(f"--tak-ssl needs certificates: in {a.roaree} run "
                 "`python -m sentinel_c2 tak-certs --host <this Mac's IP> --user <name>`")
    world = OUT / "world.json"
    W = write_world(str(world), a.seed, a.city)
    CH = W["chaser"]
    gimbal = CH.get("gimbal_pitch", False) and not a.fixed_camera
    home = W["home"]
    procs: list[subprocess.Popen] = []
    names: dict[int, str] = {}
    tango = ground = None
    score = Score()
    try:
        print(f"{W['name']}: {len(W['boxes'])} buildings", flush=True)
        print("1/5 ArduPilot simulator", flush=True)
        work = tempfile.mkdtemp(prefix="sitl-demo-")
        sitl = subprocess.Popen([a.arducopter, "--model", "quad", "--speedup", "1", "--defaults", a.defaults,
                                 f"-I{I}", "--home", f"{home[0]},{home[1]},10,0", "--wipe"], cwd=work,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        procs.append(sitl)
        time.sleep(3)
        ground = StoppableGround(f"tcp:127.0.0.1:{P.sitl}")
        # let ArduPilot fly as fast as the chaser asks (GUIDED caps velocity at WPNAV_SPEED) and climb out briskly
        # GUIDED caps horizontal speed at the waypoint speed (default 10 m/s) and climbs at 2.5 m/s: let the
        # chaser fly as fast as it asks. Names changed across ArduPilot versions (WP_SPD in m/s on current
        # master, WPNAV_SPEED in cm/s on Copter 4.x); a name the firmware doesn't know is ignored, so set both.
        ground.set_params({**FC_PARAMS, "WP_SPD": a.max_speed, "WP_SPD_UP": 5.0, "WP_ACC": 6.0,
                           "WPNAV_SPEED": int(a.max_speed * 100), "WPNAV_SPEED_UP": 500, "WPNAV_ACCEL": 600,
                           "ATC_ANGLE_MAX": 45.0, "ANGLE_MAX": 4500, "PILOT_SPEED_UP": 500})
        if not a.tango:
            tango = Tango(P.rc)
            tango.set(mode=HIGH, throttle=LOW)

        print(f"2/5 world (street grid, target, chaser camera): http://127.0.0.1:{P.view}", flush=True)
        procs.append(start("world", [sys.executable, "-u", "scripts/sitl/view.py", "--demo", "--world", str(world), "--camera-tilt", str(CH["camera_tilt_deg"]),
                                     *(["--gimbal-pitch"] if gimbal else []), "--start-delay", str(a.start_delay),
                                     "--port", str(P.view), "--mavlink", f"tcp:127.0.0.1:{P.sitl + 3}",
                                     "--truth-to", f"127.0.0.1:{P.truth}", "--chaser-to", f"127.0.0.1:{P.camera}"],
                           ROOT))

        print(f"3/5 ROAREE C2 with radar, acoustic nodes, camera post: http://127.0.0.1:{P.c2_ui}", flush=True)
        procs.append(start("roaree", [py_c2, "-u", "-m", "sentinel_c2.city_demo", "--world", str(world),
                                      "--visual-port", str(P.visual), "--cue-port", str(P.cue),
                                      "--radar-port", str(P.radar), "--operator-port", str(P.operator),
                                      "--truth-port", str(P.truth), "--ui-port", str(P.c2_ui),
                                      "--no-open", *tak_args, *a.c2_arg], Path(a.roaree)))

        print("4/5 chaser (real on-drone program)", flush=True)
        procs.append(start("chaser", [sys.executable, "-u", "-m", "on_drone.main", "--backend", "mavlink",
                                      "--device", f"tcp:127.0.0.1:{P.sitl + 2}", "--source", f"udp:{P.camera}",
                                      "--operator", f"127.0.0.1:{P.visual}", "--cue-port", str(P.cue),
                                      "--tango-port", str(P.tango_fly),
                                      "--rate", "20",
                                      "--auto-launch", str(a.auto_launch),
                                      "--launch-alt", str(CH["search_alt_m"] or W["cruise_alt_m"]),
                                      *(["--search-alt", str(CH["search_alt_m"])] if CH["search_alt_m"] else []),
                                      "--camera-tilt", str(CH["camera_tilt_deg"]),
                                      *(["--gimbal-pitch"] if gimbal else []),
                                      *(["--corner-search"] if CH.get("corner_search") else []),
                                      *(["--vision-only"] if a.vision_only else []),
                                      *(["--lost-alt", str(CH["lost_alt_m"])] if CH.get("lost_alt_m") else []),
                                      "--height-offset", str(CH["height_offset_m"]),
                                      "--obstacles", str(world), "--max-speed", str(a.max_speed),
                                      "--alt-min", "5", "--fence-radius", "800",
                                      "--standoff", str(CH["standoff_m"])], ROOT))
        status: dict = {}
        serve_page(P.page, f"http://127.0.0.1:{P.c2_ui}/", f"http://127.0.0.1:{P.view}/", W["name"], status, W)
        print(f"open http://127.0.0.1:{P.page}  (C2 and chaser on one page)", flush=True)
        time.sleep(2)
        if not a.no_open:
            webbrowser.open(f"http://127.0.0.1:{P.page}")
        print("5/5 waiting for the GPS fix (~45 s), then the target sets off "
              f"{a.start_delay:.0f} s later" + (". Put the Tango's switch high to allow launch." if a.tango else ""),
              flush=True)

        t0, last_line, end_at = time.time(), None, None
        while time.time() - t0 < a.max_seconds:
            if any(p.poll() is not None for p in procs):
                bad = [getattr(p, "demo_name", "simulator") for p in procs if p.poll() is not None]
                print(f"stopped early: {', '.join(bad)}; see {OUT}/<name>.log", flush=True)
                break
            c2, w = get(f"http://127.0.0.1:{P.c2_ui}/state.json"), get(f"http://127.0.0.1:{P.view}/state.json")
            now = time.time()
            score.sample(now, c2, w, ground.armed)
            if score.t_landed and end_at is None:
                end_at = now + a.after_landing
            if end_at and now >= end_at:
                break
            if c2 and w:
                tr = [x for x in c2.get("tracks", []) if x["confirmed"] and x["fresh"]]
                status.update(c2=c2["verdict"]["title"], by=" + ".join(tr[0]["seen_by"]) if tr else "",
                              chaser=f"{ground.mode or '?'} · {ground.alt:.0f} m" + ("" if ground.armed else " · on the ground"),
                              armed=ground.armed, camera="locked" if w.get("lock") == "target" else (
                                  "target landed" if w.get("landed") else "searching"))
                line = (f"C2 {c2['verdict']['title']:13s} "
                        f"{'(' + ' + '.join(tr[0]['seen_by']) + ')' if tr else '':28s} "
                        f"chaser {ground.mode or '?':7s} {'ARMED' if ground.armed else 'disarmed':8s} "
                        f"{ground.alt:5.1f} m  camera {'LOCKED' if w.get('lock') == 'target' else '-':6s}"
                        f"{' TARGET LANDED' if w.get('landed') else ''}")
                if line != last_line:
                    print(time.strftime("%H:%M:%S"), line, flush=True)
                    last_line = line
            time.sleep(0.5)
        s = score.summary()
        (OUT / "summary.json").write_text(json.dumps({"summary": s, "samples": score.samples}, indent=1))
        print("\nresult")
        for k, v in s.items():
            print(f"  {k:55s} {v}")
        print(f"\nfull record: {OUT / 'summary.json'}")
        return 0
    except KeyboardInterrupt:
        print("stopping")
        return 0
    finally:
        if tango is not None:
            tango.stop.set()
        if ground is not None:
            ground.close()
        for p in reversed(procs):
            if p.poll() is None:
                p.terminate()
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()


if __name__ == "__main__":
    sys.exit(main())
