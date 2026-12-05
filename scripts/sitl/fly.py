"""Fly ArduPilot's simulator (SITL) yourself with the real Tango 2, chaser optional.

Starts the simulated quad (ArduCopter firmware, simulated physics) with the chaser's
FC setup, then shows mode, height and speed once a second. In another terminal run
`tango sitl` so the Tango's sticks and switches reach the simulator's radio input,
exactly as the drone's Crossfire receiver would deliver them.

  python scripts/sitl/fly.py                 # just the quad: practise manual flying
  python scripts/sitl/fly.py --chaser        # plus the real chaser program, flying a simulated target

On the Tango:
  mode switch low = LOITER (you fly, holds position), middle = ALT_HOLD, high = GUIDED (the chaser flies)
  arm:     throttle all the way down, yaw stick right, hold 2 s (switch low or middle)
  take off: raise the throttle past the middle; centred throttle holds height
  take over from the chaser: any stick past 25 %, or switch low
  disarm:  land, throttle down, yaw left 2 s

A ground station (QGroundControl, Mission Planner, MAVProxy) can watch too: connect to
TCP 127.0.0.1:5763.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from takeover_test import FC_PARAMS, Ground  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
HOME = "40.8081,-73.9639,10,0"  # Columbia, Morningside Heights


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--arducopter", default=str(Path.home() / "ardupilot/build/sitl/bin/arducopter"))
    ap.add_argument("--defaults", default=str(Path.home() / "ardupilot/Tools/autotest/default_params/copter.parm"))
    ap.add_argument("--chaser", action="store_true", help="also run the chaser (on_drone.main --sim on FC port 5762)")
    ap.add_argument("--home", default=HOME, help="lat,lon,alt,heading of the launch point")
    a = ap.parse_args()
    for f in (a.arducopter, a.defaults):
        if not Path(f).exists():
            sys.exit(f"not found: {f}\nbuild ArduPilot first (see docs/on-drone.md, 'Simulator')")

    work = tempfile.mkdtemp(prefix="sitl-fly-")
    sitl = subprocess.Popen([a.arducopter, "--model", "quad", "--speedup", "1", "--defaults", a.defaults,
                             "-I0", "--home", a.home, "--wipe"], cwd=work,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    chaser = None
    try:
        time.sleep(3)
        ground = Ground("tcp:127.0.0.1:5760")
        ground.set_params({**FC_PARAMS, "ARMING_CHECK": 0})
        print("simulator up. Run `tango sitl` in another terminal, then fly with the Tango.", flush=True)
        print("until `tango sitl` runs, the simulator fills in default radio values (its mode switch reads high),"
              " so start it before arming.", flush=True)
        print("the simulated GPS needs ~45 s to get a fix: arm and fly in ALT_HOLD (switch middle) until then;"
              " LOITER and GUIDED are refused without a position.", flush=True)
        if a.chaser:
            chaser = subprocess.Popen([sys.executable, "-u", "-m", "on_drone.main", "--backend", "mavlink",
                                       "--device", "tcp:127.0.0.1:5762", "--sim", "--no-telemetry",
                                       "--max-speed", "8"], cwd=ROOT)
            print("chaser running: flip the mode switch high (GUIDED) to hand it the aircraft.", flush=True)
        last = None
        while sitl.poll() is None:
            line = (f"mode {ground.mode or '?':9s} {'ARMED ' if ground.armed else 'disarmed'}  "
                    f"height {ground.alt:5.1f} m  speed {ground.speed:4.1f} m/s")
            if line != last:
                print(line, flush=True)
                last = line
            time.sleep(1.0)
        return 0
    except KeyboardInterrupt:
        print("stopping")
        return 0
    finally:
        for p in (chaser, sitl):
            if p is not None and p.poll() is None:
                p.terminate()


if __name__ == "__main__":
    sys.exit(main())
