"""Check launch against ArduPilot's simulator (SITL): press-to-launch, refusals, abort, auto-launch.

  python scripts/sitl/launch_test.py            (ArduPilot built in ~/ardupilot, see docs/on-drone.md)

  1. launch with the mode switch LOW          -> refused, stays disarmed
  2. switch HIGH (GUIDED), launch              -> arms, climbs to 20 m, hands over to the chase
  3. new boot, switch HIGH, launch, then push the roll stick while climbing -> aborted, pilot has it (LOITER)
  4. new boot, chaser with --auto-launch 300, a ROAREE track 200 m away -> launches on its own

Exits 0 when every step behaves.
"""
from __future__ import annotations

import argparse
import json
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from takeover_test import FC_PARAMS, HIGH, LOW, MID, Ground, Tango, wait_for  # noqa: E402

from on_drone.geo import move  # noqa: E402
from on_drone.launch import launch_msg  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
HOME = (40.8081, -73.9639)


class Chaser:
    def __init__(self, extra: list[str]):
        self.p = subprocess.Popen([sys.executable, "-u", "-m", "on_drone.main", "--backend", "mavlink",
                                   "--device", "tcp:127.0.0.1:5762", "--sim", "--operator", "127.0.0.1:47010",
                                   "--rate", "20", *extra], cwd=ROOT, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True)
        self.lines: list[str] = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.p.stdout:
            line = line.rstrip()
            self.lines.append(line)
            print(f"    chaser | {line}", flush=True)

    def saw(self, text: str, since: int = 0) -> bool:
        return any(text in ln for ln in self.lines[since:])

    def close(self):
        self.p.terminate()
        try:
            self.p.wait(5)
        except subprocess.TimeoutExpired:
            self.p.kill()


class StoppableGround(Ground):
    """Ground with a reader that ends when the simulator does (the base one spins on a dead socket)."""

    def __init__(self, url):
        self.stopped = threading.Event()
        super().__init__(url)

    def _read(self):
        while not self.stopped.is_set():
            try:
                msg = self.m.recv_match(blocking=True, timeout=1)
            except Exception:
                return
            if msg is None:
                continue
            t = msg.get_type()
            if t == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.type not in (6, 18):
                from pymavlink import mavutil
                self.mode = mavutil.mode_string_v10(msg)
                self.armed = bool(msg.base_mode & 128)
            elif t == "LOCAL_POSITION_NED":
                self.speed = (msg.vx ** 2 + msg.vy ** 2) ** 0.5
                self.alt = -msg.z

    def close(self):
        self.stopped.set()
        try:
            self.m.close()
        except Exception:
            pass


def shutdown(chaser, tango, ground, sitl):
    chaser.close()
    tango.stop.set()
    ground.close()
    sitl.terminate()
    sitl.wait()


def press_launch():
    socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(launch_msg("test"), ("127.0.0.1", 47014))


def boot(a):
    sitl = subprocess.Popen([a.arducopter, "--model", "quad", "--speedup", "1", "--defaults", a.defaults, "-I0",
                             "--home", f"{HOME[0]},{HOME[1]},10,0", "--wipe"], cwd=tempfile.mkdtemp(prefix="sitl-"),
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(3)
    tango = Tango()
    ground = StoppableGround("tcp:127.0.0.1:5760")
    ground.set_params({**FC_PARAMS, "ARMING_CHECK": 0})
    return sitl, tango, ground


def launch_until_accepted(chaser, timeout=120.0) -> bool:
    """Press launch until a launch gets airborne. Refusals (no GPS fix yet: the sim GPS takes ~45 s)
    and failed arming are retried, as a person would press again."""
    end = time.time() + timeout
    while time.time() < end:
        n = len(chaser.lines)
        press_launch()
        time.sleep(3)
        if chaser.saw("refused", n):
            continue
        if wait_for(lambda: chaser.saw("launch failed", n) or chaser.saw("handing over", n)
                    or chaser.saw("aborted", n) or chaser.saw("climbing to", n), 25):
            if not chaser.saw("launch failed", n):
                return True
    return False


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--arducopter", default=str(Path.home() / "ardupilot/build/sitl/bin/arducopter"))
    ap.add_argument("--defaults", default=str(Path.home() / "ardupilot/Tools/autotest/default_params/copter.parm"))
    a = ap.parse_args()
    results = []

    def check(name, ok, detail=""):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)

    # 1 + 2: press to launch
    sitl, tango, ground = boot(a)
    chaser = Chaser([])
    try:
        tango.set(mode=LOW, throttle=LOW)
        time.sleep(4)
        n = len(chaser.lines)
        press_launch()
        time.sleep(2)
        check("1. launch with the switch LOW is refused", chaser.saw("launch refused", n) and not ground.armed,
              f"armed={ground.armed}")
        tango.set(mode=HIGH)
        ok = launch_until_accepted(chaser)
        climbed = ok and wait_for(lambda: ground.alt > 18.0, 45)
        handed = wait_for(lambda: chaser.saw("handing over to the chase"), 15)
        chasing = wait_for(lambda: chaser.saw("mode autonomous (tracking)") and ground.speed > 0.5, 20)
        check("2. switch HIGH + launch: arms, climbs to 20 m, hands over to the chase", climbed and handed and chasing,
              f"alt={ground.alt:.1f} m speed={ground.speed:.1f} m/s")
    finally:
        shutdown(chaser, tango, ground, sitl)
    time.sleep(2)

    # 3: pilot takes over during the climb
    sitl, tango, ground = boot(a)
    chaser = Chaser(["--launch-alt", "40"])
    try:
        tango.set(mode=HIGH, throttle=LOW)
        ok = launch_until_accepted(chaser) and wait_for(lambda: ground.alt > 8.0, 30) and ground.alt < 36.0
        n = len(chaser.lines)
        tango.set(roll=1800)
        aborted = wait_for(lambda: chaser.saw("launch aborted", n) and ground.mode == "LOITER", 8)
        check("3. stick push during the climb aborts the launch, pilot has it", ok and aborted,
              f"mode={ground.mode} alt={ground.alt:.1f} m")
    finally:
        shutdown(chaser, tango, ground, sitl)
    time.sleep(2)

    # 4: auto-launch on a close ROAREE track
    sitl, tango, ground = boot(a)
    chaser = Chaser(["--auto-launch", "300"])
    stop = threading.Event()
    try:
        tango.set(mode=HIGH, throttle=LOW)
        lat, lon = move(HOME[0], HOME[1], 0.0, 200.0)
        cue = {"v": 1, "type": "cue", "track_id": 12, "lat": lat, "lon": lon, "alt_m": 30.0, "sigma_m": 5.0,
               "vel_e": 0.0, "vel_n": 0.0, "confirmed": True, "radar_age_s": 0.1}
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        def roaree():
            while not stop.wait(0.5):
                sock.sendto(json.dumps({**cue, "t": time.time()}).encode(), ("127.0.0.1", 47011))
        threading.Thread(target=roaree, daemon=True).start()
        launched = wait_for(lambda: chaser.saw("launch: auto-launch: ROAREE track 12"), 150)  # accepted, not refused
        climbed = launched and wait_for(lambda: ground.alt > 18.0, 45)
        check("4. --auto-launch: a ROAREE track 200 m away launches it", launched and climbed,
              f"alt={ground.alt:.1f} m")
    finally:
        stop.set()
        shutdown(chaser, tango, ground, sitl)

    print(f"\n{sum(results)}/{len(results)} checks passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
