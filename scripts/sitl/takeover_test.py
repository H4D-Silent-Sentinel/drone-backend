"""Practise the Tango takeover against ArduPilot's simulator (SITL), no hardware needed.

Plays the pilot (a simulated Tango 2 feeding the FC's radio input) and a ground station
(arm, take off), runs the real chaser program (`on_drone.main --backend mavlink --sim`), then:

  1. switch to GUIDED   -> the chaser flies (it sends velocity setpoints, the copter moves)
  2. switch to LOITER   -> the FC stops listening to the chaser; the chaser goes quiet
  3. back to GUIDED     -> the chaser flies again
  4. push the roll stick -> the chaser hands the aircraft back (FC to LOITER) on its own
  5. kill switch        -> motors stop (ArduPilot motor emergency stop on channel 7)

Usage (from the repo root, ArduPilot built with `./waf copter`):
  python scripts/sitl/takeover_test.py --arducopter ~/ardupilot/build/sitl/bin/arducopter \
      --defaults ~/ardupilot/Tools/autotest/default_params/copter.parm

Exits 0 when every step behaves; prints what happened either way.
"""
from __future__ import annotations

import argparse
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

from pymavlink import mavutil

LOW, MID, HIGH = 1000, 1500, 2000
# Tango 2 channel order as the FC sees it: roll, pitch, throttle, yaw, mode switch, -, kill switch, -
FC_PARAMS = {
    "FLTMODE_CH": 5, "FLTMODE1": 5, "FLTMODE4": 2, "FLTMODE6": 4,  # low LOITER, mid ALT_HOLD, high GUIDED
    "RC7_OPTION": 31,  # motor emergency stop
    "FS_GCS_ENABLE": 0, "ARMING_CHECK": 0,  # simulator convenience only; keep checks on the real aircraft
}


class Tango:
    """A simulated Tango 2: sends channel values to the simulator's radio input at 50 Hz."""

    def __init__(self, port: int = 5501):
        self.ch = [MID, MID, LOW, MID, LOW, LOW, LOW, LOW] + [MID] * 8
        self.addr = ("127.0.0.1", port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def set(self, **kw):
        names = {"roll": 0, "pitch": 1, "throttle": 2, "yaw": 3, "mode": 4, "kill": 6}
        for k, v in kw.items():
            self.ch[names[k]] = v

    def _run(self):
        while not self.stop.wait(0.02):
            self.sock.sendto(struct.pack("<16H", *self.ch), self.addr)


class Chaser:
    """The real chaser program, its output captured line by line."""

    def __init__(self, device: str):
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        self.p = subprocess.Popen(
            [sys.executable, "-m", "on_drone.main", "--backend", "mavlink", "--device", device,
             "--sim", "--no-telemetry", "--rate", "20"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
        self.lines: list[str] = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.p.stdout:
            self.lines.append(line.rstrip())
            print("    chaser |", line.rstrip(), flush=True)

    def saw(self, text: str) -> bool:
        return any(text in ln for ln in self.lines)

    def close(self):
        self.p.terminate()
        try:
            self.p.wait(5)
        except subprocess.TimeoutExpired:
            self.p.kill()


def wait_for(cond, timeout: float, step: float = 0.2) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return False


class Ground:
    """Ground-station side: watches mode, speed and motor outputs."""

    def __init__(self, url: str):
        self.m = mavutil.mavlink_connection(url, source_system=255)
        self.m.wait_heartbeat(timeout=60)
        self.mode, self.armed, self.speed, self.alt, self.motors = None, False, 0.0, 0.0, []
        for msg_id, hz in ((32, 10), (36, 10), (24, 2)):  # LOCAL_POSITION_NED, SERVO_OUTPUT_RAW, GPS_RAW_INT
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component, 511, 0,
                                         msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while True:
            msg = self.m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            t = msg.get_type()
            if t == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.type not in (6, 18):
                self.mode = mavutil.mode_string_v10(msg)
                self.armed = bool(msg.base_mode & 128)
            elif t == "LOCAL_POSITION_NED":
                self.speed = (msg.vx ** 2 + msg.vy ** 2) ** 0.5
                self.alt = -msg.z
            elif t == "SERVO_OUTPUT_RAW":
                self.motors = [msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw]

    def set_params(self, params: dict):
        for k, v in params.items():
            self.m.mav.param_set_send(self.m.target_system, self.m.target_component, k.encode(), float(v),
                                      mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            time.sleep(0.05)

    def arm_and_takeoff(self, alt: float) -> bool:
        m = self.m
        for _ in range(60):  # the simulated EKF needs a GPS fix before it will arm
            m.mav.command_long_send(m.target_system, m.target_component, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            if wait_for(lambda: self.armed, 1.5):
                break
        if not self.armed:
            return False
        m.mav.command_long_send(m.target_system, m.target_component, 22, 0, 0, 0, 0, 0, 0, 0, alt)
        return wait_for(lambda: self.alt > alt * 0.9, 40)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--arducopter", required=True, help="path to the SITL arducopter binary")
    ap.add_argument("--defaults", required=True, help="Tools/autotest/default_params/copter.parm")
    a = ap.parse_args()

    work = tempfile.mkdtemp(prefix="sitl-")
    sitl = subprocess.Popen([a.arducopter, "--model", "quad", "--speedup", "1", "--defaults", a.defaults,
                             "-I0", "--home", "40.8081,-73.9639,10,0", "--wipe"],
                            cwd=work, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    results: list[tuple[str, bool, str]] = []
    chaser = None

    def check(name, ok, detail=""):
        results.append((name, ok, detail))
        print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)

    try:
        time.sleep(3)
        tango = Tango()
        ground = Ground("tcp:127.0.0.1:5760")
        ground.set_params(FC_PARAMS)
        time.sleep(1)

        print("pilot: switch high (GUIDED), arm, take off to 15 m", flush=True)
        tango.set(mode=HIGH, throttle=LOW)
        ok = wait_for(lambda: ground.mode == "GUIDED", 10) and ground.arm_and_takeoff(15)
        check("takeoff in GUIDED", ok, f"mode={ground.mode} alt={ground.alt:.1f} m")
        if not ok:
            return 1
        tango.set(throttle=MID)  # centred throttle: LOITER/ALT_HOLD hold height when the pilot takes over

        print("chaser: starting the real on-drone program", flush=True)
        chaser = Chaser("tcp:127.0.0.1:5762")
        check("1. chaser flies in GUIDED",
              wait_for(lambda: chaser.saw("mode autonomous") and ground.speed > 0.5, 30),
              f"speed={ground.speed:.1f} m/s")

        print("pilot: mode switch LOW (LOITER)", flush=True)
        n = len(chaser.lines)
        tango.set(mode=LOW)
        # the chaser stands down on whichever it sees first: the switch (radio, 20 Hz) or the FC mode
        ok = wait_for(lambda: ground.mode == "LOITER"
                      and any("mode manual" in ln for ln in chaser.lines[n:]), 5)
        stopped = wait_for(lambda: ground.speed < 0.5, 15)
        check("2. switch takes over: FC in LOITER, chaser stands down, copter stops", ok and stopped,
              f"mode={ground.mode} speed={ground.speed:.1f} m/s")

        print("pilot: mode switch HIGH again (GUIDED)", flush=True)
        n = len(chaser.lines)
        tango.set(mode=HIGH)
        check("3. back to GUIDED: chaser flies again",
              wait_for(lambda: ground.mode == "GUIDED" and any("mode autonomous" in ln for ln in chaser.lines[n:])
                       and ground.speed > 0.5, 20), f"speed={ground.speed:.1f} m/s")

        print("pilot: push the roll stick hard right (switch still HIGH)", flush=True)
        tango.set(roll=1800)
        ok = wait_for(lambda: chaser.saw("handed the aircraft to the pilot") and ground.mode == "LOITER", 5)
        check("4. stick breakout: chaser hands back, FC in LOITER though switch is high", ok, f"mode={ground.mode}")
        tango.set(roll=MID)
        time.sleep(2)
        check("   ...and stays with the pilot (cycle the switch to give autonomy back)",
              ground.mode == "LOITER", f"mode={ground.mode}")

        print("pilot: KILL switch", flush=True)
        tango.set(kill=HIGH)
        ok = wait_for(lambda: ground.motors and max(ground.motors) <= 1000, 3)
        check("5. kill switch stops the motors", ok, f"motor outputs={ground.motors}")
    finally:
        if chaser:
            chaser.close()
        sitl.terminate()

    failed = [r for r in results if not r[1]]
    print(f"\n{len(results) - len(failed)}/{len(results)} checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
