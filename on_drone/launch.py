"""Launch: arm and take off on a command, then hand over to the chase.

A launch is asked for by the operator (`python -m on_drone.launch`, or a Tango button
mapped in tango's flight map) or, only if the chaser was started with
`--auto-launch RANGE`, by a ROAREE track coming within RANGE meters of the drone.

The pilot stays in charge:
  * launch is refused unless the pilot's mode switch is already at autonomous and the FC
    is in GUIDED (the pilot put it there): setting the switch is the pre-authorization;
  * it needs a position fix, a disarmed aircraft on the ground, and an FC backend that
    can arm (ArduPilot over MAVLink);
  * flipping the switch out of GUIDED, or any stick breakout, during the climb aborts it
    and the pilot has the aircraft, exactly as in the chase.

Sequence: arm (retried for up to 10 s), take off to `launch_alt_m`, and once at 90 % of
that height hand over to pursuit (cue or camera). No pursuit setpoints are sent while it
climbs, so they cannot cancel the takeoff.
"""

from __future__ import annotations

import json
import socket
import time
from dataclasses import dataclass

IDLE, ARMING, CLIMBING = "idle", "arming", "climbing"
ABORT_REASONS = ("stick_breakout", "fc_not_guided", "switch_manual", "radio_lq_low", "fc_unhealthy",
                 "tango_link_lost", "breakout_latched", "assist_off")


@dataclass
class LaunchConfig:
    alt_m: float = 20.0
    arm_timeout_s: float = 20.0  # the FC may still be settling its position estimate after the GPS fix
    climb_timeout_s: float = 40.0
    auto_range_m: float | None = None  # auto-launch when a ROAREE track is this close (None: never)
    auto_cooldown_s: float = 30.0


class Launcher:
    def __init__(self, cfg: LaunchConfig | None = None, log=print) -> None:
        self.cfg = cfg or LaunchConfig()
        self.log = log
        self.state = IDLE
        self.why: str | None = None
        self.t0 = 0.0
        self._last_arm = 0.0
        self.last_auto = -1e9
        self.launches = 0
        self.refused = False  # the last request was refused (auto-launch retries sooner)

    @property
    def active(self) -> bool:
        return self.state != IDLE

    def request(self, why: str) -> None:
        if self.state == IDLE:
            self.why = why
            self.state = "requested"

    def _end(self, msg: str, refused: bool = False) -> None:
        self.refused = refused
        self.log(msg)
        self.state, self.why = IDLE, None

    def tick(self, fc, pose, inputs, reason: str, now: float) -> str | None:
        """Advance the launch. Returns the status to show ("arming", "launching"), or None when idle."""
        if self.state == IDLE:
            return None
        if self.state == "requested":
            problem = self._refusal(fc, pose, inputs)
            if problem:
                self._end(f"launch refused ({self.why}): {problem}", refused=True)
                return None
            self.log(f"launch: {self.why}; arming, then take off to {self.cfg.alt_m:.0f} m")
            self.state, self.t0, self._last_arm = ARMING, now, -1e9
        if reason in ABORT_REASONS:
            self._end(f"launch aborted: {reason.replace('_', ' ')}; the pilot has the aircraft")
            if reason in ("stick_breakout", "breakout_latched") and fc.hand_back():
                self.log("launch: handed the aircraft to the pilot")
            return None
        if self.state == ARMING:
            if fc.armed():
                fc.takeoff(self.cfg.alt_m)
                self.state, self.t0 = CLIMBING, now
                self.log(f"launch: armed, climbing to {self.cfg.alt_m:.0f} m")
                return "launching"
            if now - self.t0 > self.cfg.arm_timeout_s:
                self._end("launch failed: the FC would not arm")
                return None
            if now - self._last_arm >= 1.0:
                fc.arm()
                self._last_arm = now
            return "arming"
        if self.state == CLIMBING:
            if not fc.armed():
                self._end("launch failed: disarmed during takeoff")
                return None
            if pose is not None and pose.alt_m >= 0.9 * self.cfg.alt_m:
                self.launches += 1
                self._end(f"launch: at {pose.alt_m:.0f} m, handing over to the chase")
                return None
            if now - self.t0 > self.cfg.climb_timeout_s:
                self._end("launch: climb timed out, handing over to the chase")
                return None
            return "launching"
        return None

    def _refusal(self, fc, pose, inputs) -> str | None:
        if not getattr(fc, "can_launch", False):
            return f"the {fc.name} backend cannot arm (use --backend mavlink)"
        if not inputs.switch_autonomous or inputs.fc_guided is not True:
            return "put the mode switch at GUIDED first (the pilot authorizes the launch)"
        if fc.armed():
            return "already armed"
        if pose is None:
            return "no position fix yet"
        ready = getattr(fc, "launch_ready", None)
        if ready is not None and not ready():
            return "the FC's position estimate is not ready yet (try again in a few seconds)"
        if pose.alt_m > 2.0:
            return "already airborne"
        return None


def launch_msg(src: str = "operator") -> bytes:
    return json.dumps({"v": 1, "type": "launch", "src": src, "t": time.time()}, separators=(",", ":")).encode()


def main(argv=None) -> None:
    import argparse
    ap = argparse.ArgumentParser(description="Ask the chaser to launch (it still needs the pilot's switch at GUIDED).")
    ap.add_argument("--to", default="127.0.0.1:47014", help="chaser host[:port] (its tango link, default 47014)")
    a = ap.parse_args(argv)
    host, _, port = a.to.rpartition(":") if ":" in a.to else (a.to, "", "")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.sendto(launch_msg("cli"), (host or "127.0.0.1", int(port) if port else 47014))
    print(f"launch requested from the chaser at {host or '127.0.0.1'}:{port or 47014}; watch its log for the result")


if __name__ == "__main__":
    main()
