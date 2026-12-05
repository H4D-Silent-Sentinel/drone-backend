"""Receives `tango fly`'s stick/override reports (UDP 47014) and turns them
into ModeManager inputs. See tango/README.md "Protocol" (`sticks` message)
and docs/on-drone.md ("Stick / override link"). Sends `pursuer_status` back
to whoever sent the sticks, so the pilot sees mode, range and bearing.

tango does not report Crossfire radio link quality -- that number would come
from the flight controller's own telemetry, not from this link, so this
module never fabricates one. What it does provide is `switch_autonomous`,
`stick_deflection`, the throttle stick and the pilot's standoff distance,
straight from the pilot's hands.

A missing or stale report is treated the same as the pilot asking for
manual: no report heard recently, or `connected: false`, forces
switch_autonomous=False and stick_deflection=1.0 (full deflection) so
ModeManager fails to MANUAL rather than defaulting open.

Staleness is measured from when THIS machine received the report, never from
the sender's timestamp: the laptop's and the drone's clocks need not agree.
Reports carry `seq`; a late or duplicate datagram (seq not newer than the last
one) is dropped, unless the link has gone stale (tango fly restarted).
"""
from __future__ import annotations

import json
import socket
import time
from dataclasses import dataclass

STICKS_PORT = 47014
STALE_S = 0.5  # tango fly sends at 50 Hz; a few missed frames should not matter


@dataclass
class TangoSticks:
    t: float  # when this machine received it
    connected: bool
    switch_autonomous: bool
    stick_deflection: float
    throttle: float | None = None  # 0..1
    standoff_m: float | None = None
    seq: int | None = None
    assist: bool = False  # mode switch high and assist switch on
    roll: float = 0.0  # pilot's sticks, -1..1 (pitch > 0 = forward)
    pitch: float = 0.0
    yaw: float = 0.0


class TangoLink:
    """Non-blocking UDP receiver for tango fly's `sticks` messages."""

    def __init__(self, port: int = STICKS_PORT, stale_s: float = STALE_S, clock=time.time):
        self.stale_s = stale_s
        self.clock = clock
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.setblocking(False)
        self._last: TangoSticks | None = None
        self.sender: tuple[str, int] | None = None  # where status replies go
        self.dropped = 0  # late or duplicate datagrams
        self.launch: str | None = None  # a launch request waiting to be taken (see on_drone/launch.py)

    def poll(self) -> None:
        """Drain any pending datagrams, keeping only the newest valid one."""
        while True:
            try:
                data, addr = self.sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                return
            self._handle(data, addr)

    def _handle(self, data: bytes, addr=None) -> None:
        now = self.clock()
        try:
            m = json.loads(data)
            if isinstance(m, dict) and m.get("type") == "launch":
                self.launch = f"{m.get('src', 'operator')} pressed launch"
                return
            if not isinstance(m, dict) or m.get("type") != "sticks":
                return
            seq = m.get("seq")
            seq = int(seq) if seq is not None else None
            last = self._last
            if (seq is not None and last is not None and last.seq is not None
                    and seq <= last.seq and now - last.t <= self.stale_s):
                self.dropped += 1
                return
            throttle = m.get("throttle")
            standoff = m.get("standoff_m")
            self._last = TangoSticks(
                t=now,
                connected=bool(m.get("connected", False)),
                switch_autonomous=bool(m.get("autonomous", False)),
                stick_deflection=float(m.get("deflection", 1.0)),
                throttle=None if throttle is None else max(0.0, min(1.0, float(throttle))),
                standoff_m=None if standoff is None else float(standoff),
                seq=seq,
                assist=bool(m.get("assist", False)),
                roll=max(-1.0, min(1.0, float(m.get("roll", 0.0)))),
                pitch=max(-1.0, min(1.0, float(m.get("pitch", 0.0)))),
                yaw=max(-1.0, min(1.0, float(m.get("yaw", 0.0)))),
            )
            if addr is not None:
                self.sender = addr
        except (ValueError, TypeError, KeyError):
            return  # malformed datagram: keep the last good reading (or the failsafe)

    def reading(self, now: float | None = None) -> TangoSticks:
        """The latest reading, or a fail-to-manual reading if none has ever
        arrived, the pilot's controller is unplugged, or the last report is
        older than `stale_s`."""
        now = self.clock() if now is None else now
        if self._last is None or not self._last.connected or now - self._last.t > self.stale_s:
            return TangoSticks(t=now, connected=False, switch_autonomous=False, stick_deflection=1.0)
        return self._last

    def take_launch(self) -> str | None:
        """A pending launch request (once), or None."""
        req, self.launch = self.launch, None
        return req

    def send_status(self, status: dict) -> None:
        """Reply to tango fly with `pursuer_status` (mode, reason, range, bearing)."""
        if self.sender is None:
            return
        msg = {"v": 1, "type": "pursuer_status", "t": self.clock(), **status}
        try:
            self.sock.sendto(json.dumps(msg, separators=(",", ":")).encode(), self.sender)
        except OSError:
            pass

    def close(self) -> None:
        self.sock.close()
