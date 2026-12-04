"""Receives `tango fly`'s stick/override reports (UDP 47014) and turns them
into ModeManager inputs. See tango/README.md "Protocol" (`sticks` message)
and docs/on-drone.md ("Stick / override link").

tango does not report Crossfire radio link quality -- that number would come
from the flight controller's own telemetry, not from this link, so this
module never fabricates one. What it does provide is `switch_autonomous` and
`stick_deflection`, straight from the pilot's hands.

A missing or stale report is treated the same as the pilot asking for
manual: no report heard recently, or `connected: false`, forces
switch_autonomous=False and stick_deflection=1.0 (full deflection) so
ModeManager fails to MANUAL rather than defaulting open.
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
    t: float
    connected: bool
    switch_autonomous: bool
    stick_deflection: float


_FAILSAFE = TangoSticks(t=0.0, connected=False, switch_autonomous=False, stick_deflection=1.0)


class TangoLink:
    """Non-blocking UDP receiver for tango fly's `sticks` messages."""

    def __init__(self, port: int = STICKS_PORT, stale_s: float = STALE_S):
        self.stale_s = stale_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.setblocking(False)
        self._last: TangoSticks | None = None

    def poll(self) -> None:
        """Drain any pending datagrams, keeping only the newest valid one."""
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                return
            except OSError:
                return
            self._handle(data)

    def _handle(self, data: bytes) -> None:
        try:
            m = json.loads(data)
            if not isinstance(m, dict) or m.get("type") != "sticks":
                return
            self._last = TangoSticks(
                t=float(m.get("t", time.time())),
                connected=bool(m.get("connected", False)),
                switch_autonomous=bool(m.get("autonomous", False)),
                stick_deflection=float(m.get("deflection", 1.0)),
            )
        except (ValueError, TypeError, KeyError):
            return  # malformed datagram: keep the last good reading (or the failsafe)

    def reading(self, now: float | None = None) -> TangoSticks:
        """The latest reading, or a fail-to-manual reading if none has ever
        arrived, the pilot's controller is unplugged, or the last report is
        older than `stale_s`."""
        now = time.time() if now is None else now
        if self._last is None or not self._last.connected or now - self._last.t > self.stale_s:
            return TangoSticks(t=now, connected=False, switch_autonomous=False, stick_deflection=1.0)
        return self._last

    def close(self) -> None:
        self.sock.close()
