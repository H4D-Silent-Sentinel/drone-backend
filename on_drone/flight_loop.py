"""The pursuer's control loop: mode arbitration, pursuit / yaw assist, FC setpoints.

Runs on its own clock (default 30 Hz), independent of how fast the camera and
YOLO deliver frames, so takeover checks and setpoints never wait on vision.
The vision side hands in each frame's locked target with `offer()`:

  new frame with the target   pursuit / assist update from that observation
  new frame without it        pursuit coasts (keeps turning where it went), then hovers
  no new frame yet            last command repeated (the FC needs a steady stream)
  frames stopped (> stale_s)  treated as no target: coast, then the mode arbiter hands back
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass

from on_drone.control.assist import PilotSticks, assist_command
from on_drone.control.pursuit import PursuitController, TrackObservation, estimate_range
from on_drone.fc_interface.base import StickCommand
from on_drone.modes.manager import FlightMode, ModeInputs, ModeManager
from on_drone.modes.rc import pilot_sticks, standoff_from_rc, to_mode_inputs
from on_drone.telemetry.roaree_link import sticks_payload

STATUS_HZ = 5.0  # pursuer_status replies to tango fly
FRAME_STALE_S = 0.5  # no frame for this long: vision has stopped


def mode_inputs(fc, tango=None, *, has_track: bool, bench_autonomous: bool, now=None) -> ModeInputs:
    """What the ModeManager decides on, each tick. First source that applies wins:

    1. Real FC (mavlink) with radio: the Tango's channels as the drone's own Crossfire
       receiver hears them, plus the FC's flight mode. This is the path that flies.
    2. Real FC without radio data: lost radio, so no autonomy. A laptop link never
       stands in for the drone's own receiver.
    3. No FC radio (null backend, bench): tango fly's override link (TangoLink, UDP 47014).
    4. Bench with --no-tango-link: the --autonomous flag as a fixed switch.
    """
    guided = fc.in_guided()
    rc = fc.read_rc()
    if rc is not None:
        return to_mode_inputs(rc, has_track=has_track, fc_healthy=fc.healthy(), fc_guided=guided)
    if guided is not None:
        return ModeInputs(switch_autonomous=False, radio_lq=0.0, has_track=has_track,
                          fc_healthy=fc.healthy(), fc_guided=guided)
    if tango is not None:
        sticks = tango.reading(time.time() if now is None else now)
        return ModeInputs(switch_autonomous=sticks.switch_autonomous or sticks.assist, assist=sticks.assist,
                          radio_lq=100.0,  # not reported by tango fly; see on_drone/telemetry/tango_link.py
                          stick_deflection=sticks.stick_deflection, throttle=sticks.throttle,
                          has_track=has_track, fc_healthy=fc.healthy(), link_lost=not sticks.connected)
    return ModeInputs(switch_autonomous=bench_autonomous, radio_lq=100.0, stick_deflection=0.0,
                      has_track=has_track, fc_healthy=fc.healthy())


def pilot_input(fc, tango=None, now=None) -> PilotSticks | None:
    """The pilot's sticks for yaw assist: the drone's own radio first, then tango fly on the bench."""
    rc = fc.read_rc()
    if rc is not None:
        return pilot_sticks(rc, getattr(getattr(fc, "cfg", None), "pitch_forward_low", True))
    if tango is not None:
        r = tango.reading(time.time() if now is None else now)
        if r.connected:
            return PilotSticks(roll=r.roll, pitch=r.pitch, yaw=r.yaw,
                               throttle=0.5 if r.throttle is None else r.throttle)
    return None


def pilot_standoff(fc, tango, standoff_min: float, standoff_max: float, now=None) -> float | None:
    """The pilot's standoff setting: the drone's own radio first, then tango fly."""
    rc = fc.read_rc()
    if rc is not None:
        return standoff_from_rc(rc, standoff_min, standoff_max)
    if tango is not None:
        return tango.reading(time.time() if now is None else now).standoff_m
    return None


def fc_mode(fc) -> str:
    mode = getattr(fc, "flight_mode", lambda: None)()
    return mode or "n/a"


@dataclass
class _Frame:
    obs: TrackObservation | None
    target: dict | None  # the locked detection (for telemetry)
    t: float
    seq: int


class FlightLoop:
    def __init__(self, fc, pursuit: PursuitController | None = None, modes: ModeManager | None = None,
                 tango=None, link=None, *, bench_autonomous: bool = False, standoff_min: float = 8.0,
                 standoff_max: float = 40.0, frame_stale_s: float = FRAME_STALE_S, log=print,
                 clock=time.monotonic) -> None:
        self.fc, self.tango, self.link = fc, tango, link
        self.pursuit = pursuit or PursuitController()
        self.modes = modes or ModeManager(clock=clock)
        self.bench_autonomous = bench_autonomous
        self.standoff_min, self.standoff_max = standoff_min, standoff_max
        self.frame_stale_s = frame_stale_s
        self.log, self.clock = log, clock
        self._lock = threading.Lock()
        self._frame: _Frame | None = None
        self._seq = 0
        self._used_seq = 0
        self._last_step: float | None = None
        self.cmd = StickCommand()
        self.mode, self.reason = FlightMode.MANUAL, "boot_manual"
        self._last_logged = None
        self._was_commanding = False
        self._next_status = 0.0
        self.sent = 0  # setpoints handed to the FC backend
        self.locked_id: int | None = None

    # -- vision side ------------------------------------------------------------------------
    def offer(self, obs: TrackObservation | None, target: dict | None = None, t: float | None = None) -> None:
        """A processed frame: the locked target's box, or None if this frame has none."""
        with self._lock:
            self._seq += 1
            self._frame = _Frame(obs, target, self.clock() if t is None else t, self._seq)

    # -- control side -----------------------------------------------------------------------
    def _step_dt(self, now: float) -> float:
        dt = 0.033 if self._last_step is None else now - self._last_step
        self._last_step = now
        return min(0.5, max(1e-3, dt))

    def tick(self, now: float | None = None) -> StickCommand:
        now = self.clock() if now is None else now
        with self._lock:
            frame = self._frame
        fresh = frame is not None and now - frame.t <= self.frame_stale_s
        obs = frame.obs if fresh else None
        new = fresh and frame.seq != self._used_seq
        if new:
            self._used_seq = frame.seq
        update = new or not fresh  # a new frame, or vision has stopped: move the estimates on

        if self.tango is not None:
            self.tango.poll()
        self.pursuit.set_standoff(pilot_standoff(self.fc, self.tango, self.standoff_min, self.standoff_max))
        mode = self.modes.update(mode_inputs(self.fc, self.tango, has_track=obs is not None,
                                             bench_autonomous=self.bench_autonomous))
        self.mode, self.reason = mode, self.modes.reason
        if (mode, self.reason) != self._last_logged:
            self.log(f"mode {mode.value} ({self.reason}); FC {fc_mode(self.fc)}")
            self._last_logged = (mode, self.reason)

        if mode is FlightMode.ASSIST:
            pilot = pilot_input(self.fc, self.tango) or PilotSticks()
            if update:
                cmd = assist_command(pilot, self.pursuit, obs, self._step_dt(now))
            else:  # pilot's translation is live every tick; yaw holds until the next frame
                cmd = self._assist_hold(pilot)
            self._send(cmd)
        elif mode is FlightMode.AUTONOMOUS:
            self.pursuit.yaw_by = None
            cmd = self.pursuit.step(obs, self._step_dt(now)) if update else self.cmd
            self._send(cmd)
        else:
            if self._was_commanding:  # we just lost authority: stop pushing, then hand over if the pilot asked
                self.fc.stop()
                if self.reason in ("stick_breakout", "assist_off") and self.fc.hand_back():
                    self.log(f"{self.reason.replace('_', ' ')}: handed the aircraft to the pilot")
            self.pursuit.yaw_by = None
            if update:
                self.pursuit.observe(obs, self._step_dt(now))  # estimates stay current; nothing is sent
            cmd = StickCommand()
        self._was_commanding = self.modes.companion_may_command()
        self.cmd = cmd

        if self.tango is not None and now >= self._next_status:
            self.tango.send_status(self.status())
            self._next_status = now + 1.0 / STATUS_HZ
        if self.link is not None and update:
            self._send_visual(frame.target if fresh else None, obs)
        return cmd

    def _assist_hold(self, pilot: PilotSticks) -> StickCommand:
        from on_drone.control.assist import AssistConfig, deadzone
        a = AssistConfig()
        yaw = self.cmd.yaw if self.pursuit.yaw_by == "assist" else deadzone(pilot.yaw, a.deadzone)
        if abs(pilot.yaw) >= a.yaw_override:
            yaw = deadzone(pilot.yaw, a.deadzone)
        return StickCommand(roll=deadzone(pilot.roll, a.deadzone), pitch=deadzone(pilot.pitch, a.deadzone),
                            yaw=yaw, throttle=deadzone((pilot.throttle - 0.5) * 2.0, a.throttle_deadzone))

    def _send(self, cmd: StickCommand) -> None:
        self.fc.send_sticks(cmd)
        self.sent += 1

    def _send_visual(self, target: dict | None, obs: TrackObservation | None) -> None:
        tracks = []
        if target is not None and obs is not None:
            w, h = max(obs.frame_w, 1.0), max(obs.frame_h, 1.0)
            rng = estimate_range(obs, self.pursuit.cfg)
            tracks.append({"id": target.get("id"),
                           "bbox": [round(obs.x1 / w, 4), round(obs.y1 / h, 4),
                                    round((obs.x2 - obs.x1) / w, 4), round((obs.y2 - obs.y1) / h, 4)],
                           "conf": round(float(target.get("conf") or 0), 3), "class": target.get("label", "drone"),
                           **({"range_m": round(rng, 1)} if rng is not None else {})})
        self.link.send_visual(tracks=tracks, mode=self.mode.value, mode_reason=self.reason,
                              sticks=sticks_payload(self.cmd))

    def status(self) -> dict:
        return {"mode": self.mode.value, "reason": self.reason, **self.pursuit.estimate()}

    def state(self) -> dict:
        """For the operator feed: what the loop is doing right now."""
        c = self.cmd
        return {"mode": self.mode.value, "reason": self.reason,
                "sticks": {"roll": round(c.roll, 4), "pitch": round(c.pitch, 4), "yaw": round(c.yaw, 4),
                           "throttle": round(c.throttle, 4)},
                "estimate": self.pursuit.estimate(), "fc": fc_mode(self.fc), "setpoints": self.sent}

    def run(self, rate_hz: float = 30.0, stop: threading.Event | None = None) -> None:
        stop = stop or threading.Event()
        period = 1.0 / max(rate_hz, 1.0)
        while not stop.is_set():
            t0 = self.clock()
            self.tick(t0)
            stop.wait(max(0.0, period - (self.clock() - t0)))

    def start(self, rate_hz: float = 30.0) -> threading.Event:
        stop = threading.Event()
        threading.Thread(target=self.run, args=(rate_hz, stop), daemon=True, name="flight-loop").start()
        return stop
