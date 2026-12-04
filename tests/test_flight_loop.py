import math

from on_drone.control.pursuit import CameraModel, PursuitConfig, PursuitController, TrackObservation
from on_drone.fc_interface.base import NullFlightController
from on_drone.flight_loop import FlightLoop
from on_drone.modes.manager import FlightMode
from on_drone.telemetry.tango_link import TangoSticks

W, H = 1280.0, 720.0


class Tango:
    """tango fly stand-in: switch position and sticks set by the test."""

    def __init__(self, autonomous=True, assist=False, yaw=0.0, deflection=0.0):
        self.sticks = TangoSticks(t=0.0, connected=True, switch_autonomous=autonomous, stick_deflection=deflection,
                                  throttle=0.5, assist=assist, yaw=yaw)
        self.status = []

    def poll(self):
        pass

    def reading(self, now=None):
        return self.sticks

    def send_status(self, s):
        self.status.append(s)


def box(bearing_deg, range_m=25.0, tid=1):
    c = PursuitConfig(camera=CameraModel(hfov_deg=78.0))
    f = c.camera.focal_px(W)
    span = c.target_span_m * f / range_m
    cx = W / 2 + f * math.tan(math.radians(bearing_deg))
    return TrackObservation(cx - span / 2, H / 2 - span / 2, cx + span / 2, H / 2 + span / 2, W, H, 0.9, tid)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make(tango, clock):
    fc = NullFlightController()
    return FlightLoop(fc, PursuitController(), tango=tango, log=lambda *_: None, clock=clock), fc


def run(loop, clock, frames, seconds, rate=30.0, fps=15.0):
    """Tick the loop at `rate`, offering a frame from `frames(t)` at `fps`."""
    next_frame = clock.t
    for _ in range(int(seconds * rate)):
        if frames is not None and clock.t >= next_frame:
            obs = frames(clock.t)
            loop.offer(obs, None if obs is None else {"id": obs.track_id, "conf": 0.9})
            next_frame += 1.0 / fps
        loop.tick()
        clock.t += 1.0 / rate


def test_flies_on_offered_detections_between_frames():
    clock = Clock()
    loop, fc = make(Tango(), clock)
    run(loop, clock, lambda t: box(15), 2.0)
    assert loop.mode is FlightMode.AUTONOMOUS and loop.reason == "tracking"
    assert fc.last.yaw > 0.2 and fc.last.pitch > 0.1  # turning right toward it and closing from 25 m
    assert loop.sent == 60  # a setpoint every control tick, though frames came at 15 Hz


def test_no_detections_means_no_autonomy():
    clock = Clock()
    loop, fc = make(Tango(), clock)
    run(loop, clock, lambda t: None, 3.0)
    assert loop.mode is FlightMode.MANUAL and fc.last is None


def test_vision_stopping_coasts_then_hands_back():
    clock = Clock()
    loop, fc = make(Tango(), clock)
    run(loop, clock, lambda t: box(10), 1.0)
    run(loop, clock, None, 1.0)  # camera / YOLO stalled: no frames at all
    assert loop.reason == "lost_track_hold" and loop.pursuit.estimate()["coasting"]
    run(loop, clock, None, 2.0)
    assert loop.mode is FlightMode.MANUAL and loop.reason == "lost_track"


def test_switch_low_sends_nothing_but_keeps_estimates_for_the_pilot():
    clock = Clock()
    tango = Tango(autonomous=False)
    loop, fc = make(tango, clock)
    run(loop, clock, lambda t: box(5), 1.0)
    assert fc.last is None and loop.sent == 0
    assert tango.status[-1]["range_m"] is not None and tango.status[-1]["mode"] == "manual"


def test_assist_turns_onto_detections_while_the_pilot_flies():
    clock = Clock()
    tango = Tango(autonomous=False, assist=True)
    tango.sticks.pitch = 0.5
    loop, fc = make(tango, clock)
    run(loop, clock, lambda t: box(-20), 1.0)
    assert loop.mode is FlightMode.ASSIST
    assert fc.last.pitch > 0.4 and fc.last.yaw < -0.2  # pilot's forward speed, assist yaws left onto the target
