from on_drone.cues import CueBook
from on_drone.flight_loop import FlightLoop
from on_drone.geo import DroneState, move
from on_drone.launch import LaunchConfig, Launcher, launch_msg
from on_drone.modes.manager import ModeInputs
from on_drone.telemetry.tango_link import TangoLink, TangoSticks

O = (40.8075, -73.9626)


class FakeFC:
    name, can_launch = "fake", True

    def __init__(self, guided=True):
        self._armed, self.alt, self.guided = False, 0.0, guided
        self.arms = self.takeoffs = 0
        self.handed_back = False

    def armed(self):
        return self._armed

    def arm(self):
        self.arms += 1
        self._armed = True
        return True

    def takeoff(self, alt):
        self.takeoffs += 1
        return True

    def hand_back(self):
        self.handed_back = True
        return True


def pose(alt=0.0):
    return DroneState(*O, alt_m=alt, heading_deg=0.0)


ON = ModeInputs(switch_autonomous=True, fc_guided=True)


def test_press_launch_arms_climbs_then_hands_over():
    fc, logs = FakeFC(), []
    ln = Launcher(LaunchConfig(alt_m=20), log=logs.append)
    ln.request("operator pressed launch")
    assert ln.tick(fc, pose(), ON, "tracking", 0.0) == "arming" and fc.arms == 1
    assert ln.tick(fc, pose(), ON, "tracking", 0.1) == "launching" and fc.takeoffs == 1
    assert ln.tick(fc, pose(10), ON, "tracking", 3.0) == "launching"
    assert ln.tick(fc, pose(18.5), ON, "tracking", 6.0) is None and not ln.active and ln.launches == 1
    assert any("handing over" in x for x in logs)


def test_refused_without_the_pilots_switch_or_a_position():
    for inputs, p, why in ((ModeInputs(switch_autonomous=False, fc_guided=False), pose(), "mode switch"),
                           (ModeInputs(switch_autonomous=True, fc_guided=False), pose(), "mode switch"),
                           (ON, None, "position")):
        fc, logs = FakeFC(), []
        ln = Launcher(log=logs.append)
        ln.request("operator pressed launch")
        assert ln.tick(fc, p, inputs, "x", 0.0) is None and fc.arms == 0
        assert why in logs[-1]


def test_refused_on_a_backend_that_cannot_arm():
    class Bench(FakeFC):
        name, can_launch = "null", False
    logs = []
    ln = Launcher(log=logs.append)
    ln.request("cli")
    assert ln.tick(Bench(), pose(), ON, "x", 0.0) is None and "cannot arm" in logs[-1]


def test_pilot_takes_over_during_the_climb():
    fc, logs = FakeFC(), []
    ln = Launcher(log=logs.append)
    ln.request("cli")
    ln.tick(fc, pose(), ON, "tracking", 0.0)
    ln.tick(fc, pose(), ON, "tracking", 0.1)
    assert ln.tick(fc, pose(8), ON, "stick_breakout", 2.0) is None and fc.handed_back
    assert "aborted" in " ".join(logs)


def test_launch_request_arrives_over_the_tango_link():
    import json, socket, time
    link = TangoLink(port=0)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(launch_msg("cli"), ("127.0.0.1", link.sock.getsockname()[1]))
    time.sleep(0.05)
    link.poll()
    assert link.take_launch() == "cli pressed launch" and link.take_launch() is None
    assert json.loads(launch_msg())["type"] == "launch"
    link.close()


def test_auto_launch_on_a_close_roaree_track_only_when_enabled():
    clock = [100.0]

    class Tango:
        sticks = TangoSticks(t=0.0, connected=True, switch_autonomous=True, stick_deflection=0.0, throttle=0.0)
        def poll(self): pass
        def reading(self, now=None): return self.sticks
        def send_status(self, s): pass
        def take_launch(self): return None

    class FC(FakeFC):
        def pose(self): return pose()
        def in_guided(self): return True
        def read_rc(self):
            from on_drone.modes.rc import RcChannels
            return RcChannels(mode_switch=2000, throttle=1000)  # pilot's switch at GUIDED, throttle idle
        def healthy(self): return True
        def send_sticks(self, c): pass
        def stop(self): pass

    for rng, expect in ((None, 0), (300.0, 1)):
        fc, logs = FC(), []
        loop = FlightLoop(fc, tango=Tango(), log=logs.append, clock=lambda: clock[0],
                          cues=CueBook(clock=lambda: clock[0]),
                          launcher=Launcher(LaunchConfig(auto_range_m=rng), log=logs.append))
        lat, lon = move(*O, 0.0, 250.0)
        loop.cues.add({"type": "cue", "track_id": 5, "lat": lat, "lon": lon, "alt_m": 30, "sigma_m": 5})
        loop.tick()
        assert fc.arms == expect, (rng, logs)


def test_refused_until_the_fc_position_estimate_is_ready():
    class NotReady(FakeFC):
        def launch_ready(self):
            return False
    logs = []
    ln = Launcher(log=logs.append)
    ln.request("cli")
    assert ln.tick(NotReady(), pose(), ON, "x", 0.0) is None and "not ready" in logs[-1] and ln.refused
