"""The pursuer's control loop: mode arbitration, pursuit / yaw assist, FC setpoints.

Runs on its own clock (default 30 Hz), independent of how fast the camera and
YOLO deliver frames, so takeover checks and setpoints never wait on vision.
The vision side hands in each frame's locked target with `offer()`; ROAREE's
cues arrive on the telemetry link. Each tick it flies on, in order:

  1. the camera lock, on each new frame (between frames the last setpoint repeats);
  2. otherwise a fresh ROAREE cue, from the drone's own GPS and heading: this is the
     hand-off (fly to where the base sensors say the drone is, until the camera
     locks) and the fallback (keep after the target while it hides behind a
     building, and look where the camera should pick it back up). The cue followed
     is the one matched to the camera lock, else the one the operator selected in
     ROAREE, else the nearest;
  3. otherwise nothing: coast toward where the target went, then the mode arbiter
     hands back.

Camera locks that sit on a cue also teach the pursuit the target's real size, and
count as confirmation for the lock (see on_drone/target_lock.py). Safety limits
(fence radius, altitude floor/ceiling) are applied to every command the companion
sends, on top of the FC's own fence.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field

import collections
import dataclasses
import math

from on_drone.control.assist import PilotSticks, assist_command
from on_drone.control.pursuit import PursuitController, TrackObservation, estimate_range, from_cue, measure, project
from on_drone.cues import Cue, CueBook
from on_drone.fc_interface.base import StickCommand
from on_drone.geo import DroneState, move, offset_m, relative, wrap180
from on_drone.launch import Launcher
from on_drone.modes.manager import FlightMode, ModeInputs, ModeManager
from on_drone.modes.rc import pilot_sticks, standoff_from_rc, to_mode_inputs
from on_drone.telemetry.roaree_link import sticks_payload

STATUS_HZ = 5.0  # pursuer_status replies to tango fly
FRAME_STALE_S = 0.5  # no frame for this long: vision has stopped


def mode_inputs(fc, tango=None, *, has_track: bool, bench_autonomous: bool, now=None,
                has_cue: bool = False) -> ModeInputs:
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
        inputs = to_mode_inputs(rc, has_track=has_track, fc_healthy=fc.healthy(), fc_guided=guided)
    elif guided is not None:
        inputs = ModeInputs(switch_autonomous=False, radio_lq=0.0, has_track=has_track,
                            fc_healthy=fc.healthy(), fc_guided=guided)
    elif tango is not None:
        sticks = tango.reading(time.time() if now is None else now)
        inputs = ModeInputs(switch_autonomous=sticks.switch_autonomous or sticks.assist, assist=sticks.assist,
                            radio_lq=100.0,  # not reported by tango fly; see on_drone/telemetry/tango_link.py
                            stick_deflection=sticks.stick_deflection, throttle=sticks.throttle,
                            has_track=has_track, fc_healthy=fc.healthy(), link_lost=not sticks.connected)
    else:
        inputs = ModeInputs(switch_autonomous=bench_autonomous, radio_lq=100.0, stick_deflection=0.0,
                            has_track=has_track, fc_healthy=fc.healthy())
    inputs.has_cue = has_cue
    return inputs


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
class SafetyLimits:
    """Companion-side limits on every command it sends (the FC's own fence still applies).

    fence_radius_m: horizontal distance from home it will not fly beyond (velocity
    outward is removed near the edge; past it, it is pushed back in).
    alt_min_m / alt_max_m: height above home it will not sink below / climb above.
    search_alt_m: while flying on a cue (target not in view), climb to at least this
    height, e.g. above the rooftops, so it can look down into street canyons instead
    of flying through them blind."""

    fence_radius_m: float | None = None
    alt_min_m: float | None = None
    alt_max_m: float | None = None
    search_alt_m: float | None = None
    margin_m: float = 10.0
    # known buildings as boxes (x0, y0, x1, y1, height) in meters east/north of `obstacle_origin`
    # (lat, lon); heights above the same ground as the drone's home. See load_obstacles().
    obstacles: list = field(default_factory=list)
    obstacle_origin: tuple[float, float] | None = None
    wall_margin_m: float = 4.0  # never closer to a wall than this
    wall_lookahead_s: float = 2.0  # start sliding along a wall this far ahead at the current speed

    @property
    def active(self) -> bool:
        return bool(self.obstacles) or any(
            v is not None for v in (self.fence_radius_m, self.alt_min_m, self.alt_max_m, self.search_alt_m))


def load_obstacles(path: str) -> tuple[tuple[float, float], list]:
    """Building boxes for the virtual walls, from JSON:
    {"origin": [lat, lon], "boxes": [[x0, y0, x1, y1, height_m], ...]} (meters east/north of origin)."""
    import json
    raw = json.loads(open(path).read())
    boxes = [tuple(float(v) for v in b) for b in raw["boxes"]]
    if any(len(b) != 5 or b[0] >= b[2] or b[1] >= b[3] for b in boxes):
        raise ValueError("each box is [x0, y0, x1, y1, height] with x0 < x1 and y0 < y1")
    return (float(raw["origin"][0]), float(raw["origin"][1])), boxes


def avoid_walls(pos, vel, boxes, margin: float, lookahead_s: float):
    """Velocity (e, n) adjusted so it never closes on a known building: the part heading into
    a nearby wall is removed, more the closer it is, so the drone slides along walls instead
    of hitting them; inside the margin it is pushed back out. pos = (e, n, up)."""
    ve, vn = vel
    speed = math.hypot(ve, vn)
    reach = margin + max(3.0, speed * lookahead_s)
    hit = False
    for x0, y0, x1, y1, h in boxes:
        if pos[2] > h + margin:
            continue  # above it
        cx, cy = min(max(pos[0], x0), x1), min(max(pos[1], y0), y1)
        dx, dy = pos[0] - cx, pos[1] - cy
        d = math.hypot(dx, dy)
        if d >= reach:
            continue
        if d < 1e-6:  # inside the footprint: leave by the nearest side
            exits = [(pos[0] - x0, -1, 0), (x1 - pos[0], 1, 0), (pos[1] - y0, 0, -1), (y1 - pos[1], 0, 1)]
            _, nx, ny = min(exits)
        else:
            nx, ny = dx / d, dy / d  # away from the wall
        toward = -(ve * nx + vn * ny)
        k = 1.0 if d <= margin else max(0.0, 1.0 - (d - margin) / (reach - margin))
        if toward > 0:
            ve, vn = ve + k * toward * nx, vn + k * toward * ny
            hit = True
        if d < margin:
            push = 1.5 * (margin - d) / margin
            ve, vn = ve + push * nx, vn + push * ny
            hit = True
    return (ve, vn), hit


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
                 clock=time.monotonic, cues: CueBook | None = None, limits: SafetyLimits | None = None,
                 alt_offset_m: float = 0.0, max_speed_mps: float = 5.0, max_climb_mps: float = 2.0,
                 launcher: Launcher | None = None) -> None:
        self.fc, self.tango, self.link = fc, tango, link
        self.pursuit = pursuit or PursuitController()
        self.modes = modes or ModeManager(clock=clock)
        self.bench_autonomous = bench_autonomous
        self.standoff_min, self.standoff_max = standoff_min, standoff_max
        self.frame_stale_s = frame_stale_s
        self.log, self.clock = log, clock
        self.cues = cues or CueBook(clock=clock)
        self.limits = limits or SafetyLimits()
        self.alt_offset_m = alt_offset_m
        self.max_speed_mps, self.max_climb_mps = max_speed_mps, max_climb_mps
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
        self.pose: DroneState | None = None
        self.home: tuple[float, float] | None = None
        self.cue_id: int | None = None  # the ROAREE track being followed
        self.limited: str | None = None  # which safety limit last changed a command
        self.launcher = launcher or Launcher(log=log)
        self.routing = False  # flying a street route to a hidden cue
        self.last_known_s = 15.0  # after the base's sensors lose the drone, fly to where they last had it this long
        self.last_known = False
        self._had_cue_or_lock = False
        self.cue_jump_mps = 30.0  # a cue moving faster than this between updates is bad data
        self.cue_settle_s = 5.0
        self._cue_seen: dict[int, tuple[float, float, float]] = {}
        self._last_good_cue: Cue | None = None
        self.vision_only = False  # after the first camera lock, fly on the camera alone (ROAREE cues only hand off)
        self.visual_last_known = True  # the camera's own fixes count as last known position when it loses sight
        self.handoff_span_px = 8.0  # vision-only: cues guide until the box is this big (0.35 m drone: ~35 m)
        self.handoff_s = 1.0  # ... for this long
        self._solid_since: float | None = None
        self._seen_visual = False
        self._poses: collections.deque = collections.deque(maxlen=60)  # (t, pose): the pose a frame was taken at
        self._vis = None  # last camera fix: t, az, el, range, span, and the target's world position/velocity
        self._fixes: collections.deque = collections.deque(maxlen=40)  # (t, e, n, up) world fixes from the camera
        self.corner_search = False  # when the base loses the drone, go to the corner it was heading into and look
        self.lost_grace_s = 2.0
        self._searching = False
        self.lost_alt_m: float | None = None  # and climb to this for a wider view (None: stay)
        self._corner = None
        self._lk_range: float | None = None
        self._router = None
        self._route: tuple[float, tuple, float] | None = None  # (when, aim point, length)

    # -- vision side ------------------------------------------------------------------------
    def offer(self, obs: TrackObservation | None, target: dict | None = None, t: float | None = None) -> None:
        """A processed frame: the locked target's box, or None if this frame has none."""
        with self._lock:
            self._seq += 1
            self._frame = _Frame(obs, target, self.clock() if t is None else t, self._seq)

    def cue_match(self, target: dict, frame_w: float, frame_h: float) -> bool:
        """Whether a fresh ROAREE cue puts a drone where this detection is (for TargetLock). Flying
        vision-only, the camera's own last fix plays the cue's part: a detection where the lost drone
        should be by now (its last position, moved on, with an uncertainty that grows with time)."""
        pose, now = self.pose, self.clock()
        if pose is None or now - pose.t > 1.0:
            return False
        x1, y1, x2, y2 = target["box"]
        m = measure(TrackObservation(x1, y1, x2, y2, frame_w, frame_h), self.pursuit.cfg, pose)
        if self.cues_on:
            return self._matching_cue(m, pose, now) is not None
        own = self._own_cue(now)
        return own is not None and self._matching_cue(m, pose, now, [own]) is not None

    def _own_cue(self, now: float) -> Cue | None:
        """The camera's last fix as a cue, its uncertainty grown by how far the drone may have flown."""
        good = self._last_good_cue
        if good is None or good.track_id != -1 or now - good.rx_t > self.last_known_s:
            return None
        return dataclasses.replace(good, sigma_m=good.sigma_m + 4.0 * (now - good.rx_t))

    # -- cues -------------------------------------------------------------------------------
    def _relative(self, cue: Cue, pose: DroneState, now: float):
        lat, lon, alt = cue.position(now)
        return relative(pose, lat, lon, alt, cue.sigma_m, self.alt_offset_m)

    def _cue_hidden(self, cue: Cue, pose: DroneState, now: float) -> bool:
        """Whether the building map puts a building between us and where the cue says the drone is:
        then whatever the camera sees on that bearing is not the cued drone (a bird in front of it)."""
        lim = self.limits
        if not lim.obstacles or lim.obstacle_origin is None:
            return False
        from on_drone.route import line_blocked
        o = lim.obstacle_origin
        lat, lon, alt = cue.position(now)
        here = (*offset_m(o[0], o[1], pose.lat, pose.lon), pose.alt_m + self.alt_offset_m)
        return line_blocked(here, (*offset_m(o[0], o[1], lat, lon), alt), lim.obstacles)

    def _matching_cue(self, m, pose: DroneState, now: float, cues=None) -> Cue | None:
        best, best_err = None, None
        for cue in (self.cues.fresh(now) if cues is None else cues):
            rel = self._relative(cue, pose, now)
            gate = min(max(3.0 * rel.sigma_deg, 4.0), 15.0)
            db, de = abs(wrap180(m.bearing_deg - rel.bearing_deg)), abs(m.elevation_deg - rel.elevation_deg)
            if m.range_m is not None and rel.range_m > 0 and not 0.65 <= m.range_m / rel.range_m <= 2.0:
                # its size puts it at a different distance. The gate is as wide as the target's size is
                # unknown: 0.25-0.7 m Group 1 drones against the 0.35 m assumed give 0.7-2x. A gull 30 m out
                # on the bearing of a drone 55 m out (0.58x) is refused.
                continue
            if db <= gate and de <= 1.5 * gate and not self._cue_hidden(cue, pose, now):
                err = db / gate + de / (1.5 * gate)
                if best_err is None or err < best_err:
                    best, best_err = cue, err
        return best

    @property
    def cues_on(self) -> bool:
        """ROAREE cues steer the chaser unless it flies vision-only and the camera has had the target."""
        return not (self.vision_only and self._seen_visual)

    def _pose_at(self, t: float) -> DroneState | None:
        """The pose closest in time to t (a frame's capture time), if within 0.3 s."""
        best = min(self._poses, key=lambda tp: abs(tp[0] - t), default=None)
        return best[1] if best is not None and abs(best[0] - t) <= 0.3 else None

    def _camera_fix(self, obs: TrackObservation, vm, pose: DroneState, t: float) -> None:
        """Remember where the camera saw the target: the direction (for predicting where it will be in
        the next frames as we turn and pitch) and, when its size gives a range, its position on the
        map and its velocity. That position becomes the last known one if it disappears."""
        az = (pose.heading_deg + vm.bearing_deg) % 360.0
        self._vis = {"t": t, "az": az, "el": vm.elevation_deg, "range": vm.range_m, "span": obs.span_px,
                     "w": obs.frame_w, "h": obs.frame_h}
        if vm.range_m is None or not self.limits.obstacle_origin and self.home is None:
            return
        o = self.limits.obstacle_origin or self.home
        here = offset_m(o[0], o[1], pose.lat, pose.lon)
        horiz = vm.range_m * math.cos(math.radians(vm.elevation_deg))
        e = here[0] + horiz * math.sin(math.radians(az))
        n = here[1] + horiz * math.cos(math.radians(az))
        up = pose.alt_m + vm.range_m * math.sin(math.radians(vm.elevation_deg))
        self._fixes.append((t, e, n, up))
        while self._fixes and t - self._fixes[0][0] > 2.0:
            self._fixes.popleft()
        ve = vn = 0.0
        if len(self._fixes) >= 4 and self._fixes[-1][0] - self._fixes[0][0] >= 0.5:
            t0, e0, n0, _ = self._fixes[0]
            dt = t - t0
            ve, vn = (e - e0) / dt, (n - n0) / dt
            if math.hypot(ve, vn) > 30.0:  # range noise, not motion
                ve = vn = 0.0
        lat, lon = move(o[0], o[1], e, n)
        self._vis.update(e=e, n=n, up=up, ve=ve, vn=vn, origin=o)
        if not self.visual_last_known:
            return
        self._last_good_cue = Cue(track_id=-1, lat=lat, lon=lon, alt_m=up, sigma_m=max(5.0, 0.2 * vm.range_m),
                                  vel_e=ve, vel_n=vn, selected=False, rx_t=t, data_age_s=0.0)
        self._had_cue_or_lock = True

    def predict_box(self, frame_w: float, frame_h: float, now: float | None = None):
        """Where the last camera fix should be in the current frame, given how we have turned and
        pitched since (and the target's own motion, if known): (cx, cy, gate radius px, span px),
        or None. For the full-resolution crop and for keeping the lock when YOLO renumbers the track."""
        v, pose = self._vis, self.pose
        now = self.clock() if now is None else now
        if v is None or pose is None or now - v["t"] > 3.0:
            return None
        age = now - v["t"]
        az, el, span = v["az"], v["el"], v["span"]
        if v.get("e") is not None:
            o = v["origin"]
            here = offset_m(o[0], o[1], pose.lat, pose.lon)
            de, dn = v["e"] + v["ve"] * age - here[0], v["n"] + v["vn"] * age - here[1]
            du = v["up"] - pose.alt_m
            horiz = math.hypot(de, dn)
            az, el = math.degrees(math.atan2(de, dn)) % 360.0, math.degrees(math.atan2(du, horiz))
            lim = self.limits
            if lim.obstacles and lim.obstacle_origin is not None:
                from on_drone.route import line_blocked
                oo = lim.obstacle_origin
                me = (*offset_m(oo[0], oo[1], pose.lat, pose.lon), pose.alt_m + self.alt_offset_m)
                it = (*offset_m(oo[0], oo[1], *move(o[0], o[1], v["e"] + v["ve"] * age, v["n"] + v["vn"] * age)),
                      v["up"])
                if line_blocked(me, it, lim.obstacles):
                    return None  # it should be behind a building: what shows there now is something else
            dist = math.hypot(horiz, du)
            if v["range"] and dist > 1.0:
                span = span * v["range"] / dist
        pt = project(wrap180(az - pose.heading_deg), el, self.pursuit.cfg, pose, frame_w, frame_h)
        if pt is None:
            return None
        gate = max(40.0, 3.0 * span) + 80.0 * age
        return pt[0], pt[1], gate, span

    def _cue_plausible(self, cue: Cue, now: float) -> bool:
        """A cue whose track jumped faster than any small drone flies is bad data (the base's
        tracker re-associated it to clutter); ignore it until it settles or `cue_settle_s` pass."""
        lat, lon, _ = cue.position(now)
        prev = self._cue_seen.get(cue.track_id)
        if prev is not None:
            t0, plat, plon = prev
            jump = math.hypot(*offset_m(plat, plon, lat, lon))
            if jump / max(0.5, now - t0) > self.cue_jump_mps and now - t0 < self.cue_settle_s:
                return False
        self._cue_seen[cue.track_id] = (now, lat, lon)
        return True

    def _corner_cue(self, cue: Cue) -> Cue:
        """Where to look for a drone the base just lost in a street canyon: not straight on through
        the buildings, but the next intersection along the street it was heading down (from the
        building map). Found by walking the street from its last position along its velocity until
        the cross street opens up on both sides, or the street ends."""
        lim = self.limits
        key = (cue.track_id, cue.rx_t)
        if self._corner is not None and self._corner[0] == key:
            return self._corner[1]
        out = dataclasses.replace(cue, vel_e=0.0, vel_n=0.0)  # the last position, not extrapolated
        speed = math.hypot(cue.vel_e, cue.vel_n)
        if lim.obstacles and lim.obstacle_origin is not None and speed >= 1.0:
            o = lim.obstacle_origin
            p = offset_m(o[0], o[1], cue.lat, cue.lon)
            u = (cue.vel_e / speed, cue.vel_n / speed)
            w = (-u[1], u[0])
            inside = lambda e, n: any(x0 <= e <= x1 and y0 <= n <= y1  # noqa: E731
                                      for x0, y0, x1, y1, h in lim.obstacles if h > cue.alt_m)
            best = p
            for k in range(1, 21):  # up to 80 m on
                c = (p[0] + u[0] * 4 * k, p[1] + u[1] * 4 * k)
                if inside(*c):
                    break  # the street ends here (a T): the corner is just before it
                best = c
                if not inside(c[0] + w[0] * 12, c[1] + w[1] * 12) and not inside(c[0] - w[0] * 12, c[1] - w[1] * 12):
                    break  # the cross street: an intersection
            lat, lon = move(o[0], o[1], *best)
            out = dataclasses.replace(out, lat=lat, lon=lon)
        self._corner = (key, out)
        return out

    def _cue_to_follow(self, pose: DroneState, now: float) -> Cue | None:
        cue = self.cues.get(self.cue_id, now)
        if cue is not None and self._cue_plausible(cue, now):
            self._last_good_cue = cue
            return cue
        fresh = [c for c in self.cues.fresh(now) if c.track_id != self.cue_id or cue is None]
        fresh = [c for c in fresh if self._cue_plausible(c, now)]
        if not fresh:
            return None
        selected = [c for c in fresh if c.selected]
        if selected:
            pick = selected[0]
        elif self._last_good_cue is not None and now - self._last_good_cue.rx_t < self.last_known_s:
            # another track near where the drone last believably was (the base split or renumbered it)
            glat, glon, _ = self._last_good_cue.position(now)
            pick = min(fresh, key=lambda c: math.hypot(*offset_m(glat, glon, *c.position(now)[:2])))
        else:
            pick = min(fresh, key=lambda c: self._relative(c, pose, now).range_m)
        self.cue_id = pick.track_id
        self._last_good_cue = pick
        return pick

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

        if self.tango is not None:
            self.tango.poll()
        if self.link is not None and hasattr(self.link, "poll_cue"):
            self.cues.poll(self.link)
        pose = self.fc.pose()
        if pose is not None:
            pose.t = now if not pose.t else pose.t
            self.pose = pose
            self._poses.append((now, pose))
            if self.home is None or (getattr(self.fc, "can_launch", False) and not self.fc.armed()):
                # home is where it stands until it arms (as ArduPilot sets its own home at arming), so an
                # early, still-settling fix can't become the fence's centre
                self.home = (pose.lat, pose.lon)

        # what to fly on: the camera lock, else a cue
        cue_meas = None
        if pose is not None:
            if obs is not None and new:
                at = self._pose_at(frame.t) or pose  # the attitude the frame was taken at, not the latest
                vm = measure(obs, self.pursuit.cfg, at, self.pursuit.span_m)
                self._camera_fix(obs, vm, at, frame.t)
                # hand off to the camera only once it has had a solid view (close enough to place and hold it)
                # for a while: one big frame among flickering small ones is not a hand-off
                solid = vm.range_m is not None and obs.span_px >= self.handoff_span_px
                self._solid_since = (self._solid_since or frame.t) if solid else None
                if self._solid_since is not None and frame.t - self._solid_since >= self.handoff_s:
                    self._seen_visual = True
                match = self._matching_cue(vm, pose, now) if self.cues_on else None
                if match is not None:
                    self.cue_id = match.track_id
                    rel = self._relative(match, pose, now)
                    self.pursuit.learn_size(obs, rel.range_m, match.sigma_m)
            if obs is None:
                cue = self._cue_to_follow(pose, now) if self.cues_on else None
                self.last_known = False
                if cue is None and self._had_cue_or_lock:
                    # the base's sensors lost it too: go to where they last had it (moved on along its
                    # velocity for up to 2 s) rather than stop and hover
                    good = self._last_good_cue
                    cue = good if good is not None and good.age(now) <= self.last_known_s else None
                    # a flicker (a frame or two without the box) is not "lost": search the corner and
                    # climb only once it has been gone lost_grace_s
                    self._searching = cue is not None and now - good.rx_t > self.lost_grace_s
                    if cue is not None and self.corner_search and self._searching:
                        cue = self._corner_cue(cue)
                    self.last_known = cue is not None
                if cue is not None:
                    cue_meas = from_cue(self._relative(cue, pose, now), cue.track_id)
                    self._lk_range = cue_meas.range_m if self.last_known else None
                    cue_meas = self._route_around(cue, cue_meas, pose, now)
        update = new or not fresh or cue_meas is not None

        self.pursuit.set_standoff(pilot_standoff(self.fc, self.tango, self.standoff_min, self.standoff_max))
        inputs = mode_inputs(self.fc, self.tango, has_track=obs is not None,
                             bench_autonomous=self.bench_autonomous, has_cue=cue_meas is not None)
        mode = self.modes.update(inputs)
        self.mode, self.reason = mode, self.modes.reason
        if obs is not None or (cue_meas is not None and not self.last_known):
            self._had_cue_or_lock = True
        if self.last_known and self.reason == "following_cue":
            self.reason = "last_known_position"

        # launch: asked for by the operator, or by a close ROAREE track if auto-launch is on
        if self.tango is not None and hasattr(self.tango, "take_launch"):
            req = self.tango.take_launch()
            if req:
                self.launcher.request(req)
        self._auto_launch(pose, inputs, now)
        launching = self.launcher.tick(self.fc, pose, inputs, self.reason, now)
        if launching is not None:  # arming / climbing: send no pursuit setpoints (they would cancel the takeoff)
            self.reason = launching
            self.pursuit.observe(obs if obs is not None else cue_meas, self._step_dt(now), pose)
            self._was_commanding = False
            self.cmd = StickCommand()
            if self.tango is not None and now >= self._next_status:
                self.tango.send_status(self.status())
                self._next_status = now + 1.0 / STATUS_HZ
            return self.cmd
        if (mode, self.reason) != self._last_logged:
            self.log(f"mode {mode.value} ({self.reason}); FC {fc_mode(self.fc)}")
            self._last_logged = (mode, self.reason)

        flown = obs if obs is not None else cue_meas
        if mode is FlightMode.ASSIST:
            pilot = pilot_input(self.fc, self.tango) or PilotSticks()
            if update:
                cmd = assist_command(pilot, self.pursuit, flown, self._step_dt(now), attitude=pose)
            else:  # pilot's translation is live every tick; yaw holds until the next frame
                cmd = self._assist_hold(pilot)
            self._send(self._safe(cmd, pose, searching=False))
        elif mode is FlightMode.AUTONOMOUS:
            self.pursuit.yaw_by = None
            cmd = self.pursuit.step(flown, self._step_dt(now), pose) if update else self.cmd
            if self.last_known and self._searching and self.corner_search and self._lk_range is not None \
                    and self._lk_range < 15.0:
                cmd = StickCommand(yaw=0.5, throttle=cmd.throttle)  # at the corner: turn and look down each street
            self._send(self._safe(cmd, pose, searching=obs is None))
            cmd = self.cmd
        else:
            if self._was_commanding:  # we just lost authority: stop pushing, then hand over if the pilot asked
                self.fc.stop()
                if self.reason in ("stick_breakout", "assist_off") and self.fc.hand_back():
                    self.log(f"{self.reason.replace('_', ' ')}: handed the aircraft to the pilot")
            self.pursuit.yaw_by = None
            if update:
                self.pursuit.observe(flown, self._step_dt(now), pose)  # estimates stay current; nothing is sent
            cmd = StickCommand()
            self.cmd = cmd
        self._was_commanding = self.modes.companion_may_command()

        if self.tango is not None and now >= self._next_status:
            self.tango.send_status(self.status())
            self._next_status = now + 1.0 / STATUS_HZ
        if self.link is not None and (new or not fresh):
            self._send_visual(frame.target if fresh else None, obs, pose)
        return self.cmd

    def _auto_launch(self, pose: DroneState | None, inputs, now: float) -> None:
        lc, ln = self.launcher.cfg, self.launcher
        cooldown = 3.0 if ln.refused else lc.auto_cooldown_s  # refused (not ready yet): try again soon
        if lc.auto_range_m is None or ln.active or pose is None or now - ln.last_auto < cooldown:
            return
        if not inputs.switch_autonomous or self.fc.armed():
            return
        for cue in self.cues.fresh(now):
            lat, lon, _ = cue.position(now)
            d = math.hypot(*offset_m(pose.lat, pose.lon, lat, lon))
            if d <= lc.auto_range_m:
                ln.last_auto = now
                ln.request(f"auto-launch: ROAREE track {cue.track_id} at {d:.0f} m")
                return

    def _route_around(self, cue: Cue, m, pose: DroneState, now: float):
        """With a building map: if buildings are between us and the cue, head for the next
        corner of the street route instead (keeping the cue's height and the route's length
        as the range, so the pursuer keeps going until it is near)."""
        lim = self.limits
        self.routing = False
        if not lim.obstacles or lim.obstacle_origin is None:
            return m
        from on_drone.route import Router, line_blocked
        lat, lon, alt = cue.position(now)
        here = offset_m(lim.obstacle_origin[0], lim.obstacle_origin[1], pose.lat, pose.lon)
        there = offset_m(lim.obstacle_origin[0], lim.obstacle_origin[1], lat, lon)
        h = pose.alt_m + self.alt_offset_m
        if not line_blocked((*here, h), (*there, alt), lim.obstacles):
            return m
        if self._router is None:
            self._router = Router(lim.obstacles)
        if self._route is None or now - self._route[0] > 0.5:  # re-plan twice a second
            got = self._router.steer(here, there, h)
            self._route = None if got is None else (now, got[0], got[1])
        if self._route is None:
            return m
        aim, length = self._route[1], self._route[2]
        az = math.degrees(math.atan2(aim[0] - here[0], aim[1] - here[1]))
        self.routing = True
        m.bearing_deg = wrap180(az - pose.heading_deg)
        m.range_m = max(m.range_m or 0.0, length)
        return m

    def _assist_hold(self, pilot: PilotSticks) -> StickCommand:
        from on_drone.control.assist import AssistConfig, deadzone
        a = AssistConfig()
        yaw = self.cmd.yaw if self.pursuit.yaw_by == "assist" else deadzone(pilot.yaw, a.deadzone)
        if abs(pilot.yaw) >= a.yaw_override:
            yaw = deadzone(pilot.yaw, a.deadzone)
        return StickCommand(roll=deadzone(pilot.roll, a.deadzone), pitch=deadzone(pilot.pitch, a.deadzone),
                            yaw=yaw, throttle=deadzone((pilot.throttle - 0.5) * 2.0, a.throttle_deadzone))

    def _safe(self, cmd: StickCommand, pose: DroneState | None, searching: bool) -> StickCommand:
        """Apply the safety limits. Without a position they cannot be checked: hover instead."""
        lim, self.limited = self.limits, None
        if not lim.active:
            return cmd
        if pose is None:
            self.limited = "no_position"
            return StickCommand()
        pitch, roll, throttle = cmd.pitch, cmd.roll, cmd.throttle
        if lim.obstacles and lim.obstacle_origin is not None:
            h = math.radians(pose.heading_deg)
            ve = (pitch * math.sin(h) + roll * math.cos(h)) * self.max_speed_mps
            vn = (pitch * math.cos(h) - roll * math.sin(h)) * self.max_speed_mps
            e, n = offset_m(lim.obstacle_origin[0], lim.obstacle_origin[1], pose.lat, pose.lon)
            (ve, vn), hit = avoid_walls((e, n, pose.alt_m + self.alt_offset_m), (ve, vn), lim.obstacles,
                                        lim.wall_margin_m, lim.wall_lookahead_s)
            if hit:
                pitch = (ve * math.sin(h) + vn * math.cos(h)) / self.max_speed_mps
                roll = (ve * math.cos(h) - vn * math.sin(h)) / self.max_speed_mps
                self.limited = "wall"
        if lim.fence_radius_m is not None and self.home is not None:
            de, dn = offset_m(self.home[0], self.home[1], pose.lat, pose.lon)
            d = math.hypot(de, dn)
            if d > lim.fence_radius_m - lim.margin_m and d > 0:
                h = math.radians(pose.heading_deg)
                ve = (pitch * math.sin(h) + roll * math.cos(h)) * self.max_speed_mps
                vn = (pitch * math.cos(h) - roll * math.sin(h)) * self.max_speed_mps
                ue, un = de / d, dn / d
                out = ve * ue + vn * un
                if out > 0:
                    ve, vn = ve - out * ue, vn - out * un
                if d > lim.fence_radius_m:
                    ve, vn = ve - 1.0 * ue, vn - 1.0 * un  # push back inside
                pitch = (ve * math.sin(h) + vn * math.cos(h)) / self.max_speed_mps
                roll = (ve * math.cos(h) - vn * math.sin(h)) / self.max_speed_mps
                self.limited = "fence"
        alt = pose.alt_m
        if self.last_known and self._searching and self.lost_alt_m is not None and alt < self.lost_alt_m:
            throttle = max(throttle, min(1.0, 0.5 * (self.lost_alt_m - alt) / self.max_climb_mps))
            self.limited = self.limited or "lost_alt"
        if searching and lim.search_alt_m is not None and alt < lim.search_alt_m:
            throttle = max(throttle, min(1.0, 0.5 * (lim.search_alt_m - alt) / self.max_climb_mps))
            self.limited = self.limited or "search_alt"
        if lim.alt_min_m is not None and alt < lim.alt_min_m + 2.0:
            floor = 0.0 if alt >= lim.alt_min_m else min(1.0, 0.5 * (lim.alt_min_m - alt) / self.max_climb_mps + 0.2)
            if throttle < floor:
                throttle, self.limited = floor, "alt_min"
        if lim.alt_max_m is not None and alt > lim.alt_max_m - 2.0:
            ceil = 0.0 if alt <= lim.alt_max_m else -min(1.0, 0.5 * (alt - lim.alt_max_m) / self.max_climb_mps + 0.2)
            if throttle > ceil:
                throttle, self.limited = ceil, "alt_max"
        clip = lambda v: max(-1.0, min(1.0, v))  # noqa: E731
        return StickCommand(roll=clip(roll), pitch=clip(pitch), yaw=cmd.yaw, throttle=clip(throttle))

    def _send(self, cmd: StickCommand) -> None:
        self.cmd = cmd
        self.fc.send_sticks(cmd)
        self.sent += 1

    def _send_visual(self, target: dict | None, obs: TrackObservation | None, pose: DroneState | None) -> None:
        cfg = self.pursuit.cfg
        tracks, sensor = [], None
        if pose is not None:
            vfov = None
            if obs is not None:
                f = cfg.camera.focal_px(obs.frame_w)
                vfov = round(math.degrees(2 * math.atan2(obs.frame_h / 2, f)), 2)
            sensor = {"lat": pose.lat, "lon": pose.lon, "alt_m": round(pose.alt_m + self.alt_offset_m, 1),
                      "yaw_deg": round(pose.heading_deg % 360, 1),
                      "pitch_deg": round(cfg.camera.tilt_deg + pose.pitch_deg, 1),
                      "hfov_deg": cfg.camera.hfov_deg, **({"vfov_deg": vfov} if vfov else {})}
        if target is not None and obs is not None:
            w, h = max(obs.frame_w, 1.0), max(obs.frame_h, 1.0)
            rng = estimate_range(obs, cfg, self.pursuit.span_m)
            tr = {"id": target.get("id"),
                  "bbox": [round(obs.x1 / w, 4), round(obs.y1 / h, 4),
                           round((obs.x2 - obs.x1) / w, 4), round((obs.y2 - obs.y1) / h, 4)],
                  "conf": round(float(target.get("conf") or 0), 3), "class": target.get("label", "drone"),
                  **({"range_m": round(rng, 1)} if rng is not None else {})}
            if pose is not None:  # world bearing, corrected for the airframe's tilt
                m = measure(obs, cfg, pose, self.pursuit.span_m)
                tr["az_deg"] = round((pose.heading_deg + m.bearing_deg) % 360, 2)
                tr["el_deg"] = round(m.elevation_deg, 2)
            tracks.append(tr)
        self.link.send_visual(tracks=tracks, sensor=sensor, mode=self.mode.value, mode_reason=self.reason,
                              sticks=sticks_payload(self.cmd))

    def status(self) -> dict:
        return {"mode": self.mode.value, "reason": self.reason, **self.pursuit.estimate(),
                "cue_track": self.cue_id, "limited": self.limited, "routing": self.routing}

    def state(self) -> dict:
        """For the operator feed: what the loop is doing right now."""
        c = self.cmd
        return {"mode": self.mode.value, "reason": self.reason,
                "sticks": {"roll": round(c.roll, 4), "pitch": round(c.pitch, 4), "yaw": round(c.yaw, 4),
                           "throttle": round(c.throttle, 4)},
                "estimate": self.pursuit.estimate(), "fc": fc_mode(self.fc), "setpoints": self.sent,
                "cue_track": self.cue_id, "limited": self.limited}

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
