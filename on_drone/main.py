"""On-drone pursuit entrypoint (bench-safe with --backend null)."""

from __future__ import annotations

import argparse
import time

from on_drone.control.assist import PilotSticks, assist_command
from on_drone.control.pursuit import CameraModel, PursuitConfig, PursuitController, TrackObservation, estimate_range
from on_drone.fc_interface.base import StickCommand, create_backend
from on_drone.modes.manager import FlightMode, ModeInputs, ModeManager
from on_drone.modes.rc import pilot_sticks, standoff_from_rc, to_mode_inputs
from on_drone.sim_track import simulated_track
from on_drone.telemetry.roaree_link import RoareeEndpoints, RoareeLink, sticks_payload, track_payload
from on_drone.telemetry.tango_link import TangoLink
from on_drone.vision.tracker import VisionTrack, VisionTracker


STATUS_HZ = 5.0  # pursuer_status replies to tango fly


def parse_operator(text: str) -> tuple[str, int]:
    host, _, port = text.rpartition(":") if ":" in text else (text, "", "")
    return host or "127.0.0.1", int(port) if port else 47010


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Pursuer on-drone loop")
    p.add_argument("--backend", default="null", choices=["null", "mavlink", "msp", "crsf"])
    p.add_argument("--device", default="/dev/ttyACM0",
                   help="FC connection: serial port, or tcp:127.0.0.1:5762 for the ArduPilot simulator")
    p.add_argument("--baud", type=int, default=115200, help="FC serial baud rate")
    p.add_argument("--source", default="app", help="app uses the standalone camera; a number opens that camera")
    p.add_argument("--src-id", default="chaser-1", help="ROAREE visual src id")
    p.add_argument("--rate", type=float, default=30.0, help="control loop Hz")
    p.add_argument("--autonomous", action="store_true", help="simulate mode switch ON")
    p.add_argument("--sim", action="store_true", help="fly a locked simulated target; no camera")
    p.add_argument("--operator", default="127.0.0.1:47010", help="operator visual listener")
    p.add_argument("--no-telemetry", action="store_true", help="skip UDP to the operator")
    p.add_argument("--http", type=int, default=8090, help="camera and track feed for the operator")
    p.add_argument("--no-tango-link", action="store_true",
                    help="bench only: skip the tango fly override link and use --autonomous as a fixed switch")
    g = p.add_argument_group("following")
    g.add_argument("--standoff", type=float, default=15.0, help="distance to hold from the target, m "
                   "(the pilot can change it with the Tango's standoff knob)")
    g.add_argument("--min-range", type=float, default=6.0, help="never close inside this, m")
    g.add_argument("--standoff-min", type=float, default=8.0, help="standoff at the knob's low end, m")
    g.add_argument("--standoff-max", type=float, default=40.0, help="standoff at the knob's high end, m")
    g.add_argument("--target-size", type=float, default=0.35, help="target tip-to-tip size for range, m")
    g.add_argument("--hfov", type=float, default=78.0, help="chaser camera horizontal field of view, deg")
    g.add_argument("--camera-tilt", type=float, default=0.0, help="camera pitched up (+) / down (-), deg")
    g.add_argument("--height-offset", type=float, default=0.0, help="hold this far above the target, m")
    return p.parse_args()


def pursuit_config(args) -> PursuitConfig:
    return PursuitConfig(camera=CameraModel(hfov_deg=args.hfov, tilt_deg=args.camera_tilt),
                         target_span_m=args.target_size, standoff_m=args.standoff,
                         min_range_m=args.min_range, height_offset_m=args.height_offset)


def pilot_standoff(fc, tango, args, now=None) -> float | None:
    """The pilot's standoff setting: the drone's own radio first, then tango fly."""
    rc = fc.read_rc()
    if rc is not None:
        return standoff_from_rc(rc, args.standoff_min, args.standoff_max)
    if tango is not None:
        return tango.reading(time.time() if now is None else now).standoff_m
    return None


def observation(track: VisionTrack) -> TrackObservation:
    return TrackObservation(
        x1=track.x1, y1=track.y1, x2=track.x2, y2=track.y2,
        frame_w=640, frame_h=480, conf=track.conf, track_id=track.track_id,
    )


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


def fc_mode(fc) -> str:
    mode = getattr(fc, "flight_mode", lambda: None)()
    return mode or "n/a"


def main() -> None:
    args = parse_args()
    if not args.sim:
        from on_drone.feed import Feed, serve

        feed = Feed(int(args.source) if str(args.source).isdigit() else None)
        serve(feed, args.http)
        try:
            feed.run()
        except KeyboardInterrupt:
            print("stopping")
        return
    host, port = parse_operator(args.operator)
    fc = create_backend(args.backend, **({"device": args.device, "baud": args.baud}
                                         if args.backend == "mavlink" else {}))
    fc.connect()
    modes = ModeManager()
    pursuit = PursuitController(pursuit_config(args))
    vision = VisionTracker(source=int(args.source) if str(args.source).isdigit() else args.source)
    link = None
    if not args.no_telemetry:
        link = RoareeLink(
            src=args.src_id,
            endpoints=RoareeEndpoints(visual_host=host, visual_port=port),
            listen=not args.sim,
        )

    dt = 1.0 / max(args.rate, 1.0)
    fixed_switch = args.autonomous or args.sim  # only used with --no-tango-link
    tango = None if args.no_tango_link else TangoLink()
    preferred_id: int | None = None
    last_mode, was_autonomous = None, False
    last_tick, next_status = time.monotonic(), 0.0
    print(f"pursuer backend={args.backend} src={args.src_id} rate={args.rate}Hz sim={args.sim}")
    if link is not None:
        print(f"sending tracks and sticks to {host}:{port}")
    if tango is None:
        print(f"no tango fly override link (--no-tango-link): switch fixed to {fixed_switch}, deflection 0.0")
    else:
        print(f"listening for tango fly override on udp/{tango.sock.getsockname()[1]}")

    try:
        if not args.sim:
            frames = list(vision.frames())
            if not frames:
                print("no camera frames — pass --sim to drive the mock sticks from a locked target")
        while True:
            t0 = time.monotonic()
            loop_dt = min(0.2, max(1e-3, t0 - last_tick))  # real time since the last tick, not the nominal rate
            last_tick = t0
            target = simulated_track(t0) if args.sim else vision.pick_target([], preferred_id)

            if link is not None:
                cue = link.poll_cue()
                if cue and cue.get("type") == "cue":
                    preferred_id = cue.get("track_id", preferred_id)

            obs = observation(target) if target is not None else None
            if tango is not None:
                tango.poll()
            pursuit.set_standoff(pilot_standoff(fc, tango, args))
            mode = modes.update(mode_inputs(fc, tango, has_track=obs is not None, bench_autonomous=fixed_switch))
            if (mode.value, modes.reason) != last_mode:
                print(f"mode {mode.value} ({modes.reason}); FC {fc_mode(fc)}")
                last_mode = (mode.value, modes.reason)

            cmd = StickCommand()
            if mode is FlightMode.ASSIST:
                pilot = pilot_input(fc, tango)
                cmd = assist_command(pilot, pursuit, obs, loop_dt) if pilot else StickCommand()
                fc.send_sticks(cmd)
            elif modes.companion_may_command():
                pursuit.yaw_by = None
                cmd = pursuit.step(obs, loop_dt)
                fc.send_sticks(cmd)
            else:
                if was_autonomous:  # we just lost authority: stop pushing, then hand over if the pilot asked
                    fc.stop()
                    if modes.reason in ("stick_breakout", "assist_off") and fc.hand_back():
                        print(f"{modes.reason.replace('_', ' ')}: handed the aircraft to the pilot")
                pursuit.yaw_by = None
                pursuit.observe(obs, loop_dt)  # keep range and bearing current for the pilot; nothing is sent
            was_autonomous = modes.companion_may_command()
            if tango is not None and t0 >= next_status:
                tango.send_status({"mode": mode.value, "reason": modes.reason, **pursuit.estimate()})
                next_status = t0 + 1.0 / STATUS_HZ

            if link is not None:
                link.send_visual(
                    tracks=[track_payload(target, range_m=estimate_range(obs, pursuit.cfg))]
                    if target is not None else [],
                    mode=mode.value,
                    mode_reason=modes.reason,
                    sticks=sticks_payload(cmd),
                )

            elapsed = time.monotonic() - t0
            time.sleep(max(0.0, dt - elapsed))
    except KeyboardInterrupt:
        print("stopping")
    finally:
        if link is not None:
            link.close()
        if tango is not None:
            tango.close()
        fc.close()


if __name__ == "__main__":
    main()
