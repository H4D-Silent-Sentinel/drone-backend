"""On-drone pursuit entrypoint (bench-safe with --backend null)."""

from __future__ import annotations

import argparse
import time

from on_drone.control.pursuit import CameraModel, PursuitConfig, PursuitController, TrackObservation
from on_drone.fc_interface.base import create_backend
from on_drone.flight_loop import (FlightLoop, SafetyLimits, fc_mode, mode_inputs, pilot_input,  # noqa: F401
                                  pilot_standoff)
from on_drone.modes.manager import ModeManager
from on_drone.sim_track import FRAME_H, FRAME_W, simulated_track
from on_drone.telemetry.roaree_link import RoareeEndpoints, RoareeLink
from on_drone.telemetry.tango_link import TangoLink
from on_drone.vision.tracker import VisionTrack


def parse_operator(text: str) -> tuple[str, int]:
    host, _, port = text.rpartition(":") if ":" in text else (text, "", "")
    return host or "127.0.0.1", int(port) if port else 47010


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Pursuer on-drone loop")
    p.add_argument("--backend", default="null", choices=["null", "mavlink", "msp", "crsf"])
    p.add_argument("--device", default="/dev/ttyACM0",
                   help="FC connection: serial port, or tcp:127.0.0.1:5762 for the ArduPilot simulator")
    p.add_argument("--baud", type=int, default=115200, help="FC serial baud rate")
    p.add_argument("--source", default="app",
                   help="app uses the standalone camera; a number opens that camera; a video file plays it; "
                        "udp:PORT takes simulated detections (the full-system demo)")
    p.add_argument("--src-id", default="chaser-1", help="ROAREE visual src id")
    p.add_argument("--rate", type=float, default=30.0, help="control loop Hz")
    p.add_argument("--autonomous", action="store_true", help="simulate mode switch ON")
    p.add_argument("--sim", action="store_true", help="fly a locked simulated target; no camera")
    p.add_argument("--operator", default=None,
                   help="send tracks and mode to ROAREE at host[:port] (default 127.0.0.1:47010 with --sim; "
                        "off for a camera unless given)")
    p.add_argument("--no-telemetry", action="store_true", help="skip UDP to the operator")
    p.add_argument("--cue-port", type=int, default=47011, help="UDP port to hear ROAREE's cues on")
    p.add_argument("--tango-port", type=int, default=None, help="UDP port for `tango fly` (default 47014)")
    p.add_argument("--http", type=int, default=8090, help="camera and track feed for the operator")
    p.add_argument("--no-tango-link", action="store_true",
                    help="bench only: skip the tango fly override link and use --autonomous as a fixed switch")
    p.add_argument("--no-verify", action="store_true",
                   help="bench only: fly on YOLO tracks without the VLM check (8 steady frames at conf >= 0.65)")
    p.add_argument("--weights", help="YOLO weights (default: newest trained in runs/train)")
    g = p.add_argument_group("following")
    g.add_argument("--standoff", type=float, default=15.0, help="distance to hold from the target, m "
                   "(the pilot can change it with the Tango's standoff knob)")
    g.add_argument("--min-range", type=float, default=6.0, help="never close inside this, m")
    g.add_argument("--standoff-min", type=float, default=8.0, help="standoff at the knob's low end, m")
    g.add_argument("--standoff-max", type=float, default=40.0, help="standoff at the knob's high end, m")
    g.add_argument("--target-size", type=float, default=0.35, help="target tip-to-tip size for range, m")
    g.add_argument("--hfov", type=float, default=78.0, help="chaser camera horizontal field of view, deg")
    g.add_argument("--camera-tilt", type=float, default=0.0, help="camera pitched up (+) / down (-), deg")
    g.add_argument("--gimbal-pitch", action="store_true",
                   help="camera on a pitch-stabilised mount: --camera-tilt is from the horizon, not the airframe")
    g.add_argument("--height-offset", type=float, default=0.0, help="hold this far above the target, m")
    g.add_argument("--max-speed", type=float, default=5.0,
                   help="top horizontal speed, m/s; must beat the target's speed to keep up (sim: 7 m/s target, 12)")
    s = p.add_argument_group("safety (on top of the flight controller's own fence)")
    s.add_argument("--fence-radius", type=float, help="don't fly beyond this distance from home, m")
    s.add_argument("--alt-min", type=float, help="don't sink below this height above home, m")
    s.add_argument("--alt-max", type=float, help="don't climb above this height above home, m")
    s.add_argument("--search-alt", type=float, help="while flying on a ROAREE cue (target not in view), climb to "
                   "at least this height above home, e.g. above the rooftops")
    s.add_argument("--vision-only", action="store_true",
                   help="ROAREE cues hand the drone over, then the camera alone (once it has held a solid view 1 s)")
    s.add_argument("--corner-search", action="store_true",
                   help="when ROAREE loses the drone, fly to the corner it was heading into (building map) and look")
    s.add_argument("--lost-alt", type=float, help="when ROAREE loses the drone, climb to this for a wider view, m")
    s.add_argument("--launch-alt", type=float, default=20.0, help="take-off height for a launch, m")
    s.add_argument("--auto-launch", type=float, metavar="RANGE",
                   help="launch on its own when a ROAREE track is within RANGE m (still needs the pilot's "
                        "switch at GUIDED). Off unless given")
    s.add_argument("--obstacles", help="known buildings for virtual walls (JSON: origin + boxes); see "
                   "on_drone.flight_loop.load_obstacles")
    s.add_argument("--alt-offset", type=float, default=0.0,
                   help="home's height above ROAREE's site ground (launching from a roof), m")
    return p.parse_args()


def pursuit_config(args) -> PursuitConfig:
    return PursuitConfig(camera=CameraModel(hfov_deg=args.hfov, tilt_deg=args.camera_tilt,
                                            gimbal_pitch=args.gimbal_pitch),
                         target_span_m=args.target_size, standoff_m=args.standoff,
                         min_range_m=args.min_range, height_offset_m=args.height_offset,
                         max_speed_mps=args.max_speed)


def observation(track: VisionTrack, frame_w: float = FRAME_W, frame_h: float = FRAME_H) -> TrackObservation:
    return TrackObservation(
        x1=track.x1, y1=track.y1, x2=track.x2, y2=track.y2,
        frame_w=frame_w, frame_h=frame_h, conf=track.conf, track_id=track.track_id,
    )


def build_loop(args, log=print) -> FlightLoop:
    kwargs = {}
    if args.backend == "mavlink":
        from on_drone.fc_interface.mavlink import MavlinkConfig
        kwargs = {"device": args.device, "baud": args.baud, "config": MavlinkConfig(max_speed_mps=args.max_speed)}
    fc = create_backend(args.backend, **kwargs)
    fc.connect()
    operator = args.operator or ("127.0.0.1:47010" if args.sim else None)
    link = None
    if operator and not args.no_telemetry:
        host, port = parse_operator(operator)
        try:  # listen for ROAREE's cues on 47011 too
            link = RoareeLink(src=args.src_id, endpoints=RoareeEndpoints(visual_host=host, visual_port=port,
                                                                         cue_port=args.cue_port), listen=True)
            log(f"sending tracks and mode to {host}:{port}; listening for cues on udp/{args.cue_port}")
        except OSError as e:
            link = RoareeLink(src=args.src_id, endpoints=RoareeEndpoints(visual_host=host, visual_port=port),
                              listen=False)
            log(f"cue port unavailable ({e}); sending only, no ROAREE cues")
    tango, bench_autonomous = None, args.autonomous or args.sim
    if not args.no_tango_link:
        try:
            tango = TangoLink(**({'port': args.tango_port} if args.tango_port else {}))
            bench_autonomous = False
            log(f"listening for tango fly override on udp/{tango.sock.getsockname()[1]}")
        except OSError as e:  # port taken (e.g. another pursuer on this machine): no override link, no autonomy
            bench_autonomous = False
            log(f"tango fly link unavailable ({e}); autonomy disabled")
    else:
        log(f"no tango fly override link (--no-tango-link): switch fixed to {bench_autonomous}, deflection 0.0")
    limits = SafetyLimits(fence_radius_m=args.fence_radius, alt_min_m=args.alt_min, alt_max_m=args.alt_max,
                          search_alt_m=args.search_alt)
    if args.obstacles:
        from on_drone.flight_loop import load_obstacles
        limits.obstacle_origin, limits.obstacles = load_obstacles(args.obstacles)
        log(f"virtual walls: {len(limits.obstacles)} buildings")
    from on_drone.launch import LaunchConfig, Launcher
    launcher = Launcher(LaunchConfig(alt_m=args.launch_alt, auto_range_m=args.auto_launch), log=log)
    if args.auto_launch is not None:
        log(f"auto-launch ON: a ROAREE track within {args.auto_launch:.0f} m launches (needs the switch at GUIDED)")
    loop = FlightLoop(fc, PursuitController(pursuit_config(args)), ModeManager(), tango, link,
                      launcher=launcher,
                      bench_autonomous=bench_autonomous, standoff_min=args.standoff_min,
                      standoff_max=args.standoff_max, log=log, limits=limits, alt_offset_m=args.alt_offset,
                      max_speed_mps=args.max_speed)
    loop.corner_search, loop.lost_alt_m = args.corner_search, args.lost_alt
    loop.vision_only = args.vision_only
    return loop


def run_sim(loop: FlightLoop, rate: float) -> None:
    period = 1.0 / max(rate, 1.0)
    while True:
        t0 = time.monotonic()
        loop.offer(observation(simulated_track(t0)), {"id": 7, "conf": 0.9, "label": "drone"})
        loop.tick(t0)
        time.sleep(max(0.0, period - (time.monotonic() - t0)))


def main() -> None:
    args = parse_args()
    loop = build_loop(args)
    print(f"pursuer backend={args.backend} src={args.src_id} rate={args.rate}Hz sim={args.sim}")
    try:
        if args.sim:
            run_sim(loop, args.rate)
            return
        from on_drone.target_lock import TargetLock
        if str(args.source).startswith("udp:"):
            from on_drone.virtual_camera import run_virtual
            run_virtual(loop, int(str(args.source)[4:]), TargetLock(require_verified=not args.no_verify),
                        rate=args.rate)
            return
        from on_drone.feed import Feed, serve

        source = int(args.source) if str(args.source).isdigit() else (None if args.source == "app" else args.source)
        feed = Feed(source, flight=loop, lock=TargetLock(require_verified=not args.no_verify),
                    verify=not args.no_verify, weights=args.weights)
        serve(feed, args.http)
        loop.start(args.rate)
        feed.run()
    except KeyboardInterrupt:
        print("stopping")
    finally:
        loop.fc.stop() if loop.modes.companion_may_command() else None
        if loop.link is not None:
            loop.link.close()
        if loop.tango is not None:
            loop.tango.close()
        loop.fc.close()


if __name__ == "__main__":
    main()
