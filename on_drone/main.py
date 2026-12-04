"""On-drone pursuit entrypoint (bench-safe with --backend null)."""

from __future__ import annotations

import argparse
import time

from on_drone.control.pursuit import PursuitController, TrackObservation
from on_drone.fc_interface.base import StickCommand, create_backend
from on_drone.modes.manager import ModeInputs, ModeManager
from on_drone.sim_track import simulated_track
from on_drone.telemetry.roaree_link import RoareeEndpoints, RoareeLink, sticks_payload, track_payload
from on_drone.telemetry.tango_link import TangoLink
from on_drone.vision.tracker import VisionTrack, VisionTracker


def parse_operator(text: str) -> tuple[str, int]:
    host, _, port = text.rpartition(":") if ":" in text else (text, "", "")
    return host or "127.0.0.1", int(port) if port else 47010


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Pursuer on-drone loop")
    p.add_argument("--backend", default="null", choices=["null", "mavlink", "msp", "crsf"])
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
    return p.parse_args()


def observation(track: VisionTrack) -> TrackObservation:
    return TrackObservation(
        x1=track.x1, y1=track.y1, x2=track.x2, y2=track.y2,
        frame_w=640, frame_h=480, conf=track.conf, track_id=track.track_id,
    )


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
    fc = create_backend(args.backend)
    fc.connect()
    modes = ModeManager()
    pursuit = PursuitController()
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
            target = simulated_track(t0) if args.sim else vision.pick_target([], preferred_id)

            if link is not None:
                cue = link.poll_cue()
                if cue and cue.get("type") == "cue":
                    preferred_id = cue.get("track_id", preferred_id)

            obs = observation(target) if target is not None else None
            if tango is not None:
                tango.poll()
                sticks = tango.reading(time.time())
                switch_autonomous, stick_deflection = sticks.switch_autonomous, sticks.stick_deflection
            else:
                switch_autonomous, stick_deflection = fixed_switch, 0.0
            mode = modes.update(
                ModeInputs(
                    switch_autonomous=switch_autonomous,
                    radio_lq=100.0,  # not reported by tango fly; see on_drone/telemetry/tango_link.py
                    stick_deflection=stick_deflection,
                    has_track=obs is not None,
                    fc_healthy=fc.healthy(),
                )
            )

            cmd = StickCommand()
            if modes.companion_may_command():
                cmd = pursuit.step(obs, dt)
                fc.send_sticks(cmd)
            else:
                pursuit.reset()

            if link is not None:
                link.send_visual(
                    tracks=[track_payload(target)] if target is not None else [],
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
