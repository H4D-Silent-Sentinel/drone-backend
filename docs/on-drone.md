# On-drone architecture

## Goal

Close the loop from YOLO/ByteTrack to real Group‑1 airframe motion, while keeping a hard human override on the TBS Tango 2.

## Who owns what

Nothing below is reimplemented in this repo.

| Repo | Owns | Runs where |
|---|---|---|
| drone-backend (`visual_tracker/`, `on_drone/`) | Detection, tracking, pursuit, flight-controller commands, telemetry send | Drone computer |
| operator | Dashboard, desktop window, phone page, bench downlink view | Operator |
| roaree | Fusion, map, TAK, sensor mute | Operator |
| sentinel | Acoustic nodes, LoRa, localization | Field nodes + base |
| radar | RD-03D bench radar | Bench / field station |
| tango | Tango 2 USB sticks. `tango fly` is the pursuit mode switch | Operator laptop |

The Tango 2 does not command motors over USB. Crossfire still carries the sticks to the receiver. `tango fly` only reports whether autonomy is allowed.

## Two radios, two jobs

```
Tango 2 sticks ──Crossfire 915/868 MHz──▶ Crossfire RX ──▶ Flight Controller
                                                              ▲
On-drone Jetson ──UART/USB (MAVLink|MSP|CRSF)─────────────────┘
        │
        └── Wi‑Fi / Ethernet UDP 47010/47011 ──▶ ROAREE (operator)
```

1. **Stick / override link** — dedicated Crossfire frequency matching the Tango 2 region band and the RX. Range and LQ are whatever Crossfire provides at the configured power; keep this path free of companion-computer gating.
2. **Status / track link** — reuse the Jetson ↔ base JSON contract (`sentinel/docs/jetson-interface.md`): `visual` on UDP 47010, `cue`/`status` on 47011. Add a second RF tunnel only if the class field denies Wi‑Fi.

## Mode arbitration

```
RC mode switch / failsafe / stick breakout
                │
                ▼
        ┌───────────────┐
        │ ModeManager   │
        └───────┬───────┘
                │
     MANUAL     │     AUTONOMOUS
        │       │          │
        │       │          ▼
        │       │   Track box → errors → PID → StickCommand
        │       │          │
        ▼       ▼          ▼
     FC receives radio sticks only    FC receives companion sticks
     (companion idle / pass-through)  (only if ModeManager allows)
```

Rules:

- Default power-up mode: `MANUAL`.
- Enter `AUTONOMOUS` only when: mode switch engaged, LQ above threshold, track (or cue) present, FC link healthy.
- Any large stick deflection → immediate `MANUAL`.
- Lost track → hold / hover / slow climb policy (config), never continue last chase command blindly for long.
- Lost radio → FC hardware failsafe (RTL / disarm per FC config). Software cannot replace that.

## FC-agnostic layer

`StickCommand` is normalized `[-1, 1]` for roll, pitch, yaw, throttle (plus optional aux).

| Backend | Typical firmware | Mechanism |
|---|---|---|
| `mavlink` | ArduPilot | GUIDED-mode body-frame velocity setpoints; reads the radio and FC mode (`on_drone/fc_interface/mavlink.py`) |
| `msp` | Betaflight, INAV | MSP RC / setpoint |
| `crsf` | Any CRSF-capable FC | Inject CRSF channels on a free UART (careful with RX priority) |
| `null` | none | Log commands for SITL / bench |

Radio sticks must remain the highest priority input on the FC (receiver failsafe + mode channel). Companion injection is additive only while armed for autonomy.

## Manual takeover (ArduPilot)

The Tango 2 wins because of how the flight controller is set up, not because of code on the Jetson. The Jetson's code only makes sure it goes quiet when it should.

Flight controller (Mission Planner), Tango 3-position switch on channel 5:

| Parameter | Value | Why |
|---|---|---|
| `FLTMODE_CH` | 5 | Tango mode switch |
| `FLTMODE1` | 5 (LOITER) | switch low: pilot flies, GPS holds position |
| `FLTMODE4` | 2 (ALT_HOLD) | switch middle: pilot flies, no GPS needed |
| `FLTMODE6` | 4 (GUIDED) | switch high: the Jetson flies |
| `RC7_OPTION` | 31 | kill switch: motor emergency stop |
| `SERIALx_PROTOCOL` | 23 | Crossfire receiver UART (`RSSI_TYPE = 3`) |
| `SERIALy_PROTOCOL` | 2 | Jetson UART, MAVLink2 |
| RC and GCS failsafes | RTL or LAND | lost Tango or lost Jetson |
| `WPNAV_SPEED` (Copter 4.x, cm/s) or `WP_SPD` (newer, m/s) | at least the chaser's `--max-speed` | **GUIDED caps horizontal speed here** (default 10 m/s): leave it and the chaser can't outrun a 10 m/s target. Set the one your firmware has |
| `WPNAV_SPEED_UP` / `WP_SPD_UP` | 5 m/s | climb rate, also the launch climb (default 2.5 m/s) |
| `ANGLE_MAX` (4.x, centidegrees) / `ATC_ANGLE_MAX` (newer, degrees) | 45° | lean limit: top speed needs it |

What happens:

| Pilot does | Flight controller | Jetson (`on_drone`) |
|---|---|---|
| Mode switch high | GUIDED | flies: velocity setpoints at the loop rate |
| Mode switch low or middle | LOITER / ALT_HOLD at once; ignores the Jetson | sees the mode, stops sending (`fc_not_guided`) |
| Pushes roll, pitch or yaw ≥ 25%, or moves the throttle ≥ 12.5% of its travel from where it sat when autonomy engaged, while in GUIDED | stays GUIDED until asked | stops, hovers, asks the FC for LOITER (`stick_breakout`). Autonomy stays off (`breakout_latched`) until the pilot re-arms on purpose: switch seen low, or the FC seen out of GUIDED and flipped back. Letting go of the sticks never re-engages it |
| Mode switch high **and** assist switch on (`rc_map["assist"]`) | GUIDED | yaw assist (`assist`): flies the pilot's pitch, roll and throttle (centered throttle holds height) and turns onto the target itself. Stick movement is not a breakout here. Yaw stick past 25% gives the pilot yaw until released, then the assist takes it back smoothly |
| Turns the assist switch off, mode switch still high | stays GUIDED until asked | hovers, asks the FC for LOITER (`assist_off`) and latches: full autonomy only after a switch cycle |
| Lets go of the target for a moment (it ducks behind a building) | stays GUIDED | keeps turning toward where it was heading for 2 s (`lost_track_hold`), then hovers and hands back (`lost_track`) |
| Kill switch | motors stop | irrelevant |
| Tango out of range | its RC failsafe (RTL/LAND) | sees the mode change or the lost radio, stops |

The Jetson never switches the aircraft into GUIDED, and arms it only on an explicit launch (below), only while the pilot has the switch at GUIDED. Its setpoints are body-frame velocities: pitch = forward, roll = right, throttle = climb (signed), yaw = turn rate; limits in `MavlinkConfig` (5 m/s, 2 m/s climb, 60°/s by default).

Run it: `python -m on_drone.main --backend mavlink --device /dev/ttyTHS1 --baud 921600 --source 0` on the Jetson (use the UART and baud you wired, and the camera index), or `--device tcp:127.0.0.1:5762` against ArduPilot's simulator. With a camera (`--source N`, a video file, or `app`), the pursuer flies on what YOLO sees (see "Vision path"); `--sim` flies a simulated target instead.

Yaw assist needs a 2-position switch on a spare channel, mapped with `MavlinkConfig.rc_map["assist"] = <channel>`. Because GUIDED ignores the radio sticks, the pilot's sticks reach the motors through the Jetson in assist (RC_CHANNELS streamed at 50 Hz). Flipping the mode switch out of GUIDED still takes the aircraft back in the FC at once. ArduPilot's convention is assumed (pitch stick forward lowers the PWM); set `pitch_forward_low=False` if your radio is the other way.

**Simulator with your own Tango.** Build ArduPilot's simulator once (macOS or Linux):

```sh
git clone --depth 1 --branch Copter-4.7.3 --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot.git ~/ardupilot
python3 -m venv .venv-sim && .venv-sim/bin/pip install "empy==3.3.4" future pexpect dronecan lxml pymavlink pygame-ce
cd ~/ardupilot && ../path/to/.venv-sim/bin/python ./waf configure --board sitl && ../path/to/.venv-sim/bin/python ./waf copter
```

Then `python scripts/sitl/fly.py` (add `--chaser` for the chaser) and, in another terminal, `tango sitl` from the tango repo. The Tango's sticks and switches reach the simulated flight controller exactly as the real receiver would deliver them: fly it in LOITER/ALT_HOLD, flip to GUIDED to hand it to the chaser, push a stick to take it back. Arm with throttle down and yaw right for 2 s. The simulated GPS takes about 45 s to get a fix; until then fly in ALT_HOLD (switch middle), since LOITER and GUIDED need a position. Checked with a scripted pilot through `tango sitl`: stick arming, throttle climb, the three switch positions, and pitch forward flying forward.

ArduPilot Copter-4.7.3 does not link on current macOS (Apple's linker rejects the unaligned pointers in the packed `AP_FWVersion`, and the old `-ld_classic` linker is gone). For a SITL build, drop `PACKED` from `class PACKED AP_FWVersion` in `libraries/AP_Common/AP_FWVersion.h` when `CONFIG_HAL_BOARD == HAL_BOARD_SITL`; real flight-controller builds are unaffected.

Practise without hardware: `scripts/sitl/takeover_test.py` runs ArduPilot's simulator with a simulated Tango, takes off, starts the chaser, and checks each row above, the kill switch included.

## Launch

The chaser can take off on a command, then hand over to the chase (`on_drone/launch.py`):

- **Press launch:** `python -m on_drone.launch --to CHASER_IP` from the laptop, or a Tango button mapped as `"launch": {"button": N}` in tango's flight map (`tango fly` sends one request per press).
- **Auto-launch:** start the chaser with `--auto-launch RANGE`; a ROAREE track within RANGE meters launches it. Off unless given.
- **The pilot authorizes it:** launch is refused unless the mode switch is already at GUIDED (FC in GUIDED). It also needs a GPS 3D fix and the FC's position estimate ready (`EKF_STATUS_REPORT`), a disarmed aircraft on the ground, and the MAVLink backend. A refusal says why.
- **Sequence:** arm, take off to `--launch-alt` (default 20 m), then at 90 % of that height hand over to the chase (cue or camera). No pursuit setpoints are sent while it climbs. Flipping the switch or pushing a stick during the climb aborts it and the pilot has the aircraft.

Checked against ArduPilot Copter 4.7.3 SITL with `scripts/sitl/launch_test.py` (4/4): refused with the switch low; press-launch climbs to 20 m and hands over; a stick push mid-climb aborts to LOITER; auto-launch on a ROAREE track 200 m away. The takeover test still passes 7/7.

Whether to launch on its own at all is a team and sponsor decision: auto-launch exists, but is off by default.

## Vision path

On the Jetson:

1. Run YOLO + ByteTrack with the weights in this checkout (`--weights` to pick; default the newest in `runs/train`).
2. Lock a target (`on_drone/target_lock.py`). A lock starts only on a detection the VLM verifier has **confirmed**. Once locked, the same track ID is kept while it is visible, even while the verifier re-reviews it (`pending` when the box grows as the chaser closes in), until it is rejected or out of view for 1 s. While the locked drone is briefly hidden, nothing else is picked and the pursuer coasts. `--no-verify` (bench only, no VLM) locks instead on a YOLO track held for 8 frames in a row at confidence ≥ 0.65. At 5 frames ≥ 0.5 a close seagull got locked on the test clips; drone tracks sit at 0.75–0.90.

   The control loop (`on_drone/flight_loop.py`) runs on its own 30 Hz clock, not YOLO's frame rate. Each new frame updates pursuit. Between frames the last setpoint is repeated. If frames stop for 0.5 s it is treated as no target: coast, then hand back. Mode checks (switch, breakout, link) run every tick even if vision stalls. With the switch high but nothing locked, it stays manual (`no_track`) rather than taking the aircraft to hover.

   Tested on recorded clips with the v4 weights (CPU, ~9 fps), in the full program with a simulated Tango: locked onto the drone in `dut__video01` and every yaw command pointed toward it; no lock on `negatives__seagulls_close`; with the VLM check on, a "drone" verdict locks and flies and a "bird" verdict never flies. Replay a clip: `python -m on_drone.main --source path/to/clip.mp4 [--no-verify]`, then watch `http://127.0.0.1:8090/state.json`.

   The VLM is one vote, not the judge. A lock starts on a steady YOLO track plus one independent check: the VLM confirming it, *or* a ROAREE cue putting a drone where the box is. The cue route is for boxes under 12 px, which the VLM cannot review; at a 640-px frame and 78° camera, a 0.35 m drone is under 12 px beyond ~11 m. Keeping a lock is lenient: one "not a drone" verdict holds the lock and asks the VLM to look again at once, and only a second rejection in a row drops it. A rejection while a cue still puts a drone on the track does not count. Rejected tracks YOLO still rates ≥ 0.6 are re-reviewed every 4 s.

## Base sensors: hand-off and fallback

The pursuer listens for ROAREE's cues (UDP 47011; start with `--operator HOST` so ROAREE learns the drone and sends them). With its own GPS and heading from the FC (`GLOBAL_POSITION_INT`, `ATTITUDE`), each cue becomes a bearing, elevation and range from the drone, and the same control laws fly on it (`on_drone/flight_loop.py`, `on_drone/cues.py`):

- **Hand-off:** nothing locked yet, a fresh cue → fly toward it (`following_cue`) until the camera locks.
- **Fallback:** lock lost behind a building → keep after the cue and look where the camera should pick it back up, instead of hovering after 2 s.
- **Which cue:** the one matched to the camera lock (same bearing within the cue's uncertainty), else the one the operator selected in ROAREE (`"selected": true`, sent by ROAREE for its selected drone), else the nearest. A cue is fresh while time since it arrived plus the age of its sensor data is ≤ 3 s; its position is projected forward by its velocity.
- **Target size:** whenever a camera box and a cue range coincide, the pursuer learns the target's real size, so camera range stays right afterwards. The YOLO model has one class (`drone`), so the size cannot come from the label.
- **Camera tilt:** the camera tilts with the airframe, so camera angles are corrected with the FC's pitch and roll.
- The pursuer's own position and the corrected bearing now go out in its `visual` reports. Before this, ROAREE rejected every chaser report ("no position for sensor").

Altitudes: the drone's height is above home, the cue's is in the site frame. Launching from a roof, pass `--alt-offset` (home's height above the site ground).

## Safety limits and buildings

On top of the FC's own fence (set `FENCE_ENABLE=1`, `FENCE_TYPE` circle + altitude, `FENCE_RADIUS`, `FENCE_ALT_MAX`, `FENCE_ACTION=RTL` in Mission Planner), every companion command passes through `SafetyLimits`:

| Option | Effect |
|---|---|
| `--fence-radius M` | no velocity outward past (radius − 10 m) from home; pushed back in beyond it |
| `--alt-min M` / `--alt-max M` | never sinks below / climbs above |
| `--search-alt M` | while flying on a cue (target not in view), climb to at least this, e.g. above the rooftops |
| `--obstacles FILE` | known buildings (`{"origin": [lat, lon], "boxes": [[x0, y0, x1, y1, height], ...]}`, meters east/north): the part of any command heading into a nearby wall is removed so the drone slides along it, and when buildings hide the cue it follows the street route (A* at its height) instead of the straight line |

With no position from the FC, the limits cannot be checked, so the companion hovers. Nothing on the drone *senses* obstacles: the walls are only as good as the building map (OpenStreetMap footprints, or a survey of the base).

`--max-speed` must beat the target's speed. At the old 5 m/s default the simulated chaser never caught a 7 m/s target.

## Closed-loop simulation

`python -m on_drone.sim.closed_loop` flies the real FlightLoop, PursuitController, ModeManager and TargetLock in a simulated 5×5-block street grid. Buildings are 30–70 m tall. A target weaves through the streets at 25 m and 7 m/s, with a decoy bird. The camera is 1280×720, 78°, and buildings block it. YOLO and the VLM are simulated, including 15% false "not a drone" verdicts. Ground-sensor cues arrive every 0.5 s, 0.4 s late, ±4 m. Pursuer top speed is 12 m/s and the run lasts 150 s; numbers are averaged over 3 cities.

| Scenario | In view | Locked | False lock | Wall hits |
|---|---|---|---|---|
| Camera only, starts 120 m behind | 1% | 0% | 0% | 0 |
| Camera + ROAREE cues | 91% | 90% | 0% | 4 |
| Hand-off from 250 m, cues | 68% | 68% | 0% | 12 |
| Camera + cues + building map | 94% | 92% | 0% | 0 |
| Hand-off + building map | 57% | 53% | 0% | 0 |
| Hand-off, overwatch above rooftops (camera −40°, 45 m above, 60 m standoff) | 59% | 59% | 0% | 0 |

Every time the target went behind a building while being followed, the camera had it again within 10 s in all but two cases. Turning tilt compensation off raised the average height error while locked from 0.09 m to 6.6 m. Told the target was 0.9 m, the pursuer learned 0.33–0.37 m (real 0.35). These are a simple kinematic model's numbers, not a flight test.
3. Work out where the target is, in physical units (`on_drone/control/pursuit.py`):

```
bearing   = atan((cx - frame_w/2) / focal_px)                 # deg, + = right
elevation = atan((frame_h/2 - cy) / focal_px) + camera tilt   # deg, + = above
range     = target_span_m * focal_px / span_px                # m; the mil relation:
                                                              # range = size x 1000 / mils
focal_px  = (frame_w/2) / tan(hfov/2)
```

   Each is smoothed with an alpha-beta filter, so the controller also knows how fast the target is moving across the view and how fast the range is opening. A box cut off by the frame edge gives no range. A box only a few pixels wide is treated as far away: the pursuer closes at half speed until it can measure.

4. Follow → `StickCommand` at 20–50 Hz:

| Axis | Law |
|---|---|
| yaw rate | turn toward the bearing, plus a lead term for the target's own angular rate around us |
| forward | hold the standoff distance; feed forward how fast the range is opening. Closing speed only once the target is within ~10–35° of straight ahead (turn first, then go), scaled down at low detection confidence, and capped by a braking curve so it never closes inside `--min-range` (backs off if inside) |
| climb | match the target's height: range × sin(elevation), plus `--height-offset` |

   Commands are rate-limited (gentle to speed up, quicker to slow down). When the track drops out the estimates keep predicting for 2 s, so the pursuer keeps turning toward where the target was going instead of stopping dead.

   Options: `--standoff 15` (m), `--min-range 6`, `--target-size 0.35` (m tip to tip), `--hfov 78` (camera), `--camera-tilt 0`, `--height-offset 0`. The pilot can change the standoff in flight with a knob: add `"standoff": <channel>` to `MavlinkConfig.rc_map` for the drone's own radio (knob range `--standoff-min`..`--standoff-max`), or a `standoff` axis in tango's flight map on the bench.

   While the pilot flies, the pursuer still tracks (it sends nothing), so range and bearing stay current and autonomy starts smoothly from hover. It replies to `tango fly` with `pursuer_status` (mode, reason, range, bearing, elevation, standoff) at 5 Hz, and adds `range_m` to each track it reports to ROAREE.

5. Emit `visual` JSON to ROAREE so the operator UI shows the chase.

The operator dashboard stays on the ground. Live pursuit inference does not depend on the laptop.

### Watching it

Two browser views share one page (`on_drone/sim/viewer.html`): a top-down map of the
blocks (heights labelled), trails and the camera's field of view, next to what the
chaser's camera sees (3D, the target drawn at its real 0.35 m size, lock box on top).

```bash
# replay one closed-loop run (scenario numbers follow the table above)
python -m on_drone.sim.closed_loop --view sim_out/replay.html --scenario 4 --seconds 120

# live: fly ArduPilot's simulator with the Tango and watch it in the same city
python scripts/sitl/fly.py        # terminal 1
tango sitl                        # terminal 2
python scripts/sitl/view.py       # terminal 3, then open http://127.0.0.1:8095
```

In the live view the buildings and the target are visual only: ArduPilot's physics does
not know about them, so the page flags when you fly through a block.

### Chase angles: the camera needs a pitch-stabilised mount

**Superseded note:** earlier replays suggested a fixed camera tilted up 10–15° was enough. That came from a sim drone
that barely leaned (2° per m/s). ArduPilot's simulator shows the real picture: sprinting after a target, the
chaser leans **30–45° nose down**. A camera fixed to the airframe then points at the ground, and the target
(20–30° below, ahead) is above the top of the frame. In the full demo (Erbil, real ArduPilot SITL), with the
chaser within 60 m, the target was in frame only 35–41% of the time.

| Camera mount (full demo, Erbil, with corner search + climb when lost) | Camera locked on the target |
|---|---|
| Fixed to the airframe, tilted 25° down | 5% (1 run); 8–15% before the corner/climb changes |
| Pitch-stabilised, 25° below the horizon | 48–67% (see the project's demo doc for the latest spread) |

Re-tilting a fixed camera doesn't fix it (closed-loop sim with real sensor gaps: 46–55% at tilts from −25° to +10°,
against 69% stabilised).

On the aircraft:
- **Servo tilt mount** (cheapest): one servo driven by ArduPilot's mount library, stabilising pitch.
  `MNT1_TYPE = 1` (servo) and `SERVOn_FUNCTION = 7` (mount tilt/pitch) on the servo's output, then the
  stabilisation and angle-range settings for your firmware version (check ArduPilot's "Servo Gimbal" page; the
  names have moved between versions). Then run the chaser with `--gimbal-pitch --camera-tilt -25` (tilt is from the horizon).
- **Small brushless gimbal**: smoother, heavier, costs more.
- **Digital crop** (no moving parts): a wide vertical-field lens, with the Jetson cropping the window by the
  measured pitch. It costs resolution, and resolution is what small, distant drones need, so use it only if the mount
  can't carry a gimbal.

Flags: `--gimbal-pitch` (chaser), `scripts/sitl/view.py --gimbal-pitch`, `closed_loop` `Scenario(gimbal=True)`.
The demo uses it by default; `full_demo.py --fixed-camera` shows the difference.

### Vision-only following (`--vision-only`)

ROAREE's cues hand the drone over; after that the chaser flies on its camera alone. Each piece below is off in
`closed_loop` unless asked for (Scenario flags), and on in the chaser and the demo.

| Piece | What it does | Flag / code |
|---|---|---|
| Hand-off rule | cues keep guiding until the camera has held a solid view (box ≥ 8 px, so the drone can be ranged) for 1 s | `FlightLoop.handoff_span_px`, `handoff_s` |
| Own last known position | each camera fix gives the drone's map position (bearing, elevation, range from size) and velocity; when the camera loses it, that's where to go, and the same corner search / climb as with ROAREE | `FlightLoop._camera_fix` |
| Re-lock on its own track | a detection where the lost drone should be by now (uncertainty grows 4 m/s) re-locks like a cue would; map and distance checks still apply | `FlightLoop.cue_match` → `_own_cue` |
| Lock through YOLO ID changes | a new ID where the locked drone is predicted (our own turns and pitch taken out), of its size, scoring ≥ 0.55, inherits the lock within 2 s; never when the map puts the drone behind a building | `TargetLock.predict`, `FlightLoop.predict_box` |
| Full-resolution crop | when the locked drone is missing from a frame, a second YOLO pass on a 640 px native-resolution window around where it should be | `on_drone/crop.py`, `Feed._crop_pass` |
| Pose at capture time | each frame is measured with the attitude from when it was taken, not the latest | `FlightLoop._pose_at` |

Lost-drone search (corner, climb) starts only after 2 s without the box (`lost_grace_s`): a 5 px drone flickers,
and treating every flicker as "lost" sent the chaser climbing until the drone was too small to see.

Results (Erbil, pitch-stabilised camera):
- Fast sim, real sensor gaps, 4 runs: vision-only 3% as first built → 57% with the hand-off rule → **64%** with the
  lock handover. The crop added nothing measurable here. C2 throughout: 77%.
- Full demo on ArduPilot SITL, 3 runs: **vision-only 57–61%**, against 57% for the C2-guided run in the same batch.
  The chaser ended 5–24 m from where the target landed.
- No false locks in any scenario (gull crossing included, `test_lock_handover_and_crop_never_take_the_bird`).

Still slow: getting the lock back after a real loss takes a median of 18–27 s per run.

## Acoustic + RF on the drone

- **Acoustic**: optional onboard mic pipeline for close-range confirmation. Field-node LoRa network remains in `sentinel`; do not duplicate node firmware here.
- **RF sensing**: placeholder package for future sniffer / energy detect; reports go out through `telemetry/` as extra fields on `visual` or a sibling UDP type once ROAREE accepts them.

## Ground side

`ground/status_receiver` listens for pursuer heartbeats / mode / LQ.
The operator repo shows the pursuit grid. ROAREE still fuses the same UDP reports.

No stick commands are generated on the ground for flight. Ground only displays and cues.

## Safety checklist (class / Group‑1)

- [ ] Crossfire TX/RX same band and firmware family; bind verified; LQ/RSSI logged
- [ ] Mode switch on Tango 2 mapped and tested before autonomy enabled
- [ ] FC failsafe configured (signal loss → drop companion authority)
- [ ] Geofence / max altitude set on FC
- [ ] `null` backend bench test of PID before any live FC backend
- [ ] Lost-track and lost-link behaviors rehearsed on a tether or short hop
- [ ] `--hfov` and `--target-size` set for the real camera and target; range checked against a measured distance before trusting `--standoff`
- [ ] Breakout latch rehearsed: yank a stick, let go, confirm it stays manual until the switch is cycled
