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

The Jetson never arms the aircraft and never switches it into GUIDED. Its setpoints are body-frame velocities: pitch = forward, roll = right, throttle = climb (signed), yaw = turn rate; limits in `MavlinkConfig` (5 m/s, 2 m/s climb, 60°/s by default).

Run it: `python -m on_drone.main --backend mavlink --device /dev/ttyTHS1 --baud 921600 --source 0` on the Jetson (use the UART and baud you wired, and the camera index), or `--device tcp:127.0.0.1:5762` against ArduPilot's simulator. With a camera (`--source N`, a video file, or `app`), the pursuer flies on what YOLO sees (see "Vision path"); `--sim` flies a simulated target instead.

Yaw assist needs a 2-position switch on a spare channel, mapped with `MavlinkConfig.rc_map["assist"] = <channel>`. Because GUIDED ignores the radio sticks, the pilot's sticks reach the motors through the Jetson in assist (RC_CHANNELS streamed at 50 Hz). Flipping the mode switch out of GUIDED still takes the aircraft back in the FC at once. ArduPilot's convention is assumed (pitch stick forward lowers the PWM); set `pitch_forward_low=False` if your radio is the other way.

Practise without hardware: `scripts/sitl/takeover_test.py` runs ArduPilot's simulator with a simulated Tango, takes off, starts the chaser, and checks each row above, the kill switch included.

## Vision path

On the Jetson:

1. Run YOLO + ByteTrack with the weights in this checkout (`--weights` to pick; default the newest in `runs/train`).
2. Lock a target (`on_drone/target_lock.py`). A lock starts only on a detection the VLM verifier has **confirmed**. Once locked, the same track ID is kept while it is visible, even while the verifier re-reviews it (`pending` when the box grows as the chaser closes in), until it is rejected or out of view for 1 s. While the locked drone is briefly hidden, nothing else is picked and the pursuer coasts. `--no-verify` (bench only, no VLM) locks instead on a YOLO track held for 8 frames in a row at confidence ≥ 0.65. At 5 frames ≥ 0.5 a close seagull got locked on the test clips; drone tracks sit at 0.75–0.90.

   The control loop (`on_drone/flight_loop.py`) runs on its own 30 Hz clock, not YOLO's frame rate. Each new frame updates pursuit. Between frames the last setpoint is repeated. If frames stop for 0.5 s it is treated as no target: coast, then hand back. Mode checks (switch, breakout, link) run every tick even if vision stalls. With the switch high but nothing locked, it stays manual (`no_track`) rather than taking the aircraft to hover.

   Tested on recorded clips with the v4 weights (CPU, ~9 fps), in the full program with a simulated Tango: locked onto the drone in `dut__video01` and every yaw command pointed toward it; no lock on `negatives__seagulls_close`; with the VLM check on, a "drone" verdict locks and flies and a "bird" verdict never flies. Replay a clip: `python -m on_drone.main --source path/to/clip.mp4 [--no-verify]`, then watch `http://127.0.0.1:8090/state.json`.

   ROAREE's cue `track_id` is a fused C2 track, not a camera track ID, so it is not used to pick the camera target.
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
