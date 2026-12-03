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
| Pushes roll, pitch or yaw ≥ 25% while in GUIDED | stays GUIDED until asked | stops, hovers, asks the FC for LOITER (`stick_breakout`); the pilot cycles the switch to give autonomy back |
| Kill switch | motors stop | irrelevant |
| Tango out of range | its RC failsafe (RTL/LAND) | sees the mode change or the lost radio, stops |

The Jetson never arms the aircraft and never switches it into GUIDED. Its setpoints are body-frame velocities: pitch = forward, roll = right, throttle = climb (signed), yaw = turn rate; limits in `MavlinkConfig` (5 m/s, 2 m/s climb, 60°/s by default).

Run it: `python -m on_drone.main --backend mavlink --device /dev/ttyTHS1 --baud 921600` on the Jetson (use the UART and baud you wired), or `--device tcp:127.0.0.1:5762` against ArduPilot's simulator.

Practise without hardware: `scripts/sitl/takeover_test.py` runs ArduPilot's simulator with a simulated Tango, takes off, starts the chaser, and checks each row above, the kill switch included.

## Vision path

On the Jetson:

1. Run YOLO + ByteTrack with the weights in this checkout.
2. Select target track ID (operator cue from ROAREE, or highest-conf drone class).
3. Compute image-plane errors:

```
error_x = (cx - frame_w/2) / (frame_w/2)   # yaw / roll
error_y = (cy - frame_h/2) / (frame_h/2)   # pitch / throttle
error_z = (target_box_area - desired) / desired   # forward speed proxy
```

4. PID → `StickCommand` at 20–50 Hz.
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
