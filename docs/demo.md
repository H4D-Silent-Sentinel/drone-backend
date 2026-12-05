# Full-system demo

One command, one page: the ROAREE C2 with radar, acoustic nodes and a camera post, and an autonomous chaser on
ArduPilot's simulator, all sensing one target drone in one of Tai's Range cities.

```bash
python scripts/demo/full_demo.py                 # Erbil
python scripts/demo/full_demo.py --city nyc      # nyc (Morningside Heights), dc, doha, or grid
python scripts/demo/full_demo.py --tango         # you hold the radio: run `tango sitl` too
python scripts/demo/full_demo.py --tak-ssl       # also on iTAK/ATAK phones (see roaree's README, "TAK")
```

`--tak` puts the C2's picture on ATAK (same Wi-Fi, or TCP 8087); `--tak-ssl` adds the SSL port iTAK needs, with a
package from `python -m sentinel_c2 tak-certs` run in the roaree checkout. Needs roaree with the TAK output (#4).

Open **http://127.0.0.1:8100**: the C2 dashboard on the left, the chaser's view (map from above plus its camera) on the
right, live status along the top. It opens by itself unless `--no-open`.

Needs: ArduPilot built in `~/ardupilot` (see on-drone.md, "Simulator"), the `.venv-sim` environment, and the roaree
checkout next to this one with its `.venv` (roaree + sentinel installed). If another simulator or C2 is already running,
add `--instance 1` to move every port up.

## What happens (about 3 minutes)

| Time | What you see |
|---|---|
| 0–45 s | Simulator boots, GPS fix. C2: ALL CLEAR. |
| +20 s | The target comes in from the east above the rooftops. The radar on the HQ roof or the microphones pick it up: POSSIBLE DRONE, then DRONE TRACKED. |
| ~30 s | The track is inside `--auto-launch` range: the chaser arms and takes off on its own. |
| on | The target drops into the streets. Buildings cut off radar, camera post and microphones in turn; the plan says which sensors hold the track at each moment. The chaser flies the C2's cue above the roofs, camera tilted down, and locks on when the drone is in view. |
| end | The target lands. Results print: share of the flight tracked, position error, which sensor carried it, time to launch, camera lock, reacquire times, how close the C2 and the chaser ended up to the landing point. Saved in `sim_out/demo/summary.json`. |

Flip the Tango's switch low (with `--tango`) or push a stick at any point to take the chaser over.

## Parts

| Process | What it is | Real or simulated |
|---|---|---|
| ArduPilot SITL | the chaser's flight controller and flight physics | real firmware, simulated physics |
| `scripts/sitl/view.py --demo` | the city, the target, what the chaser's camera would see | simulated |
| `roaree: python -m sentinel_c2.city_demo` | the C2 hub, fusion, cues, dashboard | real C2 code; sensors simulated (real packet formats) |
| `on_drone.main --source udp:…` | the chaser program: lock, pursuit, launch, walls | real on-drone code |
| page on :8100 | one view of everything, and the bridge to Tai's Range | |

The sensor models are stand-ins to exercise the pipeline (see `sentinel_c2/city_demo.py`); they don't predict field range.

## Tai's Range

The cities are his, building for building, and his page can join the demo live: see [range-bridge.md](range-bridge.md).
