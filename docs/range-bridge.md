# Range bridge: Tai's Range ↔ the Silent Sentinel demo

Tai's site ([trzaidi.github.io](https://trzaidi.github.io), drive to the Sentinel outpost, Enter, **Range**) draws
Erbil, NYC (Morningside Heights) and DC. The full-system demo builds the **same** cities building for building
(`on_drone/sim/cities.py` is his generator in Python; `tests/test_cities.py` checks it against his page), so the two
can share one world:

- **Demo → Range:** C2 tracks and which sensors hold them, the chaser's real position and attitude from ArduPilot's
  simulator, its camera lock, and every sensor's position and status. His page draws them in his 3D city.
- **Range → demo:** the drone a player flies in the Range becomes the target. The radar, acoustic nodes, camera post
  and chaser react to a drone a person is actually flying.

## Run it

```bash
python scripts/demo/full_demo.py --city erbil     # or nyc, dc (match the city picked in the Range)
```

Then open the Range in a browser on the same laptop. The bridge is `http://127.0.0.1:8100`
(`/range.json` to read, `POST /range/target` to fly the target). It answers browser requests from any page
(CORS, including Chrome's private-network check), so the https site can reach it.

## Tai's side: one file, three calls

Copy `integrations/range/sentinel-bridge.js` into the site and:

```js
import { SentinelBridge } from './sentinel-bridge.js'

const bridge = new SentinelBridge()          // http://127.0.0.1:8100
bridge.onState(s => {
  if (!s.connected) return                   // demo not running: the Range works as it does today
  // s.tracks:  C2 tracks {id, x, y, z, sigma_m, fresh, seen_by}: a marker + ring of sigma_m
  // s.chaser:  {x, y, z, heading_deg, pitch_deg, roll_deg, camera}: move the chaser model there
  // s.sensors: acoustic nodes, radar, camera post with status: colour them
})
bridge.start()

// while the player flies the hostile drone:
bridge.sendTarget(drone.position)            // {x, y, z} in the Range's frame
```

Frame: the Range's own (x east, y up, z south, meters from the HQ center). Headings are compass degrees; for a
model that faces north (−z) at rotation 0, use `rotation.y = -heading_deg * Math.PI / 180`.

## Notes

- One city at a time: the city decides ArduPilot's home and the buildings, so it's chosen when the demo starts.
  `bridge.sameCity('erbil')` tells the page whether the demo is running the city it shows.
- Simulation is labelled as such: `target_truth` is only known because it's a simulation; a real C2 has only `tracks`.
- Nothing leaves the laptop. The bridge only listens on 127.0.0.1.
