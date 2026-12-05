// sentinel-bridge.js: connects Tai's Range (trzaidi.github.io) to the Silent Sentinel demo
// running on the same laptop (python scripts/demo/full_demo.py --city erbil|nyc|dc).
//
// No dependencies. Everything is in the Range's own scene frame: x east, y up, z south,
// meters from the HQ's center, the same frame his cities are built in. The demo builds
// the identical buildings (on_drone/sim/cities.py is his generator, checked to the meter).
//
//   import { SentinelBridge } from './sentinel-bridge.js'
//   const bridge = new SentinelBridge()                 // http://127.0.0.1:8100 by default
//   bridge.onState(s => { ...draw s.tracks, s.chaser, s.sensors... })
//   bridge.start()
//   // every frame while the player flies the drone:
//   bridge.sendTarget(drone.position)                   // {x, y, z}; stop calling to hand it back
//
// State (about 10 times a second):
//   { v, t, city, connected, c2: "ALL CLEAR" | "POSSIBLE DRONE" | "DRONE TRACKED" | "DRONE LOST",
//     tracks:  [{ id, x, y, z, sigma_m, confirmed, fresh, seen_by: ["radar radar-1", "microphones", ...], speed_mps }],
//     chaser:  { x, y, z, heading_deg, pitch_deg, roll_deg, mode, reason, camera: "locked"|"searching",
//                range_est_m, hfov_deg } | null,
//     target_truth: { x, y, z, landed } | null,     // where the target really is (simulation only)
//     sensors: [{ id, kind: "node"|"camera"|"radar", status: "ok"|"alert"|"down"|"off", x, y, z }] }
//
// heading_deg is a compass heading (0 north, 90 east). In three.js with y up and z south,
// an object facing north at rotation.y = 0 (looking down -z) gets rotation.y = -heading in radians.

export class SentinelBridge {
  constructor(url = 'http://127.0.0.1:8100', { hz = 10 } = {}) {
    this.url = url.replace(/\/$/, '')
    this.period = 1000 / hz
    this.handlers = []
    this.state = { connected: false }
    this._timer = null
    this._lastSend = 0
  }

  onState(fn) { this.handlers.push(fn); return () => { this.handlers = this.handlers.filter(h => h !== fn) } }

  start() {
    if (this._timer) return
    const poll = async () => {
      try {
        const r = await fetch(this.url + '/range.json', { cache: 'no-store' })
        this.state = { ...(await r.json()), connected: true }
      } catch {
        this.state = { connected: false }
      }
      for (const h of this.handlers) { try { h(this.state) } catch (e) { console.error(e) } }
      this._timer = setTimeout(poll, this.period)
    }
    poll()
  }

  stop() { clearTimeout(this._timer); this._timer = null }

  // The drone the player flies becomes the target the sensors and the chaser go after.
  // Call it every frame; it sends at most 10 times a second. Stop calling it and, 1.5 s
  // later, the demo's own target takes over again.
  sendTarget({ x, y, z }) {
    const now = performance.now()
    if (now - this._lastSend < 100) return
    this._lastSend = now
    fetch(this.url + '/range/target', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ x, y, z }),
    }).catch(() => {})
  }

  // Whether the demo runs the city the Range is showing (the city decides the buildings).
  sameCity(cityId) { return !this.state.connected || this.state.city === cityId }
}
