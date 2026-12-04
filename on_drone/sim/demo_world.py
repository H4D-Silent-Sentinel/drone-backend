"""The world of the full-system demo, shared by every process in it.

One city, one target route, and where the base's sensors stand. `write_world()` puts it all
in one JSON file; the chaser reads it for its virtual walls (--obstacles), ROAREE's city demo
reads it to place the acoustic nodes, the radar and the camera post, and the launcher reads
it for the simulator's home. So every process works in the same frame and sees the same
buildings.

Cities: "erbil", "nyc", "dc", "doha" are Tai's Range cities (on_drone.sim.cities), built
exactly as his page builds them, HQ in the middle. "grid" is the closed-loop sim's 5x5 grid.

Frame: meters east/north of `origin`. The chaser starts at `base`, a street corner next to
the HQ; ArduPilot's simulator puts its home there.
"""
from __future__ import annotations

import json

from on_drone.geo import move
from on_drone.sim.city import street_grid

HOME = (40.8081, -73.9639)  # the grid world's SITL home (Morningside Heights)
BASE = (10.0, 10.0)  # the grid world's launch corner
ORIGIN = move(*HOME, -BASE[0], -BASE[1])


def c(k: int) -> float:
    """Street centerline k (0..5) of the default grid."""
    return k * 80.0 + 10.0


def demo_route(alt_m: float = 25.0) -> list[tuple[float, float, float]]:
    """Grid world: comes in from the east above the rooftops, drops into the streets, turns
    corners behind the buildings, and lands in a street on the north side."""
    return [(700.0, c(4), 70.0), (c(5) + 60, c(4), 45.0), (c(5), c(4), alt_m), (c(3), c(4), alt_m),
            (c(3), c(2), alt_m), (c(1), c(2), alt_m), (c(1), c(5), alt_m), (c(2) + 30, c(5), alt_m),
            (c(2) + 30, c(5), 0.5)]


NODES = [(1, c(1), c(1), 3.0), (2, c(3), c(1), 3.0), (3, c(5), c(2), 3.0),
         (4, c(2), c(3), 3.0), (5, c(4), c(4), 3.0), (6, c(1), c(5), 3.0)]
POST = (BASE[0], BASE[1], 4.0)

# Tai's cities, in street-grid units: (i, j) = (k + 0.5) is a street centerline (cities.street)
CITY_ROUTE = [(9.0, 1.5, "high"), (6.0, 1.5, "mid"), (4.5, 1.5, None), (1.5, 1.5, None), (1.5, -2.5, None),
              (-2.5, -2.5, None), (-2.5, 2.5, None), (-1.2, 2.5, None), (-1.2, 2.5, "land")]
CITY_NODES = [(1, -3.5, -3.5), (2, 1.5, -3.5), (3, 4.5, -0.5), (4, -1.5, 0.5), (5, 2.5, 2.5), (6, -3.5, 3.5)]
CITY_BASE = (0.5, -0.5)  # the corner just south-east of the HQ


def _grid_world(seed: int) -> dict:
    city = street_grid(seed=seed)
    roof = next(b for b in city if b.x0 <= 50 <= b.x1 and b.y0 <= 50 <= b.y1)  # the base's building
    return {
        "name": "Full-system demo (simulated street grid)", "city": "grid",
        "origin": list(ORIGIN), "home": list(HOME), "base": list(BASE), "seed": seed, "cruise_alt_m": 25.0,
        "chaser": {"search_alt_m": None, "camera_tilt_deg": 0.0, "height_offset_m": 0.0, "standoff_m": 15.0},
        "boxes": [[b.x0, b.y0, b.x1, b.y1, b.h] for b in city],
        "route": [list(p) for p in demo_route()],
        "nodes": [{"id": i, "e": e, "n": n, "height_m": h} for i, e, n, h in NODES],
        "post": {"id": "post-1", "e": POST[0], "n": POST[1], "height_m": POST[2]},
        "radar": {"id": "radar-1", "e": 50.0, "n": 50.0, "height_m": roof.h + 3.0},
    }


def _tai_world(name: str) -> dict:
    from on_drone.sim.cities import CITIES, buildings, street, style
    cfg = CITIES[name]
    city = buildings(name)
    hq = city[-1]
    cruise = round(cfg["hMin"] + 0.4 * (cfg["hMax"] - cfg["hMin"]), 1)  # down among the roofs
    alts = {"high": cfg["towerMax"] + 20.0, "mid": cfg["hMax"] + 10.0, None: cruise, "land": 0.5}
    route = [[*street(name, i, j), alts[a]] for i, j, a in CITY_ROUTE]
    base = street(name, *CITY_BASE)
    origin = (cfg["lat"], cfg["lon"])
    return {
        "name": f"Full-system demo: {cfg['name']}, {cfg['area']} (Tai's Range city)", "city": name,
        "origin": list(origin), "home": list(move(*origin, *base)), "base": list(base), "seed": 0,
        "cruise_alt_m": cruise,
        # the chaser's tactic here: fly the cue above the roofs, camera tilted down, hold above the target
        # (closed-loop sim, Erbil: camera locked 89% vs 49% flying at street level)
        # closed-loop sim with real sensor gaps, Erbil: a pitch-stabilised camera locks 69% vs 53% fixed to the
        # airframe (which points at the ground when it sprints); corner search + climbing when lost on top
        "chaser": {"search_alt_m": cfg["hMax"] + 8.0, "camera_tilt_deg": -25.0, "height_offset_m": 10.0,
                   "standoff_m": 15.0, "gimbal_pitch": True, "corner_search": True,
                   "lost_alt_m": cfg["hMax"] + 28.0},
        "boxes": [[b.x0, b.y0, b.x1, b.y1, round(b.h, 2)] for b in city],
        "style": style(name),  # Tai's colours, so the views look like his Range
        "route": route,
        "nodes": [{"id": i, "e": e, "n": n, "height_m": 3.0}
                  for i, (e, n) in ((k, street(name, a, b)) for k, a, b in CITY_NODES)],
        "post": {"id": "post-1", "e": base[0], "n": base[1], "height_m": 4.0},
        "radar": {"id": "radar-1", "e": (hq.x0 + hq.x1) / 2, "n": (hq.y0 + hq.y1) / 2, "height_m": hq.h + 3.0},
    }


def world(seed: int = 1, city: str = "grid") -> dict:
    return _grid_world(seed) if city == "grid" else _tai_world(city)


def write_world(path: str, seed: int = 1, city: str = "grid") -> dict:
    w = world(seed, city)
    with open(path, "w") as f:
        json.dump(w, f, indent=1)
    return w


if __name__ == "__main__":
    import sys
    w = write_world(sys.argv[1] if len(sys.argv) > 1 else "world.json", city=sys.argv[2] if len(sys.argv) > 2 else "grid")
    print(f"{w['name']}: {len(w['boxes'])} buildings, radar at {w['radar']['height_m']:.0f} m, "
          f"cruise {w['cruise_alt_m']} m")
