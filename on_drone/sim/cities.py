"""Tai's Range cities (trzaidi.github.io, "Silent Sentinel > Range"), rebuilt building for
building so the demo flies the streets his page draws.

His page generates each city in the browser from a few numbers (block size, street width,
height range, share of towers) and a seeded random generator; this is the same recipe in
Python, the same generator and the same seed, so the buildings come out identical. The HQ
(the base) sits in the middle block; blocks run 5 either side of it.

Frame: his scene's x is east and z is south (three.js), so north = -z here. Meters.
"""
from __future__ import annotations

from on_drone.sim.city import Building

CITIES = {
    "nyc": dict(name="New York City", area="Morningside Heights", lat=40.8075, lon=-73.9626, bx=64, bz=26,
                street=14, hMin=16, hMax=42, tower=0.06, towerMax=70, hq=dict(w=28, d=18, h=78)),
    "dc": dict(name="Washington DC", area="Downtown", lat=38.8977, lon=-77.0365, bx=50, bz=50, street=20,
               hMin=22, hMax=39, tower=0.0, towerMax=39, hq=dict(w=34, d=26, h=40)),
    "erbil": dict(name="Erbil", area="City center", lat=36.1911, lon=44.0092, bx=34, bz=34, street=12,
                  hMin=7, hMax=24, tower=0.04, towerMax=48, hq=dict(w=30, d=20, h=30)),
    "doha": dict(name="Doha", area="West Bay", lat=25.3203, lon=51.5268, bx=52, bz=52, street=22,
                 hMin=24, hMax=70, tower=0.35, towerMax=170, hq=dict(w=30, d=24, h=130)),
}
RINGS = 5  # blocks either side of the HQ (his MC)


def _rng(seed: int):
    """His H9: Park-Miller minimal standard generator."""
    state = [seed]

    def nxt() -> float:
        state[0] = state[0] * 16807 % 2147483647
        return (state[0] - 1) / 2147483646
    return nxt


def blocks(city: str) -> list[dict]:
    """His building list (scene frame): x, z centers, w (x size), d (z size), h, tower."""
    c = CITIES[city]
    ee, ke = c["bx"] + c["street"], c["bz"] + c["street"]
    A = _rng(4242 + len(city) * 97)
    out = []
    for o in range(-RINGS, RINGS + 1):
        for a in range(-RINGS, RINGS + 1):
            if o == 0 and a == 0:
                continue
            l, D = o * ee, a * ke
            ring = max(abs(o), abs(a))
            S = 1 if ring <= 2 else (0.8 if ring <= 3 else 0.6)
            u = A()
            M, K = c["bx"], c["bz"]
            if u < 0.22:
                parts = [[l, D, M, K]]
            elif u < 0.6:
                parts = ([[l - M / 4, D, M / 2, K], [l + M / 4, D, M / 2, K]] if M >= K
                         else [[l, D - K / 4, M, K / 2], [l, D + K / 4, M, K / 2]])
            elif M > K * 1.8:
                parts = [[l - M / 2 + M / 8 + k * M / 4, D, M / 4, K] for k in range(4)]
            else:
                parts = [[l - M / 4, D - K / 4, M / 2, K / 2], [l + M / 4, D - K / 4, M / 2, K / 2],
                         [l - M / 4, D + K / 4, M / 2, K / 2], [l + M / 4, D + K / 4, M / 2, K / 2]]
            for k, N, J, R in parts:
                b = A() < c["tower"] * S
                q = 2 + A() * 3 if b else 0.4 + A() * 1.2
                h = (c["hMax"] + A() * (c["towerMax"] - c["hMax"]) if b
                     else c["hMin"] + A() * (c["hMax"] - c["hMin"]) * S)
                A()  # his colour pick (palette index): consumed to keep the sequence in step
                out.append({"x": k, "z": N, "w": max(6, J - q * 2), "d": max(6, R - q * 2), "h": h, "tower": b})
    hq = c["hq"]
    out.append({"x": 0.0, "z": 0.0, "w": hq["w"], "d": hq["d"], "h": hq["h"], "tower": False, "hq": True})
    return out


def buildings(city: str) -> list[Building]:
    """As boxes in east/north meters (north = -z), HQ last."""
    out = []
    for b in blocks(city):
        x0, x1 = b["x"] - b["w"] / 2, b["x"] + b["w"] / 2
        n0, n1 = -b["z"] - b["d"] / 2, -b["z"] + b["d"] / 2
        out.append(Building(x0, n0, x1, n1, b["h"]))
    return out


def street(city: str, i: float, j: float) -> tuple[float, float]:
    """East/north of a point on the street grid: (i, j) = (k + 0.5) is a street centerline,
    so (0.5, -0.5) is the corner just south-east of the HQ."""
    c = CITIES[city]
    return i * (c["bx"] + c["street"]), j * (c["bz"] + c["street"])
