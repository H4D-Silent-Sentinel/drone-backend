"""Where the drone is, and where a ROAREE cue is relative to it.

DroneState comes from the flight controller (MAVLink GLOBAL_POSITION_INT + ATTITUDE)
or the simulator. Positions use a flat-earth local frame, fine over the few km a
Group 1 chase covers.

Altitudes: the drone's `alt_m` is height above its home (launch point). ROAREE's
cue `alt_m` is height in the site frame. They are taken as the same reference;
if the drone launches from a roof, set `alt_offset_m` (home height above the site
ground) so they line up.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

EARTH_R = 6_371_000.0


@dataclass
class DroneState:
    lat: float
    lon: float
    alt_m: float  # above home
    heading_deg: float  # 0 = north, clockwise
    pitch_deg: float = 0.0  # nose up +
    roll_deg: float = 0.0  # right wing down +
    t: float = 0.0  # when this was measured (local monotonic clock)


def offset_m(lat0: float, lon0: float, lat1: float, lon1: float) -> tuple[float, float]:
    """(east, north) meters from point 0 to point 1."""
    dn = math.radians(lat1 - lat0) * EARTH_R
    de = math.radians(lon1 - lon0) * EARTH_R * math.cos(math.radians((lat0 + lat1) / 2))
    return de, dn


def move(lat: float, lon: float, east_m: float, north_m: float) -> tuple[float, float]:
    """The point east_m / north_m from (lat, lon)."""
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


@dataclass
class Relative:
    bearing_deg: float  # left/right of the drone's heading, + = right
    elevation_deg: float  # above (+) / below the horizon
    range_m: float  # straight-line distance
    sigma_deg: float  # angular uncertainty of the cue as seen from here


def relative(drone: DroneState, lat: float, lon: float, alt_m: float, sigma_m: float = 5.0,
             alt_offset_m: float = 0.0) -> Relative:
    """Where a point (a cue) is from the drone, in the drone's heading frame (level)."""
    de, dn = offset_m(drone.lat, drone.lon, lat, lon)
    dz = alt_m - (drone.alt_m + alt_offset_m)
    horiz = math.hypot(de, dn)
    rng = max(0.1, math.hypot(horiz, dz))
    az = math.degrees(math.atan2(de, dn))
    return Relative(bearing_deg=wrap180(az - drone.heading_deg),
                    elevation_deg=math.degrees(math.atan2(dz, max(horiz, 1e-6))),
                    range_m=rng,
                    sigma_deg=math.degrees(math.atan2(max(sigma_m, 0.5), rng)))
