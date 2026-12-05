"""FC-agnostic stick injection API."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass
class StickCommand:
    """Normalized sticks in [-1, 1]. Throttle 0 = low, 1 = high after mapping."""

    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    throttle: float = 0.0
    aux: tuple[float, ...] = ()

    def clamped(self) -> StickCommand:
        def c(v: float) -> float:
            return max(-1.0, min(1.0, v))

        return StickCommand(
            roll=c(self.roll),
            pitch=c(self.pitch),
            yaw=c(self.yaw),
            throttle=max(0.0, min(1.0, self.throttle)),
            aux=tuple(c(a) for a in self.aux),
        )


class FlightController(ABC):
    name: str = "base"
    can_launch = False  # whether arm() / takeoff() do anything (see on_drone/launch.py)

    @abstractmethod
    def connect(self) -> None:
        ...

    @abstractmethod
    def close(self) -> None:
        ...

    @abstractmethod
    def send_sticks(self, cmd: StickCommand) -> None:
        ...

    @abstractmethod
    def healthy(self) -> bool:
        ...

    # Optional: backends that can see the radio and the FC's mode override these.
    def read_rc(self):
        """The pilot's radio channels as the FC receives them (RcChannels), or None if unknown."""
        return None

    def in_guided(self) -> bool | None:
        """Whether the FC is in its companion-controlled mode; None if this backend can't tell."""
        return None

    def pose(self):
        """The drone's position and attitude (on_drone.geo.DroneState), or None if unknown."""
        return None

    def armed(self) -> bool:
        return False

    def arm(self) -> bool:
        """Ask the FC to arm (launch only). False if this backend can't."""
        return False

    def takeoff(self, alt_m: float) -> bool:
        return False

    def stop(self) -> None:
        """Command a hover / neutral sticks, if this backend is allowed to command at all."""

    def hand_back(self) -> bool:
        """Hand the aircraft to the pilot's mode. Returns True if a mode change was requested."""
        return False


class NullFlightController(FlightController):
    """Bench backend: stores the last command, sends nothing."""

    name = "null"

    def __init__(self) -> None:
        self.last: StickCommand | None = None
        self._ok = True

    def connect(self) -> None:
        self._ok = True

    def close(self) -> None:
        self._ok = False

    def send_sticks(self, cmd: StickCommand) -> None:
        self.last = cmd.clamped()

    def healthy(self) -> bool:
        return self._ok


class _NotBuilt(FlightController):
    """A backend that is not written yet. It refuses to start, rather than reporting itself
    connected and healthy while dropping every command, which would let the mode arbiter
    believe the companion is flying when nothing reaches the aircraft."""

    name = "unbuilt"
    what = ""

    def __init__(self, device: str = "", baud: int = 0) -> None:
        self.device = device
        self.baud = baud

    def connect(self) -> None:
        raise NotImplementedError(f"the {self.name} backend is not implemented ({self.what}); "
                                  "use --backend mavlink (ArduPilot) or --backend null for the bench")

    def close(self) -> None:
        pass

    def send_sticks(self, cmd: StickCommand) -> None:
        raise RuntimeError(f"{self.name} backend not implemented")

    def healthy(self) -> bool:
        return False


class MspFlightController(_NotBuilt):
    """Placeholder for Betaflight / INAV over MSP (MSP_SET_RAW_RC). Not implemented."""

    name = "msp"
    what = "Betaflight / INAV MSP_SET_RAW_RC"

    def __init__(self, device: str = "/dev/ttyACM0", baud: int = 115200) -> None:
        super().__init__(device, baud)


class CrsfFlightController(_NotBuilt):
    """Placeholder for direct CRSF channel injection. Not implemented."""

    name = "crsf"
    what = "CRSF RC channel frames"

    def __init__(self, device: str = "/dev/ttyUSB0", baud: int = 416666) -> None:
        super().__init__(device, baud)


def create_backend(name: str, **kwargs) -> FlightController:
    from on_drone.fc_interface.mavlink import MavlinkFlightController  # ArduPilot; see that module

    backends = {
        "null": NullFlightController,
        "mavlink": MavlinkFlightController,
        "msp": MspFlightController,
        "crsf": CrsfFlightController,
    }
    try:
        cls = backends[name.lower()]
    except KeyError as exc:
        raise ValueError(f"unknown FC backend {name!r}; choose from {sorted(backends)}") from exc
    return cls(**kwargs)
