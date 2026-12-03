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


class MspFlightController(FlightController):
    """Placeholder for Betaflight / INAV MSP RC."""

    name = "msp"

    def __init__(self, device: str = "/dev/ttyACM0", baud: int = 115200) -> None:
        self.device = device
        self.baud = baud
        self._ok = False

    def connect(self) -> None:
        self._ok = True

    def close(self) -> None:
        self._ok = False

    def send_sticks(self, cmd: StickCommand) -> None:
        if not self._ok:
            raise RuntimeError("msp backend not connected")
        _ = cmd.clamped()
        # TODO: MSP_SET_RAW_RC

    def healthy(self) -> bool:
        return self._ok


class CrsfFlightController(FlightController):
    """Placeholder for direct CRSF channel injection (advanced)."""

    name = "crsf"

    def __init__(self, device: str = "/dev/ttyUSB0", baud: int = 416666) -> None:
        self.device = device
        self.baud = baud
        self._ok = False

    def connect(self) -> None:
        self._ok = True

    def close(self) -> None:
        self._ok = False

    def send_sticks(self, cmd: StickCommand) -> None:
        if not self._ok:
            raise RuntimeError("crsf backend not connected")
        _ = cmd.clamped()
        # TODO: CRSF RC channels frame; never starve the real RX

    def healthy(self) -> bool:
        return self._ok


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
