"""Tiny PID used by the pursuit controller."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PIDGains:
    kp: float = 0.6
    ki: float = 0.0
    kd: float = 0.05
    i_limit: float = 0.5
    out_limit: float = 1.0
    deadband: float = 0.02


class PID:
    def __init__(self, gains: PIDGains | None = None) -> None:
        self.gains = gains or PIDGains()
        self._integral = 0.0
        self._prev_error: float | None = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None

    def step(self, error: float, dt: float) -> float:
        g = self.gains
        if abs(error) < g.deadband:
            error = 0.0
        if dt <= 0:
            dt = 1e-3

        self._integral = max(-g.i_limit, min(g.i_limit, self._integral + error * dt))
        derivative = 0.0 if self._prev_error is None else (error - self._prev_error) / dt
        self._prev_error = error

        out = g.kp * error + g.ki * self._integral + g.kd * derivative
        return max(-g.out_limit, min(g.out_limit, out))
