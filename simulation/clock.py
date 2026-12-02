"""Deterministic virtual simulation clock for repeatable ECU & protocol execution."""

from __future__ import annotations


class SimulationClock:
    """Monotonic millisecond clock stepped explicitly by tests or the simulation loop."""

    def __init__(self, start_ms: float = 0.0) -> None:
        self._now_ms: float = float(start_ms)

    @property
    def now_ms(self) -> float:
        return self._now_ms

    @property
    def now_s(self) -> float:
        return self._now_ms / 1000.0

    def step(self, dt_ms: float) -> float:
        """Advance clock by `dt_ms` (must be >= 0) and return new time in ms."""
        if dt_ms < 0:
            raise ValueError(f"Clock step dt_ms must be non-negative, got {dt_ms}")
        self._now_ms += float(dt_ms)
        return self._now_ms

    def reset(self, start_ms: float = 0.0) -> None:
        """Reset clock back to `start_ms`."""
        self._now_ms = float(start_ms)
