"""Response metrics. A quantity that is undefined or not reached is None, never a filler number."""
from __future__ import annotations

import numpy as np


def last_exit_time(t: np.ndarray, error: np.ndarray, band: float, interpolate: bool = False):
    """First time after which |error| stays within band; None if it is outside at the end."""
    outside = np.flatnonzero(np.abs(error) > band)
    if outside.size == 0:
        return float(t[0])
    i = outside[-1]
    if i == len(t) - 1:
        return None
    if not interpolate:
        return float(t[i + 1])
    a, b = abs(error[i]), abs(error[i + 1])
    return float(t[i] + (a - band) / (a - b) * (t[i + 1] - t[i]))


def step_metrics(t: np.ndarray, y: np.ndarray, final: float, band: float = 0.02) -> dict:
    """10-90 % rise, last-exit settling, overshoot and peak for a response from rest to `final`."""
    if final == 0.0 or not np.isfinite(final):
        return {key: None for key in ("rise_time", "settling_time", "overshoot_pct", "peak", "peak_time")}
    signed = y * np.sign(final)
    size = abs(final)
    reached_low, reached_high = signed >= 0.1 * size, signed >= 0.9 * size
    rise = float(t[reached_high.argmax()] - t[reached_low.argmax()]) if reached_high.any() else None
    k = int(signed.argmax())
    return {
        "rise_time": rise,
        "settling_time": last_exit_time(t, y - final, band * size, interpolate=True),
        "overshoot_pct": float(max(0.0, 100.0 * (signed[k] - size) / size)),
        "peak": float(signed[k]),
        # without a peak beyond the final value, the largest sample of a flat tail is decided by rounding
        "peak_time": float(t[k]) if signed[k] > size * (1.0 + 1e-6) else None,
    }


def inverse_response(y: np.ndarray, final: float) -> float:
    """Largest excursion against the direction of the final value, in output units."""
    return float(max(0.0, -(y * np.sign(final)).min()))
