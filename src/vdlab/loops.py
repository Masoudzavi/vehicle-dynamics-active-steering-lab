"""Loop analysis with the loop broken at the steering actuator.

command = H(s) x, x = P(s) delta. With negative-feedback convention the return ratio is
L(s) = -H(s) P(s); H already carries the controller's sign. The controller's own use of the steering
signal (the observer input) is closed inside H.
"""
from __future__ import annotations

import numpy as np

from .closed_loop import assemble
from .controllers import Controller
from .model import matrices
from .params import Config


def return_ratio(cfg: Config, c: Controller, w: np.ndarray, mu: float = 1.0) -> np.ndarray:
    A, B = matrices(cfg.vehicle, cfg.v, mu)
    Ac = c.Ac + np.outer(c.Bd, c.Cc)
    By = c.Ax + np.outer(c.Bd, c.Dx)
    out = np.empty(len(w), dtype=complex)
    for k, wk in enumerate(w):
        s = 1j * wk
        P = np.linalg.solve(s * np.eye(2) - A, B)[:, 0]
        H = c.Dx.astype(complex)
        if c.order:
            H = H + c.Cc @ np.linalg.solve(s * np.eye(c.order) - Ac, By)
        out[k] = -(H @ P)
    return out


def stable_with_gain(cfg: Config, c: Controller, gain: float, mu: float = 1.0) -> bool:
    """Closed loop when the actuator delivers gain * command; the controller still sees the command."""
    A, B = matrices(cfg.vehicle, cfg.v, mu)
    B1 = B[:, 0]
    M = np.block([[A + gain * np.outer(B1, c.Dx), gain * np.outer(B1, c.Cc)],
                  [c.Ax + np.outer(c.Bd, c.Dx), c.Ac + np.outer(c.Bd, c.Cc)]])
    return bool(np.linalg.eigvals(M).real.max() < -1e-9)


def gain_margin_range(cfg: Config, c: Controller, mu: float = 1.0, limit: float = 1e3) -> dict:
    """Actuator gain interval around 1 that keeps the loop stable; None where no bound below the limit."""
    out = {}
    for name, end in (("lower", 1.0 / limit), ("upper", limit)):
        grid = np.geomspace(1.0, end, 400)
        bad = next((i for i, g in enumerate(grid) if not stable_with_gain(cfg, c, g, mu)), None)
        if bad is None:
            out[name] = None
            continue
        good, fail = grid[bad - 1], grid[bad]
        for _ in range(50):
            middle = np.sqrt(good * fail)
            good, fail = (middle, fail) if stable_with_gain(cfg, c, middle, mu) else (good, middle)
        out[name] = float(good)
    return out


def analyse(cfg: Config, c: Controller, mu: float = 1.0) -> dict:
    """Poles, and margins when there is a loop at all."""
    M, _ = assemble(cfg, c, mu)
    poles = sorted(np.linalg.eigvals(M), key=lambda z: (z.real, z.imag))
    result = {"poles": [[float(z.real), float(z.imag)] for z in poles],
              "stable": bool(max(z.real for z in poles) < 0), "has_loop": False}
    w = np.logspace(-2, 4, 20001)
    L = return_ratio(cfg, c, w, mu)
    if np.abs(L).max() == 0 or not result["stable"]:
        return result
    magnitude = np.abs(L)
    crossings = []
    for i in np.flatnonzero(np.diff(np.sign(magnitude - 1.0)) != 0):
        f = (1.0 - magnitude[i]) / (magnitude[i + 1] - magnitude[i])
        wc = w[i] + f * (w[i + 1] - w[i])
        value = return_ratio(cfg, c, np.array([wc]), mu)[0]
        margin = np.degrees(np.angle(-value))
        crossings.append({"w_radps": float(wc), "phase_margin_deg": float(margin)})
    delays = [np.radians(x["phase_margin_deg"]) / x["w_radps"] for x in crossings if x["phase_margin_deg"] > 0]
    result.update({"has_loop": True, "sensitivity_peak": float((1.0 / np.abs(1.0 + L)).max()),
                   "crossovers": crossings, "delay_margin_s": float(min(delays)) if delays else None,
                   "gain_range": gain_margin_range(cfg, c, mu)})
    return result


def channels(cfg: Config, c: Controller, w: np.ndarray, mu: float = 1.0) -> dict:
    """Closed-loop magnitudes: reference, yaw torque and yaw-sensor noise to yaw rate and steering."""
    M, N = assemble(cfg, c, mu)
    n = c.order
    out = {key: np.empty(len(w)) for key in
           ("r_per_ref", "r_per_torque", "r_per_noise", "delta_per_ref", "delta_per_noise")}
    for k, wk in enumerate(w):
        z = np.linalg.solve(1j * wk * np.eye(2 + n) - M, N.astype(complex))
        row = np.concatenate([c.Dx, c.Cc]).astype(complex)
        delta = row @ z + np.array([c.Dr, 0.0, c.Dx[1]])
        out["r_per_ref"][k], out["r_per_torque"][k], out["r_per_noise"][k] = np.abs(z[1])
        out["delta_per_ref"][k], out["delta_per_noise"][k] = abs(delta[0]), abs(delta[2])
    return {"w_radps": w, **out}
