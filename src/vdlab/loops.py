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


def _controller_side(c: Controller, observer_input: str):
    """Controller matrices with its own steering input resolved.

    "command": the controller is fed what it commanded, so that path stays inside H.
    "applied": it is fed the measured actuator output, which lies on the plant side of the break.
    """
    if observer_input not in ("command", "applied"):
        raise ValueError("observer_input must be 'command' or 'applied'")
    if observer_input == "command":
        return c.Ac + np.outer(c.Bd, c.Cc), c.Ax + np.outer(c.Bd, c.Dx), np.zeros(c.order)
    return c.Ac, c.Ax, c.Bd


def return_ratio(cfg: Config, c: Controller, w: np.ndarray, mu: float = 1.0,
                 observer_input: str = "command") -> np.ndarray:
    A, B = matrices(cfg.vehicle, cfg.v, mu)
    Ac, By, Bu = _controller_side(c, observer_input)
    s = 1j * np.asarray(w, dtype=float)[:, None, None]
    P = np.linalg.solve(s * np.eye(2) - A, np.broadcast_to(B.astype(complex), (len(w), 2, 1)))[..., 0]
    command = P @ c.Dx
    if c.order:  # the controller is driven by the state through By and by the steering through Bu
        drive = P @ By.T + Bu
        inner = np.linalg.solve(s * np.eye(c.order) - Ac, drive[..., None].astype(complex))[..., 0]
        command = command + inner @ c.Cc
    return -command


def stable_with_gain(cfg: Config, c: Controller, gain: float, mu: float = 1.0,
                     observer_input: str = "command") -> bool:
    """Closed loop when the actuator delivers gain * command."""
    A, B = matrices(cfg.vehicle, cfg.v, mu)
    B1 = B[:, 0]
    Ac, By, Bu = _controller_side(c, observer_input)
    M = np.block([[A + gain * np.outer(B1, c.Dx), gain * np.outer(B1, c.Cc)],
                  [By + gain * np.outer(Bu, c.Dx), Ac + gain * np.outer(Bu, c.Cc)]])
    return bool(np.linalg.eigvals(M).real.max() < -1e-9)


def gain_margin_range(cfg: Config, c: Controller, mu: float = 1.0, limit: float = 1e3,
                      observer_input: str = "command") -> dict:
    """Actuator gain interval around 1 that keeps the loop stable; None where no bound below the limit."""
    out = {}
    for name, end in (("lower", 1.0 / limit), ("upper", limit)):
        grid = np.geomspace(1.0, end, 400)
        bad = next((i for i, g in enumerate(grid) if not stable_with_gain(cfg, c, g, mu, observer_input)), None)
        if bad is None:
            out[name] = None
            continue
        good, fail = grid[bad - 1], grid[bad]
        for _ in range(50):
            middle = np.sqrt(good * fail)
            good, fail = (middle, fail) if stable_with_gain(cfg, c, middle, mu, observer_input) else (good, middle)
        out[name] = float(good)
    return out


def analyse(cfg: Config, c: Controller, mu: float = 1.0, observer_input: str = "command") -> dict:
    """Poles, and margins when there is a loop at all."""
    M, _ = assemble(cfg, c, mu)
    poles = sorted(np.linalg.eigvals(M), key=lambda z: (z.real, z.imag))
    result = {"poles": [[float(z.real), float(z.imag)] for z in poles],
              "stable": bool(max(z.real for z in poles) < 0), "has_loop": False}
    w = np.logspace(-2, 4, 20001)
    L = return_ratio(cfg, c, w, mu, observer_input)
    if np.abs(L).max() == 0 or not result["stable"]:
        return result
    magnitude = np.abs(L)
    crossings = []
    for i in np.flatnonzero(np.diff(np.sign(magnitude - 1.0)) != 0):
        f = (1.0 - magnitude[i]) / (magnitude[i + 1] - magnitude[i])
        wc = w[i] + f * (w[i + 1] - w[i])
        value = return_ratio(cfg, c, np.array([wc]), mu, observer_input)[0]
        margin = np.degrees(np.angle(-value))
        crossings.append({"w_radps": float(wc), "phase_margin_deg": float(margin)})
    delays = [np.radians(x["phase_margin_deg"]) / x["w_radps"] for x in crossings if x["phase_margin_deg"] > 0]
    result.update({"has_loop": True, "sensitivity_peak": float((1.0 / np.abs(1.0 + L)).max()),
                   "crossovers": crossings, "delay_margin_s": float(min(delays)) if delays else None,
                   "gain_range": gain_margin_range(cfg, c, mu, observer_input=observer_input)})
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
