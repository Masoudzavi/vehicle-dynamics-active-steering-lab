"""Practical variant: sampled controller driving a steering actuator with angle and rate limits.

The limits are assumptions, not data for any vehicle. Anti-windup is conditional integration: the
error integrator is held while the command is limited and integrating would push it further.
Gains are the ones designed for the unlimited loop; nothing is retuned.
"""
from __future__ import annotations

import numpy as np

from .closed_loop import inputs
from .controllers import Controller
from .model import disturbance_vector, matrices
from .params import Config
from .simulate import zoh


def run_sampled(cfg: Config, c: Controller, settings: dict, mu: float = 1.0, angle: float = np.inf,
                rate: float = np.inf, anti_windup: bool = True, observer_input: str = "applied") -> dict:
    """angle [rad], rate [rad/s]. The command is computed at each sample and held.

    observer_input: what the controller's internal model is fed, the "applied" steering (assumes the
    actuator position is measured) or the "command".
    """
    if observer_input not in ("applied", "command"):
        raise ValueError("observer_input must be 'applied' or 'command'")
    A, B = matrices(cfg.vehicle, cfg.v, mu)
    F = disturbance_vector(cfg.vehicle)
    t, u = inputs(settings)
    h = settings["dt"]
    Ad, Bd = zoh(A, np.hstack([B, F]), h)
    n = c.order
    torque_column = c.knows_torque if c.knows_torque is not None else np.zeros(n)
    if n:
        Acd, Gd = zoh(c.Ac, np.column_stack([c.Ax, c.Br, c.Bd, torque_column]), h)
    x, xc, previous = np.zeros(2), np.zeros(n), 0.0
    states = np.empty((len(t), n))
    out = {name: np.empty(len(t)) for name in ("vy_mps", "r_radps", "delta_cmd_rad", "delta_rad", "integrator")}
    for k in range(len(t)):
        ref, torque = u[k, 0], u[k, 1]
        states[k] = xc
        wanted = float(xc @ c.Cc + x @ c.Dx + c.Dr * ref)
        clipped = min(max(wanted, -angle), angle)
        applied = min(max(clipped, previous - rate * h), previous + rate * h)
        out["vy_mps"][k], out["r_radps"][k] = x
        out["delta_cmd_rad"][k], out["delta_rad"][k] = wanted, applied
        out["integrator"][k] = xc[c.integrator] if c.integrator is not None else 0.0
        if n:
            drive = np.concatenate([x, [ref, applied if observer_input == "applied" else wanted, torque]])
            next_xc = Acd @ xc + Gd @ drive
            i = c.integrator
            if anti_windup and i is not None and abs(wanted - applied) > 1e-12:
                if (next_xc[i] - xc[i]) * c.Cc[i] * (wanted - applied) > 0:
                    next_xc[i] = xc[i]
            xc = next_xc
        x = Ad @ x + Bd @ np.array([applied, torque])
        previous = applied
    if c.name.startswith("observer"):
        out["vy_hat_mps"], out["r_hat_radps"] = states[:, 0], states[:, 1]
    return {"t_s": t, "r_ref_radps": u[:, 0], "torque_nm": u[:, 1], **out}
