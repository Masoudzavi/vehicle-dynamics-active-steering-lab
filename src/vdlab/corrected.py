"""Corrected, front-steer, v > 0 studies. Separate from the historical replay."""
from __future__ import annotations

import numpy as np
from scipy.optimize import brentq

from . import properties as pr
from .controllers import yaw_damping
from .metrics import inverse_response, step_metrics
from .model import envelope_flags, matrices
from .params import Config
from .simulate import simulate, time_grid


def step_study(cfg: Config, v: float, mu: float, command: float, k: float = 0.0,
               match: bool = False, t_end: float = 8.0, h: float = 1e-4) -> dict:
    A, B = matrices(cfg.vehicle, v, mu)
    Acl, Bcl, n = yaw_damping(A, B, k, match)
    t = time_grid(t_end, h)
    u = np.full((len(t), 1), command)
    x = simulate(Acl, Bcl, u, h)
    delta = n * command - k * x[:, 1]
    final = -np.linalg.solve(Acl, Bcl)[:, 0] * command
    out = {"v_mps": v, "mu": mu, "command_rad": command, "k_s": k, "command_scale": n,
           "zeta": pr.damping_ratio(Acl), "tau_modal_s": pr.modal_time_constant(Acl),
           "envelope": envelope_flags(cfg, x, delta, v, mu), "peak_steer_rad": float(np.abs(delta).max())}
    for index, name in ((0, "vy"), (1, "r")):
        metrics = step_metrics(t, x[:, index], float(final[index]))
        metrics["final"] = float(final[index])
        metrics["inverse_response"] = inverse_response(x[:, index], float(final[index]))
        out[name] = metrics
    return out


def overshoot_threshold_speed(cfg: Config, percent: float = 5.0, low: float = 10.0, high: float = 40.0) -> float:
    """Speed where the real yaw step (with its zero) first reaches the given overshoot."""
    def excess(v):
        return step_study(cfg, v, 1.0, 1.0, t_end=4.0, h=5e-4)["r"]["overshoot_pct"] - percent
    return float(brentq(excess, low, high))


def summary(cfg: Config) -> dict:
    p = cfg.vehicle
    A, B = matrices(p, cfg.v, cfg.mu)
    num_vy, num_r, den = pr.transfer_polynomials(A, B)
    vs = pr.singular_speed(p)
    icy = {"v": 15.0, "mu": 0.2}
    return {
        "nominal": {"A": A.tolist(), "B": B.ravel().tolist(),
                    "poles": [[z.real, z.imag] for z in sorted(np.linalg.eigvals(A), key=lambda z: z.imag)],
                    "num_vy": num_vy.tolist(), "num_r": num_r.tolist(), "den": den.tolist(),
                    "zeros_vy_r": list(pr.zeros(A, B)), "dc_vy_r": list(pr.steady_state_gains(A, B))},
        "structure": {"singular_speed_mps": vs, "pbh_margin_at_singular": pr.pbh_margin(*matrices(p, vs)),
                      "gramian": {str(v): pr.scaled_gramian(cfg, v) for v in (5.0, 15.0, 30.0, 60.0)}},
        "handling": {"understeer_gradient_rad_per_mps2": pr.understeer_gradient(p),
                     "understeer_gradient_deg_per_g": pr.understeer_gradient_deg_per_g(p),
                     "lateral_zero_crossing_mps": pr.lateral_zero_crossing_speed(p),
                     "yaw_gain_peak_speed_mps": float(np.sqrt(p.L / pr.understeer_gradient(p)))},
        "overshoot_5pct_speed_mps": overshoot_threshold_speed(cfg),
        "steps": {
            "course_step_nominal": step_study(cfg, cfg.v, 1.0, 0.05),
            "small_step_nominal": step_study(cfg, cfg.v, 1.0, 0.01),
            "icy_open": step_study(cfg, icy["v"], icy["mu"], 0.05),
            "icy_damped_same_command": step_study(cfg, icy["v"], icy["mu"], 0.05, cfg.k_yaw),
            "icy_damped_matched_gain": step_study(cfg, icy["v"], icy["mu"], 0.05, cfg.k_yaw, match=True),
            "nominal_damped_same_command": step_study(cfg, cfg.v, 1.0, 0.05, cfg.k_yaw),
            "nominal_damped_matched_gain": step_study(cfg, cfg.v, 1.0, 0.05, cfg.k_yaw, match=True),
        },
    }
