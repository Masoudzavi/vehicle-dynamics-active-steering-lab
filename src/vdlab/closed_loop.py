"""Interconnection of plant and controller: state space, time response and metrics."""
from __future__ import annotations

import numpy as np

from .controllers import Controller
from .metrics import last_exit_time
from .model import STANDARD_GRAVITY, disturbance_vector, envelope_flags, matrices, signals
from .params import Config
from .simulate import simulate, time_grid


def assemble(cfg: Config, c: Controller, mu: float = 1.0):
    """State [x, xc]; inputs [reference, torque, yaw-measurement noise]."""
    A, B = matrices(cfg.vehicle, cfg.v, mu)
    F = disturbance_vector(cfg.vehicle)[:, 0]
    B1 = B[:, 0]
    n = c.order
    M = np.zeros((2 + n, 2 + n))
    M[:2, :2] = A + np.outer(B1, c.Dx)
    M[:2, 2:] = np.outer(B1, c.Cc)
    M[2:, :2] = c.Ax + np.outer(c.Bd, c.Dx)
    M[2:, 2:] = c.Ac + np.outer(c.Bd, c.Cc)
    N = np.zeros((2 + n, 3))
    N[:2, 0], N[2:, 0] = B1 * c.Dr, c.Br + c.Bd * c.Dr
    N[:2, 1] = F
    if c.knows_torque is not None:
        N[2:, 1] = c.knows_torque
    N[:2, 2] = B1 * c.Dx[1]
    N[2:, 2] = c.Ax[:, 1] + c.Bd * c.Dx[1]
    return M, N


def command(c: Controller, x: np.ndarray, xc: np.ndarray, ref, noise=0.0) -> np.ndarray:
    return xc @ c.Cc + x @ c.Dx + c.Dr * ref + c.Dx[1] * noise


def inputs(settings: dict) -> tuple[np.ndarray, np.ndarray]:
    t = time_grid(settings["horizon"], settings["dt"])
    torque = settings["torque"] * (t >= settings["torque_time"] - 1e-9)
    return t, np.column_stack([np.full_like(t, settings["reference"]), torque, np.zeros_like(t)])


def steady_state_error_pct(cfg: Config, c: Controller, settings: dict, mu: float = 1.0) -> float:
    """Error as t -> infinity under constant reference and torque; meaningful only if the loop is stable."""
    M, N = assemble(cfg, c, mu)
    r = -np.linalg.solve(M, N @ np.array([settings["reference"], settings["torque"], 0.0]))[1]
    return float(abs(r - settings["reference"]) / settings["reference"] * 100)


def run_linear(cfg: Config, c: Controller, settings: dict, mu: float = 1.0) -> dict:
    t, u = inputs(settings)
    M, N = assemble(cfg, c, mu)
    z = simulate(M, N, u, settings["dt"])
    x, xc = z[:, :2], z[:, 2:]
    delta = command(c, x, xc, u[:, 0])
    out = {"t_s": t, "r_ref_radps": u[:, 0], "torque_nm": u[:, 1], "vy_mps": x[:, 0], "r_radps": x[:, 1],
           "delta_cmd_rad": delta, "delta_rad": delta}
    if c.name.startswith("observer"):
        out["vy_hat_mps"], out["r_hat_radps"] = xc[:, 0], xc[:, 1]
    return out


def metrics(cfg: Config, run: dict, settings: dict, mu: float = 1.0) -> dict:
    t, r, delta = run["t_s"], run["r_radps"], run["delta_rad"]
    ref, band, onset = settings["reference"], settings["settling_band"], settings["torque_time"]
    x = np.column_stack([run["vy_mps"], r])
    flags = envelope_flags(cfg, x, delta, cfg.v, mu)
    derived = signals(cfg.vehicle, x, delta, cfg.v, mu=mu)
    pre, post = t < onset - 1e-9, t >= onset - 1e-9
    error = r - ref
    dt = t[1] - t[0]
    settled = last_exit_time(t[pre], error[pre], band * ref)
    recovered = last_exit_time(t[post], error[post], band * ref)
    saturated = np.abs(run["delta_cmd_rad"] - delta) > 1e-9
    limit = cfg.envelope
    outside = ((np.maximum(np.abs(derived["slip_front_rad"]), np.abs(derived["slip_rear_rad"]))
                > np.radians(limit["slip_max"])) | (np.abs(derived["ay_mps2"]) > limit["ay_max_g"] * mu * STANDARD_GRAVITY))
    nonzero = np.sign(delta[np.abs(delta) > 1e-5])
    return {
        "settling_s": settled,
        "tracking_overshoot_pct": float(max(0.0, (r[pre] - ref).max()) / ref * 100),
        "yaw_opposite_sign_pct": float(max(0.0, -r.min()) / ref * 100),
        "error_before_torque_pct": float(abs(error[pre][-1]) / ref * 100),
        "torque_peak_pct": float(np.abs(error[post]).max() / ref * 100),
        "recovery_s": None if recovered is None else max(0.0, recovered - onset),
        "final_error_pct": float(abs(error[-1]) / ref * 100),
        "peak_steer_deg": float(np.degrees(np.abs(delta).max())),
        # the command jumps at t = 0 when the reference steps; no actuator can follow that, so it is kept apart
        "initial_steer_step_deg": float(np.degrees(abs(delta[0]))),
        "peak_steer_rate_degps": float(np.degrees(np.abs(np.diff(delta)).max() / dt)),
        "rms_steer_deg": float(np.degrees(np.sqrt(np.mean(delta**2)))),
        "steer_sign_changes": int(np.count_nonzero(np.diff(nonzero))),
        "peak_ay_mps2": flags["max_ay_mps2"],
        "peak_slip_deg": flags["max_slip_deg"],
        "peak_sideslip_deg": float(np.degrees(np.abs(derived["sideslip_rad"]).max())),
        "envelope_exceeded": bool(flags["slip_exceeded"] or flags["ay_exceeded"]),
        "envelope_exceeded_s": float(outside.sum() * dt),
        "saturated_fraction": float(saturated.mean()),
        "not_settled": settled is None or recovered is None,
        "iae_tracking": float(np.abs(error[pre]).sum() * dt),
        "iae_disturbance": float(np.abs(error[post]).sum() * dt),
        "steer_total_variation_deg": float(np.degrees(np.abs(np.diff(delta)).sum() + abs(delta[0]))),
        "reference_inside_envelope": bool(cfg.v * ref <= cfg.envelope["ay_max_g"] * mu * STANDARD_GRAVITY),
    }
