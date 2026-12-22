"""Front-steered linear single-track model.

Body frame: x forward, y left; yaw rate and front road-wheel angle positive counter-clockwise.
State [vy, r], inputs delta [rad] and external yaw moment Mz [N m], measured output r.
`matrices` is the product model (v > 0). `historical_matrices` also evaluates negative speeds,
which the original study plotted; that is algebra only, not a model of reversing.
"""
from __future__ import annotations

import numpy as np

from .params import Config, Vehicle

C = np.array([[0.0, 1.0]])
STANDARD_GRAVITY = 9.80665


def disturbance_vector(p: Vehicle) -> np.ndarray:
    return np.array([[0.0], [1.0 / p.J]])


def stiffness_terms(p: Vehicle, mu: float = 1.0) -> tuple[float, float, float]:
    """alpha, beta, gamma. beta is a stiffness moment, not the body sideslip angle."""
    cf, cr = mu * p.cf, mu * p.cr
    return (cf + cr) / p.m, -cf * p.lf + cr * p.lr, (cf * p.lf**2 + cr * p.lr**2) / p.J


def _check_mu(mu: float) -> None:
    if not (np.isfinite(mu) and 0.0 < mu <= 1.0):
        raise ValueError(f"stiffness multiplier must be in (0, 1], got {mu}")


def historical_matrices(p: Vehicle, v: float, mu: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    _check_mu(mu)
    if not np.isfinite(v) or v == 0.0:
        raise ValueError("the model divides by speed: v = 0 is undefined")
    alpha, beta, gamma = stiffness_terms(p, mu)
    A = np.array([[-alpha / v, beta / (p.m * v) - v], [beta / (p.J * v), -gamma / v]])
    B = np.array([[mu * p.cf / p.m], [mu * p.cf * p.lf / p.J]])
    return A, B


def matrices(p: Vehicle, v: float, mu: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
    if not (np.isfinite(v) and v > 0.0):
        raise ValueError(f"forward speed must be positive, got {v}")
    return historical_matrices(p, v, mu)


def rhs_from_forces(p: Vehicle, x, delta: float, v: float, mu: float = 1.0, mz: float = 0.0) -> np.ndarray:
    """Newton-Euler from per-axle slip angles; independent of `matrices` and used to check it."""
    vy, r = x
    front_force = mu * p.cf * (delta - (vy + p.lf * r) / v)
    rear_force = mu * p.cr * (-(vy - p.lr * r) / v)
    return np.array([(front_force + rear_force) / p.m - v * r, (p.lf * front_force - p.lr * rear_force + mz) / p.J])


def signals(p: Vehicle, x: np.ndarray, delta, v: float, mz=0.0, mu: float = 1.0) -> dict:
    """Derived signals for state samples x of shape (n, 2)."""
    vy, r = x[:, 0], x[:, 1]
    delta = np.broadcast_to(delta, vy.shape)
    A, B = matrices(p, v, mu)
    vy_dot = x @ A[0] + B[0, 0] * delta
    return {
        "slip_front_rad": delta - (vy + p.lf * r) / v,
        "slip_rear_rad": -(vy - p.lr * r) / v,
        "sideslip_rad": np.arctan2(vy, v),
        "ay_mps2": vy_dot + v * r,
    }


def envelope_flags(cfg: Config, x: np.ndarray, delta, v: float, mu: float = 1.0) -> dict:
    """Which declared linear-model limits a trajectory exceeds. A warning, never a safety statement."""
    s = signals(cfg.vehicle, x, delta, v, mu=mu)
    slip = max(np.abs(s["slip_front_rad"]).max(), np.abs(s["slip_rear_rad"]).max())
    ay = np.abs(s["ay_mps2"]).max()
    env = cfg.envelope
    return {
        "speed_outside_range": bool(not env["v_min"] <= v <= env["v_max"]),
        "slip_exceeded": bool(np.degrees(slip) > env["slip_max"]),
        "ay_exceeded": bool(ay > env["ay_max_g"] * mu * STANDARD_GRAVITY),
        "max_slip_deg": float(np.degrees(slip)),
        "max_ay_mps2": float(ay),
    }
