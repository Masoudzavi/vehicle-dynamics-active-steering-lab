"""Off-design evaluation: gains stay fixed at the 30 m/s nominal design while the plant changes."""
from __future__ import annotations

from dataclasses import replace

import numpy as np
from scipy.linalg import solve_discrete_lyapunov

from .closed_loop import assemble, metrics, run_linear, steady_state_error_pct
from .controllers import Controller
from .estimation import discretise
from .model import C, matrices
from .params import Config
from .simulate import zoh

VEHICLE_FIELDS = ("m", "J", "cf", "cr")


def variant(cfg: Config, v: float | None = None, **scale) -> Config:
    """Same configuration with scaled vehicle parameters (m, J, cf, cr) and/or another speed."""
    unknown = set(scale) - set(VEHICLE_FIELDS)
    if unknown:
        raise ValueError(f"unknown parameter(s): {sorted(unknown)}")
    changed = {k: getattr(cfg.vehicle, k) * s for k, s in scale.items()}
    return replace(cfg, vehicle=replace(cfg.vehicle, **changed), v=cfg.v if v is None else v)


def evaluate(cfg: Config, c: Controller, settings: dict, mu: float = 1.0) -> dict:
    """status: unstable | reference_outside_envelope | outside_envelope | valid.

    `mu` scales both axle cornering stiffnesses. It is not a friction coefficient or a tire law.
    """
    M, _ = assemble(cfg, c, mu)
    abscissa = float(np.linalg.eigvals(M).real.max())
    if abscissa >= -1e-9:
        return {"status": "unstable", "abscissa": abscissa}
    m = metrics(cfg, run_linear(cfg, c, settings, mu), settings, mu)
    m["steady_error_pct"] = steady_state_error_pct(cfg, c, settings, mu)
    m["abscissa"] = abscissa
    if not m["reference_inside_envelope"]:
        m["status"] = "reference_outside_envelope"
    elif m["envelope_exceeded"]:
        m["status"] = "outside_envelope"
    else:
        m["status"] = "valid"
    return m


def steering_noise_std(cfg: Config, c: Controller, Ts: float, noise_std: float, L=None):
    """Stationary steering standard deviation [rad] caused by yaw-sensor noise alone.

    Sampled controller. With L given, the sampled observer with that gain replaces the controller's
    internal observer. Returns None if the sampled loop is unstable. Laws that use the lateral
    velocity assume it is measured without noise and are not comparable here.
    """
    A, B = matrices(cfg.vehicle, cfg.v)
    Ad, Bd = zoh(A, B, Ts)
    n = c.order
    Dx, Cc = c.Dx, c.Cc
    if n == 0:
        Acd, Gx, Gu = np.zeros((0, 0)), np.zeros((0, 2)), np.zeros(0)
    elif L is None:
        Acd, G = zoh(c.Ac, np.column_stack([c.Ax, c.Br, c.Bd]), Ts)
        Gx, Gu = G[:, :2], G[:, 3]
    else:
        An, Bn, _, _ = discretise(cfg, Ts, 0.0)
        Acd = np.zeros((3, 3))
        Acd[:2, :2], Acd[2, 2] = An - np.outer(L, C[0]), 1.0
        Gx = np.zeros((3, 2))
        Gx[:2, 1], Gx[2, 1] = L, Ts
        Gu = np.array([Bn[0], Bn[1], 0.0])
    u_state = np.concatenate([Dx, Cc])
    u_noise = Dx[1]
    M = np.zeros((2 + n, 2 + n))
    M[:2, :2], M[2:, :2], M[2:, 2:] = Ad, Gx, Acd
    M += np.outer(np.concatenate([Bd[:, 0], Gu]), u_state)
    g = np.concatenate([Bd[:, 0], Gu]) * u_noise
    g[2:] += Gx[:, 1]
    if np.abs(np.linalg.eigvals(M)).max() >= 1 - 1e-9:
        return None
    P = solve_discrete_lyapunov(M, np.outer(g, g) * noise_std**2)
    return float(np.sqrt(max(0.0, u_state @ P @ u_state + (u_noise * noise_std) ** 2)))
