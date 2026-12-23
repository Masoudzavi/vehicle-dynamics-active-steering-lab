"""Structural, modal and handling properties of the single-track model."""
from __future__ import annotations

import numpy as np
from scipy.linalg import expm
from scipy.optimize import brentq

from .model import C, STANDARD_GRAVITY, historical_matrices, matrices
from .params import Config, Vehicle


def reachability_determinant(A: np.ndarray, B: np.ndarray) -> float:
    b1, b2 = B[0, 0], B[1, 0]
    return float(A[1, 0] * b1**2 + (A[1, 1] - A[0, 0]) * b1 * b2 - A[0, 1] * b2**2)


def singular_speed(p: Vehicle, mu: float = 1.0) -> float:
    """Positive speed where steering cannot reach both states. det = c1*v + c2/v."""
    d1 = reachability_determinant(*matrices(p, 1.0, mu))
    d2 = reachability_determinant(*matrices(p, 2.0, mu))
    c2 = (d1 - d2 / 2.0) * 4.0 / 3.0
    c1 = d1 - c2
    if -c2 / c1 <= 0:
        raise ValueError("no positive singular speed for these parameters")
    return float(np.sqrt(-c2 / c1))


def pbh_margin(A: np.ndarray, B: np.ndarray) -> float:
    """Smallest singular value of [A - lambda I, B] over the eigenvalues; zero means unreachable."""
    n = A.shape[0]
    return float(min(np.linalg.svd(np.hstack([A - z * np.eye(n), B]), compute_uv=False)[-1]
                     for z in np.linalg.eigvals(A)))


def observability_determinant(A: np.ndarray) -> float:
    return float(np.linalg.det(np.vstack([C, C @ A])))


def scaled_gramian(cfg: Config, v: float, mu: float = 1.0) -> dict:
    """Finite-horizon reachability Gramian in declared units, so that conditioning means something."""
    A, B = matrices(cfg.vehicle, v, mu)
    g = cfg.gramian
    S = np.diag([g["vy"], g["r"]])
    a, b = np.linalg.solve(S, A @ S), np.linalg.solve(S, B) * g["delta"]
    # Van Loan over a short step, then doubled: over the whole horizon the block mixes e^+40 with e^-40 at low
    # speed, and the digits that survive depend on the processor.
    doublings = max(0, int(np.ceil(np.log2(np.abs(a).sum(axis=1).max() * g["T"] / 0.5))))
    E = expm(np.block([[a, b @ b.T], [np.zeros((2, 2)), -a.T]]) * (g["T"] / 2**doublings))
    step = E[:2, :2]
    W = E[:2, 2:] @ step.T
    for _ in range(doublings):
        W = W + step @ W @ step.T
        step = step @ step
    low, high = np.linalg.eigvalsh((W + W.T) / 2.0)
    return {"min_eig": float(low), "cond": float(high / low) if low > 0 else float("inf")}


def damping_ratio(A: np.ndarray) -> float:
    """-tr/(2 sqrt(det)) of a stable 2x2 system; above 1 means two distinct real poles."""
    det = np.linalg.det(A)
    if det <= 0:
        raise ValueError("damping ratio is undefined: determinant is not positive")
    return float(-np.trace(A) / (2.0 * np.sqrt(det)))


def modal_time_constant(A: np.ndarray) -> float:
    """1/|Re| of the slowest pole. A modal quantity, not a measured settling time."""
    slowest = max(np.linalg.eigvals(A).real)
    if slowest >= 0:
        raise ValueError("no decay: the system is not asymptotically stable")
    return float(-1.0 / slowest)


def steady_state_gains(A: np.ndarray, B: np.ndarray) -> tuple[float, float]:
    """(vy, r) per unit steering angle."""
    x = -np.linalg.solve(A, B)
    return float(x[0, 0]), float(x[1, 0])


def transfer_polynomials(A: np.ndarray, B: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Numerators of vy/delta and r/delta and the common denominator."""
    den = np.array([1.0, -np.trace(A), np.linalg.det(A)])
    num_vy = np.array([B[0, 0], A[0, 1] * B[1, 0] - A[1, 1] * B[0, 0]])
    num_r = np.array([B[1, 0], A[1, 0] * B[0, 0] - A[0, 0] * B[1, 0]])
    return num_vy, num_r, den


def zeros(A: np.ndarray, B: np.ndarray) -> tuple[float, float]:
    """(zero of vy/delta, zero of r/delta)."""
    num_vy, num_r, _ = transfer_polynomials(A, B)
    return float(-num_vy[1] / num_vy[0]), float(-num_r[1] / num_r[0])


def lateral_zero_crossing_speed(p: Vehicle, mu: float = 1.0) -> float:
    """Speed where the steady lateral velocity changes sign. Not a handling boundary."""
    return float(brentq(lambda v: steady_state_gains(*matrices(p, v, mu))[0], 1.0, 200.0))


def understeer_gradient(p: Vehicle) -> float:
    """rad per m/s^2; positive means understeer. Divide by mu for scaled stiffness."""
    return float(p.m / p.L * (p.lr / p.cf - p.lf / p.cr))


def understeer_gradient_deg_per_g(p: Vehicle) -> float:
    return float(np.degrees(understeer_gradient(p) * STANDARD_GRAVITY))


def yaw_gain_from_gradient(p: Vehicle, v: float, mu: float = 1.0) -> float:
    return float(v / (p.L + understeer_gradient(p) / mu * v**2))


def stability_map(p: Vehicle, speeds, mus) -> dict:
    """Damping and slowest decay on a grid. Cells outside v > 0 are NaN and stay NaN."""
    zeta = np.full((len(mus), len(speeds)), np.nan)
    tau = np.full_like(zeta, np.nan)
    for i, mu in enumerate(mus):
        for j, v in enumerate(speeds):
            if v <= 0:
                continue
            A, _ = historical_matrices(p, v, mu)
            zeta[i, j], tau[i, j] = damping_ratio(A), modal_time_constant(A)
    return {"zeta": zeta, "tau_s": tau}
