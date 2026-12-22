"""Estimation study (third script). Front AND rear steering, unlike the other three.

Known defects, kept on purpose: a 5 rad/s reference (150 m/s^2), disturbances scaled to match a
figure, mixed innovation signs, and a noisy helper that diverges. Not a benchmark.
"""
from __future__ import annotations

import control as ct
import numpy as np

from ..model import C
from ..simulate import time_grid
from .common import plant

REF, H, T_END, SCALE = 5.0, 1e-3, 1.2, 2.7
KO = np.array([-3862.0, -89.0])
KW = np.array([0.105, -0.068])


def movmean(x: np.ndarray, width: int = 10) -> np.ndarray:
    """MATLAB movmean for an even width: 5 samples back, 4 forward, shrinking at the ends."""
    back, ahead = width // 2, width - width // 2 - 1
    return np.array([x[max(0, i - back): i + ahead + 1].mean() for i in range(len(x))])


def setup(cfg) -> dict:
    p = cfg.vehicle
    A, _ = plant(cfg)
    B = np.array([[p.cf / p.m, p.cr / p.m], [p.cf * p.lf / p.J, -p.cr * p.lr / p.J]])
    wo = 1.0 / (0.7 * 0.02)
    L = np.atleast_2d(ct.place(A.T, C.T, np.roots([1.0, 2 * 0.7 * wo, wo**2]))).T[:, 0]
    den = np.poly(A)
    wn, zeta = np.sqrt(den[2]), den[1] / (2 * np.sqrt(den[2]))
    # ASSUMPTION: lqr(A', C', V1, V2) with a scalar V1 means Q = V1*I. Needs a native MATLAB check.
    lqr_gain = np.atleast_2d(ct.lqr(A.T, C.T, 0.01**2 * np.eye(2), 0.1**2)[0])
    return {"A": A, "B": B, "L": L, "Kw_lqr": -lqr_gain[0],
            "gains_luenberger": (11.0, 64.0), "gains_wiener": (0.8 * 2 * zeta * wn, 0.8 * wn**2)}


def regulate(s, gains, observer_gain, d: float, bias_on_state: bool):
    """One deterministic run. bias_on_state=False adds d to both steering inputs instead."""
    A, B = s["A"], s["B"]
    kp, ki = gains
    t = time_grid(T_END, H)
    x, xh, integral = np.zeros(2), np.zeros(2), np.zeros(2)
    X, XH, U = (np.empty((len(t), 2)) for _ in range(3))
    for k in range(len(t)):
        y = x[1]
        error = xh - np.array([0.0, REF])
        integral = integral + error * H
        u = np.linalg.solve(B, -kp * error - ki * integral - A @ xh)
        bias = np.array([0.5 * d, 0.0]) if bias_on_state else np.zeros(2)
        u_applied = u if bias_on_state else u + d
        xh = xh + (A @ xh + B @ u_applied + bias + observer_gain * (y - xh[1])) * H
        x = x + (A @ x + B @ u_applied + bias) * H
        X[k], XH[k], U[k] = x, xh, u_applied
    return t, X, XH, U


def noisy_error_loop(s, seed: int = 1) -> dict:
    """Section with innovation y_hat - y: consistent with both hard-coded gains, so stable."""
    A = s["A"]
    rng = np.random.RandomState(seed)
    t = time_grid(T_END, H)
    x, xl, xw = np.array([0.0, -2.5]), np.zeros(2), np.zeros(2)
    eL, eW = np.empty(len(t)), np.empty(len(t))
    for k in range(len(t)):
        y = x[1] + 0.1 * rng.randn()
        xl = xl + (A @ xl + KO * (xl[1] - y)) * H
        xw = xw + (A @ xw + KW * (xw[1] - y)) * H
        x = x + (A @ x) * H + np.array([0.0, 1.0]) * 0.01 * rng.randn() * np.sqrt(H)
        eL[k], eW[k] = xl[1] - x[1], xw[1] - x[1]
    return {"t_s": t, "er_luenberger_radps": eL, "er_wiener_radps": eW}


def noisy_helper(s, gains, observer_gain, seed: int = 1):
    """The script's helper: innovation y - y_hat with the same hard-coded gain."""
    A, B = s["A"], s["B"]
    kp, ki = gains
    rng = np.random.RandomState(seed)
    t = time_grid(T_END, H)
    x, xh, integral = np.zeros(2), np.zeros(2), np.zeros(2)
    out = np.empty((len(t), 2))
    for k in range(len(t)):
        error = xh - np.array([0.0, REF])
        integral = integral + error * H
        u = np.linalg.solve(B, -kp * error - ki * integral - A @ xh)
        x = x + (A @ x + B @ u) * H + np.array([0.0, 1.0]) * np.sqrt(0.012) * rng.randn() * np.sqrt(H)
        y = x[1] + np.sqrt(0.12) * rng.randn()
        xh = xh + (A @ xh + B @ u + observer_gain * (y - xh[1])) * H
        out[k] = xh
    return t, out


def run(cfg) -> dict:
    s = setup(cfg)
    data = {}
    levels = (0.0, 0.15, 1.0)
    lu, wi = {"t_s": None}, {"t_s": None}
    for level in levels:
        d = level * SCALE
        t, _, xh, u = regulate(s, s["gains_luenberger"], s["L"], d, bias_on_state=False)
        lu.update({"t_s": t, f"vy_hat_d{level}": xh[:, 0], f"r_error_d{level}": xh[:, 1] - REF,
                   f"front_steer_d{level}": u[:, 0]})
        t, _, xh, _ = regulate(s, s["gains_wiener"], s["Kw_lqr"], d, bias_on_state=True)
        wi.update({"t_s": t, f"vy_hat_d{level}": xh[:, 0], f"r_error_d{level}": xh[:, 1] - REF,
                   f"vy_hat_smoothed_d{level}": movmean(xh[:, 0]),
                   f"r_error_smoothed_d{level}": movmean(xh[:, 1] - REF)})
    data["regulation_luenberger"], data["regulation_wiener"] = lu, wi
    data["noisy_error_unverified_noise"] = noisy_error_loop(s)
    t, diverging = noisy_helper(s, s["gains_luenberger"], KO)
    _, bounded = noisy_helper(s, s["gains_wiener"], KW)
    data["noisy_estimates_unverified_noise"] = {
        "t_s": t, "vy_hat_luenberger": diverging[:, 0], "r_hat_luenberger": diverging[:, 1],
        "vy_hat_wiener": bounded[:, 0], "r_hat_wiener": bounded[:, 1]}
    return {"datasets": data, "printed": {}, "notes": [
        "The script prints no numbers, so it has no numeric gates.",
        "Noisy runs use NumPy noise; MATLAB's rng(1) normal stream is not reproduced.",
        "The noisy Luenberger helper diverges with the saved gain and sign.",
        "Estimation error in the deterministic runs is zero by construction.",
        "The LQR observer gain assumes a scalar Q expands to Q*I (unverified in MATLAB)."]}
