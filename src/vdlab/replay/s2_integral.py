"""Integral state feedback study (second script): explicit Euler, state logged after the update."""
from __future__ import annotations

import control as ct
import numpy as np
from scipy.optimize import brentq

from ..model import C, disturbance_vector
from ..simulate import simulate
from .common import grid, plant

REF, MZ, T_STEP, H = 0.05, 1000.0, 2.0, 1e-3


def design(cfg) -> dict:
    A, B = plant(cfg)
    tau = 1.0 / abs(np.linalg.eigvals(A)[0].real)
    real_pole = -1.2 / (tau * 1.2)
    A_aug = np.block([[A, np.zeros((2, 1))], [C, np.zeros((1, 1))]])
    B_aug = np.vstack([B, [[0.0]]])
    K = ct.place(A_aug, B_aug, [real_pole, 1.2 * real_pole, 5 * real_pole])
    K2 = ct.place(A, B, [real_pole, 1.2 * real_pole])
    prefilter = -1.0 / (C @ np.linalg.solve(A - B @ K2, B))[0, 0]
    return {"tau": tau, "K": np.atleast_2d(K), "K2": np.atleast_2d(K2), "Kr": float(prefilter)}


def euler_integral(cfg, K, mu=1.0, torque=False):
    A, B = plant(cfg, mu=mu)
    F = disturbance_vector(cfg.vehicle)[:, 0]
    t = grid(0, H, 5)
    x, xi = np.zeros(2), 0.0
    y, u = np.empty(len(t)), np.empty(len(t))
    for k, tk in enumerate(t):
        xi += (x[1] - REF) * H
        delta = -float(K[0, :2] @ x) - K[0, 2] * xi
        x = x + (A @ x + B[:, 0] * delta + F * (MZ if torque and tk >= T_STEP - 1e-12 else 0.0)) * H
        y[k], u[k] = x[1], delta
    return t, y, u


def euler_state_feedback(cfg, K2, Kr, torque=False):
    A, B = plant(cfg)
    F = disturbance_vector(cfg.vehicle)[:, 0]
    t = grid(0, H, 5)
    x = np.zeros(2)
    y, u = np.empty(len(t)), np.empty(len(t))
    for k, tk in enumerate(t):
        delta = float(-K2[0] @ x + Kr * REF)
        x = x + (A @ x + B[:, 0] * delta + F * (MZ if torque and tk >= T_STEP - 1e-12 else 0.0)) * H
        y[k], u[k] = x[1], delta
    return t, y, u


def euler_open(cfg, delta, torque=False):
    A, B = plant(cfg)
    F = disturbance_vector(cfg.vehicle)[:, 0]
    t = grid(0, H, 5)
    x, y = np.zeros(2), np.empty(len(t))
    for k, tk in enumerate(t):
        x = x + (A @ x + B[:, 0] * delta + F * (MZ if torque and tk >= T_STEP - 1e-12 else 0.0)) * H
        y[k] = x[1]
    return t, y


def _first_in_band(t, y):
    inside = np.abs(y - REF) < 0.02 * REF
    return float(t[inside.argmax()]) if inside.any() else None


def _exit_reentry(t, y):
    post = t >= T_STEP - 1e-12
    error = np.abs(y[post] - REF)
    outside = error > 0.02 * REF
    if not outside.any():
        return 0.0
    i = outside.argmax()
    back = error[i:] <= 0.02 * REF
    return float(t[post][i + back.argmax()] - T_STEP) if back.any() else None


def run(cfg) -> dict:
    d = design(cfg)
    K = d["K"]
    A, B = plant(cfg)
    data, printed = {}, {}
    printed["s2.open_tau"] = d["tau"]
    printed["s2.open_zeta"] = float(-np.linalg.eigvals(A)[0].real / abs(np.linalg.eigvals(A)[0]))
    printed.update({"s2.Kp": K[0, 0], "s2.Kw": K[0, 1], "s2.Ki": K[0, 2]})

    t, y_open = euler_open(cfg, np.radians(1.0))
    _, y_cl, u_cl = euler_integral(cfg, K)
    _, y_open_d = euler_open(cfg, 0.0, torque=True)
    _, y_cl_d, u_cl_d = euler_integral(cfg, K, torque=True)
    data["tracking"] = {"t_s": t, "r_open_1deg_radps": y_open, "r_closed_radps": y_cl, "delta_rad": u_cl}
    data["torque"] = {"t_s": t, "r_open_radps": y_open_d, "r_closed_radps": y_cl_d, "delta_rad": u_cl_d}

    for mu in (1.0, 0.7, 0.3):
        _, y, _ = euler_integral(cfg, K, mu)
        _, yd, _ = euler_integral(cfg, K, mu, torque=True)
        data[f"robust_mu{mu}"] = {"t_s": t, "r_tracking_radps": y, "r_torque_radps": yd}
        key = f"s2.mu{mu}"
        printed[f"{key}_settling"] = _first_in_band(t, y)
        printed[f"{key}_overshoot"] = float((y.max() - REF) / REF * 100)
        printed[f"{key}_dist_peak"] = float((yd[t >= T_STEP - 1e-12].max() - REF) / REF * 100)
        printed[f"{key}_recovery"] = _exit_reentry(t, yd)

    _, y2, u2 = euler_state_feedback(cfg, d["K2"], d["Kr"])
    _, y2d, _ = euler_state_feedback(cfg, d["K2"], d["Kr"], torque=True)
    data["two_controllers"] = {"t_s": t, "r_state_feedback_radps": y2, "r_integral_radps": y_cl,
                               "delta_state_feedback_rad": u2, "r_state_feedback_torque_radps": y2d,
                               "r_integral_torque_radps": y_cl_d}
    printed["s2.two_state_feedback_settling"] = _first_in_band(t, y2)
    printed["s2.two_state_feedback_offset"] = float(np.mean(REF - y2d[t >= 3 - 1e-12]))

    # margins of the script's approximate yaw-only loop; NOT the real loop
    loop = lambda w: (K[0, 1] + K[0, 2] / (1j * w)) * (C @ np.linalg.solve(1j * w * np.eye(2) - A, B))[0, 0]
    wc = brentq(lambda w: abs(loop(w)) - 1.0, 10, 80)
    printed["s2.approx_pm_deg"] = float(180 + np.degrees(np.angle(loop(wc))))
    printed["s2.approx_crossover"] = float(wc)

    # reference path: T_ref and 1 - T_ref
    A_cl = np.block([[A - B @ K[:, :2], -B * K[0, 2]], [C, np.zeros((1, 1))]])
    B_cl = np.array([0.0, 0.0, -1.0])
    w = np.logspace(-2, 3, 501)
    T = np.array([np.linalg.solve(1j * wi * np.eye(3) - A_cl, B_cl)[1] for wi in w])
    data["reference_frequency"] = {"w_radps": w, "T_abs": np.abs(T), "one_minus_T_abs": np.abs(1 - T)}
    step = grid(0, H, 5)
    data["exact_steps"] = {
        "t_s": step,
        "r_closed_ref_radps": simulate(A_cl, B_cl[:, None], np.full((len(step), 1), REF), H)[:, 1],
        "r_open_1deg_radps": simulate(A, B, np.full((len(step), 1), np.radians(1.0)), H)[:, 1]}
    return {"datasets": data, "printed": {k: float(v) for k, v in printed.items()}, "notes": [
        "Explicit Euler at 1 ms, state logged after the update but labelled with the current time.",
        "Settling is first entry into the band, not last exit.",
        "The open-loop comparison uses a 1 degree step against a 0.05 rad/s reference: not matched.",
        "The margins belong to an approximate loop that ignores the lateral-velocity gain."]}
