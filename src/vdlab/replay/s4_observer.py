"""Observer-based integral control (fourth script): 10 ms grid, inputs held over each sample."""
from __future__ import annotations

import control as ct
import numpy as np

from ..metrics import last_exit_time
from ..model import C, disturbance_vector
from ..simulate import simulate
from .common import grid, plant

REF, MZ, T_STEP, H = 0.05, 1000.0, 2.0, 0.01
POLES, OBSERVER_POLES = (-5.576, -6.691, -27.88), (-50.0, -60.0)


def design(cfg) -> dict:
    A, B = plant(cfg)
    A_aug = np.block([[A, np.zeros((2, 1))], [C, np.zeros((1, 1))]])
    B_aug = np.vstack([B, [[0.0]]])
    K = np.atleast_2d(ct.place(A_aug, B_aug, POLES))
    L = np.atleast_2d(ct.place(A.T, C.T, OBSERVER_POLES)).T
    return {"A": A, "B": B, "F": disturbance_vector(cfg.vehicle), "K": K, "L": L, "A_aug": A_aug, "B_aug": B_aug}


def closed_loop(d):
    """State [x, x_hat, integral of estimated yaw]; the observer is told the true torque."""
    A, B, F, K, L = d["A"], d["B"], d["F"], d["K"], d["L"]
    Kx, Ki = K[:, :2], K[:, 2:]
    M = np.block([[A, -B @ Kx, -B @ Ki],
                  [L @ C, A - L @ C - B @ Kx, -B @ Ki],
                  [np.zeros((1, 2)), C, np.zeros((1, 1))]])
    N = np.block([[np.zeros((2, 1)), F], [np.zeros((2, 1)), F], [-np.ones((1, 1)), np.zeros((1, 1))]])
    return M, N


def run(cfg) -> dict:
    d = design(cfg)
    K, L, A, B = d["K"], d["L"], d["A"], d["B"]
    t = grid(0, H, 5)
    post = t >= T_STEP - 1e-9
    u = np.column_stack([np.full_like(t, REF), MZ * post])
    M, N = closed_loop(d)
    x = simulate(M, N, u, H)
    r, delta = x[:, 1], (-K @ x[:, 2:].T)[0]
    ideal = simulate(d["A_aug"] - d["B_aug"] @ K,
                     np.block([[np.zeros((2, 1)), d["F"]], [-np.ones((1, 1)), np.zeros((1, 1))]]), u, H)
    data = {"response": {"t_s": t, "r_observer_radps": r, "r_state_feedback_radps": ideal[:, 1],
                         "delta_observer_rad": delta, "delta_state_feedback_rad": (-K @ ideal.T)[0],
                         "vy_true_mps": x[:, 0], "vy_hat_mps": x[:, 2]}}

    pre = ~post
    error = r[post] - REF
    printed = {
        "s4.Kp": K[0, 0], "s4.Kw": K[0, 1], "s4.Ki": K[0, 2], "s4.L1": L[0, 0], "s4.L2": L[1, 0],
        "s4.settling": last_exit_time(t[pre], r[pre] - REF, 0.02 * REF, interpolate=True),
        "s4.dist_peak": float(np.abs(error).max() / REF * 100),
        "s4.recovery_as_coded": float(t[post][np.argmax(np.abs(error) < 0.02 * REF)] - T_STEP),
        "s4.peak_steer_deg": float(np.degrees(np.abs(delta).max())),
    }

    A_comp = np.block([[A - L @ C - B @ K[:, :2], -B @ K[:, 2:]], [C, np.zeros((1, 1))]])
    B_comp = np.vstack([L, [[0.0]]])
    C_comp = -K
    A_cl = d["A_aug"] - d["B_aug"] @ K
    w = np.logspace(-2, 3, 501)
    plant_tf = np.array([(C @ np.linalg.solve(1j * wi * np.eye(2) - A, B))[0, 0] for wi in w])
    comp = np.array([(C_comp @ np.linalg.solve(1j * wi * np.eye(3) - A_comp, B_comp))[0, 0] for wi in w])
    ideal_T = np.array([np.linalg.solve(1j * wi * np.eye(3) - A_cl, np.array([0.0, 0.0, -1.0]))[1] for wi in w])
    data["sensitivity_as_coded_wrong_sign"] = {
        "w_radps": w, "S_observer_abs": np.abs(1 / (1 + plant_tf * comp)),
        "one_minus_T_state_feedback_abs": np.abs(1 - ideal_T)}
    return {"datasets": data, "printed": {k: float(v) for k, v in printed.items()}, "notes": [
        "Recovery as coded takes the first in-band sample after the torque step and so prints 0.",
        "The observer receives the true disturbance torque.",
        "The plotted observer sensitivity closes the loop with the wrong sign.",
        "Hold method of MATLAB lsim for the torque step is inferred, not verified."]}
