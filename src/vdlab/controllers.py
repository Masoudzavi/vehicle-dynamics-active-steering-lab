"""Steering controllers in one common linear form.

    command = Cc xc + Dx x + Dr ref
    xc'     = Ac xc + Ax x + Br ref + Bd applied_steer

x is the plant state [vy, r]. A controller that only measures yaw rate has a zero first column in
Ax and Dx. `needs_vy` marks ideal laws that assume the lateral velocity is measured.
"""
from __future__ import annotations

from dataclasses import dataclass

import control as ct
import numpy as np

from .model import C, matrices
from .params import Config
from .properties import steady_state_gains


@dataclass(frozen=True)
class Controller:
    name: str
    label: str
    Ac: np.ndarray
    Ax: np.ndarray
    Br: np.ndarray
    Bd: np.ndarray
    Cc: np.ndarray
    Dx: np.ndarray
    Dr: float
    needs_vy: bool = False
    integrator: int | None = None  # index of the error integrator in xc
    knows_torque: np.ndarray | None = None  # torque input column, only for the historical variant

    @property
    def order(self) -> int:
        return self.Ac.shape[0]


def _static(name, label, Dx, Dr, needs_vy=False):
    empty = np.zeros((0, 0))
    return Controller(name, label, empty, np.zeros((0, 2)), np.zeros(0), np.zeros(0), np.zeros(0),
                      np.asarray(Dx, float), float(Dr), needs_vy)


def yaw_damping(A: np.ndarray, B: np.ndarray, k: float, match_open_loop_gain: bool = False):
    """delta = n * command - k * r. With matching, n restores the open-loop steady yaw rate."""
    Acl = A - k * B @ C
    n = 1.0
    if match_open_loop_gain:
        n = steady_state_gains(A, B)[1] / steady_state_gains(Acl, B)[1]
    return Acl, B * n, float(n)


def pi_integral_gain(A: np.ndarray, B: np.ndarray, kp: float, pole: float) -> float:
    """ki that puts one closed-loop pole of the yaw-only PI loop at s = pole."""
    a1, a0 = -np.trace(A), np.linalg.det(A)
    b1, b0 = B[1, 0], A[1, 0] * B[0, 0] - A[0, 0] * B[1, 0]
    s = pole
    return float(-(s**3 + (a1 + b1 * kp) * s**2 + (a0 + b0 * kp) * s) / (b1 * s + b0))


def design(cfg: Config, settings: dict) -> dict:
    """All gains come from the nominal plant; robustness runs reuse them unchanged."""
    A, B = matrices(cfg.vehicle, cfg.v, cfg.mu)
    real_part = float(np.linalg.eigvals(A)[0].real)
    poles = [real_part * f for f in settings["pole_factors"]]
    A_aug = np.block([[A, np.zeros((2, 1))], [C, np.zeros((1, 1))]])
    B_aug = np.vstack([B, [[0.0]]])
    K = np.atleast_2d(ct.place(A_aug, B_aug, poles))[0]
    K2 = np.atleast_2d(ct.place(A, B, poles[:2]))[0]
    L = np.atleast_2d(ct.place(A.T, C.T, settings["observer_poles"]))[0]
    kp = settings["pi_kp"]
    return {"A": A, "B": B, "poles": poles, "K": K, "K2": K2, "L": L,
            "Kr": float(-1.0 / (C @ np.linalg.solve(A - np.outer(B, K2), B))[0, 0]),
            "kp": kp, "ki": pi_integral_gain(A, B, kp, real_part),
            "dc_yaw": steady_state_gains(A, B)[1], "k_yaw": cfg.k_yaw,
            "F": np.array([0.0, 1.0 / cfg.vehicle.J])}


def observer_controller(d: dict, L: np.ndarray, integrate: str = "measured", knows_torque: bool = False,
                        name: str = "observer_integral", label: str = "Observer-based integral feedback") -> Controller:
    """xc = [x_hat (2), integral]. The observer sees the applied steering and the yaw measurement."""
    if integrate not in ("measured", "estimated"):
        raise ValueError("integrate must be 'measured' or 'estimated'")
    A, B, Kx, Ki = d["A"], d["B"][:, 0], d["K"][:2], d["K"][2]
    Ac = np.zeros((3, 3))
    Ac[:2, :2] = A - np.outer(L, C[0])
    Ax = np.zeros((3, 2))
    Ax[:2, 1] = L
    if integrate == "measured":
        Ax[2, 1] = 1.0
    else:
        Ac[2, 1] = 1.0
    Br = np.array([0.0, 0.0, -1.0])
    Bd = np.array([B[0], B[1], 0.0])
    torque = np.array([d["F"][0], d["F"][1], 0.0]) if knows_torque else None
    return Controller(name, label, Ac, Ax, Br, Bd, np.array([-Kx[0], -Kx[1], -Ki]), np.zeros(2), 0.0,
                      integrator=2, knows_torque=torque)


def suite(d: dict) -> dict[str, Controller]:
    K, K2, kp, ki = d["K"], d["K2"], d["kp"], d["ki"]
    feedforward = 1.0 / d["dc_yaw"]
    k = d["k_yaw"]
    Acl = d["A"] - k * d["B"] @ C
    scale = d["dc_yaw"] / steady_state_gains(Acl, d["B"])[1]
    one = np.zeros((1, 1))
    items = [
        _static("feedforward", "Open-loop feedforward (matched steady gain)", [0.0, 0.0], feedforward),
        _static("yaw_damping", "Yaw-rate damping (matched steady gain)", [0.0, -k], scale * feedforward),
        _static("state_feedback", "State feedback with prefilter", -K2, d["Kr"], needs_vy=True),
        Controller("yaw_pi", "Yaw-only PI", one, np.array([[0.0, -1.0]]), np.array([1.0]), np.zeros(1),
                   np.array([ki]), np.array([0.0, -kp]), kp, integrator=0),
        Controller("integral_state_feedback", "Integral state feedback (ideal)", one, np.array([[0.0, 1.0]]),
                   np.array([-1.0]), np.zeros(1), np.array([-K[2]]), -K[:2], 0.0, needs_vy=True, integrator=0),
        observer_controller(d, d["L"]),
        observer_controller(d, d["L"], integrate="estimated", name="observer_estimated_integral",
                            label="Observer, integral of estimated yaw (variant)"),
        observer_controller(d, d["L"], integrate="estimated", knows_torque=True, name="observer_known_torque",
                            label="Observer told the torque (historical variant)"),
    ]
    return {c.name: c for c in items}
