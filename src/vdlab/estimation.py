"""Sampled Luenberger and Kalman estimators of [vy, r] from yaw rate, compared on identical data.

Both use the same predictor form, so row k of an estimate uses measurements up to k-1:
    xh[k+1] = Ad xh[k] + Bd delta[k] + L (y[k] - C xh[k])
W and V are continuous noise intensities; a sampled sensor with per-sample variance s^2 has
V = s^2 Ts and R = V / Ts. The process covariance Qd is the exact (Van Loan) integral.
"""
from __future__ import annotations

import control as ct
import numpy as np
from scipy.linalg import expm, solve_continuous_are, solve_discrete_are, solve_discrete_lyapunov

from .model import C, disturbance_vector, matrices
from .params import Config
from .simulate import run_discrete, zoh


def intensities(est: dict, sensor: float = 1.0, process: float = 1.0) -> tuple[float, float]:
    Ts = est["sample_time"]
    return (process * est["torque_noise_std"]) ** 2 * Ts, (sensor * est["yaw_noise_std"]) ** 2 * Ts


def discretise(cfg: Config, Ts: float, W: float, mu: float = 1.0):
    A, B = matrices(cfg.vehicle, cfg.v, mu)
    F = disturbance_vector(cfg.vehicle)
    Ad, inputs_d = zoh(A, np.hstack([B, F]), Ts)
    block = np.block([[-A, W * F @ F.T], [np.zeros((2, 2)), A.T]])
    E = expm(block * Ts)
    Qd = E[2:, 2:].T @ E[:2, 2:]
    return Ad, inputs_d[:, 0], inputs_d[:, 1], (Qd + Qd.T) / 2


def kalman_bucy(cfg: Config, W: float, V: float):
    """Continuous gain and covariance from the dual Riccati equation."""
    A, _ = matrices(cfg.vehicle, cfg.v)
    F = disturbance_vector(cfg.vehicle)
    P = solve_continuous_are(A.T, C.T, W * F @ F.T, np.array([[V]]))
    return (P @ C.T / V)[:, 0], P


def kalman_gain(cfg: Config, Ts: float, W: float, V: float) -> np.ndarray:
    """Steady-state discrete predictor gain."""
    Ad, _, _, Qd = discretise(cfg, Ts, W)
    R = V / Ts
    P = solve_discrete_are(Ad.T, C.T, Qd, np.array([[R]]))
    return (Ad @ P @ C.T)[:, 0] / ((C @ P @ C.T).item() + R)


def luenberger_gain(cfg: Config, Ts: float, poles) -> np.ndarray:
    """Discrete predictor gain with the continuous design poles mapped by exp(s Ts)."""
    Ad = discretise(cfg, Ts, 0.0)[0]
    return np.atleast_2d(ct.place(Ad.T, C.T, np.exp(np.asarray(poles) * Ts))).T[:, 0]


def predicted_covariance(cfg: Config, L: np.ndarray, Ts: float, W: float, V: float) -> np.ndarray:
    """Error covariance of any stable predictor gain under the matched noise model."""
    Ad, _, _, Qd = discretise(cfg, Ts, W)
    closed = Ad - np.outer(L, C[0])
    return solve_discrete_lyapunov(closed, Qd + np.outer(L, L) * V / Ts)


def truth(cfg: Config, est: dict, seed: int, sensor: float = 1.0, process: float = 1.0, mu: float = 1.0,
          torque_step: bool = False) -> dict:
    """One seeded plant record: steering, true states and the noisy yaw measurement."""
    Ts = est["sample_time"]
    W, V = intensities(est, sensor, process)
    Ad, Bd, Fd, Qd = discretise(cfg, Ts, W, mu)
    t = np.arange(int(round(est["horizon"] / Ts)) + 1) * Ts
    delta = est["steer_amplitude"] * np.sin(2 * np.pi * est["steer_frequency"] * t)
    torque = est["torque_step"] * (t >= est["torque_step_time"] - 1e-9) if torque_step else np.zeros_like(t)
    rng = np.random.default_rng(seed)
    values, vectors = np.linalg.eigh(Qd)
    root = vectors * np.sqrt(np.clip(values, 0.0, None))
    w = rng.standard_normal((len(t), 2)) @ root.T
    v = rng.standard_normal(len(t)) * np.sqrt(V / Ts)
    x = run_discrete(Ad, np.column_stack([Bd, Fd, np.eye(2)]), np.column_stack([delta, torque, w]),
                     [est["initial_vy"], est["initial_r"]])
    return {"t_s": t, "delta_rad": delta, "x": x, "y": x[:, 1] + v}


def estimate(cfg: Config, est: dict, record: dict, L: np.ndarray) -> np.ndarray:
    """Sees only the steering and the measured yaw rate."""
    Ad, Bd, _, _ = discretise(cfg, est["sample_time"], 0.0)
    return run_discrete(Ad - np.outer(L, C[0]), np.column_stack([Bd, L]),
                        np.column_stack([record["delta_rad"], record["y"]]))


def estimate_time_varying(cfg: Config, est: dict, record: dict, W: float, V: float, P0) -> np.ndarray:
    """Kalman predictor with the full Riccati recursion from a declared initial covariance."""
    Ts = est["sample_time"]
    Ad, Bd, _, Qd = discretise(cfg, Ts, W)
    R = V / Ts
    P = np.array(P0, dtype=float)
    xh = np.zeros((len(record["t_s"]), 2))
    for k in range(len(xh) - 1):
        L = Ad @ P[:, 1] / (P[1, 1] + R)
        xh[k + 1] = Ad @ xh[k] + Bd * record["delta_rad"][k] + L * (record["y"][k] - xh[k, 1])
        closed = Ad - np.outer(L, C[0])
        P = closed @ P @ closed.T + Qd + np.outer(L, L) * R
    return xh


def gains(cfg: Config, est: dict, observer_poles, sensor: float = 1.0, process: float = 1.0) -> dict:
    Ts = est["sample_time"]
    W, V = intensities(est, sensor, process)
    return {"luenberger": luenberger_gain(cfg, Ts, observer_poles), "kalman": kalman_gain(cfg, Ts, W, V)}


def benchmark(cfg: Config, est: dict, observer_poles, sensor: float = 1.0, process: float = 1.0,
              mu: float = 1.0, torque_step: bool = False) -> dict:
    """RMSE and bias per state over the same seeded records for both estimators."""
    matched = gains(cfg, est, observer_poles, sensor, process)
    start = est["statistics_from"]
    if torque_step:
        start = est["torque_step_time"] + 1.0
    errors = {name: [] for name in matched}
    for seed in range(int(est["seeds"])):
        record = truth(cfg, est, seed, sensor, process, mu, torque_step)
        keep = record["t_s"] >= start - 1e-9
        for name, L in matched.items():
            errors[name].append((record["x"] - estimate(cfg, est, record, L))[keep])
    W, V = intensities(est, sensor, process)
    out = {}
    for name, L in matched.items():
        e = np.array(errors[name])  # seeds x samples x states, true minus estimate
        per_seed = np.sqrt((e**2).mean(axis=1))
        expected = np.sqrt(np.diag(predicted_covariance(cfg, L, est["sample_time"], W, V)))
        out[name] = {"gain": L.tolist(), "rmse_vy_mps": float(np.sqrt((e[..., 0] ** 2).mean())),
                     "rmse_r_radps": float(np.sqrt((e[..., 1] ** 2).mean())),
                     "rmse_vy_seed_std": float(per_seed[:, 0].std(ddof=1)),
                     "bias_vy_mps": float(e[..., 0].mean()), "bias_r_radps": float(e[..., 1].mean()),
                     "predicted_std_vy_mps": float(expected[0]), "predicted_std_r_radps": float(expected[1])}
    return out


def convergence_time(cfg: Config, est: dict, L: np.ndarray, fraction: float = 0.02):
    """Noise-free: time after which the scaled error norm stays below a fraction of its initial value."""
    record = truth(cfg, est, 0, sensor=0.0, process=0.0)
    e = record["x"] - estimate(cfg, est, record, L)
    norm = np.hypot(e[:, 0], e[:, 1] / 0.2)  # same scaling as the Gramian study
    outside = np.flatnonzero(norm > fraction * norm[0])
    return None if outside[-1] == len(norm) - 1 else float(record["t_s"][outside[-1] + 1])


def noisy_closed_loop(cfg: Config, est: dict, design: dict, settings: dict, L: np.ndarray, seed: int) -> dict:
    """Observer-based integral steering at the sensor rate. Same noise draws for any L."""
    Ts = est["sample_time"]
    W, V = intensities(est)
    Ad, Bd, Fd, Qd = discretise(cfg, Ts, W)
    t = np.arange(int(round(settings["horizon"] / Ts)) + 1) * Ts
    rng = np.random.default_rng(seed)
    values, vectors = np.linalg.eigh(Qd)
    w = rng.standard_normal((len(t), 2)) @ (vectors * np.sqrt(np.clip(values, 0.0, None))).T
    v = rng.standard_normal(len(t)) * np.sqrt(V / Ts)
    ref = settings["reference"]
    x, xh, z = np.zeros(2), np.zeros(2), 0.0
    r, delta = np.empty(len(t)), np.empty(len(t))
    Kx, Ki = design["K"][:2], design["K"][2]
    for k, tk in enumerate(t):
        y = x[1] + v[k]
        u = float(-Kx @ xh - Ki * z)
        r[k], delta[k] = x[1], u
        torque = settings["torque"] if tk >= settings["torque_time"] - 1e-9 else 0.0
        xh = Ad @ xh + Bd * u + L * (y - xh[1])
        z += Ts * (y - ref)
        x = Ad @ x + Bd * u + Fd * torque + w[k]
    return {"t_s": t, "r_radps": r, "delta_rad": delta}
