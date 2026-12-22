"""Linear time-invariant simulation. ZOH is exact for inputs held over each sample."""
from __future__ import annotations

import numpy as np
from scipy.linalg import expm


def zoh(A: np.ndarray, B: np.ndarray, h: float) -> tuple[np.ndarray, np.ndarray]:
    n, k = B.shape
    block = np.zeros((n + k, n + k))
    block[:n, :n], block[:n, n:] = A * h, B * h
    E = expm(block)
    return E[:n, :n], E[:n, n:]


def time_grid(t_end: float, h: float) -> np.ndarray:
    """Integer-indexed samples, so event times such as t = 2 s are exact."""
    return np.arange(int(round(t_end / h)) + 1) * h


def simulate(A: np.ndarray, B: np.ndarray, u: np.ndarray, h: float, x0=None) -> np.ndarray:
    """u[k] is held over [t_k, t_k + h); the returned row k is the state AT t_k."""
    Ad, Bd = zoh(A, B, h)
    x = np.zeros(A.shape[0]) if x0 is None else np.array(x0, dtype=float)
    out = np.empty((len(u), A.shape[0]))
    for k, uk in enumerate(u):
        out[k] = x
        x = Ad @ x + Bd @ uk
    return out
