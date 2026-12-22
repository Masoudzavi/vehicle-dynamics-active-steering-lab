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


def run_discrete(Ad: np.ndarray, Bd: np.ndarray, u: np.ndarray, x0=None, block: int = 16) -> np.ndarray:
    """x[k+1] = Ad x[k] + Bd u[k]; returns the states at k = 0 .. len(u)-1.

    Evaluated a block of samples at a time from the powers of Ad, which gives the plain recursion to
    round-off without a Python step per sample.
    """
    n, m = Bd.shape
    x = np.zeros(n) if x0 is None else np.array(x0, dtype=float)
    powers = [np.eye(n)]
    for _ in range(block):
        powers.append(Ad @ powers[-1])
    free = np.vstack(powers[:block])
    forced = np.zeros((block * n, block * m))
    for row in range(1, block):
        for col in range(row):
            forced[row * n:(row + 1) * n, col * m:(col + 1) * m] = powers[row - 1 - col] @ Bd
    reach = np.hstack([powers[block - 1 - col] @ Bd for col in range(block)])
    chunks = -(-len(u) // block)
    U = np.zeros((chunks * block, m))
    U[:len(u)] = u
    U = U.reshape(chunks, block * m)
    steps = U @ reach.T  # forced change of state over each block
    starts = np.empty((chunks, n))
    for k in range(chunks):
        starts[k] = x
        x = powers[block] @ x + steps[k]
    out = starts @ free.T + U @ forced.T
    return out.reshape(chunks * block, n)[:len(u)].copy()


def simulate(A: np.ndarray, B: np.ndarray, u: np.ndarray, h: float, x0=None) -> np.ndarray:
    """u[k] is held over [t_k, t_k + h); the returned row k is the state AT t_k."""
    Ad, Bd = zoh(A, B, h)
    return run_discrete(Ad, Bd, u, x0)
