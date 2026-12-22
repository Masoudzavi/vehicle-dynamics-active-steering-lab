"""Stability of the sampled loop with a whole number of samples of steering delay.

Plant and controller are each discretised exactly for held inputs; the command reaches the plant N
samples late. This checks the continuous-time margins by a different route.
"""
from __future__ import annotations

import numpy as np

from .controllers import Controller
from .model import matrices
from .params import Config
from .simulate import zoh


def stable(cfg: Config, c: Controller, h: float, N: int = 0, observer_input: str = "command") -> bool:
    A, B = matrices(cfg.vehicle, cfg.v)
    Ad, Bd = zoh(A, B, h)
    n = c.order
    size = 2 + n + N
    command = np.zeros(size)
    command[:2], command[2:2 + n] = c.Dx, c.Cc
    applied = command if N == 0 else np.eye(size)[size - 1]
    M = np.zeros((size, size))
    M[:2, :2] = Ad
    M[:2] += np.outer(Bd[:, 0], applied)
    if n:
        Acd, G = zoh(c.Ac, np.column_stack([c.Ax, c.Br, c.Bd]), h)
        M[2:2 + n, :2] += G[:, :2]
        M[2:2 + n, 2:2 + n] += Acd
        M[2:2 + n] += np.outer(G[:, 3], applied if observer_input == "applied" else command)
    if N:
        M[2 + n] = command
        for i in range(1, N):
            M[2 + n + i, 2 + n + i - 1] = 1.0
    return bool(np.abs(np.linalg.eigvals(M)).max() < 1 - 1e-9)


def largest_stable_delay(cfg: Config, c: Controller, h: float, observer_input: str = "command",
                         limit: int = 128):
    """(seconds, capped). seconds is None if the loop is unstable even without added delay."""
    if not stable(cfg, c, h, 0, observer_input):
        return None, False
    high = 1
    while high < limit and stable(cfg, c, h, high, observer_input):
        high *= 2
    if high >= limit and stable(cfg, c, h, high, observer_input):
        return high * h, True
    low = 0
    while high - low > 1:
        middle = (low + high) // 2
        low, high = (middle, high) if stable(cfg, c, h, middle, observer_input) else (low, middle)
    return low * h, False
