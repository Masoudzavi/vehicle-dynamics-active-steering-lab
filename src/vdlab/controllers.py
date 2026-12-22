"""P1 controllers: yaw-rate damping as in the course study. The full suite belongs to P2."""
from __future__ import annotations

import numpy as np

from .model import C
from .properties import steady_state_gains


def yaw_damping(A: np.ndarray, B: np.ndarray, k: float, match_open_loop_gain: bool = False):
    """delta = n * command - k * r. With matching, n restores the open-loop steady yaw rate."""
    Acl = A - k * B @ C
    n = 1.0
    if match_open_loop_gain:
        n = steady_state_gains(A, B)[1] / steady_state_gains(Acl, B)[1]
    return Acl, B * n, float(n)
