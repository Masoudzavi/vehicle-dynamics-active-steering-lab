from __future__ import annotations

import numpy as np

from ..model import historical_matrices


def grid(start: float, step: float, stop: float) -> np.ndarray:
    """MATLAB start:step:stop, built from integer indices."""
    return start + step * np.arange(int(np.floor((stop - start) / step + 1e-9)) + 1)


def plant(cfg, v: float = 30.0, mu: float = 1.0):
    return historical_matrices(cfg.vehicle, v, mu)


def eig_sorted(M: np.ndarray) -> np.ndarray:
    return np.array(sorted(np.linalg.eigvals(M), key=lambda z: (z.real, z.imag)), dtype=complex)


def pole_columns(speeds, poles) -> dict:
    poles = np.asarray(poles)
    return {"v_mps": np.asarray(speeds), "p1_re": poles[:, 0].real, "p1_im": poles[:, 0].imag,
            "p2_re": poles[:, 1].real, "p2_im": poles[:, 1].imag}
