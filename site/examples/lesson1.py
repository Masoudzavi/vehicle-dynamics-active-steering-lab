"""Sideslip and lateral acceleration in a steady turn."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import params  # noqa: E402
from vdlab.model import matrices  # noqa: E402

cfg = params.load()
A, B = matrices(cfg.vehicle, cfg.v)
vy, r = -np.linalg.solve(A, B)[:, 0] * 0.01  # steady state for 0.01 rad of steering
print(f"sideslip {np.degrees(np.arctan2(vy, cfg.v)):.3f} deg, lateral acceleration {cfg.v * r:.2f} m/s^2")
