"""Slip angles and axle forces after a steering step."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import params  # noqa: E402
from vdlab.model import matrices, signals  # noqa: E402
from vdlab.simulate import simulate, time_grid  # noqa: E402

cfg = params.load()
p = cfg.vehicle
A, B = matrices(p, cfg.v)
h = 0.01
t = time_grid(2.0, h)
delta = np.full((len(t), 1), np.radians(0.6))
x = simulate(A, B, delta, h)
s = signals(p, x, delta[:, 0], cfg.v)
print(f"front force {p.cf * s['slip_front_rad'][-1]:.0f} N, rear force {p.cr * s['slip_rear_rad'][-1]:.0f} N")
