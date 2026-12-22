"""Poles and damping against speed."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import params  # noqa: E402
from vdlab.model import matrices  # noqa: E402
from vdlab.properties import damping_ratio  # noqa: E402

cfg = params.load()
for v in (5.0, 15.0, cfg.v, 50.0):
    A = matrices(cfg.vehicle, v)[0]
    print(f"{v:4.0f} m/s  poles {np.round(np.linalg.eigvals(A), 2)}  damping {damping_ratio(A):.2f}")
