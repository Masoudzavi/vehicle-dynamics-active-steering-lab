"""Separation: the poles of the observer-based loop."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import closed_loop, control_config, controllers, params  # noqa: E402

cfg = params.load()
suite = controllers.suite(controllers.design(cfg, control_config.load()))
for name in ("integral_state_feedback", "observer_integral"):
    M, _ = closed_loop.assemble(cfg, suite[name])
    print(f"{name:24s} {np.round(np.sort(np.linalg.eigvals(M).real), 2)}")
