"""Observer gain, sampled error poles and the bias left by an unknown yaw moment."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import control_config, estimation, params  # noqa: E402

cfg = params.load()
est = control_config.load(params.CONFIG / "estimation.yaml")
poles = control_config.load()["observer_poles"]
Ts = est["sample_time"]
Ad, _, Gd, _ = estimation.discretise(cfg, Ts, 0.0)
L = estimation.luenberger_gain(cfg, Ts, poles)
closed = Ad - np.outer(L, [0.0, 1.0])
bias = np.linalg.solve(np.eye(2) - closed, Gd * 1000.0)
print(f"error poles {np.round(np.linalg.eigvals(closed).real, 3)}, vy bias at 1000 Nm {bias[0]:.3f} m/s")
