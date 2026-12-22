"""Kalman and observer gains with the error each predicts."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import control_config, estimation, params  # noqa: E402

cfg = params.load()
est = control_config.load(params.CONFIG / "estimation.yaml")
poles = control_config.load()["observer_poles"]
Ts = est["sample_time"]
W, V = estimation.intensities(est)
for name, L in (("kalman", estimation.kalman_gain(cfg, Ts, W, V)),
                ("observer", estimation.luenberger_gain(cfg, Ts, poles))):
    P = estimation.predicted_covariance(cfg, L, Ts, W, V)
    print(f"{name:8s} gain {np.round(L, 3)}  vy error {np.sqrt(P[0, 0]):.4f} m/s")
