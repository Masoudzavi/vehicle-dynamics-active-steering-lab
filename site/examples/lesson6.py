"""Understeer gradient and steady yaw gain."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import params  # noqa: E402
from vdlab.properties import understeer_gradient_deg_per_g, yaw_gain_from_gradient  # noqa: E402

cfg = params.load()
print(f"understeer gradient {understeer_gradient_deg_per_g(cfg.vehicle):.2f} deg/g")
for v in (10.0, cfg.v, 50.0):
    print(f"{v:4.0f} m/s  yaw gain {yaw_gain_from_gradient(cfg.vehicle, v):.2f} 1/s")
