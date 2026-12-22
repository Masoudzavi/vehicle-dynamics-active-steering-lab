"""Zeros of the two steering responses against speed."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import params  # noqa: E402
from vdlab.model import matrices  # noqa: E402
from vdlab.properties import zeros  # noqa: E402

cfg = params.load()
for v in (10.0, cfg.v, 50.0):
    lateral, yaw = zeros(*matrices(cfg.vehicle, v))
    print(f"{v:4.0f} m/s  lateral zero {lateral:7.2f}  yaw zero {yaw:7.2f}")
