"""Yaw-rate damping with and without matching the steady gain."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import params  # noqa: E402
from vdlab.controllers import yaw_damping  # noqa: E402
from vdlab.model import matrices  # noqa: E402
from vdlab.properties import damping_ratio, steady_state_gains  # noqa: E402

cfg = params.load()
A, B = matrices(cfg.vehicle, cfg.v)
for matched in (False, True):
    Ac, Bc, n = yaw_damping(A, B, cfg.k_yaw, match_open_loop_gain=matched)
    print(f"N {n:.2f}  steady gain {steady_state_gains(Ac, Bc)[1]:.2f}  damping {damping_ratio(Ac):.2f}")
