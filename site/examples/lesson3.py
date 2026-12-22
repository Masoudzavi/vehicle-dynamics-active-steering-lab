"""Where one steering input stops reaching both states."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import params  # noqa: E402
from vdlab.model import matrices  # noqa: E402
from vdlab.properties import observability_determinant, pbh_margin, singular_speed  # noqa: E402

cfg = params.load()
speed = singular_speed(cfg.vehicle)
print(f"unreachable at {speed:.3f} m/s, PBH margin there {pbh_margin(*matrices(cfg.vehicle, speed)):.1e}")
print(f"observability determinant at {cfg.v} m/s: {observability_determinant(matrices(cfg.vehicle, cfg.v)[0]):.4f}")
