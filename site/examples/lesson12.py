"""Margins of the integral state-feedback loop."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import control_config, controllers, loops, params  # noqa: E402

cfg = params.load()
suite = controllers.suite(controllers.design(cfg, control_config.load()))
result = loops.analyse(cfg, suite["integral_state_feedback"], observer_input="applied")
print(f"phase margin {result['crossovers'][0]['phase_margin_deg']:.1f} deg, "
      f"delay margin {1000 * result['delay_margin_s']:.1f} ms")
