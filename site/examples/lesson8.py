"""Disturbance rejection of the two integral designs."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from vdlab import closed_loop, control_config, controllers, params  # noqa: E402

cfg = params.load()
settings = control_config.load()
suite = controllers.suite(controllers.design(cfg, settings))
for name in ("state_feedback", "yaw_pi", "integral_state_feedback"):
    run = closed_loop.run_linear(cfg, suite[name], settings)
    m = closed_loop.metrics(cfg, run, settings)
    print(f"{name:24s} peak error {m['torque_peak_pct']:6.1f} %  final error {closed_loop.steady_state_error_pct(cfg, suite[name], settings):6.1f} %")
