"""The figures quoted in the errata and in the robustness report."""
import json

import numpy as np

from vdlab import control_config, controllers, params, properties, robustness
from vdlab.closed_loop import assemble
from vdlab.model import matrices
from vdlab.params import ROOT


def growth(cfg, controller, v):
    return np.linalg.eigvals(assemble(robustness.variant(cfg, v=v), controller)[0]).real.max()


def test_unity_feedback_on_lateral_velocity_is_unstable():
    cfg = params.load()
    A, B = matrices(cfg.vehicle, cfg.v)
    assert np.linalg.eigvals(A - np.outer(B[:, 0], [1.0, 0.0])).real.max() > 0
    assert np.linalg.eigvals(A).real.max() < 0  # the same test passes the open loop


def test_reachability_is_lost_at_the_singular_speed():
    cfg = params.load()
    speed = properties.singular_speed(cfg.vehicle)
    for v, rank in ((speed, 1), (cfg.v, 2)):
        A, B = matrices(cfg.vehicle, v)
        assert np.linalg.matrix_rank(np.column_stack([B[:, 0], A @ B[:, 0]]), tol=1e-6) == rank


def test_reported_speed_boundary_is_where_stability_is_lost():
    cfg = params.load()
    controller = controllers.suite(controllers.design(cfg, control_config.load()))["state_feedback"]
    text = (ROOT / "results" / "reports" / "ROBUSTNESS_ANALYSIS.md").read_text(encoding="utf-8")
    boundary = float(text.split("it is unstable above ")[1].split()[0])
    assert growth(cfg, controller, boundary - 0.01) < 0 < growth(cfg, controller, boundary + 0.01)
    stored = json.loads((ROOT / "site" / "data" / "research.json").read_text(encoding="utf-8"))
    assert stored["s3_disturbance_scale"] > 1
