import numpy as np
import pytest

from vdlab import corrected
from vdlab.metrics import inverse_response, last_exit_time, step_metrics


def test_second_order_overshoot_matches_theory():
    zeta, wn = 0.5, 4.0
    t = np.linspace(0, 6, 60001)
    wd = wn * np.sqrt(1 - zeta**2)
    y = 1 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta / np.sqrt(1 - zeta**2) * np.sin(wd * t))
    m = step_metrics(t, y, 1.0)
    assert np.isclose(m["overshoot_pct"], 100 * np.exp(-np.pi * zeta / np.sqrt(1 - zeta**2)), atol=1e-4)
    assert np.isclose(m["peak_time"], np.pi / wd, atol=1e-3)


def test_negative_final_value():
    t = np.linspace(0, 5, 501)
    m = step_metrics(t, -(1 - np.exp(-3 * t)), -1.0)
    assert m["overshoot_pct"] == 0.0 and m["settling_time"] > 1.0


def test_not_settled_and_zero_final_are_none():
    t = np.linspace(0, 1, 101)
    assert last_exit_time(t, np.ones_like(t), 0.02) is None
    assert all(v is None for v in step_metrics(t, t, 0.0).values())
    assert step_metrics(t, 0.1 * t, 1.0)["rise_time"] is None


def test_inverse_response_only_on_lateral_velocity(cfg):
    out = corrected.step_study(cfg, 30.0, 1.0, 0.01)
    assert out["vy"]["inverse_response"] > 0 and out["r"]["inverse_response"] == 0
    assert inverse_response(np.array([0.0, 0.5, 1.0]), 1.0) == 0.0


def test_real_overshoot_differs_from_the_proxy(cfg):
    assert np.isclose(corrected.overshoot_threshold_speed(cfg), 22.99, atol=0.01)


def test_yaw_damping_reduces_but_does_not_remove_icy_overshoot(cfg):
    open_ = corrected.step_study(cfg, 15.0, 0.2, 0.05)["r"]
    same = corrected.step_study(cfg, 15.0, 0.2, 0.05, cfg.k_yaw)["r"]
    matched = corrected.step_study(cfg, 15.0, 0.2, 0.05, cfg.k_yaw, match=True)["r"]
    assert same["overshoot_pct"] > 10 and same["overshoot_pct"] < open_["overshoot_pct"]
    assert same["final"] < 0.6 * open_["final"]
    assert np.isclose(matched["final"], open_["final"])
    assert np.isclose(matched["overshoot_pct"], same["overshoot_pct"])


def test_a_response_without_a_peak_has_no_peak_time():
    t = np.linspace(0.0, 10.0, 1001)
    flat = 1.0 - np.exp(-5.0 * t)
    assert step_metrics(t, flat, 1.0)["peak_time"] is None
    bumped = flat + 0.01 * np.exp(-((t - 4.0) ** 2))
    assert step_metrics(t, bumped, 1.0)["peak_time"] == pytest.approx(4.0, abs=0.02)
