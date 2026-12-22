import dataclasses

import numpy as np
import pytest

from vdlab import actuator, closed_loop, control_config, controllers, loops
from vdlab.model import C, matrices


@pytest.fixture(scope="module")
def settings():
    return control_config.load()


@pytest.fixture(scope="module")
def design(cfg, settings):
    return controllers.design(cfg, settings)


@pytest.fixture(scope="module")
def suite(design):
    return controllers.suite(design)


@pytest.fixture(scope="module")
def results(cfg, settings, suite):
    return {n: closed_loop.metrics(cfg, closed_loop.run_linear(cfg, c, settings), settings) for n, c in suite.items()}


def poles(cfg, c, mu=1.0):
    return np.sort_complex(np.linalg.eigvals(closed_loop.assemble(cfg, c, mu)[0]))


def test_separation_of_observer_and_feedback_poles(cfg, settings, suite, design):
    expected = np.sort_complex(np.array(design["poles"] + settings["observer_poles"], dtype=complex))
    for name in ("observer_integral", "observer_estimated_integral", "observer_known_torque"):
        assert np.allclose(poles(cfg, suite[name]), expected, rtol=1e-7)


def test_separation_is_lost_on_another_stiffness(cfg, settings, suite, design):
    expected = np.sort_complex(np.array(design["poles"] + settings["observer_poles"], dtype=complex))
    assert not np.allclose(poles(cfg, suite["observer_integral"], 0.3), expected, rtol=1e-2)


def test_pi_places_one_pole_and_no_more_is_claimed(cfg, suite, design):
    p = poles(cfg, suite["yaw_pi"])
    assert np.isclose(p, design["poles"][0]).any()
    assert np.all(p.imag == 0) and np.all(p.real <= design["poles"][0] + 1e-9)


def test_reference_gain_is_matched(cfg, settings, suite):
    for name, c in suite.items():
        M, N = closed_loop.assemble(cfg, c)
        dc = -np.linalg.solve(M, N[:, 0])[1]
        assert np.isclose(dc, 1.0), name


def test_only_integral_laws_remove_the_torque_offset(results):
    for name in ("yaw_pi", "integral_state_feedback", "observer_integral", "observer_known_torque"):
        assert results[name]["final_error_pct"] < 0.1, name
    for name in ("feedforward", "yaw_damping", "state_feedback"):
        assert results[name]["final_error_pct"] > 10, name
    assert results["observer_estimated_integral"]["final_error_pct"] > 1.0


def test_yaw_only_laws_do_not_read_lateral_velocity(suite):
    for name, c in suite.items():
        if not c.needs_vy:
            assert np.all(c.Dx[:1] == 0) and (c.order == 0 or np.all(c.Ax[:, 0] == 0)), name


def test_observer_is_not_given_the_torque(cfg, suite):
    _, N = closed_loop.assemble(cfg, suite["observer_integral"])
    assert np.all(N[2:, 1] == 0)
    _, N = closed_loop.assemble(cfg, suite["observer_known_torque"])
    assert np.any(N[2:, 1] != 0)


def test_observer_variant_name_is_checked(design):
    with pytest.raises(ValueError):
        controllers.observer_controller(design, design["L"], integrate="both")


def test_sampled_loop_without_limits_matches_the_linear_loop(cfg, settings, suite):
    for name, c in suite.items():
        a = actuator.run_sampled(cfg, c, settings)["r_radps"]
        b = closed_loop.run_linear(cfg, c, settings)["r_radps"]
        assert np.abs(a - b).max() < 0.01 * settings["reference"], name


def test_limits_are_respected_and_anti_windup_matters(cfg, settings, suite):
    angle, rate = np.radians(0.5), np.radians(5.0)
    c = suite["observer_integral"]
    held = actuator.run_sampled(cfg, c, settings, angle=angle, rate=rate)
    wound = actuator.run_sampled(cfg, c, settings, angle=angle, rate=rate, anti_windup=False)
    for run in (held, wound):
        assert np.abs(run["delta_rad"]).max() <= angle + 1e-12
        assert np.abs(np.diff(run["delta_rad"])).max() <= rate * settings["dt"] + 1e-12
    peak = lambda run: closed_loop.metrics(cfg, run, settings)["torque_peak_pct"]
    assert peak(wound) > 2 * peak(held)
    assert closed_loop.metrics(cfg, held, settings)["not_settled"]  # infeasibility stays visible


def test_return_ratio_agrees_with_state_space_stability(cfg, suite):
    """Stability with actuator gain g changes exactly where 1 + g L(jw) = 0."""
    c = suite["state_feedback"]
    upper = loops.gain_margin_range(cfg, c)["upper"]
    assert upper is not None
    assert loops.stable_with_gain(cfg, c, 0.99 * upper) and not loops.stable_with_gain(cfg, c, 1.01 * upper)
    w = np.linspace(0.0, 100, 200001)  # this limit is a real pole through the origin
    assert np.abs(1 + upper * loops.return_ratio(cfg, c, w)).min() < 1e-2


def test_wrong_loop_sign_would_be_unstable(cfg, suite):
    c = suite["observer_estimated_integral"]
    flipped = dataclasses.replace(c, Cc=-c.Cc)
    assert not loops.analyse(cfg, flipped)["stable"]


def test_return_ratio_of_yaw_damping(cfg, suite, design):
    w = np.array([0.5, 5.0, 50.0])
    A, B = matrices(cfg.vehicle, cfg.v)
    expected = [design["k_yaw"] * (C @ np.linalg.solve(1j * wk * np.eye(2) - A, B))[0, 0] for wk in w]
    assert np.allclose(loops.return_ratio(cfg, suite["yaw_damping"], w), expected)


def test_channels_match_time_domain_dc(cfg, settings, suite):
    c = suite["state_feedback"]
    out = loops.channels(cfg, c, np.array([1e-6]))
    run = closed_loop.run_linear(cfg, c, settings)
    open_part = out["r_per_torque"][0] * settings["torque"]
    assert np.isclose(run["r_radps"][-1], settings["reference"] + open_part, rtol=1e-4)


def test_settings_need_unit_and_source(tmp_path):
    path = tmp_path / "c.yaml"
    path.write_text("a: {value: 1, source: assumption}\n", encoding="utf-8")
    with pytest.raises(ValueError):
        control_config.load(path)
