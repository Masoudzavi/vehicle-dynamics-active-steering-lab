import numpy as np
import pytest

from vdlab import control_config, controllers, estimation as es
from vdlab.model import C, disturbance_vector, matrices
from vdlab.params import CONFIG


@pytest.fixture(scope="module")
def est():
    return control_config.load(CONFIG / "estimation.yaml")


@pytest.fixture(scope="module")
def observer_poles():
    return control_config.load()["observer_poles"]


@pytest.fixture(scope="module")
def nominal(cfg, est, observer_poles):
    return es.benchmark(cfg, est, observer_poles)


def test_kalman_bucy_riccati_residual(cfg, est):
    W, V = es.intensities(est)
    L, P = es.kalman_bucy(cfg, W, V)
    A, _ = matrices(cfg.vehicle, cfg.v)
    F = disturbance_vector(cfg.vehicle)
    residual = A @ P + P @ A.T - P @ C.T @ C @ P / V + W * F @ F.T
    assert np.abs(residual).max() < 1e-8 * np.abs(P @ C.T @ C @ P / V).max()


def test_discrete_gain_tends_to_the_continuous_one(cfg, est):
    W, V = es.intensities(est)
    L = es.kalman_bucy(cfg, W, V)[0]
    errors = [np.linalg.norm(es.kalman_gain(cfg, Ts, W, V) / Ts - L) for Ts in (1e-2, 1e-3, 1e-4)]
    assert errors[0] > errors[1] > errors[2]
    assert errors[2] < 0.01 * np.linalg.norm(L)


def test_empirical_error_matches_predicted_covariance(nominal):
    for name, row in nominal.items():
        assert np.isclose(row["rmse_vy_mps"], row["predicted_std_vy_mps"], rtol=0.05), name
        assert np.isclose(row["rmse_r_radps"], row["predicted_std_r_radps"], rtol=0.05), name


def test_kalman_has_the_smaller_predicted_error_when_the_model_matches(cfg, est, observer_poles):
    W, V = es.intensities(est)
    Ts = est["sample_time"]
    g = es.gains(cfg, est, observer_poles)
    best = es.predicted_covariance(cfg, g["kalman"], Ts, W, V)
    for gain in (g["luenberger"], g["kalman"] * 1.2, g["kalman"] * 0.8):
        assert np.trace(es.predicted_covariance(cfg, gain, Ts, W, V)) > np.trace(best)


def test_optimality_is_not_claimed_under_model_mismatch(cfg, est, observer_poles):
    out = es.benchmark(cfg, est, observer_poles, mu=est["mismatch_mu"])
    assert out["kalman"]["rmse_vy_mps"] > 10 * out["kalman"]["predicted_std_vy_mps"]


def test_estimators_see_only_steering_and_measurement(cfg, est, observer_poles):
    record = es.truth(cfg, est, 3)
    L = es.gains(cfg, est, observer_poles)["kalman"]
    first = es.estimate(cfg, est, record, L)
    record["x"] = record["x"] + 100.0
    assert np.array_equal(first, es.estimate(cfg, est, record, L))


def test_estimate_uses_only_past_measurements(cfg, est, observer_poles):
    record = es.truth(cfg, est, 3)
    L = es.gains(cfg, est, observer_poles)["kalman"]
    first = es.estimate(cfg, est, record, L)
    record["y"] = record["y"].copy()
    record["y"][100] += 1.0
    changed = es.estimate(cfg, est, record, L)
    assert np.array_equal(first[:101], changed[:101]) and not np.array_equal(first[101], changed[101])


def test_seeds_are_shared_and_reproducible(cfg, est):
    a, b, other = es.truth(cfg, est, 1), es.truth(cfg, est, 1), es.truth(cfg, est, 2)
    assert np.array_equal(a["y"], b["y"]) and not np.array_equal(a["y"], other["y"])


def test_noise_free_estimates_converge_and_torque_biases_them(cfg, est, observer_poles):
    for L in es.gains(cfg, est, observer_poles).values():
        assert es.convergence_time(cfg, est, L) < 1.0
    biased = es.benchmark(cfg, {**est, "seeds": 3}, observer_poles, torque_step=True)
    for row in biased.values():
        assert row["bias_vy_mps"] < -0.01


def test_luenberger_bias_matches_the_analytic_value(cfg, est, observer_poles):
    g = es.gains(cfg, est, observer_poles)["luenberger"]
    Ad, _, Fd, _ = es.discretise(cfg, est["sample_time"], 0.0)
    expected = np.linalg.solve(np.eye(2) - (Ad - np.outer(g, C[0])), Fd * est["torque_step"])
    record = es.truth(cfg, est, 0, sensor=0.0, process=0.0, torque_step=True)
    error = record["x"] - es.estimate(cfg, est, record, g)
    assert np.allclose(error[-1], expected, rtol=1e-6)
    L = controllers.design(cfg, control_config.load())["L"]
    A, _ = matrices(cfg.vehicle, cfg.v)
    continuous = -np.linalg.solve(A - np.outer(L, C[0]), disturbance_vector(cfg.vehicle)[:, 0]) * 1000.0
    assert continuous[0] < -0.18
