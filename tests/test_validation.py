import json
import sys

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from vdlab import actuator, closed_loop, control_config, controllers, estimation, loops, robustness, sampled
from vdlab.model import matrices, rhs_from_forces
from vdlab.params import CONFIG, ROOT
from vdlab.simulate import simulate

sys.path.insert(0, str(ROOT / "scripts"))


@pytest.fixture(scope="module")
def settings():
    return control_config.load()


@pytest.fixture(scope="module")
def design(cfg, settings):
    return controllers.design(cfg, settings)


@pytest.fixture(scope="module")
def suite(design):
    return controllers.suite(design)


# ---- independent re-implementation: force equations, hand-written laws, adaptive integrator

def by_hand(cfg, settings, design, name):
    p, v, ref = cfg.vehicle, cfg.v, settings["reference"]
    A, B = matrices(p, v)
    K, K2, L, k = design["K"], design["K2"], design["L"], cfg.k_yaw
    scale = np.linalg.solve(A, B)[1, 0]
    damped = np.linalg.solve(A - k * B @ np.array([[0.0, 1.0]]), B)[1, 0]
    size = {"yaw_pi": 1, "integral_state_feedback": 1, "observer_integral": 3}.get(name, 0)

    def law(x, z):
        vy, r = x
        if name == "feedforward":
            return ref / design["dc_yaw"]
        if name == "yaw_damping":
            return scale / damped * ref / design["dc_yaw"] - k * r
        if name == "state_feedback":
            return design["Kr"] * ref - K2[0] * vy - K2[1] * r
        if name == "yaw_pi":
            return design["kp"] * (ref - r) + design["ki"] * z[0]
        if name == "integral_state_feedback":
            return -(K[0] * vy + K[1] * r + K[2] * z[0])
        return -(K[0] * z[0] + K[1] * z[1] + K[2] * z[2])

    def rhs(t, y, torque):
        x, z = y[:2], y[2:]
        u = law(x, z)
        out = list(rhs_from_forces(p, x, u, v, 1.0, torque))
        if name == "yaw_pi":
            out.append(ref - x[1])
        if name == "integral_state_feedback":
            out.append(x[1] - ref)
        if name == "observer_integral":
            out += [*(rhs_from_forces(p, z[:2], u, v) + L * (x[1] - z[1])), x[1] - ref]
        return out

    y, r = np.zeros(2 + size), []
    for start, end, torque in ((0.0, 2.0, 0.0), (2.0, 5.0, settings["torque"])):
        times = np.linspace(start, end, int(round((end - start) * 100)) + 1)
        solution = solve_ivp(rhs, (start, end), y, t_eval=times, args=(torque,), rtol=1e-9, atol=1e-11,
                             method="Radau" if size == 3 else "RK45")
        y = solution.y[:, -1]
        r.append(solution.y[1, : -1 if end < 5 else None])
    return np.concatenate(r)


@pytest.mark.parametrize("name", ["feedforward", "yaw_damping", "state_feedback", "yaw_pi",
                                  "integral_state_feedback", "observer_integral"])
def test_closed_loop_matches_an_independent_implementation(cfg, settings, design, suite, name):
    ours = closed_loop.run_linear(cfg, suite[name], settings)["r_radps"][::10]
    assert np.abs(ours - by_hand(cfg, settings, design, name)).max() < 1e-7


def test_algebraic_steady_error_matches_a_long_run(cfg, settings, suite):
    long = {**settings, "horizon": 12.0}
    for name in ("feedforward", "yaw_damping", "state_feedback", "observer_estimated_integral"):
        m = closed_loop.metrics(cfg, closed_loop.run_linear(cfg, suite[name], long), long)
        assert np.isclose(m["final_error_pct"], closed_loop.steady_state_error_pct(cfg, suite[name], long), rtol=1e-6)


def test_metric_definitions_on_a_made_up_signal(cfg):
    settings = {"reference": 1.0, "settling_band": 0.02, "torque_time": 2.0}
    t = np.arange(0, 501) * 0.01
    r = np.where(t < 1.0, 0.0, 1.0)
    r[(t >= 3.0) & (t < 3.5)] = 1.4
    run = {"t_s": t, "r_radps": r, "vy_mps": 0 * t, "delta_rad": 0 * t, "delta_cmd_rad": 0 * t}
    m = closed_loop.metrics(cfg, run, settings)
    assert np.isclose(m["settling_s"], 1.0) and np.isclose(m["torque_peak_pct"], 40.0)
    assert np.isclose(m["recovery_s"], 1.5) and m["final_error_pct"] == 0.0
    assert np.isclose(m["iae_tracking"], 1.0) and np.isclose(m["iae_disturbance"], 0.2)


def test_envelope_duration_scales_with_stiffness_multiplier(cfg, settings, suite):
    run = closed_loop.run_linear(cfg, suite["yaw_pi"], settings, 0.3)
    low = closed_loop.metrics(cfg, run, settings, 0.3)
    assert low["envelope_exceeded"] and low["envelope_exceeded_s"] > 1.0
    assert not low["reference_inside_envelope"]
    assert closed_loop.metrics(cfg, run, settings, 1.0)["reference_inside_envelope"]


# ---- which steering signal the observer is fed

def test_fed_the_applied_steering_the_observer_loop_is_the_state_feedback_loop(cfg, suite):
    w = np.logspace(-1, 3, 50)
    observer = loops.return_ratio(cfg, suite["observer_integral"], w, observer_input="applied")
    ideal = loops.return_ratio(cfg, suite["integral_state_feedback"], w)
    assert np.allclose(observer, ideal, rtol=1e-6)
    assert not np.allclose(loops.return_ratio(cfg, suite["observer_integral"], w), ideal, rtol=1e-2)


@pytest.mark.parametrize("name,feed", [("yaw_pi", "command"), ("integral_state_feedback", "command"),
                                       ("observer_integral", "command"), ("observer_integral", "applied")])
def test_delay_margin_agrees_with_the_sampled_loop(cfg, suite, name, feed):
    theory = loops.analyse(cfg, suite[name], observer_input=feed)["delay_margin_s"]
    found, capped = sampled.largest_stable_delay(cfg, suite[name], 0.001, feed)
    assert not capped and abs(found - theory) < 0.0025


def test_saturated_observer_needs_the_applied_steering(cfg, settings, suite):
    quiet = {**settings, "torque": 0.0}
    limits = {"angle": np.radians(0.5), "rate": np.radians(5.0)}
    error = {}
    for feed in ("applied", "command"):
        run = actuator.run_sampled(cfg, suite["observer_integral"], quiet, observer_input=feed, **limits)
        error[feed] = np.abs(run["vy_mps"] - run["vy_hat_mps"]).max()
    assert error["command"] > 20 * error["applied"]
    with pytest.raises(ValueError):
        actuator.run_sampled(cfg, suite["observer_integral"], quiet, observer_input="guess")


# ---- robustness and noise

def test_variant_changes_only_what_is_asked(cfg):
    changed = robustness.variant(cfg, v=40.0, cr=0.5)
    assert changed.v == 40.0 and changed.vehicle.cr == 0.5 * cfg.vehicle.cr
    assert changed.vehicle.m == cfg.vehicle.m and cfg.v == 30.0
    with pytest.raises(ValueError):
        robustness.variant(cfg, mass=1.1)


def test_classification(cfg, settings, suite):
    assert robustness.evaluate(cfg, suite["yaw_pi"], settings)["status"] == "valid"
    soft_rear = robustness.variant(cfg, v=60.0, cr=0.3)
    assert robustness.evaluate(soft_rear, suite["feedforward"], settings)["status"] == "unstable"


def test_steering_noise_prediction_matches_simulation(cfg, settings, suite):
    c, Ts, std = suite["yaw_pi"], 0.01, 0.002
    predicted = robustness.steering_noise_std(cfg, c, Ts, std)
    n = 200000
    noise = np.random.default_rng(3).standard_normal(n) * std
    A, B = matrices(cfg.vehicle, cfg.v)
    from vdlab.simulate import run_discrete, zoh
    Ad, Bd = zoh(A, B, Ts)
    kp, ki = c.Dr, c.Cc[0]
    M = np.zeros((3, 3))
    M[:2, :2], M[:2, 2] = Ad - np.outer(Bd[:, 0], [0.0, kp]), Bd[:, 0] * ki
    M[2] = [0.0, -Ts, 1.0]
    G = np.array([[-Bd[0, 0] * kp], [-Bd[1, 0] * kp], [-Ts]])
    z = run_discrete(M, G, noise[:, None])
    delta = -kp * (z[:, 1] + noise) + ki * z[:, 2]
    assert np.isclose(delta[1000:].std(), predicted, rtol=0.02)


def test_time_varying_filter_ends_at_the_steady_gain(cfg):
    est = control_config.load(CONFIG / "estimation.yaml")
    W, V = estimation.intensities(est)
    record = estimation.truth(cfg, est, 0)
    L = estimation.kalman_gain(cfg, est["sample_time"], W, V)
    steady = estimation.estimate(cfg, est, record, L)
    varying = estimation.estimate_time_varying(cfg, est, record, W, V, np.diag(est["initial_covariance"]))
    early = np.abs(steady - varying)[:50, 0].max()
    late = np.abs(steady - varying)[-200:, 0].max()
    assert late < 1e-3 * early


# ---- historical step metrics

def test_one_time_spacing_reproduces_the_saved_step_metrics(cfg):
    stored = json.loads((ROOT / "results" / "p2_1" / "reconciliation.json").read_text(encoding="utf-8"))
    assert stored["best_matched"] == stored["gates_considered"] == 10 and stored["spacings_reaching_best"] == 1
    A, B = matrices(cfg.vehicle, 30.0)
    h = stored["spacing_s"]
    final = -np.linalg.solve(A, B)[1, 0] * 0.05
    for spacing, matches in ((h, True), (0.001, False)):
        y = simulate(A, B, np.full((int(3 / spacing), 1), 0.05), spacing)[:, 1]
        peak_time = round(float(np.argmax(y) * spacing), 4)
        assert (peak_time == 0.3221) is matches, peak_time
        assert abs(y.max() - final) > 0.01


def test_random_car_statistics_are_split_by_validity():
    import json

    from vdlab.params import ROOT

    study = json.loads((ROOT / "results" / "p2_1" / "uncertainty.json").read_text(encoding="utf-8"))
    for name, u in study["controllers"].items():
        inside, outside = u["within_range"], u["stable_outside_range"]
        assert inside["count"] == u["valid"], name
        assert outside["count"] == u["outside_envelope"] + u["reference_outside_envelope"], name
        assert inside["count"] + outside["count"] + u["unstable"] == study["samples"], name
    fixed = study["controllers"]["state_feedback"]
    assert (fixed["within_range"]["count"], fixed["stable_outside_range"]["count"], fixed["unstable"]) == (204, 86, 10)


def test_actuator_map_keeps_reaching_and_recovering_apart():
    """Review of 1.0.0: these runs miss the reference before the moment yet recover after it."""
    cells = json.loads((ROOT / "results" / "p2_1" / "actuator.json").read_text(encoding="utf-8"))["map"]
    cell = next(c for c in cells["observer_integral"] if c["angle_deg"] == 0.5 and c["rate_degps"] == 5)
    assert cell["settling_s"] is None and not cell["settled"]
    assert cell["recovery_s"] == pytest.approx(0.411, abs=1e-9)
    for c in cells["observer_integral"] + cells["yaw_pi"]:
        assert c["settled"] == (c["settling_s"] is not None and c["recovery_s"] is not None)


def test_generated_wording_states_what_was_tested():
    findings = " ".join(e["finding"] for e in json.loads(
        (ROOT / "site" / "data" / "gallery.json").read_text(encoding="utf-8")))
    assert "body-frame lateral velocity" in findings and "moves the car sideways" not in findings
    assert "With nominal mass and stiffness" in findings and "lets the loop settle" not in findings

