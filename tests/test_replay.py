import copy

import numpy as np
import pytest

from vdlab import gates, replay
from vdlab.model import C


@pytest.fixture(scope="module")
def results(cfg):
    return {name: module.run(cfg) for name, module in replay.SCRIPTS.items()}


@pytest.fixture(scope="module")
def printed(results):
    return {key: value for r in results.values() for key, value in r["printed"].items()}


def test_every_gate_matches_or_is_a_declared_grid_difference(printed):
    rows = gates.evaluate(printed, gates.load())
    assert gates.counts(rows)["mismatch"] == 0 and gates.counts(rows)["missing"] == 0
    assert {r["id"] for r in rows if r["verdict"] == "grid_difference"} == {
        "s1.r_rise_time", "s1.r_overshoot_pct", "s1.r_peak_time", "s1.vy_settling_time", "s1.vy_peak_time"}


def test_every_replayed_number_has_a_gate(printed):
    assert set(printed) == {g["id"] for g in gates.load()}


def test_gates_can_fail(printed):
    changed = copy.copy(printed)
    changed["s2.Ki"] *= 1.001
    del changed["s4.dist_peak"]
    counts = gates.counts(gates.evaluate(changed, gates.load()))
    assert counts["mismatch"] == 1 and counts["missing"] == 1


def test_a_different_step_size_is_detected(cfg, monkeypatch):
    monkeypatch.setattr(replay.s2_integral, "H", 2e-3)
    out = replay.s2_integral.run(cfg)["printed"]
    rows = gates.evaluate(out, [g for g in gates.load() if g["id"].startswith("s2.")])
    assert gates.counts(rows)["mismatch"] > 0


def test_all_datasets_have_equal_length_columns(results):
    for r in results.values():
        for name, columns in r["datasets"].items():
            assert len({len(c) for c in columns.values()}) == 1, name


def test_noisy_helper_diverges_with_the_saved_gain(results):
    d = results["s3"]["datasets"]["noisy_estimates_unverified_noise"]
    assert np.abs(d["r_hat_luenberger"]).max() > 1e30
    assert np.abs(d["r_hat_wiener"]).max() < 100


def test_saved_gain_is_stable_only_with_one_innovation_sign(cfg):
    A = replay.s3_estimation.setup(cfg)["A"]
    gain = replay.s3_estimation.KO[:, None]
    assert np.all(np.linalg.eigvals(A + gain @ C).real < 0)
    assert np.linalg.eigvals(A - gain @ C).real.max() > 100


def test_sensitivity_as_coded_does_not_vanish_at_low_frequency(results):
    s = results["s4"]["datasets"]["sensitivity_as_coded_wrong_sign"]
    assert s["S_observer_abs"][0] > 0.01


def test_torque_event_is_sample_aligned(results):
    for script, name in (("s2", "torque"), ("s4", "response")):
        t = results[script]["datasets"][name]["t_s"]
        assert np.count_nonzero(np.isclose(t, 2.0, atol=1e-12)) == 1
