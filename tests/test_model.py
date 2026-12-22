import numpy as np
import pytest
from scipy.integrate import solve_ivp

from vdlab import params
from vdlab.model import C, disturbance_vector, envelope_flags, historical_matrices, matrices, rhs_from_forces
from vdlab.simulate import simulate


@pytest.mark.parametrize("v,mu", [(5.0, 1.0), (30.0, 1.0), (30.0, 0.3), (60.0, 0.7)])
def test_matrices_equal_axle_force_balance(cfg, v, mu):
    p = cfg.vehicle
    A, B = matrices(p, v, mu)
    rng = np.random.default_rng(0)
    for _ in range(20):
        x, delta, mz = rng.normal(size=2), rng.normal(), rng.normal() * 1000
        linear = A @ x + B[:, 0] * delta + disturbance_vector(p)[:, 0] * mz
        assert np.allclose(linear, rhs_from_forces(p, x, delta, v, mu, mz), rtol=1e-12, atol=1e-10)


def test_force_balance_check_can_fail(cfg):
    A, B = matrices(cfg.vehicle, 30.0)
    wrong = A.copy()
    wrong[0, 1] *= -1
    x = np.array([0.1, 0.1])
    assert not np.allclose(wrong @ x, rhs_from_forces(cfg.vehicle, x, 0.0, 30.0))


@pytest.mark.parametrize("v", [0.0, -1.0, float("nan"), float("inf")])
def test_product_model_rejects_non_positive_speed(cfg, v):
    with pytest.raises(ValueError):
        matrices(cfg.vehicle, v)


def test_reverse_speed_is_available_only_as_history(cfg):
    A, _ = historical_matrices(cfg.vehicle, -30.0)
    assert np.all(np.linalg.eigvals(A).real > 0)
    with pytest.raises(ValueError):
        historical_matrices(cfg.vehicle, 0.0)


@pytest.mark.parametrize("mu", [0.0, -0.1, 1.5])
def test_stiffness_multiplier_range(cfg, mu):
    with pytest.raises(ValueError):
        matrices(cfg.vehicle, 30.0, mu)


def test_zoh_agrees_with_adaptive_integration(cfg):
    A, B = matrices(cfg.vehicle, 30.0)
    h = 0.01
    u = np.where(np.arange(201) * h < 1.0 - 1e-9, 0.02, -0.01)[:, None]
    exact = simulate(A, B, u, h)
    x = np.zeros(2)
    for start, stop, value, index in ((0.0, 1.0, 0.02, 100), (1.0, 2.0, -0.01, 200)):
        sol = solve_ivp(lambda _, s: A @ s + B[:, 0] * value, (start, stop), x, rtol=1e-11, atol=1e-13)
        x = sol.y[:, -1]
        assert np.allclose(exact[index], x, rtol=1e-8, atol=1e-10)


def test_envelope_flags_the_course_step_but_not_a_small_one(cfg):
    A, B = matrices(cfg.vehicle, 30.0)
    for command, expected in ((0.05, True), (0.005, False)):
        x = simulate(A, B, np.full((3001, 1), command), 1e-3)
        flags = envelope_flags(cfg, x, command, 30.0)
        assert flags["ay_exceeded"] is expected
    assert np.array_equal(C, [[0.0, 1.0]])


@pytest.mark.parametrize("old,new", [('source: course, note: "total mass"', 'source: guess, note: "total mass"'),
                                     ('unit: "kg",     source', 'source')])
def test_parameters_need_a_unit_and_a_known_source(tmp_path, old, new):
    text = (params.CONFIG / "vehicle.yaml").read_text(encoding="utf-8")
    assert old in text
    path = tmp_path / "bad.yaml"
    path.write_text(text.replace(old, new), encoding="utf-8")
    with pytest.raises(ValueError):
        params.load(path)


def test_block_evaluation_equals_the_plain_recursion():
    from vdlab.simulate import run_discrete
    rng = np.random.default_rng(1)
    Ad = np.array([[0.99, 0.05, 0.0], [-0.04, 0.97, 0.01], [0.0, 0.02, 1.001]])
    Bd, u = rng.standard_normal((3, 2)), rng.standard_normal((517, 2))
    x, expected = np.array([1.0, -2.0, 0.5]), []
    for uk in u:
        expected.append(x)
        x = Ad @ x + Bd @ uk
    assert np.allclose(run_discrete(Ad, Bd, u, [1.0, -2.0, 0.5]), expected, rtol=1e-11, atol=1e-12)
