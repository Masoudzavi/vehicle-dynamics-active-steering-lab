import control as ct
import numpy as np
import pytest

from vdlab import properties as pr
from vdlab.model import C, matrices


def test_transfer_functions_match_python_control(cfg):
    A, B = matrices(cfg.vehicle, 30.0)
    num_vy, num_r, den = pr.transfer_polynomials(A, B)
    sys = ct.ss(A, B, np.eye(2), np.zeros((2, 1)))
    for w in (0.1, 1.0, 10.0, 100.0):
        s = 1j * w
        expected = np.array([np.polyval(num_vy, s), np.polyval(num_r, s)]) / np.polyval(den, s)
        assert np.allclose(np.ravel(sys(s)), expected)


def test_dc_gain_and_poles(cfg):
    A, B = matrices(cfg.vehicle, 30.0)
    num_vy, num_r, den = pr.transfer_polynomials(A, B)
    assert np.allclose(pr.steady_state_gains(A, B), [num_vy[-1] / den[-1], num_r[-1] / den[-1]])
    assert np.allclose(np.sort_complex(np.roots(den)), np.sort_complex(np.linalg.eigvals(A)))


def test_reachability_is_lost_at_one_positive_speed(cfg):
    p = cfg.vehicle
    v0 = pr.singular_speed(p)
    A, B = matrices(p, v0)
    assert abs(pr.reachability_determinant(A, B)) < 1e-6
    assert pr.pbh_margin(A, B) < 1e-9
    assert np.all(np.linalg.eigvals(A).real < 0)  # stabilizable all the same
    assert pr.pbh_margin(*matrices(p, 30.0)) > 1.0


def test_determinant_formula_matches_matrix_and_shorter_formula_does_not(cfg):
    for v in (5.0, 30.0, 70.0):
        A, B = matrices(cfg.vehicle, v)
        assert np.isclose(pr.reachability_determinant(A, B), np.linalg.det(np.hstack([B, A @ B])))
        truncated = B[0, 0] * A[1, 1] - B[1, 0] * A[1, 0]
        assert not np.isclose(truncated, np.linalg.det(np.hstack([B, A @ B])), rtol=0.5)


def test_scaled_gramian_shows_conditioning(cfg):
    conds = [pr.scaled_gramian(cfg, v)["cond"] for v in (pr.singular_speed(cfg.vehicle), 5.0, 15.0, 30.0, 60.0)]
    assert conds == sorted(conds, reverse=True)
    assert conds[0] > 1e9 and conds[-1] < 10


def test_observable_from_yaw_rate(cfg):
    for v in (1.0, 30.0, 60.0):
        A, _ = matrices(cfg.vehicle, v)
        assert np.linalg.matrix_rank(np.vstack([C, C @ A])) == 2
        assert np.isclose(pr.observability_determinant(A), -A[1, 0])


@pytest.mark.parametrize("v", [10.0, 16.845061703660534, 30.0, 60.0])
@pytest.mark.parametrize("mu", [1.0, 0.3])
def test_car_understeers_at_every_speed(cfg, v, mu):
    p = cfg.vehicle
    gain = pr.steady_state_gains(*matrices(p, v, mu))[1]
    assert np.isclose(gain, pr.yaw_gain_from_gradient(p, v, mu))
    delta_per_r = 1.0 / gain
    assert np.isclose((delta_per_r - p.L / v) / v, pr.understeer_gradient(p) / mu)
    assert pr.understeer_gradient(p) > 0


def test_lateral_zero_crossing_is_separate_from_handling(cfg):
    p = cfg.vehicle
    v = pr.lateral_zero_crossing_speed(p)
    below, above = pr.zeros(*matrices(p, v - 1)), pr.zeros(*matrices(p, v + 1))
    assert below[0] < 0 < above[0]  # vy zero moves into the right half plane
    assert below[1] < 0 and above[1] < 0  # yaw zero does not
    assert not np.isclose(pr.understeer_gradient(p), 0.0)


def test_damping_ratio_and_time_constant_for_real_poles(cfg):
    A = np.diag([-2.0, -8.0])
    assert np.isclose(pr.damping_ratio(A), 1.25)
    assert np.isclose(pr.modal_time_constant(A), 0.5)
    with pytest.raises(ValueError):
        pr.damping_ratio(np.diag([-1.0, 1.0]))
    with pytest.raises(ValueError):
        pr.modal_time_constant(np.diag([-1.0, 0.0]))


def test_stability_map_masks_invalid_cells(cfg):
    out = pr.stability_map(cfg.vehicle, [-5.0, 0.0, 5.0], [1.0, 0.2])
    assert np.all(np.isnan(out["zeta"][:, :2])) and np.all(np.isfinite(out["zeta"][:, 2]))


def test_gramian_matches_an_independent_lyapunov_form_at_low_speed(cfg):
    # for a stable plant W(T) = P - e^(AT) P e^(A'T) with A P + P A' + B B' = 0
    from scipy.linalg import expm, solve_continuous_lyapunov

    g = cfg.gramian
    S = np.diag([g["vy"], g["r"]])
    for v in (5.0, 15.0, 30.0):
        A, B = matrices(cfg.vehicle, v)
        a, b = np.linalg.solve(S, A @ S), np.linalg.solve(S, B) * g["delta"]
        P = solve_continuous_lyapunov(a, -b @ b.T)
        phi = expm(a * g["T"])
        low, high = np.linalg.eigvalsh(P - phi @ P @ phi.T)
        assert pr.scaled_gramian(cfg, v)["cond"] == pytest.approx(high / low, rel=1e-10)
