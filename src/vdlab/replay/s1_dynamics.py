"""Dynamics study: the 17 analyses of the first script."""
from __future__ import annotations

import numpy as np
from scipy.optimize import brentq

from ..metrics import step_metrics
from ..model import C, stiffness_terms
from ..properties import damping_ratio
from ..simulate import simulate
from .common import eig_sorted, grid, plant, pole_columns

K_YAW = 0.5


def _zeta(cfg, v, mu=1.0):
    return damping_ratio(plant(cfg, v, mu)[0])


def _closed(cfg, v, mu):
    A, B = plant(cfg, v, mu)
    return A - K_YAW * B @ C


def _script_zeta(M):
    """-Re(p)/|p| of one pole, as scripted. It returns 1 for any negative real pole."""
    p = np.linalg.eigvals(M)[0]
    return float(-p.real / abs(p))


def run(cfg) -> dict:
    p = cfg.vehicle
    alpha, beta, gamma = stiffness_terms(p)
    b1, b2 = p.cf / p.m, p.cf * p.lf / p.J
    data, printed = {}, {}

    # 1 reachability / observability determinants, both speed signs
    v = np.concatenate([grid(-70, 0.1, -0.1), grid(0.1, 0.1, 70)])
    pairs = [plant(cfg, s) for s in v]
    data["a01_determinants"] = {
        "v_mps": v,
        "det_reach": np.array([np.linalg.det(np.hstack([B, A @ B])) for A, B in pairs]),
        "det_obs": np.array([np.linalg.det(np.vstack([C, C @ A])) for A, B in pairs])}
    # 2 eigenvalue locus
    for name, speeds in (("a02_poles_forward", grid(0.1, 0.2, 70)), ("a02_poles_reverse_math_only", -grid(0.1, 0.2, 25))):
        data[name] = pole_columns(speeds, [eig_sorted(plant(cfg, s)[0]) for s in speeds])
    # 3 damping vs speed
    v = grid(0.1, 0.1, 70)
    data["a03_damping"] = {"v_mps": v, "zeta": np.array([_zeta(cfg, s) for s in v])}
    printed["s1.zeta1_speed"] = brentq(lambda s: _zeta(cfg, s) - 1.0, 0.1, 20)
    printed["s1.zeta07_speed"] = brentq(lambda s: _zeta(cfg, s) - 0.7, 20, 40)
    # 4 zero locus
    v = np.concatenate([grid(-40, 0.1, -0.1), grid(0.1, 0.1, 40)])
    data["a04_zeros"] = {"v_mps": v, "zero_r": -(alpha / v + beta * b1 / (p.J * b2 * v)),
                         "zero_vy": -(beta * b2 / (p.m * b1 * v) + gamma / v - b2 / b1 * v)}
    printed["s1.vy_zero_speed"] = float(np.sqrt(beta / p.m + gamma * b1 / b2))
    # 5 frequency response at 30 m/s
    A, B = plant(cfg, 30.0)
    w = np.logspace(-2, 3, 501)
    H = np.array([np.linalg.solve(1j * wi * np.eye(2) - A, B)[:, 0] for wi in w])
    data["a05_frequency"] = {"w_radps": w, "vy_re": H[:, 0].real, "vy_im": H[:, 0].imag,
                             "r_re": H[:, 1].real, "r_im": H[:, 1].imag}
    # 6 step of 0.05 rad at 30 m/s; metrics on a fine grid
    h = 2e-5
    t = np.arange(int(round(2.5 / h))) * h
    x = simulate(A, B, np.full((len(t), 1), 0.05), h)
    final = -np.linalg.solve(A, B)[:, 0] * 0.05
    for index, name in ((1, "r"), (0, "vy")):
        m = step_metrics(t, x[:, index], float(final[index]))
        for key in ("rise_time", "settling_time", "overshoot_pct", "peak", "peak_time"):
            printed[f"s1.{name}_{key}"] = m[key]
        printed[f"s1.{name}_final"] = float(final[index])
    keep = slice(0, int(round(2.0 / h)) + 1, 500)
    data["a06_step"] = {"t_s": t[keep], "vy_mps": x[keep, 0], "r_radps": x[keep, 1]}
    # 7 "handling" from the vy DC gain (the script calls its zero neutral steer)
    v = grid(0.1, 0.1, 70)
    data["a07_vy_dc_gain"] = {"v_mps": v, "vy_per_rad": np.array(
        [-np.linalg.solve(*plant(cfg, s))[0, 0] for s in v])}
    # 8 and 9 proxy metrics from the canonical second-order formulae
    zeta = data["a03_damping"]["zeta"]
    under = zeta < 1
    root = np.sqrt(np.where(under, 1 - zeta**2, 1.0))
    overshoot = np.where(under, 100 * np.exp(-zeta * np.pi / root), 0.0)
    decay = np.array([-np.trace(plant(cfg, s)[0]) / 2 for s in v])  # zeta * wn
    data["a08_proxy_metrics"] = {"v_mps": v, "overshoot_proxy_pct": overshoot, "settling_proxy_s": 4 / decay}
    printed["s1.proxy_os5_speed"] = float(v[np.argmax(overshoot > 5)])
    printed["s1.proxy_ts1_speed"] = float(v[np.argmax(4 / decay > 1)])
    data["a09_time_constant"] = {"v_mps": v, "tau_proxy_s": 1 / decay}
    # 10 damping vs stiffness multiplier at 30 m/s
    mu = grid(0.1, 0.01, 1.0)
    data["a10_damping_vs_mu"] = {"mu": mu, "zeta": np.array([_zeta(cfg, 30.0, min(m, 1.0)) for m in mu])}
    # 11 damping vs speed for three multipliers
    v = grid(0.1, 0.5, 40)
    data["a11_damping_three_mu"] = {"v_mps": v, **{f"zeta_mu{m}": np.array([_zeta(cfg, s, m) for s in v])
                                                   for m in (1.0, 0.7, 0.2)}}
    printed["s1.wet_zeta06_speed"] = float(v[np.argmax(data["a11_damping_three_mu"]["zeta_mu0.7"] < 0.6)])
    # 12 and 14 surfaces
    vv, mm = np.meshgrid(np.linspace(1, 70, 50), np.linspace(0.1, 1.0, 50))
    cells = list(zip(vv.ravel(), np.minimum(mm.ravel(), 1.0)))
    data["a12_damping_surface"] = {"v_mps": vv.ravel(), "mu": mm.ravel(),
                                   "zeta_open": np.array([_zeta(cfg, s, m) for s, m in cells])}
    data["a14_closed_surface"] = {"v_mps": vv.ravel(), "mu": mm.ravel(),
                                  "zeta_closed_script": np.array([_script_zeta(_closed(cfg, s, m)) for s, m in cells])}
    # 13 open vs closed at mu = 0.2
    v = grid(1, 0.5, 40)
    data["a13_open_closed_mu02"] = {
        "v_mps": v, "zeta_open": np.array([_zeta(cfg, s, 0.2) for s in v]),
        "zeta_closed_script": np.array([_script_zeta(_closed(cfg, s, 0.2)) for s in v])}
    # 15 comparison table
    rows = ((0.3, 40.0), (0.5, 30.0), (0.7, 50.0), (1.0, 60.0))
    open_, closed = [], []
    for m, s in rows:
        open_.append(_zeta(cfg, s, m))
        closed.append(_script_zeta(_closed(cfg, s, m)))
        printed[f"s1.table_mu{m}_v{int(s)}_open"] = open_[-1]
        printed[f"s1.table_mu{m}_v{int(s)}_closed"] = closed[-1]
    data["a15_table"] = {"mu": np.array([r[0] for r in rows]), "v_mps": np.array([r[1] for r in rows]),
                         "zeta_open": np.array(open_), "zeta_closed_script": np.array(closed)}
    # 16 step at mu = 0.2, 15 m/s
    A, B = plant(cfg, 15.0, 0.2)
    t = grid(0, 0.01, 10)
    u = np.full((len(t), 1), 0.05)
    data["a16_step_icy"] = {"t_s": t, "r_open_radps": simulate(A, B, u, 0.01)[:, 1],
                            "r_damped_radps": simulate(A - K_YAW * B @ C, B, u, 0.01)[:, 1]}
    # 17 pole loci
    v = grid(1, 0.5, 40)
    data["a17_poles_open"] = pole_columns(v, [eig_sorted(plant(cfg, s, 0.2)[0]) for s in v])
    data["a17_poles_damped"] = pole_columns(v, [eig_sorted(_closed(cfg, s, 0.2)) for s in v])
    printed["s1.k_yaw"] = K_YAW
    return {"datasets": data, "printed": printed, "notes": [
        "Step metrics are computed on a fine grid; MATLAB stepinfo samples its own grid.",
        "Negative speeds are algebraic extrapolation, not reversing behaviour.",
        "'closed' damping uses the script's one-pole formula, which saturates at 1 for real poles.",
        "Proxy overshoot and settling ignore the transfer zero."]}
