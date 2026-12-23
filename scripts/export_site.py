"""Write the data the site reads and the fixtures its JavaScript core is checked against.

Python is the reference implementation. Everything here comes from configs/ and vdlab.
"""
import argparse
import csv
import json
import re
import sys
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_lyapunov
from scipy.optimize import brentq

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from vdlab import actuator, closed_loop, control_config, controllers, estimation, loops, params, properties, robustness  # noqa: E402
from vdlab.model import matrices  # noqa: E402
from vdlab.replay import s3_estimation  # noqa: E402
from vdlab.simulate import simulate, time_grid, zoh  # noqa: E402

STRIDE = 50


def plain(node):
    """NumPy to JSON types, 13 significant digits."""
    if isinstance(node, dict):
        return {k: plain(v) for k, v in node.items()}
    if isinstance(node, (list, tuple, np.ndarray)):
        return [plain(v) for v in node]
    if isinstance(node, (bool, np.bool_)):
        return bool(node)
    if isinstance(node, (float, np.floating)):
        return float(f"{node:.13g}")
    if isinstance(node, (int, np.integer)):
        return int(node)
    return node


def site_data(cfg, settings, design, est):
    vehicle = {k: getattr(cfg.vehicle, k) for k in ("m", "J", "cf", "cr", "lf", "lr")}
    keys = ("reference", "torque", "torque_time", "horizon", "dt", "settling_band", "limits_nominal",
            "limits_stress", "noise_std", "noise_sample_time")
    version = re.search(r'^version = "(.+)"', (ROOT / "pyproject.toml").read_text(encoding="utf-8"), re.M)[1]
    return {"version": version, "vehicle": vehicle, "nominal": {"v": cfg.v, "mu": cfg.mu}, "envelope": cfg.envelope,
            "experiment": {k: settings[k] for k in keys},
            "design": {k: design[k] for k in ("K", "K2", "Kr", "L", "kp", "ki", "dc_yaw", "k_yaw", "A", "B")},
            "estimator_gains": estimation.gains(cfg, est, settings["observer_poles"]),
            "pole_factors": settings["pole_factors"], "observer_poles": settings["observer_poles"],
            "estimation": {k: est[k] for k in ("sample_time", "yaw_noise_std", "torque_noise_std", "steer_amplitude",
                                                "steer_frequency", "horizon", "statistics_from", "initial_r",
                                                "torque_step", "torque_step_time", "mismatch_mu")},
            "gramian": cfg.gramian}


def handling(cfg):
    """The car without feedback, for the handling lab: independent of the browser code."""
    out, h, turn = [], 0.005, float(np.radians(3.0))
    t = time_grid(10.0, h)
    for v, cr in ((5.0, 1.0), (15.0, 1.0), (30.0, 1.0), (60.0, 1.0), (30.0, 0.5)):
        changed = robustness.variant(cfg, v=v, cr=cr)
        A, B = matrices(changed.vehicle, v)
        steer = turn / properties.steady_state_gains(A, B)[1]
        error = simulate(A, B, np.full((len(t), 1), steer), h)[:, 1] - turn
        outside = np.nonzero(np.abs(error) > 0.02 * turn)[0]
        lateral, yaw = properties.zeros(A, B)
        out.append({"v": v, "cr": cr, "turn": turn, "steer": steer,
                    "zeta": properties.damping_ratio(A), "zero_lateral": lateral, "zero_yaw": yaw,
                    "overshoot_pct": 100 * max(0.0, float(error.max())) / turn,
                    "settling_s": float(t[outside[-1] + 1]),
                    "gramian": properties.scaled_gramian(changed, v)})
    return out


def lesson_facts(cfg, settings):
    """The numbers the lessons quote, computed independently of the browser code."""
    p, v = cfg.vehicle, cfg.v
    r = float(settings["reference"])
    A, B = matrices(p, v)
    det, trace = float(np.linalg.det(A)), float(np.trace(A))
    wn = float(np.sqrt(det))
    zeta = -trace / (2 * wn)
    sigma = float(-max(np.linalg.eigvals(A).real))
    h = 0.001
    t = time_grid(5.0, h)
    x = simulate(A, B, np.ones((len(t), 1)), h)
    y = x[:, 1] / properties.steady_state_gains(A, B)[1]
    outside = np.nonzero(np.abs(y - 1) > 0.02)[0]

    def discriminant(speed):
        roots = matrices(p, speed)[0]
        return np.trace(roots) ** 2 / 4 - np.linalg.det(roots)

    front, rear = p.m * v * r * p.lr / p.L, p.m * v * r * p.lf / p.L
    g = 9.80665
    r_limit = cfg.envelope["ay_max_g"] * g / v
    lateral_zero, yaw_zero = properties.zeros(A, B)
    gradient = properties.understeer_gradient(p)
    dc = properties.steady_state_gains(A, B)[1]
    closed_A, closed_B, _ = controllers.yaw_damping(A, B, cfg.k_yaw)
    matched = controllers.yaw_damping(A, B, cfg.k_yaw, match_open_loop_gain=True)[2]
    closed_dc = properties.steady_state_gains(closed_A, closed_B)[1]
    closed_y = simulate(closed_A, closed_B, np.ones((len(t), 1)), h)[:, 1] / closed_dc
    # equilibrium with the outside moment: unknowns vy and steering at the reference yaw rate
    held = np.linalg.solve(np.column_stack([A[:, 0], B[:, 0]]),
                           -A[:, 1] * r - np.array([0.0, float(settings["torque"]) / p.J]))
    design = controllers.design(cfg, settings)
    suite = controllers.suite(design)
    runs = {name: closed_loop.metrics(cfg, closed_loop.run_linear(cfg, suite[name], settings), settings)
            for name in ("yaw_pi", "integral_state_feedback")}
    est = control_config.load(params.CONFIG / "estimation.yaml")
    Ts, M = est["sample_time"], float(settings["torque"])
    W, V = estimation.intensities(est)
    Ad, _, Gd, _ = estimation.discretise(cfg, Ts, W)
    out_C = np.array([0.0, 1.0])
    sampled = {}
    for name, L in (("kalman", estimation.kalman_gain(cfg, Ts, W, V)),
                    ("observer", estimation.luenberger_gain(cfg, Ts, settings["observer_poles"]))):
        closed_loop_error = Ad - np.outer(L, out_C)
        noise = solve_discrete_lyapunov(closed_loop_error, np.outer(L, L) * V / Ts)
        sampled[name] = {
            "L": L, "std": float(np.sqrt(estimation.predicted_covariance(cfg, L, Ts, W, V)[0, 0])),
            "noise": float(np.sqrt(noise[0, 0])),
            "bias": float(np.linalg.solve(np.eye(2) - closed_loop_error, Gd * M)[0])}
    five = np.sort(np.linalg.eigvals(closed_loop.assemble(cfg, suite["observer_integral"])[0]).real)
    for name in ("observer_integral", "observer_estimated_integral", "observer_known_torque"):
        runs[name] = closed_loop.metrics(cfg, closed_loop.run_linear(cfg, suite[name], settings), settings)
    loop = loops.analyse(cfg, suite["integral_state_feedback"], observer_input="applied")

    def growth(speed):
        changed = robustness.variant(cfg, v=speed)
        return float(np.linalg.eigvals(closed_loop.assemble(changed, suite["state_feedback"])[0]).real.max())

    return {
        "sampledPole1": float(np.exp(settings["observer_poles"][0] * Ts)),
        "sampledPole2": float(np.exp(settings["observer_poles"][1] * Ts)),
        "observerBias": sampled["observer"]["bias"], "observerNoiseStd": sampled["observer"]["noise"],
        "observerStd": sampled["observer"]["std"], "kalmanBias": sampled["kalman"]["bias"],
        "kalmanStd": sampled["kalman"]["std"], "kalmanNoiseStd": sampled["kalman"]["noise"],
        "kalmanGain1": sampled["kalman"]["L"][0], "kalmanGain2": sampled["kalman"]["L"][1],
        "pole1": five[0], "pole2": five[1], "pole3": five[2], "pole4": five[3], "pole5": five[4],
        "designBias": float(np.linalg.solve(A - np.outer(design["L"], out_C), [0.0, -M / p.J])[0]),
        "observerPeakPct": runs["observer_integral"]["torque_peak_pct"],
        "estimatedPeakPct": runs["observer_estimated_integral"]["torque_peak_pct"],
        "estimatedFinalPct": runs["observer_estimated_integral"]["steady_state_error_pct"]
        if "steady_state_error_pct" in runs["observer_estimated_integral"]
        else closed_loop.steady_state_error_pct(cfg, suite["observer_estimated_integral"], settings),
        "knownPeakPct": runs["observer_known_torque"]["torque_peak_pct"],
        "phaseMarginDeg": loop["crossovers"][0]["phase_margin_deg"],
        "delayMarginMs": 1000 * loop["delay_margin_s"], "peakSensitivity": loop["sensitivity_peak"],
        "speedLimit": float(brentq(growth, cfg.v, 60.0, xtol=1e-10)),
        "doubleSpeedDecay": float(-max(np.linalg.eigvals(matrices(p, 2 * v)[0]).real)),
        "peakYawGain": float(max(properties.steady_state_gains(*matrices(p, s))[1]
                                 for s in np.arange(5.0, 60.0, 0.001))),
        "yawZero": yaw_zero, "lateralZero": lateral_zero, "dcYaw": dc, "understeerK": gradient,
        "understeerDegPerG": properties.understeer_gradient_deg_per_g(p),
        "characteristicSpeed": float(np.sqrt(p.L / gradient)),
        "turnSteerDeg": float(np.degrees((p.L + gradient * 20**2) / 100)),
        "neutralRearStiffness": p.cf * p.lf / p.lr, "closedDc": closed_dc, "prefilter": matched,
        "closedWn": float(np.sqrt(np.linalg.det(closed_A))), "closedZeta": properties.damping_ratio(closed_A),
        "closedOvershootPct": float(100 * (closed_y.max() - 1)), "piKi": design["ki"],
        "steerNoTorqueDeg": float(np.degrees(r / dc)), "steerTorqueDeg": float(np.degrees(held[1])),
        "piPeakPct": runs["yaw_pi"]["torque_peak_pct"],
        "isfPeakPct": runs["integral_state_feedback"]["torque_peak_pct"],
        "piSteerDeg": runs["yaw_pi"]["peak_steer_deg"],
        "isfSteerDeg": runs["integral_state_feedback"]["peak_steer_deg"],
        "exSideslipDeg": float(np.degrees(np.arctan(-0.5 / 20))), "exRadius": float(np.hypot(20, 0.5) / 0.2),
        "exAy": v * r, "exAyG": v * r / g,
        "vyZeroSpeed": properties.lateral_zero_crossing_speed(p),
        "unitSlipForce": p.cf * np.pi / 180, "unitSlipAccel": p.cf * np.pi / 180 / p.m,
        "frontForce": front, "rearForce": rear,
        "frontSlipDeg": float(np.degrees(front / p.cf)), "rearSlipDeg": float(np.degrees(rear / p.cr)),
        "limitYawDeg": float(np.degrees(r_limit)),
        "limitFrontSlipDeg": float(np.degrees(p.m * v * r_limit * p.lr / p.L / p.cf)),
        "singularSpeed": properties.singular_speed(p), "criticalInertia": p.m * p.lf * p.lr,
        "neutralFrontStiffness": p.cr * p.lr / p.lf, "observability": -float(A[1, 0]),
        "wn": wn, "zeta": zeta, "sigma": sigma, "fourOverSigma": 4 / sigma,
        "settling": float(t[outside[-1] + 1]), "overshootPct": float(100 * (y.max() - 1)),
        "formulaOvershootPct": float(100 * np.exp(-np.pi * zeta / np.sqrt(1 - zeta**2))),
        "complexOnset": float(brentq(discriminant, 1.0, 29.0)),
    }


def studies(results: Path):
    """Precomputed studies the site shows; copied from results/, never retyped."""
    def read(name):
        return json.loads((results / "p2_1" / name).read_text(encoding="utf-8"))

    def rows(name, keys):
        with (results / "p2_1" / name).open(encoding="utf-8", newline="") as handle:
            out = []
            for row in csv.DictReader(handle):
                cell = {}
                for key in keys:
                    text = row[key]
                    try:
                        cell[key] = None if text == "" else float(text)
                    except ValueError:
                        cell[key] = text
                out.append(cell)
        return out

    benchmark, actuator_study, estimation_study = (read(n) for n in ("benchmark.json", "actuator.json",
                                                                     "estimation.json"))
    return {
        "tradeoff": [{k: r[k] for k in ("controller", "parameter", "peak_steer_deg", "torque_peak_pct")}
                     for r in benchmark["tradeoff"]],
        "actuator_map": actuator_study["map"],
        "speed": rows("speed_sweep.csv", ["v_mps", "design", "controller", "status", "torque_peak_pct"]),
        "stiffness": rows("stiffness_maps.csv", ["v_mps", "controller", "cf", "cr", "status", "torque_peak_pct",
                                                 "open_loop_unstable"]),
        "uncertainty": read("uncertainty.json"),
        "disturbance_map": estimation_study["disturbance_map"],
        "mismatch_map": estimation_study["mismatch_map"],
        "initial_error": estimation_study["initial_error"],
    }


def thin(run, keys=("vy_mps", "r_radps", "delta_rad")):
    return {k: run[k][::STRIDE] for k in keys}


def fixtures(cfg, settings, design, est):
    suite = controllers.suite(design)
    out = {"stride": STRIDE, "open_loop": [], "closed_loop": [], "limited": [], "estimator": {}}
    for case in ({}, {"v": 5.0}, {"v": 55.0, "cr": 0.5}, {"v": 20.0, "cf": 0.7, "m": 1.2, "J": 0.8}):
        changed = robustness.variant(cfg, **case)
        A, B = matrices(changed.vehicle, changed.v)
        Ad, Bd = zoh(A, B, settings["dt"])
        t = time_grid(2.0, settings["dt"])
        x = simulate(A, B, np.full((len(t), 1), 0.01), settings["dt"])
        out["open_loop"].append({"case": case, "A": A, "B": B[:, 0], "Ad": Ad, "Bd": Bd[:, 0], "delta": 0.01,
                                 "vy_mps": x[::STRIDE, 0], "r_radps": x[::STRIDE, 1]})
    for case in ({}, {"v": 40.0, "cr": 0.6}):
        changed = robustness.variant(cfg, **case)
        for name, c in suite.items():
            run = closed_loop.run_linear(changed, c, settings)
            out["closed_loop"].append({"case": case, "controller": name, "signals": thin(run),
                                       "metrics": closed_loop.metrics(changed, run, settings)})
    stress = {"angle": np.radians(settings["limits_stress"]["angle"]),
              "rate": np.radians(settings["limits_stress"]["rate"])}
    for name, anti_windup, feed in (("yaw_pi", True, "applied"), ("yaw_pi", False, "applied"),
                                    ("observer_integral", True, "applied"), ("observer_integral", True, "command")):
        run = actuator.run_sampled(cfg, suite[name], settings, anti_windup=anti_windup, observer_input=feed, **stress)
        out["limited"].append({"controller": name, "anti_windup": anti_windup, "observer_input": feed,
                               "signals": thin(run, ("vy_mps", "r_radps", "delta_rad", "delta_cmd_rad"))})
    out["design"] = []
    for kp, speed_up in ((0.3, 0.6), (1.0, 1.0), (2.0, 3.0)):
        d = controllers.design(cfg, {**settings, "pi_kp": kp,
                                     "pole_factors": [f * speed_up for f in settings["pole_factors"]]})
        out["design"].append({"kp": kp, "speed_up": speed_up, "ki": d["ki"], "K": d["K"], "K2": d["K2"], "Kr": d["Kr"]})
    out["abscissa"] = []
    for case in ({}, {"v": 55.0, "cr": 0.4}, {"v": 50.0, "cf": 1.3}):
        changed = robustness.variant(cfg, **case)
        for name, c in suite.items():
            M, _ = closed_loop.assemble(changed, c)
            roots = sorted(np.linalg.eigvals(M), key=lambda z: (z.real, z.imag))
            out["abscissa"].append({"case": case, "controller": name, "value": np.linalg.eigvals(M).real.max(),
                                    "poles": [[z.real, z.imag] for z in roots]})
    out["gains"] = []
    for sensor, process, pole_scale in ((1.0, 1.0, 1.0), (4.0, 0.25, 0.1), (0.25, 4.0, 0.5)):
        W, V = estimation.intensities(est, sensor, process)
        Ts = est["sample_time"]
        out["gains"].append({
            "sensor": sensor, "process": process, "pole_scale": pole_scale, "Qd": estimation.discretise(cfg, Ts, W)[3],
            "kalman": estimation.kalman_gain(cfg, Ts, W, V),
            "luenberger": estimation.luenberger_gain(cfg, Ts, [s * pole_scale for s in settings["observer_poles"]])})
    out["lessons"] = lesson_facts(cfg, settings)
    out["handling"] = handling(cfg)
    record = estimation.truth(cfg, est, 0, torque_step=True)
    L = estimation.gains(cfg, est, settings["observer_poles"])["kalman"]
    out["estimator"] = {"Ts": est["sample_time"], "L": L, "delta_rad": record["delta_rad"], "y": record["y"],
                        "estimate": estimation.estimate(cfg, est, record, L)[::10]}
    return out


HISTORICAL_PLOTS = ("s1_a07_vy_dc_gain", "s2_torque", "s4_sensitivity_as_coded_wrong_sign")


def research(root: Path):
    """The hub's downloads, copied from results/, with the replay gates and an index of the files."""
    results, out = ROOT / "results", root / "site" / "research"
    wanted = [(f"Historical replay, script {s.name[1:]}", sorted(s.glob("*.csv")), f"replay/{s.name}")
              for s in sorted((results / "replay").iterdir())]
    wanted.append(("Corrected study, sweeps", sorted((results / "p2_1").glob("*.csv")), "studies"))
    wanted.append(("Corrected study, time and frequency responses", sorted((results / "p2" / "data").glob("*.csv")),
                   "responses"))
    wanted.append(("Records and parameters", [results / "gates.json", results / "replay_index.json",
                                              ROOT / "configs" / "vehicle.yaml", ROOT / "configs" / "control.yaml",
                                              ROOT / "configs" / "estimation.yaml"], "records"))
    wanted.append(("plots", [results / "figures" / f"{name}.svg" for name in HISTORICAL_PLOTS], "plots"))
    groups = []
    for title, sources, folder in wanted:
        files = []
        for source in sources:
            target = out / folder / source.name
            target.parent.mkdir(parents=True, exist_ok=True)
            data = source.read_bytes().replace(b"\r\n", b"\n")
            target.write_bytes(data)
            files.append({"name": source.name, "href": f"research/{folder}/{source.name}",
                          "kb": max(1, round(len(data) / 1024))})
        if title != "plots":
            groups.append({"title": title, "files": files})
    gates = json.loads((results / "gates.json").read_text(encoding="utf-8"))
    return {"counts": gates["counts"], "groups": groups, "s3_disturbance_scale": s3_estimation.SCALE,
            "gates": [{k: g[k] for k in ("id", "saved", "places", "replay", "verdict")} for g in gates["gates"]]}


def export(root: Path):
    cfg = params.load()
    settings = control_config.load()
    est = control_config.load(params.CONFIG / "estimation.yaml")
    design = controllers.design(cfg, settings)
    for path, data in ((root / "site" / "data" / "model.json", site_data(cfg, settings, design, est)),
                       (root / "site" / "data" / "studies.json", studies(ROOT / "results")),
                       (root / "tests" / "fixtures" / "parity.json", fixtures(cfg, settings, design, est)),
                       (root / "site" / "data" / "research.json", research(root))):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes((json.dumps(plain(data), indent=None, separators=(",", ":")) + "\n").encode("utf-8"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=ROOT)
    export(parser.parse_args().out)
