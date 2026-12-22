"""Write the data the site reads and the fixtures its JavaScript core is checked against.

Python is the reference implementation. Everything here comes from configs/ and vdlab.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from vdlab import actuator, closed_loop, control_config, controllers, estimation, params, robustness  # noqa: E402
from vdlab.model import matrices  # noqa: E402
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
    return {"vehicle": vehicle, "nominal": {"v": cfg.v, "mu": cfg.mu}, "envelope": cfg.envelope,
            "experiment": {k: settings[k] for k in keys},
            "design": {k: design[k] for k in ("K", "K2", "Kr", "L", "kp", "ki", "dc_yaw", "k_yaw", "A", "B")},
            "estimator_gains": estimation.gains(cfg, est, settings["observer_poles"])}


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
    record = estimation.truth(cfg, est, 0, torque_step=True)
    L = estimation.gains(cfg, est, settings["observer_poles"])["kalman"]
    out["estimator"] = {"Ts": est["sample_time"], "L": L, "delta_rad": record["delta_rad"], "y": record["y"],
                        "estimate": estimation.estimate(cfg, est, record, L)[::10]}
    return out


def export(root: Path):
    cfg = params.load()
    settings = control_config.load()
    est = control_config.load(params.CONFIG / "estimation.yaml")
    design = controllers.design(cfg, settings)
    for path, data in ((root / "site" / "data" / "model.json", site_data(cfg, settings, design, est)),
                       (root / "tests" / "fixtures" / "parity.json", fixtures(cfg, settings, design, est))):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes((json.dumps(plain(data), indent=None, separators=(",", ":")) + "\n").encode("utf-8"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=ROOT)
    export(parser.parse_args().out)
