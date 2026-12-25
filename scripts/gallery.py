"""Research gallery: figures, one-sentence findings and the plotted data.

Everything is drawn from the model or from the study results in results/. No finding contains a typed
number. Run: python scripts/gallery.py
"""
import argparse
import csv
import io
import json
import sys
from pathlib import Path

import matplotlib
import numpy as np
from scipy.optimize import brentq

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from vdlab import closed_loop, control_config, controllers, params, properties, robustness  # noqa: E402
from vdlab.model import matrices  # noqa: E402

PAGE, INK, INK2, GRID = "#111c2e", "#e9eef6", "#9fb0c6", "#25324a"
SERIES = ["#338ced", "#e76624", "#00a888"]
DASHES = ["-", "--", ":"]
NAMES = {"feedforward": "Feedforward", "yaw_damping": "Yaw damping", "state_feedback": "State feedback (vy measured)",
         "yaw_pi": "Yaw-rate PI", "integral_state_feedback": "Integral state feedback (vy measured)",
         "observer_integral": "Observer integral"}
STYLE = {"svg.hashsalt": "vdlab-gallery", "svg.fonttype": "path", "font.family": "DejaVu Sans", "font.size": 12,
         "figure.facecolor": PAGE, "axes.facecolor": PAGE, "savefig.facecolor": PAGE, "text.color": INK,
         "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "axes.edgecolor": GRID,
         "axes.grid": True, "grid.color": GRID, "axes.spines.top": False, "axes.spines.right": False,
         "lines.linewidth": 2.0, "legend.frameon": False, "legend.fontsize": 11}
SPEEDS = np.arange(5.0, 60.5, 0.5)


def read_csv(path: Path) -> dict:
    with path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    out = {}
    for key in rows[0]:
        try:
            out[key] = np.array([float(r[key]) if r[key] else np.nan for r in rows])
        except ValueError:
            out[key] = np.array([r[key] for r in rows])
    return out


def study(name: str) -> dict:
    return json.loads((ROOT / "results" / "p2_1" / name).read_text(encoding="utf-8"))


def cell(value):
    if isinstance(value, (float, np.floating)):
        return "" if np.isnan(value) else f"{value:.8g}"
    return str(value)


class Gallery:
    def __init__(self, root: Path):
        self.root = root
        self.entries = []

    def add(self, key, group, title, finding, settings, columns: dict, fig):
        """columns: name -> sequence, all of one length; they are the downloadable data."""
        figure = self.root / "site" / "gallery" / f"{key}.svg"
        table = self.root / "site" / "gallery" / "data" / f"{key}.csv"
        table.parent.mkdir(parents=True, exist_ok=True)
        fig.tight_layout()
        buffer = io.BytesIO()
        fig.savefig(buffer, format="svg", metadata={"Date": None, "Creator": "vdlab"})
        plt.close(fig)
        figure.write_bytes(buffer.getvalue().replace(b"\r\n", b"\n"))
        rows = [",".join(columns)] + [",".join(cell(v) for v in row) for row in zip(*columns.values())]
        table.write_bytes(("\n".join(rows) + "\n").encode("utf-8"))
        self.entries.append({"key": key, "group": group, "title": title, "finding": finding, "settings": settings})


def lines(x, series: dict, xlabel, ylabel, marker=None):
    fig, ax = plt.subplots(figsize=(5.0, 3.6))
    for i, (name, values) in enumerate(series.items()):
        ax.plot(x, values, color=SERIES[i], linestyle=DASHES[i], label=name, marker=marker, markersize=5)
    ax.set(xlabel=xlabel, ylabel=ylabel)
    if len(series) > 1:
        ax.legend()
    return fig, ax


def heat(values, rows, columns, xlabel, ylabel, unit, marks=None):
    """One hue, dark to bright; every cell carries its number or a word."""
    fig, ax = plt.subplots(figsize=(5.0, 4.6))
    ramp = LinearSegmentedColormap.from_list("blue", ["#17263f", "#2a6fbd"])
    ax.imshow(np.ma.masked_invalid(values), cmap=ramp, aspect="auto", origin="lower")
    for i in range(len(rows)):
        for j in range(len(columns)):
            word = marks[i][j] if marks else ""
            text = word if np.isnan(values[i, j]) else f"{values[i, j]:.0f}{word}"
            ax.text(j, i, text, ha="center", va="center", fontsize=9, color="#ff8a80" if word == "unst." else INK)
    ax.set_xticks(range(len(columns)), [f"{c:g}" for c in columns])
    ax.set_yticks(range(len(rows)), [f"{r:g}" for r in rows])
    ax.set(xlabel=xlabel, ylabel=ylabel)
    ax.set_title(unit, fontsize=10, color=INK2, loc="left")
    ax.grid(False)
    return fig


def vehicle_figures(g: Gallery, cfg):
    p = cfg.vehicle
    nominal = f"Nominal car, speed {SPEEDS[0]:g} to {SPEEDS[-1]:g} m/s."

    fine = np.arange(SPEEDS[0], SPEEDS[-1] + 0.01, 0.05)
    poles = np.array([np.sort_complex(np.linalg.eigvals(matrices(p, v)[0])) for v in fine])
    fig, ax = plt.subplots(figsize=(5.0, 3.6))
    for i in range(2):
        ax.plot(poles[:, i].real, poles[:, i].imag, color=SERIES[i], linestyle=DASHES[i])
    for v in (10.0, 30.0, 60.0):
        root = poles[int(np.argmin(abs(fine - v))), 1]
        ax.plot(root.real, root.imag, "o", color=INK, markersize=5)
        ax.annotate(f"{v:g} m/s", (root.real, root.imag), textcoords="offset points",
                    xytext={10.0: (8, -4), 30.0: (-34, -16), 60.0: (-24, 8)}[v], fontsize=10)
    ax.set(xlabel="real part [1/s]", ylabel="imaginary part [1/s]", xlim=(-30, 0))
    onset = fine[np.argmax(np.abs(poles[:, 1].imag) > 0)]
    g.add("poles", "Vehicle", "Poles against speed",
          f"The poles become a complex pair near {onset:.0f} m/s and move toward the imaginary axis as speed rises.",
          nominal + " Poles left of -30 1/s are outside the frame.",
          {"v_mps": fine, "p1_re": poles[:, 0].real, "p1_im": poles[:, 0].imag, "p2_re": poles[:, 1].real,
           "p2_im": poles[:, 1].imag}, fig)

    zeta = np.array([properties.damping_ratio(matrices(p, v)[0]) for v in SPEEDS])
    fig, ax = lines(SPEEDS, {"damping ratio": zeta}, "speed [m/s]", "damping ratio")
    ax.set_ylim(0, 1.15)
    g.add("damping", "Vehicle", "Damping against speed",
          f"Damping falls from {zeta[0]:.2f} at {SPEEDS[0]:g} m/s to {zeta[-1]:.2f} at {SPEEDS[-1]:g} m/s; "
          "the car stays stable but answers with more overshoot.", nominal,
          {"v_mps": SPEEDS, "zeta": zeta}, fig)

    z = np.array([properties.zeros(*matrices(p, v)) for v in SPEEDS])
    crossing = properties.lateral_zero_crossing_speed(p)
    fig, ax = lines(SPEEDS, {"lateral velocity": z[:, 0], "yaw rate": z[:, 1]}, "speed [m/s]", "zero [1/s]")
    ax.axhline(0, color=INK2, linewidth=1)
    ax.axvline(crossing, color="#f2b84b", linewidth=1, linestyle=(0, (5, 4)))
    ax.set_ylim(-40, 45)
    g.add("zeros", "Vehicle", "Zeros against speed",
          f"Above {crossing:.2f} m/s the lateral-velocity zero is in the right half plane: after a steering step the "
          "body-frame lateral velocity first takes the sign opposite to its final one.",
          nominal + " The frame is cut at -40 1/s.",
          {"v_mps": SPEEDS, "zero_vy": z[:, 0], "zero_r": z[:, 1]}, fig)

    factors = (1.0, 0.7, 0.4)
    gains, critical = {}, []
    for f in factors:
        changed = type(p)(**{**p.__dict__, "cr": p.cr * f})
        K = properties.understeer_gradient(changed)
        denominator = changed.L + K * SPEEDS**2
        gains[f"rear stiffness x{f:g}"] = np.where(denominator > 0.15 * changed.L, SPEEDS / denominator, np.nan)
        if K < 0:
            critical.append((f, float(np.sqrt(changed.L / -K))))
    fig, ax = lines(SPEEDS, gains, "speed [m/s]", "steady yaw rate per steering [1/s]")
    ax.set_ylim(0, 20)
    worst, speed = critical[-1]
    g.add("yaw_gain", "Vehicle", "Steady yaw gain and rear stiffness",
          f"With the rear stiffness at {worst:g} of nominal the car oversteers and its gain grows without bound "
          f"toward a critical speed of {speed:.1f} m/s.", nominal + " Curves stop short of the critical speed.",
          {"v_mps": SPEEDS, **{f"gain_cr_{f:g}": gains[f"rear stiffness x{f:g}"] for f in factors}}, fig)


def control_figures(g: Gallery, cfg, settings):
    data = ROOT / "results" / "p2" / "data"
    shown = ("feedforward", "yaw_pi", "integral_state_feedback")
    runs = {name: read_csv(data / f"time_{name}.csv") for name in shown}
    t = runs["feedforward"]["t_s"]
    condition = (f"{cfg.v:g} m/s, reference {settings['reference']:g} rad/s, {settings['torque']:g} N m yaw moment "
                 f"from {settings['torque_time']:g} s.")
    bench = study("benchmark.json")["rows"]
    for key, column, title, ylabel in (("push_yaw", "r_radps", "Yaw rate under a push", "yaw rate [deg/s]"),
                                       ("push_steer", "delta_rad", "Steering used under a push",
                                        "steering [deg]")):
        series = {NAMES[n]: np.degrees(runs[n][column]) for n in shown}
        fig, _ = lines(t, series, "time [s]", ylabel)
        if key == "push_yaw":
            finding = (f"Feedforward ends {bench['feedforward']['final_error_pct']:.0f} % away from the reference; "
                       "both integral designs return to it.")
        else:
            start = {n: np.degrees(np.abs(runs[n]["delta_rad"]).max()) for n in shown}
            finding = (f"Yaw-rate PI asks for {start['yaw_pi']:.1f} deg of steering at the reference step, against "
                       f"{start['integral_state_feedback']:.2f} deg for integral state feedback.")
        g.add(key, "Control", title, finding, condition,
              {"t_s": t, **{f"{n}_{column.replace('rad', 'deg')}": np.degrees(runs[n][column]) for n in shown}}, fig)

    rows = study("benchmark.json")["tradeoff"]
    fig, ax = plt.subplots(figsize=(5.0, 3.6))
    for i, name in enumerate(("yaw_pi", "integral_state_feedback", "observer_integral")):
        chosen = [r for r in rows if r["controller"] == name]
        ax.plot([r["peak_steer_deg"] for r in chosen], [r["torque_peak_pct"] for r in chosen], color=SERIES[i],
                linestyle=DASHES[i], marker=("o", "s", "^")[i], label=NAMES[name])
        out = [r for r in chosen if r["envelope_exceeded"]]
        ax.plot([r["peak_steer_deg"] for r in out], [r["torque_peak_pct"] for r in out], linestyle="none",
                marker=("o", "s", "^")[i], markersize=8, markerfacecolor=PAGE, markeredgecolor=SERIES[i])
    ax.set(xlabel="largest steering used [deg]", ylabel="peak yaw-rate error [% of reference]")
    ax.set_title("hollow: outside the model range", fontsize=10, color=INK2, loc="left")
    ax.legend(fontsize=9)
    worst = max((r for r in rows if r["controller"] == "observer_integral"), key=lambda r: r["torque_peak_pct"])
    g.add("tradeoff", "Control", "Rejection bought with steering",
          "Yaw-rate PI keeps reducing the error as it uses more steering (its fastest settings leave the model "
          "range), while the observer-based design turns back and reaches a peak yaw-rate error of "
          f"{worst['torque_peak_pct']:.0f} % at {worst['parameter']:g} times its nominal pole speed.",
          condition + " One design parameter swept per curve.",
          {"controller": [r["controller"] for r in rows], "parameter": [r["parameter"] for r in rows],
           "peak_steer_deg": [r["peak_steer_deg"] for r in rows],
           "peak_yaw_rate_error_pct": [r["torque_peak_pct"] for r in rows],
           "outside_model_range": [r["envelope_exceeded"] for r in rows]}, fig)

    freq = {n: read_csv(data / f"frequency_{n}.csv") for n in shown}
    w = freq["feedforward"]["w_radps"]
    fig, ax = lines(w, {NAMES[n]: freq[n]["r_per_torque"] for n in shown}, "frequency [rad/s]",
                    "gain [(rad/s) per N m]")
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_ylim(top=3e-3)  # room for the legend above the curves
    ax.legend(loc="upper left", fontsize=9)
    g.add("torque_frequency", "Control", "What a yaw moment does at each frequency",
          "Integral action drives the response to a slow moment toward zero; feedforward leaves it in full.",
          f"{cfg.v:g} m/s, linear closed loop.",
          {"w_radps": w, **{f"{n}": freq[n]["r_per_torque"] for n in shown}}, fig)


def limit_figures(g: Gallery, cfg, settings):
    data = ROOT / "results" / "p2" / "data"
    runs = {"with anti-windup": read_csv(data / "time_limits_stress.csv"),
            "without anti-windup": read_csv(data / "time_limits_stress_no_anti_windup.csv")}
    limits = settings["limits_stress"]
    t = runs["with anti-windup"]["t_s"]
    fig, ax = lines(t, {k: np.degrees(v["r_radps"]) for k, v in runs.items()}, "time [s]", "yaw rate [deg/s]")
    ax.axhline(np.degrees(settings["reference"]), color=INK2, linewidth=1, linestyle=(0, (3, 3)))
    after = t >= settings["torque_time"]
    peak = {k: 100 * np.abs(v["r_radps"][after] / settings["reference"] - 1).max() for k, v in runs.items()}
    g.add("windup", "Limits", "Windup at a steering limit",
          f"Both runs recover, but after the push the largest yaw-rate error is {peak['with anti-windup']:.1f} % with "
          f"anti-windup and {peak['without anti-windup']:.1f} % without it.",
          f"Angle limit {limits['angle']:g} deg, rate limit {limits['rate']:g} deg/s, {cfg.v:g} m/s.",
          {"t_s": t, "with_deg_s": np.degrees(runs["with anti-windup"]["r_radps"]),
           "without_deg_s": np.degrees(runs["without anti-windup"]["r_radps"])}, fig)

    rows = study("actuator.json")["map"]["observer_integral"]
    angles = sorted({r["angle_deg"] for r in rows})
    rates = sorted({r["rate_degps"] for r in rows})
    lookup = {(r["angle_deg"], r["rate_degps"]): r for r in rows}
    values = np.array([[lookup[a, r]["torque_peak_pct"] for r in rates] for a in angles])
    marks = [[("†" if lookup[a, r]["settling_s"] is None else "") + ("*" if lookup[a, r]["recovery_s"] is None else "")
              for r in rates] for a in angles]
    fig = heat(values, angles, rates, "rate limit [deg/s]", "angle limit [deg]",
               "peak yaw-rate error [%], † not reached before the moment, * not recovered", marks)
    lost = max(a for a in angles if all(lookup[a, r]["settling_s"] is None for r in rates))
    back = all(lookup[a, r]["recovery_s"] is not None for a in angles if a <= lost for r in rates)
    after = ("yet all of those runs recover once the moment, which turns the car the same way, is acting"
             if back else "and some of them do not recover after it either")
    g.add("actuator_map", "Limits", "How much actuator the correction needs",
          f"With an angle limit of {lost:g} deg or less no tested rate limit reaches the reference before the outside "
          f"moment, {after}.",
          f"Observer integral with anti-windup, {cfg.v:g} m/s.",
          {"angle_deg": [r["angle_deg"] for r in rows], "rate_deg_s": [r["rate_degps"] for r in rows],
           "peak_yaw_rate_error_pct": [r["torque_peak_pct"] for r in rows], "settled": [r["settled"] for r in rows],
           "settling_before_s": [r["settling_s"] for r in rows], "recovery_s": [r["recovery_s"] for r in rows]}, fig)


def robustness_figures(g: Gallery, cfg):
    sweep = read_csv(ROOT / "results" / "p2_1" / "speed_sweep.csv")
    pick = {d: (sweep["controller"] == "state_feedback") & (sweep["design"] == d) for d in ("fixed", "redesigned")}
    v = sweep["v_mps"][pick["fixed"]]
    decay = {"one fixed design": -sweep["abscissa"][pick["fixed"]],
             "redesigned at each speed": -sweep["abscissa"][pick["redesigned"]]}
    fig, ax = lines(v, decay, "speed [m/s]", "slowest decay rate [1/s]", marker="o")
    ax.axhline(0, color="#ff8a80", linewidth=1)
    status = {d: sweep["status"][pick[d]] for d in pick}
    for i, d in enumerate(("fixed", "redesigned")):
        out = status[d] == "outside_envelope"
        ax.plot(v[out], list(decay.values())[i][out], linestyle="none", marker="o", markersize=7,
                markerfacecolor=PAGE, markeredgecolor=SERIES[i])
    ax.set_title("hollow: stable, outside the model range", fontsize=10, color=INK2, loc="left")
    # root-solved, not the first point of the sweep grid that happens to be unstable
    fixed = controllers.suite(controllers.design(cfg, control_config.load()))["state_feedback"]
    after = int(np.argmax(decay["one fixed design"] < 0))
    boundary = brentq(lambda x: float(np.linalg.eigvals(
        closed_loop.assemble(robustness.variant(cfg, v=x), fixed)[0]).real.max()), v[after - 1], v[after])
    g.add("speed_stability", "Robustness", "A fixed design against speed",
          f"With nominal mass and stiffness the fixed state-feedback design is unstable above {boundary:.2f} m/s "
          f"(root-solved); redesigned at each tested speed from {v.min():g} to {v.max():g} m/s it stays stable.",
          f"Gains from {cfg.v:g} m/s. A rate below zero means unstable.",
          {"v_mps": v, "fixed_per_s": decay["one fixed design"], "fixed_status": status["fixed"],
           "redesigned_per_s": decay["redesigned at each speed"], "redesigned_status": status["redesigned"]}, fig)

    maps = read_csv(ROOT / "results" / "p2_1" / "stiffness_maps.csv")
    keep = (maps["controller"] == "observer_integral") & (maps["v_mps"] == 50.0)
    factors = sorted(set(maps["cf"][keep]))
    values = np.full((len(factors), len(factors)), np.nan)
    marks = [["" for _ in factors] for _ in factors]
    for cf, cr, status, peak in zip(maps["cf"][keep], maps["cr"][keep], maps["status"][keep],
                                    maps["torque_peak_pct"][keep]):
        i, j = factors.index(cr), factors.index(cf)
        if status == "valid":
            values[i, j] = peak
        else:
            marks[i][j] = "unst." if status == "unstable" else "out"
    words = [m for row in marks for m in row]
    fig = heat(values, factors, factors, "front stiffness factor", "rear stiffness factor",
               "peak yaw-rate error [%], out = outside range", marks)
    g.add("stiffness_map", "Robustness", "Tire stiffness at high speed",
          f"At 50 m/s, {words.count('unst.') or 'none'} of the {len(words)} stiffness pairs are unstable, but "
          f"{words.count('out')} leave the range of the linear model, where this result says nothing.", "Observer integral designed at "
          f"{cfg.v:g} m/s, evaluated at 50 m/s.",
          {"cf": maps["cf"][keep], "cr": maps["cr"][keep], "status": maps["status"][keep],
           "peak_yaw_rate_error_pct": maps["torque_peak_pct"][keep]}, fig)

    u = study("uncertainty.json")
    names = list(u["controllers"])
    groups = {g: [u["controllers"][n][g] for n in names] for g in ("within_range", "stable_outside_range")}

    def stat(group, key):
        return [c["torque_peak_pct"][key] if c["count"] else np.nan for c in groups[group]]

    fig, ax = plt.subplots(figsize=(5.0, 4.2))
    y = np.arange(len(names))[::-1].astype(float)
    for group, offset, filled, label in (("within_range", 0.17, True, "within range"),
                                         ("stable_outside_range", -0.17, False, "outside range")):
        ax.hlines(y + offset, stat(group, "median"), stat(group, "p95"), color=GRID, linewidth=2)
        for key, marker, colour, name in (("median", "o", SERIES[0], "median"), ("p95", "D", SERIES[1], "95th")):
            ax.plot(stat(group, key), y + offset, marker, color=colour, markersize=7, linestyle="none",
                    markerfacecolor=colour if filled else PAGE, label=f"{name}, {label}")
    ax.set_yticks(y, [f"{NAMES[n].replace(' (vy measured)', ' (vy)')}\n{groups['within_range'][i]['count']} in, "
                      f"{groups['stable_outside_range'][i]['count']} out" for i, n in enumerate(names)], fontsize=9)
    ax.set(xlabel="peak yaw-rate error [%], logarithmic", xscale="log")
    ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.35, -0.17), ncol=2)
    p95 = stat("within_range", "p95")
    best = min(range(len(names)), key=lambda i: p95[i])
    g.add("random_cars", "Robustness", "Random vehicles",
          f"Across {u['samples']} sampled cars, counting only those inside the model range, the "
          f"{NAMES[names[best]].replace('Yaw-rate', 'yaw-rate')} design has the lowest 95th-percentile peak "
          f"yaw-rate error, {p95[best]:.1f} % over {groups['within_range'][best]['count']} cars.",
          f"Assumed parameter ranges, seed {u['seed']}, gains fixed at {cfg.v:g} m/s. Each controller has its own "
          "set of cars inside the range, so this is not a like-for-like ranking.",
          {"controller": names, "cars_within_range": [c["count"] for c in groups["within_range"]],
           "median_within_pct": stat("within_range", "median"), "p95_within_pct": p95,
           "cars_stable_outside": [c["count"] for c in groups["stable_outside_range"]],
           "median_outside_pct": stat("stable_outside_range", "median"),
           "p95_outside_pct": stat("stable_outside_range", "p95"),
           "cars_unstable": [u["controllers"][n]["unstable"] for n in names]}, fig)


def estimation_figures(g: Gallery, cfg, est):
    record = read_csv(ROOT / "results" / "p2" / "data" / "estimators_seed0_torque.csv")
    t = record["t_s"]
    series = {"true": record["vy_true_mps"], "Kalman": record["vy_kalman_mps"],
              "observer": record["vy_luenberger_mps"]}
    fig, ax = lines(t, series, "time [s]", "lateral velocity [m/s]")
    for line, width in zip(ax.get_lines(), (2.0, 2.0, 1.0)):
        line.set_linewidth(width)
    late = t >= est["torque_step_time"] + 1
    bias = {k: float(np.mean(series[k][late] - series["true"][late])) for k in ("Kalman", "observer")}
    g.add("estimates", "Estimation", "Two estimates under an unknown push",
          f"After the push the observer's estimate is off by {bias['observer']:.3f} m/s on average and the Kalman "
          f"filter's by {bias['Kalman']:.3f} m/s.",
          f"One noise record, {est['torque_step']:g} N m from {est['torque_step_time']:g} s.",
          {"t_s": t, "vy_true": series["true"], "vy_kalman": series["Kalman"], "vy_observer": series["observer"]}, fig)

    full = study("estimation.json")
    rows = [r for r in full["disturbance_map"] if r["process_factor"] == 1.0]
    torque = [r["torque_nm"] for r in rows]
    fig, _ = lines(torque, {"Kalman": [r["kalman"] for r in rows], "observer": [r["luenberger"] for r in rows]},
                   "unknown yaw moment [N m]", "RMS error in lateral velocity [m/s]", marker="o")
    g.add("disturbance_error", "Estimation", "Error against an unknown moment",
          f"At {torque[-1]:g} N m the RMS errors are {rows[-1]['kalman']:.3f} m/s (Kalman) and "
          f"{rows[-1]['luenberger']:.3f} m/s (observer): neither is free of the bias.",
          f"Nominal noise, {len(full['map_seeds'])} records per point.",
          {"torque_nm": torque, "kalman": [r["kalman"] for r in rows],
           "observer": [r["luenberger"] for r in rows]}, fig)

    rows = sorted((r for r in full["mismatch_map"] if r["sensor_factor"] == 1.0), key=lambda r: r["mu"])
    mu = [r["mu"] for r in rows]
    fig, _ = lines(mu, {"Kalman": [r["kalman"] for r in rows], "observer": [r["luenberger"] for r in rows]},
                   "tire cornering stiffness, share of nominal", "RMS error in lateral velocity [m/s]", marker="o")
    worse = [r["mu"] for r in rows if r["kalman"] > r["luenberger"]]
    g.add("mismatch_error", "Estimation", "Error when tire stiffness is not as modelled",
          f"The Kalman filter's error grows fastest as tire stiffness falls and exceeds the observer's at a stiffness of "
          f"{', '.join(f'{m:g}' for m in worse)}: best for the assumed noise is not best for a wrong model.",
          f"Both axle stiffnesses scaled together; not a friction model. Nominal sensor noise, "
          f"{len(full['map_seeds'])} records per point.",
          {"mu": mu, "kalman": [r["kalman"] for r in rows], "observer": [r["luenberger"] for r in rows]}, fig)


def build(root: Path) -> list:
    cfg = params.load()
    settings = control_config.load()
    est = control_config.load(params.CONFIG / "estimation.yaml")
    g = Gallery(root)
    with plt.rc_context(STYLE):
        (root / "site" / "gallery").mkdir(parents=True, exist_ok=True)
        vehicle_figures(g, cfg)
        control_figures(g, cfg, settings)
        limit_figures(g, cfg, settings)
        robustness_figures(g, cfg)
        estimation_figures(g, cfg, est)
    index = root / "site" / "data" / "gallery.json"
    index.parent.mkdir(parents=True, exist_ok=True)
    index.write_bytes((json.dumps(g.entries, indent=1) + "\n").encode("utf-8"))
    return g.entries


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=ROOT)
    for entry in build(parser.parse_args().out):
        print(f"{entry['key']:18s} {entry['finding']}")
