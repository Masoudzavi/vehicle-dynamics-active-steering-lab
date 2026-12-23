"""Regenerate every result: corrected studies, historical replay, gates and plots."""
import argparse
import hashlib
import io
import json
import platform
import sys
from pathlib import Path

import control
import matplotlib
import numpy as np
import scipy

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "scripts"))

import p2  # noqa: E402
import validation  # noqa: E402

from vdlab import corrected, gates, params, replay  # noqa: E402

MAX_ROWS = 1201
# categorical order validated for colour-vision deficiency; line styles repeat the identity
PALETTE = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
plt.rcParams.update({"svg.hashsalt": "vdlab", "svg.fonttype": "none", "font.size": 9, "lines.linewidth": 1.6,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "axes.prop_cycle": plt.cycler(color=PALETTE)
                     + plt.cycler(linestyle=["-", "--", "-.", "-", "--", "-.", ":", ":"])})

# dataset -> (x column, y columns, title); y columns are chosen by prefix
PLOTS = {
    "s1": [("a03_damping", "v_mps", ("zeta",), "Damping ratio against speed"),
           ("a06_step", "t_s", ("vy", "r_"), "Step of 0.05 rad at 30 m/s"),
           ("a07_vy_dc_gain", "v_mps", ("vy",), "Steady lateral velocity per radian (not a handling boundary)"),
           ("a11_damping_three_mu", "v_mps", ("zeta",), "Damping for three stiffness multipliers"),
           ("a16_step_icy", "t_s", ("r_",), "Yaw rate, multiplier 0.2, 15 m/s")],
    "s2": [("tracking", "t_s", ("r_",), "Tracking (comparison inputs not matched)"),
           ("torque", "t_s", ("r_",), "1000 N m yaw torque at 2 s")],
    "s3": [("regulation_luenberger", "t_s", ("r_error",), "Luenberger runs, historical two-steering study"),
           ("regulation_wiener", "t_s", ("r_error_d",), "Wiener runs, historical two-steering study")],
    "s4": [("response", "t_s", ("r_",), "Observer-based control, torque known to the observer"),
           ("sensitivity_as_coded_wrong_sign", "w_radps", ("S_", "one_"), "Sensitivity as coded (wrong loop sign)")],
}


def thin(columns):
    """Keep every k-th row (first and last included) so files stay small; note the stride."""
    n = len(next(iter(columns.values())))
    stride = max(1, int(np.ceil((n - 1) / (MAX_ROWS - 1))))
    index = np.unique(np.append(np.arange(0, n, stride), n - 1))
    return {k: np.asarray(v)[index] for k, v in columns.items()}, stride


def write_text(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(text.encode("utf-8"))


def write_csv(path, columns):
    rows = [",".join(columns)]
    rows += [",".join(f"{v:.8g}" for v in row) for row in zip(*columns.values())]
    write_text(path, "\n".join(rows) + "\n")


def plot(path, columns, x, prefixes, title):
    fig, ax = plt.subplots(figsize=(7, 3.6))
    for name, values in columns.items():
        if name != x and name.startswith(prefixes):
            ax.plot(columns[x], values, label=name, linewidth=1.2)
    if x == "w_radps":
        ax.set_xscale("log")
    ax.set(xlabel=x, title=f"Historical replay: {title}")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)
    fig.tight_layout()
    save_figure(fig, path)


def save_figure(fig, path):
    """LF line endings on every platform, no timestamp."""
    buffer = io.BytesIO()
    fig.savefig(buffer, format="svg", metadata={"Date": None, "Creator": "vdlab"})
    plt.close(fig)
    write_text(path, buffer.getvalue().decode("utf-8").replace("\r\n", "\n"))


def clean(obj):
    """Round floats so that last-bit noise does not change the files."""
    if isinstance(obj, dict):
        return {k: clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [clean(v) for v in obj]
    if isinstance(obj, (float, np.floating)):
        return float(f"{float(obj):.10g}") if abs(obj) > 1e-9 else 0.0
    return obj


def write_json(path, obj):
    write_text(path, json.dumps(clean(obj), indent=1) + "\n")


def source_sha256():
    """One hash of the code that produces results/, by content: a commit hash could not name its own commit."""
    files = sorted([*(ROOT / "src" / "vdlab").rglob("*.py"), *(ROOT / "scripts" / n for n in
                    ("run.py", "p2.py", "validation.py"))], key=lambda p: p.relative_to(ROOT).as_posix())
    digest = hashlib.sha256()
    for path in files:
        digest.update(path.relative_to(ROOT).as_posix().encode() + b"\0")
        digest.update(path.read_bytes().replace(b"\r\n", b"\n") + b"\0")
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=ROOT / "results")
    out = parser.parse_args().out
    cfg = params.load()
    write_json(out / "corrected_summary.json", corrected.summary(cfg))
    printed, index = {}, {}
    for name, module in replay.SCRIPTS.items():
        result = module.run(cfg)
        printed.update(result["printed"])
        strides = {}
        for dataset, columns in result["datasets"].items():
            small, strides[dataset] = thin(columns)
            write_csv(out / "replay" / name / f"{dataset}.csv", small)
        for dataset, x, prefixes, title in PLOTS[name]:
            plot(out / "figures" / f"{name}_{dataset}.svg", thin(result["datasets"][dataset])[0], x, prefixes, title)
        index[name] = {"notes": result["notes"], "row_stride": strides}
    p2.write(cfg, out, write_csv, write_json, write_text, save_figure, thin, plt)
    validation.write(cfg, out, write_csv, write_json, write_text, save_figure, gates.load(), plt)
    rows = gates.evaluate(printed, gates.load())
    write_json(out / "gates.json", {"counts": gates.counts(rows), "gates": rows})
    write_json(out / "replay_index.json", index)
    write_json(out / "environment.json", {
        "processor": platform.processor() or platform.machine(),  # bytes are only promised on the same one
        "python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
        "control": control.__version__, "matplotlib": matplotlib.__version__,
        "source_sha256": source_sha256(),
        "config_sha256": {p.name: hashlib.sha256(p.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
                          for p in sorted(params.CONFIG.glob("*.yaml"))}})
    print("gates:", gates.counts(rows))


if __name__ == "__main__":
    main()
