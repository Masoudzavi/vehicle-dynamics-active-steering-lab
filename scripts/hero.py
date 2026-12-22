"""README hero: a steady left turn and the step response that leads to it, drawn from the model."""
import argparse
import io
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Arc, FancyArrowPatch, Rectangle  # noqa: E402
from matplotlib.transforms import Affine2D  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from vdlab import params  # noqa: E402
from vdlab.model import matrices, signals  # noqa: E402
from vdlab.simulate import simulate, time_grid  # noqa: E402

PAGE, INK, INK2, GRID, BLUE, ORANGE, TEAL = ("#0a1220", "#e9eef6", "#9fb0c6", "#25324a", "#338ced", "#e76624",
                                             "#00a888")
STEER = 0.01  # rad
EXAGGERATION = 12.0


def steady_turn(cfg):
    p, v = cfg.vehicle, cfg.v
    A, B = matrices(p, v)
    vy, r = -np.linalg.solve(A, B)[:, 0] * STEER
    s = signals(p, np.array([[vy, r]]), STEER, v)
    front, rear = float(s["slip_front_rad"][0]), float(s["slip_rear_rad"][0])
    return {"vy": vy, "r": r, "slip_front": front, "slip_rear": rear,
            "force_front": p.cf * front, "force_rear": p.cr * rear}


def arrow(ax, start, end, colour, width=2.4):
    ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>", mutation_scale=16, color=colour, linewidth=width,
                                 shrinkA=0, shrinkB=0, zorder=5))


def polar(origin, length, angle):
    return origin[0] + length * np.cos(angle), origin[1] + length * np.sin(angle)


def vehicle(ax, cfg, turn):
    """Top view, x forward to the right, y left upwards. Angles are drawn enlarged."""
    p, v = cfg.vehicle, cfg.v
    front, rear, cg = (p.lf, 0.0), (-p.lr, 0.0), (0.0, 0.0)
    ax.add_patch(Rectangle((-2.05, -0.85), 4.35, 1.7, fill=False, edgecolor=INK2, linewidth=1.2))
    ax.plot([-2.6, 3.9], [0, 0], color=GRID, linewidth=1, linestyle=(0, (6, 4)), zorder=1)
    for x, angle in ((p.lf, STEER * EXAGGERATION), (-p.lr, 0.0)):
        wheel = Rectangle((x - 0.36, -0.14), 0.72, 0.28, color=INK, zorder=3)
        wheel.set_transform(Affine2D().rotate_around(x, 0.0, angle) + ax.transData)
        ax.add_patch(wheel)
    steering = STEER * EXAGGERATION
    ax.plot(*zip(front, polar(front, 1.6, steering)), color=INK2, linewidth=1, linestyle=":")
    for point, angle, name in ((front, np.arctan((turn["vy"] + p.lf * turn["r"]) / v) * EXAGGERATION, "front"),
                               (rear, np.arctan((turn["vy"] - p.lr * turn["r"]) / v) * EXAGGERATION, "rear")):
        arrow(ax, point, polar(point, 1.5, angle), TEAL)
    newton = 1.25 / 1000.0
    for point, key, label, side in ((front, "force_front", "F_f", 0.14), (rear, "force_rear", "F_r", 0.14)):
        tip = (point[0], turn[key] * newton)
        arrow(ax, point, tip, ORANGE, 3.0)
        ax.text(tip[0] + side, tip[1] - 0.08, f"${label}$ = {turn[key] / 1000:.2f} kN", color=INK, fontsize=10)
    ax.plot(0, 0, "o", color=BLUE, markersize=9, zorder=6)
    arrow(ax, cg, polar(cg, 1.05, np.arctan(turn["vy"] / v) * EXAGGERATION), BLUE)
    ax.add_patch(Arc(cg, 1.9, 1.9, theta1=105, theta2=165, color=BLUE, linewidth=2.2))
    arrow(ax, polar(cg, 0.95, np.radians(160)), polar(cg, 0.95, np.radians(170)), BLUE, 2.0)
    ax.text(-1.05, 0.93, "$r$", color=INK, fontsize=13)
    ax.text(3.2, 0.3, r"$\delta$", color=INK, fontsize=13)
    ax.text(2.95, -0.42, "velocity", color=TEAL, fontsize=9)
    ax.text(-0.15, -0.45, "CG", color=INK2, fontsize=9)
    ax.text(-2.6, -1.6, f"Steady left turn at {v:g} m/s, steering {np.degrees(STEER):.2f}°. Slip angles: front "
            f"{np.degrees(turn['slip_front']):.2f}°, rear {np.degrees(turn['slip_rear']):.2f}°.\n"
            f"Angles are drawn {EXAGGERATION:g} times larger; force arrows are to scale with each other.",
            color=INK2, fontsize=8.5, va="top")
    ax.set(xlim=(-2.7, 4.3), ylim=(-2.15, 2.35), aspect="equal")
    ax.axis("off")


def response(ax, t, values, colour, title):
    ax.plot(t, values, color=colour, linewidth=2)
    ax.set_title(title, color=INK, fontsize=10, loc="left")
    ax.set_facecolor(PAGE)
    ax.grid(color=GRID, linewidth=0.8)
    ax.axhline(0, color=INK2, linewidth=0.8)
    ax.tick_params(colors=INK2, labelsize=8, length=0)
    for spine in ax.spines.values():
        spine.set_visible(False)


def build(path: Path):
    cfg = params.load()
    turn = steady_turn(cfg)
    plt.rcParams.update({"svg.hashsalt": "vdlab-hero", "svg.fonttype": "path", "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(12, 5), facecolor=PAGE)
    grid = fig.add_gridspec(2, 2, width_ratios=[1.75, 1], left=0.02, right=0.97, top=0.76, bottom=0.08,
                            wspace=0.08, hspace=0.6)
    fig.text(0.03, 0.915, "Vehicle Dynamics & Active Steering Lab", color=INK, fontsize=22, weight="bold")
    fig.text(0.03, 0.85, "What happens between a steering command and the motion of a vehicle?", color=INK2,
             fontsize=12)
    vehicle(fig.add_subplot(grid[:, 0]), cfg, turn)
    A, B = matrices(cfg.vehicle, cfg.v)
    h = 0.005
    t = time_grid(2.0, h)
    x = simulate(A, B, np.where(t >= 0.2 - 1e-9, STEER, 0.0)[:, None], h)
    response(fig.add_subplot(grid[0, 1]), t, np.degrees(x[:, 1]), BLUE, "Yaw rate [°/s], steering step at 0.2 s")
    lower = fig.add_subplot(grid[1, 1])
    response(lower, t, x[:, 0], TEAL, "Lateral velocity [m/s]")
    lower.set_xlabel("time [s]", color=INK2, fontsize=8)
    buffer = io.BytesIO()
    fig.savefig(buffer, format="svg", facecolor=PAGE, metadata={"Date": None, "Creator": "vdlab"})
    plt.close(fig)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(buffer.getvalue().replace(b"\r\n", b"\n"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=ROOT / "docs" / "assets" / "hero.svg")
    parser.add_argument("--png", type=Path, help="also write a preview bitmap")
    args = parser.parse_args()
    build(args.out)
    if args.png:
        original = plt.Figure.savefig

        def bitmap(self, *a, **k):
            original(self, args.png, dpi=110, facecolor=PAGE)
            original(self, *a, **k)

        plt.Figure.savefig = bitmap
        build(args.out)
        plt.Figure.savefig = original
