"""Hero figures: a steady left turn and the step response that leads to it, drawn from the model.

Writes the README master (vector), a high-resolution bitmap of it, a copy without the title for the
home page and a social preview. Every angle, velocity and force comes from the single-track model.
"""
import argparse
import io
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Arc, FancyArrowPatch, FancyBboxPatch, Rectangle  # noqa: E402
from matplotlib.transforms import Affine2D  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from vdlab import params  # noqa: E402
from vdlab.model import matrices, signals  # noqa: E402
from vdlab.simulate import simulate, time_grid  # noqa: E402

PAGE, SURFACE, INK, INK2, GRID, BLUE, ORANGE, TEAL = ("#0a1220", "#111c2e", "#e9eef6", "#9fb0c6", "#25324a",
                                                      "#338ced", "#e76624", "#00a888")
STEER = 0.01  # rad
EXAGGERATION = 25.0
STEP_AT, HEADING_AT = 0.2, 2.0
TITLE = "Vehicle Dynamics & Active Steering Lab"


def steady_turn(cfg):
    p, v = cfg.vehicle, cfg.v
    A, B = matrices(p, v)
    vy, r = -np.linalg.solve(A, B)[:, 0] * STEER
    s = signals(p, np.array([[vy, r]]), STEER, v)
    front, rear = float(s["slip_front_rad"][0]), float(s["slip_rear_rad"][0])
    return {"vy": float(vy), "r": float(r), "slip_front": front, "slip_rear": rear,
            "force_front": p.cf * front, "force_rear": p.cr * rear}


def step_response(cfg):
    A, B = matrices(cfg.vehicle, cfg.v)
    h = 0.005
    t = time_grid(HEADING_AT, h)
    x = simulate(A, B, np.where(t >= STEP_AT - 1e-9, STEER, 0.0)[:, None], h)
    heading = float(np.sum(x[:-1, 1] + x[1:, 1]) * h / 2)  # psi at the last sample
    return t, x, heading


def polar(origin, length, angle):
    return origin[0] + length * np.cos(angle), origin[1] + length * np.sin(angle)


def arrow(ax, start, end, colour, width=2.4, head=15):
    ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>", mutation_scale=head, color=colour, linewidth=width,
                                 shrinkA=0, shrinkB=0, zorder=5))


def dashed(ax, start, end, colour=INK2, style=(0, (4, 3))):
    ax.plot(*zip(start, end), color=colour, linewidth=1, linestyle=style, zorder=2)


def arc(ax, centre, radius, a, b, colour, width=1.6):
    low, high = sorted((np.degrees(a), np.degrees(b)))
    ax.add_patch(Arc(centre, 2 * radius, 2 * radius, theta1=low, theta2=high, color=colour, linewidth=width, zorder=4))


def schematic(ax, cfg, turn, heading, size):
    """Top view in the body frame: x forward to the right, y left upwards. Small angles are drawn enlarged."""
    p, v, big = cfg.vehicle, cfg.v, EXAGGERATION
    front, rear, cg = (p.lf, 0.0), (-p.lr, 0.0), (0.0, 0.0)
    ax.add_patch(FancyBboxPatch((-2.2, -0.9), 4.6, 1.8, boxstyle="round,pad=0,rounding_size=0.55",
                                facecolor=SURFACE, edgecolor=INK2, linewidth=1.4, zorder=1))
    delta = STEER * big
    for x, angle in ((p.lf, delta), (-p.lr, 0.0)):
        dashed(ax, (x, -0.86), (x, 0.86), GRID, "-")  # axle
        for y, alpha in ((-0.86, 0.35), (0.86, 0.35), (0.0, 1.0)):  # real wheels faint, model wheel solid
            wheel = Rectangle((x - 0.34, y - 0.12), 0.68, 0.24, color=INK, alpha=alpha, zorder=3)
            wheel.set_transform(Affine2D().rotate_around(x, y, angle) + ax.transData)
            ax.add_patch(wheel)

    # body frame
    arrow(ax, cg, (4.15, 0.0), INK2, 1.0, 11)
    arrow(ax, cg, (0.0, 2.15), INK2, 1.0, 11)
    ax.text(4.22, -0.06, "$x_b$", color=INK2, fontsize=size, va="top")
    ax.text(0.1, 2.05, "$y_b$", color=INK2, fontsize=size)

    # velocity of the centre of gravity and its lateral component
    beta = np.arctan(turn["vy"] / v) * big
    tip = polar(cg, 3.0, beta)
    arrow(ax, cg, tip, BLUE)
    arrow(ax, (tip[0], 0.0), tip, BLUE, 1.6, 10)
    ax.text(tip[0] + 0.12, tip[1] / 2 - 0.05, "$v_y$", color=BLUE, fontsize=size, va="center")
    ax.text(tip[0] + 0.08, tip[1] - 0.04, "$V$", color=BLUE, fontsize=size, va="top")

    # wheel headings, wheel velocities, slip angles and lateral forces
    scale = 1.45 / max(abs(turn["force_front"]), abs(turn["force_rear"]))
    for point, angle, offset, slip, force, f_name, a_name in (
            (front, delta, p.lf * turn["r"], turn["slip_front"], turn["force_front"], "F_{yf}", r"\alpha_f"),
            (rear, 0.0, -p.lr * turn["r"], turn["slip_rear"], turn["force_rear"], "F_{yr}", r"\alpha_r")):
        motion = np.arctan((turn["vy"] + offset) / v) * big
        dashed(ax, point, polar(point, 1.75, angle), INK)
        arrow(ax, point, polar(point, 1.4, motion), TEAL)
        arc(ax, point, 1.0, motion, angle, TEAL)
        below = polar(point, 1.05, motion - 0.2)
        ax.text(below[0], below[1], f"${a_name}$", color=TEAL, fontsize=size + 1, ha="center", va="top")
        end = polar(point, force * scale, angle + np.pi / 2)
        arrow(ax, point, end, ORANGE, 3.2, 18)
        ax.text(end[0] + 0.1, end[1] + 0.05, f"${f_name}$ {force / 1000:.2f} kN", color=ORANGE, fontsize=size - 1)
    dashed(ax, front, (front[0] + 1.75, 0.0))
    arc(ax, front, 0.85, 0.0, delta, INK)
    ax.text(*polar(front, 0.98, delta / 2 + 0.04), r"$\delta$", color=INK, fontsize=size + 2, va="center")

    # yaw rate, centre of gravity
    arc(ax, cg, 1.05, np.radians(105), np.radians(160), BLUE, 2.4)
    arrow(ax, polar(cg, 1.05, np.radians(154)), polar(cg, 1.05, np.radians(168)), BLUE, 2.0, 13)
    ax.text(*polar(cg, 1.3, np.radians(128)), "$r$", color=BLUE, fontsize=size + 3, ha="center")
    ax.plot(0, 0, "o", color=BLUE, markersize=10, zorder=6)
    ax.text(0.12, 0.12, "CG", color=INK, fontsize=size - 2, va="bottom", zorder=6)

    # inertial frame, turned by the true heading
    origin = (-3.55, -1.55)
    arrow(ax, origin, polar(origin, 1.15, -heading), INK2, 1.3, 11)
    arrow(ax, origin, polar(origin, 1.15, np.pi / 2 - heading), INK2, 1.3, 11)
    dashed(ax, origin, (origin[0] + 1.15, origin[1]))
    arc(ax, origin, 0.75, -heading, 0.0, INK2)
    ax.text(*polar(origin, 1.3, -heading), "$X$", color=INK2, fontsize=size, va="center")
    ax.text(*polar(origin, 1.3, np.pi / 2 - heading), "$Y$", color=INK2, fontsize=size, va="center")
    ax.text(origin[0] + 0.5, origin[1] + 0.2, rf"$\psi$ {np.degrees(heading):.0f}°", color=INK2,
            fontsize=size - 2, va="center")
    ax.set(xlim=(-3.75, 4.6), ylim=(-2.1, 2.35), aspect="equal")
    ax.axis("off")


def response(ax, t, values, colour, title, size):
    ax.plot(t, values, color=colour, linewidth=2.2)
    ax.set_title(title, color=INK, fontsize=size, loc="left")
    ax.set_facecolor(PAGE)
    ax.grid(color=GRID, linewidth=0.8)
    ax.axhline(0, color=INK2, linewidth=0.8)
    ax.tick_params(colors=INK2, labelsize=size - 2, length=0)
    ax.set_xlabel("time [s]", color=INK2, fontsize=size - 2)
    for spine in ax.spines.values():
        spine.set_visible(False)


def note(cfg, turn):
    return (f"Steady left turn at {cfg.v:g} m/s with {np.degrees(STEER):.2f}° of steering. Slip: front "
            f"{np.degrees(turn['slip_front']):.2f}°, rear {np.degrees(turn['slip_rear']):.2f}°.\n"
            f"Slip, steering and velocity angles are drawn {EXAGGERATION:g}× larger; ψ is true (t = {HEADING_AT:g} s).")


def figure(cfg, kind):
    turn = steady_turn(cfg)
    t, x, heading = step_response(cfg)
    if kind == "social":
        fig = plt.figure(figsize=(12.8, 6.4), facecolor=PAGE)
        fig.text(0.04, 0.86, "Vehicle Dynamics &\nActive Steering Lab", color=INK, fontsize=30, weight="bold",
                 va="top", linespacing=1.15)
        fig.text(0.04, 0.56, "Independent Engineering Project · 2026", color=INK2, fontsize=15)
        fig.text(0.04, 0.42, "Lateral dynamics · active steering\nfeedback · robustness · state estimation",
                 color=INK, fontsize=14, va="top", linespacing=1.6)
        schematic(fig.add_axes([0.42, 0.04, 0.57, 0.92]), cfg, turn, heading, 14)
        fig.text(0.04, 0.07, f"Model-computed schematic. Slip, steering and velocity angles drawn {EXAGGERATION:g}× larger.",
                 color=INK2, fontsize=11)
        return fig
    title = kind == "readme"
    fig = plt.figure(figsize=(9, 8.95 if title else 7.95), facecolor=PAGE)
    height = fig.get_figheight()

    def y(inches_from_top):
        return 1 - inches_from_top / height

    if title:
        fig.text(0.04, y(0.55), TITLE, color=INK, fontsize=23, weight="bold")
        fig.text(0.04, y(0.95), "Independent Engineering Project · 2026", color=INK2, fontsize=16)
    top = 1.2 if title else 0.15
    schematic(fig.add_axes([0.02, y(top + 4.75), 0.96, 4.75 / height]), cfg, turn, heading, 15)
    for left, column, colour, name in ((0.09, 1, BLUE, "Yaw rate r [°/s]"), (0.585, 0, TEAL,
                                                                             "Lateral velocity v$_y$ [m/s]")):
        ax = fig.add_axes([left, y(top + 6.6), 0.38, 1.45 / height])
        response(ax, t, np.degrees(x[:, column]) if column else x[:, column], colour, name, 15)
    fig.text(0.04, y(top + 7.17), note(cfg, turn), color=INK2, fontsize=11.5, va="top", linespacing=1.5)
    return fig


def save(fig, path: Path, **options):
    buffer = io.BytesIO()
    fig.savefig(buffer, facecolor=PAGE, **options)
    plt.close(fig)
    path.parent.mkdir(parents=True, exist_ok=True)
    data = buffer.getvalue()
    path.write_bytes(data.replace(b"\r\n", b"\n") if path.suffix == ".svg" else data)


def build(root: Path, bitmaps: bool = True):
    cfg = params.load()
    with plt.rc_context({"svg.hashsalt": "vdlab-hero", "svg.fonttype": "path", "font.family": "DejaVu Sans"}):
        meta = {"Date": None, "Creator": "vdlab"}
        save(figure(cfg, "readme"), root / "docs" / "assets" / "hero.svg", format="svg", metadata=meta)
        save(figure(cfg, "site"), root / "site" / "assets" / "schematic.svg", format="svg", metadata=meta)
        if bitmaps:
            save(figure(cfg, "readme"), root / "docs" / "assets" / "hero.png", format="png", dpi=220)
            save(figure(cfg, "social"), root / "site" / "assets" / "social.png", format="png", dpi=100)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, default=ROOT)
    build(parser.parse_args().out)
