# Vehicle Dynamics & Active Steering Lab

![A steady left turn with tire forces and slip angles, beside the step response of yaw rate and lateral velocity](docs/assets/hero.svg)

What happens between a steering command and the motion of a vehicle?

A reproducible simulation study of a front-steered single-track model: tire forces, yaw dynamics, feedback and
state estimation, using a course-derived "BMW 730" parameter set. Educational analysis only. It is not
production steering software, not validated on a physical vehicle, and not endorsed by any manufacturer.

Masoud Esmaeili, Mechatronics Engineer | Robotics, Control & Autonomous Systems.

It starts from the author's coursework and keeps the original results, including their defects, apart
from the new analyses.

**Status:** scientific core, historical replay, controllers, estimators and validation studies are in
place. The website has five laboratories (driving, controllers, actuator limits, estimation and
robustness). The Academy holds twelve lessons with exercises, and the Research page shows
sixteen figures, each with its finding, settings and data. Rebuild them with
`python scripts/gallery.py`. The same page holds the methods, the
historical replay, an errata list and the data downloads.

- [Controller benchmark](results/reports/CONTROLLER_BENCHMARK.md)
- [Robustness and sensitivity](results/reports/ROBUSTNESS_ANALYSIS.md)
- [State estimation](results/reports/ESTIMATION_ANALYSIS.md)
- [Validation report and limitations](docs/reports/P2_1_VALIDATION_REPORT.md)

## Quick start

```
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.lock
.venv\Scripts\python scripts\run.py
.venv\Scripts\python -m pytest -q
```

On Linux or macOS use `.venv/bin/python`. Verified so far: Python 3.12 on Windows only.

## The website (in progress)

```
python -m http.server 8000 --directory site
```

Then open `http://localhost:8000`; the laboratories, Academy and Research pages are linked from its header. The
precomputed studies the pages show are copied from `results/` by `python scripts/export_site.py`. Its JavaScript core is checked against the Python model with
`node --test tests/js/`. Design decisions are in [DESIGN.md](DESIGN.md).

## Two levels, never mixed

| Level | Where | Meaning |
| --- | --- | --- |
| Historical replay | `src/vdlab/replay/` | The original scripts as written, defects included ([docs/REPLAY.md](docs/REPLAY.md)) |
| Corrected model | `src/vdlab/` | Front steering only, forward speed only ([docs/MODEL.md](docs/MODEL.md)) |

Results are in `results/`; the controller and estimator summary is
[results/p2/SUMMARY.md](results/p2/SUMMARY.md), described in [docs/CONTROL.md](docs/CONTROL.md). Provenance is in [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

## Licences

Code: MIT (`LICENSE`). Original educational text and figures: CC BY 4.0 (`LICENSE-content`).
Third-party components: `THIRD_PARTY.md`.
