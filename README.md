# Vehicle Dynamics & Active Steering Lab

![A steady left turn with tire forces and slip angles, beside the step response of yaw rate and lateral velocity](docs/assets/hero.svg)

**What happens between a steering command and the motion of a vehicle?**

Turning the front wheels makes the tires slip. Slip produces side forces, the two axle forces move the car
sideways and rotate it, and speed decides how quickly that settles. Feedback can hold a yaw rate against an
outside push, but only if it knows the car's state, and here only one signal is measured. This project follows
that chain in a front-steered single-track model: tire forces, yaw dynamics, feedback and state estimation.

It is an educational analysis of a course-derived "BMW 730" parameter set. It is not production steering
software, has not been validated on a physical vehicle and is not endorsed by any manufacturer.

Masoud Esmaeili, Mechatronics Engineer | Robotics, Control & Autonomous Systems.

## What the model shows

Each sentence is produced by `scripts/gallery.py` from computed results; a test fails if this list and the
figures disagree.

- Above 16.85 m/s the lateral-velocity zero is in the right half plane, so a steering step first moves the car sideways the other way.
- Feedforward ends 49 % away from the reference; both integral designs return to it.
- The fixed state-feedback design is unstable above 45.87 m/s (root-solved); redesigned at each speed it stays stable.
- The Kalman filter's error grows fastest as grip falls and exceeds the observer's at a grip of 0.7: best for the assumed noise is not best for a wrong model.

## Explore

The site is static and needs no installation beyond Python:

```
python -m http.server 8000 --directory site
```

Then open `http://localhost:8000`.

| Page | What it is for |
| --- | --- |
| [Drive Lab](site/drive.html) and [Handling & Stability](site/handling.html) | Tires, forces, modes and stability without feedback |
| [Control Studio](site/control.html) | Controllers, actuator limits, estimation and robustness |
| [Academy](site/academy.html) | Twelve lessons with derivations, experiments, exercises and code |
| [Research](site/research.html) | Methods, sixteen figures with their data, historical replay and errata |

The links above show the page sources here on GitHub; run the command to use them.

## Behind the project

This began as my MSc coursework in Mechatronics Engineering at the University of Rome Tor Vergata, in the
course *Control of Mechanical Systems*: one study of vehicle dynamics and one of active steering. Later I came
back to it to make it reproducible and to check it. The original scripts are replayed as written, defects
included, and kept apart from the corrected work. Where the two disagree, the
[errata](site/research.html) say what was wrong and why. How the software was built, including the use of AI
assistance and the authorship recorded in one original script, is described in
[docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

## Limitations

- Linear tires: no saturation, no load transfer, no roll, constant forward speed.
- The slip-angle and lateral-acceleration limits are engineering assumptions, not identified tire data.
- Noise levels and actuator limits are assumed values, not measurements.
- The controllers regulate yaw rate. Nothing here follows a lane or a path.
- No MATLAB was available: the historical replay is checked against values saved in the original files.
- Stability statements concern the linear model and say nothing about safety on a road.
- Run export (saving a lab run with its status) is not available yet; it is planned for version 1.1.

## Reproduce

```
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.lock
.venv\Scripts\python scripts\run.py
.venv\Scripts\python -m pytest -q -rs
```

On Linux or macOS use `.venv/bin/python`. The browser core is compared with Python by
`node --test tests/js/parity.test.js`, and every page is checked in a real browser by
`node --test tests/js/browser.test.js` (Node 22 or later, with Chrome, Chromium or Edge installed). Those
browser checks are automated and are not an accessibility certification. Tests that cannot run are reported
as skipped, which is not a pass.

Verified so far: Python 3.12 on Windows. The CI workflow also covers Python 3.11 and Ubuntu but has not run yet.

## Where things are

| Level | Where | Meaning |
| --- | --- | --- |
| Historical replay | `src/vdlab/replay/` | The original scripts as written, defects included ([docs/REPLAY.md](docs/REPLAY.md)) |
| Corrected model | `src/vdlab/` | Front steering only, forward speed only ([docs/MODEL.md](docs/MODEL.md)) |
| Practical extension | actuator limits, estimation and robustness studies | What goes beyond the original study ([docs/CONTROL.md](docs/CONTROL.md)) |

- [Controller benchmark](results/reports/CONTROLLER_BENCHMARK.md)
- [Robustness and sensitivity](results/reports/ROBUSTNESS_ANALYSIS.md)
- [State estimation](results/reports/ESTIMATION_ANALYSIS.md)
- [Validation report](docs/reports/P2_1_VALIDATION_REPORT.md)
- [Design decisions](DESIGN.md)

## Licences

Code: MIT (`LICENSE`). Original educational text and figures: CC BY 4.0 (`LICENSE-content`).
Third-party components: [THIRD_PARTY.md](THIRD_PARTY.md). To cite this work see [CITATION.cff](CITATION.cff).
