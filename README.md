# Vehicle Dynamics & Active Steering Lab

**Independent Engineering Project · 2026** · Masoud Esmaeili, Mechatronics Engineer | Robotics, Control & Autonomous Systems

*A reproducible engineering laboratory for lateral vehicle dynamics, active steering, feedback control, robustness and state estimation.*

[![Top view of a single-track vehicle in a steady left turn with body and ground axes, velocity, slip angles, tire forces and yaw rate, above the yaw-rate and lateral-velocity responses to a steering step](docs/assets/hero.svg)](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/)

**[Open the interactive laboratory](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/drive.html)** · [Research gallery](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/research.html) · [Release v1.0.1](https://github.com/Masoudzavi/vehicle-dynamics-active-steering-lab/releases/tag/v1.0.1) · [Documentation](#project-architecture) · [High-resolution image](docs/assets/hero.png)

## Engineering overview

A simulation-based engineering laboratory exploring the relationship between steering inputs, tire forces,
lateral vehicle motion and yaw dynamics. It brings together a checked single-track vehicle model, active
steering controllers, disturbance-rejection benchmarks, actuator constraints, robustness analysis and state
estimation. The emphasis is on controller performance, the assumptions under it and where it stops holding.

- How does steering input generate lateral motion and yaw?
- How does behaviour change with speed and cornering stiffness?
- Where does a fixed-gain controller lose stability?
- How do actuator limits affect disturbance rejection?
- When does state estimation help, and when does a wrong model defeat it?
- Where does the linear vehicle model cease to be credible?

## Selected findings

Each sentence is produced by `scripts/gallery.py` from computed results; a test fails if this list and the
figures disagree.

- Above 16.85 m/s the lateral-velocity zero is in the right half plane: after a steering step the body-frame lateral velocity first takes the sign opposite to its final one.
- Feedforward ends 49 % away from the reference; both integral designs return to it.
- With nominal mass and stiffness the fixed state-feedback design is unstable above 45.87 m/s (root-solved); redesigned at each tested speed from 5 to 60 m/s it stays stable.
- After the push the observer's estimate is off by 0.178 m/s on average and the Kalman filter's by 0.020 m/s.
- The Kalman filter's error grows fastest as tire stiffness falls and exceeds the observer's at a stiffness of 0.7: best for the assumed noise is not best for a wrong model.

## Interactive laboratories

The laboratories run in the browser at [the project site](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/). The site is static and also runs
locally at `http://localhost:8000`:

```
python -m http.server 8000 --directory site
```

| Laboratory | Engineering question |
| --- | --- |
| [Drive Lab](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/drive.html) | What do steering, speed, stiffness and mass do to forces and motion? |
| [Handling & Stability](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/handling.html) | Where are the poles, and how are damping and settling affected? |
| [Control Studio](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/control.html) | Which control structure holds a yaw rate against a push, and at what steering cost? |
| [Actuator limits](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/actuator.html) | What do angle limits, rate limits and anti-windup change? |
| [Estimation](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/estimation.html) | Luenberger or Kalman, and what does each assume? |
| [Robustness](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/robustness.html) | How far can the vehicle change before a fixed design fails? |

Drive, Control, Actuator, Estimation and Robustness runs can be exported as JSON or CSV with their settings,
experiment, signals, metrics and validity status. The [Academy](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/academy.html) has twelve tutorials and the
[Research](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/research.html) page sixteen figures with their data.

## Controller and estimation benchmarks

One scenario for every controller: a constant yaw-rate reference at 30 m/s, then a constant outside yaw moment.
Peak error is the largest yaw-rate tracking error after the moment starts, relative to the reference.

| Controller | Peak error [%] | Final error [%] | Peak steering [°] | Command jump at t = 0 [°] |
| --- | --- | --- | --- | --- |
| Feedforward | 59.0 | 48.5 | 0.61 | 0.61 |
| Yaw damping | 17.7 | 14.4 | 2.04 | 2.04 |
| State feedback ¹ | 104.6 | 104.6 | 0.95 | 0.36 |
| Yaw-rate PI | 8.8 | 0.0 | 2.86 | 2.86 |
| Integral state feedback ¹ | 13.5 | 0.0 | 0.61 | 0.00 |
| Observer integral | 9.9 | 0.0 | 0.61 | 0.00 |

¹ Assumes lateral velocity is measured, which this study has no sensor for. The commands are ideal: a jump at
t = 0 cannot be delivered by an actuator. Full definitions, tracking, effort and margins:
[controller benchmark](results/reports/CONTROLLER_BENCHMARK.md). Also
[state estimation](results/reports/ESTIMATION_ANALYSIS.md) and
[robustness](results/reports/ROBUSTNESS_ANALYSIS.md), where all gains stay fixed unless stated.

## Reproducibility and verification

```
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.lock
.venv\Scripts\python scripts\run.py
.venv\Scripts\python -m pytest -q -rs
```

Supported: Python 3.11 and 3.12, on Windows and Linux (the combinations CI runs). The scripts and tests are run
from the repository root and import the package from `src/`, so it does not have to be installed. To import
`vdlab` from elsewhere, add `.venv\Scripts\python -m pip install -e .`.

On Linux or macOS use `.venv/bin/python`. Node 22 or later runs the parity tests between the Python reference
and the browser code, and a browser test of every page in Chrome, Chromium or Edge. Tests that cannot run are
reported as skipped, which is not a pass.

Verification status:

- Hosted CI: 133 passed, none failed or skipped, on each of Ubuntu and Windows with Python 3.11 and 3.12,
  including the private-identifier scans. The [release candidate report](docs/reports/FINAL_RELEASE_CANDIDATE_REPORT.md)
  records the revisions.
- Historical replay: 57 numeric comparisons, 52 matches and 5 differences that depend on the time grid.
  MATLAB was not run.

## Project architecture

| Level | Where | Meaning |
| --- | --- | --- |
| Historical replay | `src/vdlab/replay/` | The original scripts as written, defects included ([replay notes](docs/REPLAY.md)) |
| Verified engineering model | `src/vdlab/` | Front steering, constant forward speed ([model](docs/MODEL.md)) |
| Extended engineering analysis | actuator, estimation and robustness studies | Work beyond the original study ([control](docs/CONTROL.md)) |

`configs/` holds every parameter, `scripts/` generates `results/` and the site data, `site/` is the static
website and `tests/` checks them. See also the [validation report](docs/reports/P2_1_VALIDATION_REPORT.md)
and [design decisions](DESIGN.md), and the [references](docs/REFERENCES.md).

## Engineering limitations

- Linear tires: no saturation, friction limit, load sensitivity or combined slip.
- The stiffness multiplier scales both axle cornering stiffnesses. It is not a friction coefficient.
- Constant forward speed, with no load transfer, roll or pitch.
- The slip-angle and lateral-acceleration limits that mark validity are assumptions, not identified tire data.
- Sensor noise and actuator limits are assumed values.
- The controllers regulate yaw rate. Nothing here follows a lane or a path.
- The parameter set is educational and course-derived. It is labelled "BMW 730" in the source material; it is
  not manufacturer data.
- No physical vehicle validation, no production steering or driver-assistance use, no safety certification and
  no endorsement by any manufacturer.

## Behind the project

I developed this laboratory to explore the interaction between vehicle dynamics, feedback control and state estimation through reproducible engineering experiments.

The project builds on two vehicle dynamics and active steering studies completed during my MSc in Mechatronics Engineering at the University of Rome Tor Vergata. The 2026 development extends those foundations into a dedicated engineering laboratory with independently checked models, additional controller benchmarks, robustness studies, interactive simulations and automated verification.

My focus is on understanding not only why a controller works, but also where its assumptions break down.

The [technical development](docs/DEVELOPMENT.md), original studies and subsequent [corrections](https://masoudzavi.github.io/vehicle-dynamics-active-steering-lab/research.html) are documented separately to preserve scientific transparency.

## Citation and licensing

To cite this work see [CITATION.cff](CITATION.cff). Code: MIT (`LICENSE`). Original educational text and
figures: CC BY 4.0 (`LICENSE-content`). Third-party components: [THIRD_PARTY.md](THIRD_PARTY.md).
