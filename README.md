# Vehicle Dynamics & Active Steering Lab

What happens between a steering command and the motion of a vehicle?

A reproducible study of a front-steered single-track model: tire forces, yaw dynamics, feedback and
state estimation, using a course-derived "BMW 730" parameter set. Educational analysis only. It is not
production steering software, not validated on a physical vehicle, and not endorsed by any manufacturer.

**Status: phases P1 and P2 (scientific core, historical replay, controllers and estimators).** The
website and the lessons are not built yet.

## Quick start

```
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.lock
.venv\Scripts\python scripts\run.py
.venv\Scripts\python -m pytest -q
```

On Linux or macOS use `.venv/bin/python`. Verified so far: Python 3.12 on Windows only.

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
