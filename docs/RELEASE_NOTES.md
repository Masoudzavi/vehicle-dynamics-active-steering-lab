# Release notes

## 1.0.1 — not yet released

Corrections after an independent review. The vehicle model, the controller gains and the nominal results are
unchanged.

- Actuator laboratory: a run that never reaches the reference is no longer reported as recovered. Reaching the
  reference before the outside moment and recovering after it are reported and mapped separately.
- Estimation laboratory: the simulated car is checked against the model's validity limits, separately from whether
  the estimators' model matches it.
- Inverse response is described as a property of body-frame lateral velocity, not of the path over the ground.
- Findings name the conditions they were tested under. The pole-speed slider and the steering comparisons say
  what they compare.
- Exports include the experiment settings and the plotted signals, and a record is written even when every
  selected loop is unstable.
- Added a bibliography and the supported installation steps.

## 1.0.0 — 2026-12-24

Independent Engineering Project · 2026.

- Checked single-track vehicle model with front steering at constant forward speed.
- Six yaw-rate controller designs compared under one disturbance, with margins, effort and validity status.
- Actuator angle and rate limits with anti-windup.
- Luenberger observer and Kalman filter from a noisy yaw-rate measurement.
- Robustness studies over speed, tire cornering stiffness, mass and sampled parameter sets.
- Six interactive laboratories, twelve lessons, sixteen figures with data, and run export as JSON or CSV.

Limits: linear tires, constant speed, assumed sensor and actuator values, no physical validation and no
production use. The parameter set is educational and course-derived. MATLAB has not been run.
