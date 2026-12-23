# P2.1 validation report

Numbers that depend on the model are in the generated reports:
[controller benchmark](../../results/reports/CONTROLLER_BENCHMARK.md),
[robustness](../../results/reports/ROBUSTNESS_ANALYSIS.md),
[estimation](../../results/reports/ESTIMATION_ANALYSIS.md). This page records what was checked, what was
wrong, and what remains open. Test counts are reported with the delivery, not typed here.

## 1. What was checked, and how

| Claim | Independent check | Outcome |
| --- | --- | --- |
| Model matrices and signs | force balance per axle (`rhs_from_forces`) | agree |
| Six closed loops | laws rewritten by hand, adaptive integrator | yaw rate agrees to better than 1e-7 rad/s |
| Numerical integration | exact hold discretisation; time step divided by ten | metrics change only in the third figure or later |
| Steady errors | algebraic solution against a long run | agree |
| Delay margins | sampled loop with whole-sample delay | agree at 1 ms within 2.5 ms |
| Observer loop with measured actuator | equals the state-feedback loop (separation) | agrees |
| Noise transmission | Lyapunov prediction against simulation | agree within 2 % |
| Estimator error | empirical RMSE against predicted covariance | agree within 5 % |

These are checks of the implementation against the mathematics. None is evidence about a vehicle.

## 2. Defects found and fixed

1. **Observer loop margins described a different system from the actuator study.** P2 broke the loop with
   the observer fed the commanded steering; the actuator study feeds it the applied steering. The margins
   differ considerably. Both are now reported and labelled.
2. **Envelope duration ignored the stiffness multiplier.** The time outside the envelope used 0.4 g at
   every stiffness. It now uses 0.4 mu g, like the flag.
3. **The stiffness 0.3 comparison is outside the model.** The reference alone exceeds the acceleration
   limit. The P2 numbers are kept and now marked as not being robustness evidence.
4. **The lock file could not be installed on Python 3.11.** Three packages have no 3.11 build at the
   pinned version. The lock is now split by Python version.
5. **The reproducibility test could only pass on the machine that produced the results.** Elsewhere it now
   compares numbers with a tolerance and ignores figures.

## 3. Findings that change how results should be read

- The observer-based law's smaller torque peak than ideal full-state feedback comes from estimation bias.
- The yaw PI's small torque peak is bought with much more steering; the sweep shows the trade-off.
- Under a tight angle limit no law can track before the torque arrives. That is infeasibility, not tuning.
- This discretised observer controller needs a sample time of 10 ms or less.
- The Kalman filter is not uniformly better: see the scenario table.

## 4. Kinds of statement, kept apart

| Kind | What is claimed here |
| --- | --- |
| Theoretical stability | eigenvalues and margins of linear continuous models |
| Numerical stability | exact hold discretisation; sampled stability checked separately |
| Robustness | only the listed sweeps and one seeded random sample of an assumed box |
| Practical performance | none; no sensor, actuator or vehicle was measured |

## 5. Historical MATLAB reconciliation

57 printed values are gated: 52 match, 5 differ in the last digits, none mismatch or are missing. One
fitted uniform sample spacing reproduces all ten grid-dependent step metrics of the first script,
including the five. **MATLAB and Octave are not installed; no native MATLAB verification was performed.**
The gates keep their status; the fit is reported beside them.

## 6. Environments

When this report was written only Windows with Python 3.12 had run. Status since:

Hosted CI (GitHub Actions, private repository) at revision `630020b`:

| Where | Passed | Skipped | Failed |
| --- | ---: | ---: | ---: |
| Ubuntu, Python 3.11 | 122 | 2 | 0 |
| Ubuntu, Python 3.12 | 122 | 2 | 0 |
| Windows, Python 3.11 | 122 | 2 | 0 |
| Windows, Python 3.12 | 122 | 2 | 0 |

Both skips are the private-identifier scans, which ran without their pattern. Later revisions have not run in
CI; see the [release candidate report](FINAL_RELEASE_CANDIDATE_REPORT.md).

## 7. Known limitations

- Linear single-track model: no load transfer, tire saturation, combined slip, roll or longitudinal motion.
- One design speed; no gain scheduling in the fixed-gain results.
- Noise levels, actuator limits, uncertainty ranges and envelope limits are assumptions.
- Actuator dynamics are not modelled; only angle, rate and, in one study, pure delay.
- Anti-windup is one method (conditional integration).
- No disturbance observer: the unknown-torque bias is shown, not removed.
- Robustness is sampled, not proved (no structured singular value or common Lyapunov analysis).
- Some audit corrections are recorded without a dedicated test (see the traceability table).

## 8. Readiness for P3

The scientific core is ready to carry a site: one tested implementation, declared protocols and generated
data. Before publication, not before P3, two things remain: decide whether to check the historical scripts in
MATLAB, and have the assumed values reviewed. The CI matrix has since run (section 6).
