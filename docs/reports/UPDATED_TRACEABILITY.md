# Traceability: source, equation, code, test, lesson

Supersedes the planning table written before implementation. S1 is the dynamics script, S2 the integral
feedback script, S3 the estimation script, S4 the observer-control script. Lesson numbers L1 to L12 are
the planned lessons; **no lesson is written yet**. Code paths are under `src/vdlab/`, tests under `tests/`.

## A. The 17 dynamics analyses (S1)

All are replayed in `replay/s1_dynamics.py`; dataset names start with the number.

| # | Analysis | Corrected code | Test | Lesson | Known defect in the original |
| --: | --- | --- | --- | --- | --- |
| 1 | Reachability, observability | properties.py | test_properties: reachability, observability, Gramian | L3 | wrong determinant formula |
| 2 | Eigenvalue locus | model.py | test_properties: dc_gain_and_poles | L4 | reverse speed plotted as physical |
| 3 | Damping against speed | properties.py | replay gates | L4 | |
| 4 | Zeros | properties.py | test_properties: lateral zero crossing | L5 | wrong closed expression in the report |
| 5 | Bode, Nyquist | replay only | replay datasets | L5 | unity-feedback conclusion wrong |
| 6 | Step response | metrics.py | S1 step gates, reconciliation test | L4 | course input implies 0.72 g |
| 7 | Lateral velocity gain | properties.py | car_understeers_at_every_speed | L6 | zero crossing called neutral steer |
| 8 | Overshoot, settling | metrics.py | real_overshoot_differs_from_the_proxy | L4 | proxy ignores the zero |
| 9 | Time constant | properties.py | damping_ratio_and_time_constant | L4 | wrong rule for real poles |
| 10, 11 | Damping and stiffness | properties.py | replay gates | L6 | statement on icy damping wrong |
| 12 | Stability surface | properties.py | stability_map_masks_invalid_cells | L6 | threshold is a grid value |
| 13, 16 | Yaw damping | controllers.py | yaw_damping_reduces_but_does_not_remove | L7 | unequal steady outputs compared |
| 14, 15, 17 | Surfaces, table, pole locus | properties.py | replay gates | L7 | damping printed as 1 above critical |

## B. Active steering and estimation (S2 to S4 and the new studies)

| Item | Equation or method | Code | Test (test_ prefix omitted) | Lesson | Result |
| --- | --- | --- | --- | --- | --- |
| Six controllers in one form | command = Cc xc + Dx x + Dr ref | controllers.py | reference_gain_is_matched, closed_loop_matches_an_independent_implementation | L7, L8 | CONTROLLER_BENCHMARK |
| Separation | poles of the 5-state loop | closed_loop.py | separation_of_observer_and_feedback_poles, separation_is_lost | L11 | SUMMARY |
| Yaw-only PI | third-order characteristic polynomial | controllers.py | pi_places_one_pole | L8 | CONTROL |
| Metrics | windowed last-exit definitions | closed_loop.py, metrics.py | metric_definitions_on_a_made_up_signal, algebraic_steady_error | L8 | CONTROLLER_BENCHMARK |
| Return ratio, margins | loop broken at the actuator, two observer inputs | loops.py | return_ratio_*, fed_the_applied_steering | L12 | CONTROLLER_BENCHMARK |
| Sampling and delay | exact hold discretisation | sampled.py | delay_margin_agrees_with_the_sampled_loop | L12 | CONTROLLER_BENCHMARK |
| Actuator limits, anti-windup | conditional integration | actuator.py | limits_are_respected, saturated_observer_needs | L8 | ROBUSTNESS |
| Speed, parameter, uncertainty sweeps | fixed nominal gains | robustness.py | variant_changes_only, classification | L12 | ROBUSTNESS |
| Luenberger, Kalman | predictor form, Van Loan covariance | estimation.py | estimation tests, time_varying_filter | L9, L10 | ESTIMATION |
| Sensor noise to steering | discrete Lyapunov | robustness.py | steering_noise_prediction_matches_simulation | L10 | CONTROLLER_BENCHMARK |
| Historical S2 to S4 | as written | replay/ | test_replay | L8 to L11 | REPLAY |

## C. Corrections found in the audit

"Tested" means a test would fail if the correction were undone. "Recorded" means it is documented or
avoided by construction but has no dedicated test; lessons must still state it.

| Topic | Status |
| --- | --- |
| Reachability determinant; reverse speed; handling boundary; proxy step metrics; damping above critical | tested |
| Yaw damping compared at unequal gain; persistent settling; recovery definition | tested |
| Name of the integral controller; separate state-feedback law | tested |
| S3 two-steering study; noisy helper divergence; estimator gain units | tested (replay and estimation) |
| Estimated against measured yaw integrator; sensitivity sign | tested |
| Lateral-velocity unity feedback; damping at very low speed; yaw DC-gain formula; report typos | recorded |
| Report text describing features the code lacks; inputs scaled to match a picture | recorded |
| Third-party figures in the reports | not reused |

## D. Planned laboratories

See `P3_IMPLEMENTATION_PLAN.md` for which datasets feed each one.
