# Historical replay

The four original MATLAB scripts are reimplemented as written, so that the corrected work can be
compared with what was originally computed. It is a Python replay. MATLAB was not run, so no parity is
claimed beyond the numbers each script printed.

## Gates

`configs/replay_gates.yaml` lists every printed value at its printed precision; `results/gates.json`
holds the verdicts. A few step-response values differ in the last printed digits. They are attributed
to MATLAB `stepinfo` sampling its own time grid. That explanation is an inference, and those gates are
reported as `grid_difference`, not as matches.

Of the 57 gates, 52 match and 5 are grid differences. P2.1 fitted one uniform sample spacing to the ten
grid-dependent step metrics of the first script; a single spacing reproduces all ten at printed
precision, including the five differences (`results/p2_1/reconciliation.json`). This strengthens the
explanation. It is still a fit, not a MATLAB run.

## Defects kept on purpose

| Script | What to know |
| --- | --- |
| S1 dynamics | The zero of the lateral-velocity gain is called neutral steer; it is not. Proxy overshoot and settling ignore the transfer zero. The closed-loop "damping" saturates at 1 for real poles. |
| S2 integral feedback | Settling means first entry into the band. The open-loop comparison is not matched. Stability margins belong to an approximate loop. |
| S3 estimation | Uses front and rear steering. A 5 rad/s reference is far outside the model. Estimation error is zero by construction. The noisy helper diverges with the saved gain and sign. |
| S4 observer control | The observer is given the true disturbance. The recovery metric prints 0. The observer sensitivity uses the wrong loop sign. |

## Not reproduced or not verified

- MATLAB's `rng(1)` normal noise: noisy datasets carry `unverified_noise` in their names.
- The complex-data warnings saved with the third script.
- The meaning of a scalar weight in that script's `lqr` call (assumed `Q*I`).
- The hold method `lsim` used for the torque step (zero-order hold reproduces the printed values).
- Figures saved blank in the original files. The plots in `results/figures/` are drawn from replay
  data; they are not copies of the originals.

CSV files keep every k-th sample; the stride of each is in `results/replay_index.json`.
