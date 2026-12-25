# Controllers and estimators

Numbers are in `results/p2/SUMMARY.md`, which is generated. This page states what is compared and how.

## Common form

```
command = Cc xc + Dx x + Dr ref
xc'     = Ac xc + Ax x + Br ref + Bd applied_steer
```

All gains are designed at 30 m/s with nominal stiffness and reused unchanged at other stiffnesses.

| Controller | Law | Measures |
| --- | --- | --- |
| Feedforward | ref divided by the steady yaw gain | nothing |
| Yaw damping | course gain k = 0.5 s, reference scaled to the same steady gain | r |
| State feedback | two poles placed, prefilter | vy, r |
| Yaw-only PI | kp chosen, ki puts one pole at the open-loop real part | r |
| Integral state feedback | three poles placed on [vy, r, integral of r - ref] | vy, r |
| Observer-based | the same gains on the estimate, integral of the **measured** yaw error | r |

Two variants are kept apart: the integral of the *estimated* yaw, and an observer that is told the true
torque (what the original study did).

### Yaw-only PI: what two gains can do

With `r/delta = (b s + c) / (s^2 + a s + d)` the closed-loop polynomial is

```
s^3 + (a + b kp) s^2 + (d + c kp + b ki) s + c ki
```

Three coefficients depend on two gains, so three poles cannot be placed freely: choosing `kp` fixes the
sum of the poles, and `ki` moves them under that constraint. The study chooses `kp` (an approved design
choice), solves `ki` so that one pole sits at the open-loop real part, and reports the other two.
Its largest steering is its command jump at the reference step, an ideal step that no actuator can follow; see the
command-jump column of the benchmark before comparing peak steering between laws.

## Loop convention

The loop is broken at the steering actuator. With `command = H(s) x` and `x = P(s) delta`, the return
ratio is `L = -H P` and the sensitivity is `1/(1 + L)`. The observer's own use of the steering signal is
closed inside `H`. Reference tracking, torque-to-yaw and noise paths are computed from the closed-loop
state space, not from `1 - T`.

## Which steering signal the observer is fed

The linear closed loop is the same either way, but margins and saturation behaviour are not. The actuator
study feeds the *applied* steering, which assumes the actuator position is measured. Loop margins are
reported for both cases.

## Actuator limits

The angle and rate limits are assumptions, fixed before the results were produced. The controller is
sampled at 1 ms, anti-windup is conditional integration, and no gain is retuned. The stress case is
deliberately too tight to track without the disturbance.

## Estimators

Both use `xh[k+1] = Ad xh[k] + Bd delta[k] + L (y[k] - C xh[k])`, so an estimate at sample k uses
measurements up to k-1. The Luenberger poles are the course's continuous poles mapped by `exp(s Ts)`.
The Kalman gain is the steady-state discrete gain with `R = V/Ts` and the exact process covariance.
Noise levels are assumptions, not sensor data.

For each seed both estimators receive the same steering and the same measurements. In the closed-loop
table the trajectories differ, so only the noise draws are shared.

## Reading the estimator tables

The Kalman gain has the smaller error on matched data but, with an unknown constant torque, it follows
the measurement less and carries a larger yaw-rate bias than the Luenberger observer. In the closed loop
it also gives a larger yaw error with a smaller steering peak. Neither estimator is better on every count.

## Limits of these results

Linear model, one design speed, assumed noise and actuator values, no tire saturation. Nothing here is
evidence about a physical vehicle.
