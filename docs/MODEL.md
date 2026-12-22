# Model, units and limits

Body frame: x forward, y left. Yaw rate `r` and front road-wheel angle `delta` are positive
counter-clockwise. Forward speed `v` is constant.

| Symbol | Meaning | Unit |
| --- | --- | --- |
| `vy`, `r` | lateral velocity at the centre of gravity, yaw rate (state) | m/s, rad/s |
| `delta`, `Mz` | steering input, external yaw moment | rad, N m |
| `Cf`, `Cr` | cornering stiffness of a whole axle (not of one tire) | N/rad |
| `mu` | uniform multiplier on both stiffnesses; not a friction law | (0, 1] |

```
Fyf = mu Cf (delta - (vy + lf r)/v)        Fyr = mu Cr (-(vy - lr r)/v)
m (vy' + v r) = Fyf + Fyr                  J r' = lf Fyf - lr Fyr + Mz
```

Values and their sources are in `configs/vehicle.yaml`.

## Properties worth knowing

- Steering cannot reach both states at one positive speed, about 2.16 m/s.
- The understeer gradient is positive: the car understeers at every forward speed.
- The steady lateral velocity changes sign near 16.85 m/s. That is not a handling boundary.
- The yaw step overshoots more than the canonical second-order formula predicts, because of its zero.

## Limits

The model is linear: small slip angles, no tire saturation, no roll, no load transfer, constant speed.
The warning thresholds in the configuration are engineering assumptions, not identified tire data and
not safety limits. The course's 0.05 rad step at 30 m/s already exceeds them. Speeds `v <= 0` are
rejected; negative speeds appear only in the historical replay, as algebra.
