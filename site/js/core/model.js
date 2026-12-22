// Front-steered linear single-track model. Same equations and signs as src/vdlab/model.py.
export const G = 9.80665;

export function matrices(p, v, mu = 1) {
  if (!(v > 0)) throw new RangeError("forward speed must be positive");
  if (!(mu > 0 && mu <= 1)) throw new RangeError("stiffness multiplier must be in (0, 1]");
  const cf = mu * p.cf;
  const cr = mu * p.cr;
  const alpha = (cf + cr) / p.m;
  const beta = -cf * p.lf + cr * p.lr;
  const gamma = (cf * p.lf ** 2 + cr * p.lr ** 2) / p.J;
  return {
    A: [[-alpha / v, beta / (p.m * v) - v], [beta / (p.J * v), -gamma / v]],
    B: [cf / p.m, (cf * p.lf) / p.J],
  };
}

/** Eigenvalues of a 2x2 matrix as [{re, im}, {re, im}]. */
export function poles(A) {
  const trace = A[0][0] + A[1][1];
  const det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
  const disc = (trace / 2) ** 2 - det;
  if (disc >= 0) {
    const d = Math.sqrt(disc);
    return [{ re: trace / 2 - d, im: 0 }, { re: trace / 2 + d, im: 0 }];
  }
  const w = Math.sqrt(-disc);
  return [{ re: trace / 2, im: -w }, { re: trace / 2, im: w }];
}

export const isStable = (A) => poles(A).every((z) => z.re < 0);

/** Steady [vy, r] per radian of steering; meaningful only for a stable plant. */
export function steadyGains({ A, B }) {
  const det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
  return [-(A[1][1] * B[0] - A[0][1] * B[1]) / det, -(A[0][0] * B[1] - A[1][0] * B[0]) / det];
}

export function signals(p, v, mu, vy, r, delta) {
  const { A, B } = matrices(p, v, mu);
  return {
    slipFront: delta - (vy + p.lf * r) / v,
    slipRear: -(vy - p.lr * r) / v,
    sideslip: Math.atan2(vy, v),
    ay: A[0][0] * vy + A[0][1] * r + B[0] * delta + v * r,
  };
}

/** Which declared linear-model limits a trajectory exceeds. A warning, never a safety statement. */
export function envelope(p, limits, v, mu, vy, r, delta) {
  let slip = 0;
  let ay = 0;
  for (let k = 0; k < r.length; k += 1) {
    const s = signals(p, v, mu, vy[k], r[k], delta[k]);
    slip = Math.max(slip, Math.abs(s.slipFront), Math.abs(s.slipRear));
    ay = Math.max(ay, Math.abs(s.ay));
  }
  const slipDeg = (slip * 180) / Math.PI;
  return {
    maxSlipDeg: slipDeg,
    maxAy: ay,
    slipExceeded: slipDeg > limits.slip_max,
    ayExceeded: ay > limits.ay_max_g * mu * G,
    speedOutside: v < limits.v_min || v > limits.v_max,
  };
}
