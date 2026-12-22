import { dot, zoh } from "./linalg.js";

/** Integer-indexed samples, so event times are exact. */
export const timeGrid = (end, h) => Array.from({ length: Math.round(end / h) + 1 }, (_, k) => k * h);

/** u(k) is held over [t_k, t_k + h); returns one array per state, value AT t_k. */
export function simulate(A, B, h, steps, u, x0 = new Array(A.length).fill(0)) {
  const { Ad, Bd } = zoh(A, B, h);
  const out = A.map(() => new Float64Array(steps));
  let x = x0.slice();
  for (let k = 0; k < steps; k += 1) {
    for (let i = 0; i < x.length; i += 1) out[i][k] = x[i];
    const input = u(k);
    x = Ad.map((row, i) => dot(row, x) + dot(Bd[i], input));
  }
  return out;
}

/** World pose from body velocities: psi' = r, X' = v cos(psi) - vy sin(psi), Y' = v sin(psi) + vy cos(psi). */
export function pose(v, vy, r, h) {
  const n = r.length;
  const x = new Float64Array(n);
  const y = new Float64Array(n);
  const psi = new Float64Array(n);
  for (let k = 1; k < n; k += 1) {
    psi[k] = psi[k - 1] + (h * (r[k - 1] + r[k])) / 2;
    const mid = (psi[k - 1] + psi[k]) / 2;
    const side = (vy[k - 1] + vy[k]) / 2;
    x[k] = x[k - 1] + h * (v * Math.cos(mid) - side * Math.sin(mid));
    y[k] = y[k - 1] + h * (v * Math.sin(mid) + side * Math.cos(mid));
  }
  return { x, y, psi };
}
