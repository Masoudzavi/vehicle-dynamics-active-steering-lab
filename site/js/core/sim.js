import { zoh } from "./linalg.js";

/** Integer-indexed samples, so event times are exact. */
export const timeGrid = (end, h) => Array.from({ length: Math.round(end / h) + 1 }, (_, k) => k * h);

/** u(k) is held over [t_k, t_k + h); returns one array per state, value AT t_k. */
export function simulate(A, B, h, steps, u, x0 = new Array(A.length).fill(0)) {
  const { Ad, Bd } = zoh(A, B, h);
  const n = x0.length;
  const out = A.map(() => new Float64Array(steps));
  let x = Float64Array.from(x0);
  let next = new Float64Array(n);
  for (let k = 0; k < steps; k += 1) {
    const input = u(k);
    for (let i = 0; i < n; i += 1) {
      out[i][k] = x[i];
      let sum = 0;
      for (let j = 0; j < n; j += 1) sum += Ad[i][j] * x[j];
      for (let j = 0; j < input.length; j += 1) sum += Bd[i][j] * input[j];
      next[i] = sum;
    }
    [x, next] = [next, x];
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
