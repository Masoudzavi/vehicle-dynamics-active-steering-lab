// The car alone, without feedback: modes, zeros, a steering step and scaled conditioning.
import { zeros } from "../lessons/facts.js";
import { lastExit } from "./metrics.js";
import { expm, mul, transpose, zeros as blank } from "./linalg.js";
import { envelope, matrices, poles, steadyGains } from "./model.js";
import { simulate, timeGrid } from "./sim.js";

/**
 * Finite-horizon reachability Gramian with the states and the input in declared units, as
 * src/vdlab/properties.py scaled_gramian(). Built over a short step and doubled, which stays accurate at low speed.
 */
export function scaledGramian(p, v, units, mu = 1) {
  const { A, B } = matrices(p, v, mu);
  const s = [units.vy, units.r];
  const a = A.map((row, i) => row.map((x, j) => (x * s[j]) / s[i]));
  const b = B.map((x, i) => (x * units.delta) / s[i]);
  const size = Math.max(...a.map((row) => Math.abs(row[0]) + Math.abs(row[1])));
  const doublings = Math.max(0, Math.ceil(Math.log2((size * units.T) / 0.5)));
  const h = units.T / 2 ** doublings;
  const block = blank(4, 4);
  for (let i = 0; i < 2; i += 1) {
    for (let j = 0; j < 2; j += 1) {
      block[i][j] = a[i][j] * h;
      block[i][2 + j] = b[i] * b[j] * h;
      block[2 + i][2 + j] = -a[j][i] * h;
    }
  }
  const E = expm(block);
  let phi = [E[0].slice(0, 2), E[1].slice(0, 2)];
  let W = mul([E[0].slice(2), E[1].slice(2)], transpose(phi));
  for (let k = 0; k < doublings; k += 1) {
    const next = mul(mul(phi, W), transpose(phi));
    W = W.map((row, i) => row.map((x, j) => x + next[i][j]));
    phi = mul(phi, phi);
  }
  const off = (W[0][1] + W[1][0]) / 2;
  const high = (W[0][0] + W[1][1]) / 2 + Math.hypot((W[0][0] - W[1][1]) / 2, off);
  const low = (W[0][0] * W[1][1] - off * off) / high;
  return { minEig: low, cond: low > 0 ? high / low : Infinity };
}

/**
 * One car at one speed, given a steering step sized to end in a steady turn at yawRate [rad/s].
 * state is "unstable", "range" (stable, but beyond the assumed limits) or "ok".
 */
export function handling(p, limits, v, yawRate, { horizon = 10, h = 0.005, band = 0.02 } = {}) {
  const system = matrices(p, v);
  const { A, B } = system;
  const roots = poles(A);
  const det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
  const out = {
    poles: roots,
    zeta: det > 0 ? -(A[0][0] + A[1][1]) / (2 * Math.sqrt(det)) : null,
    decay: -Math.max(...roots.map((z) => z.re)),
    zeros: zeros(p, v),
  };
  if (!(out.decay > 0)) return { ...out, state: "unstable" };
  const steer = yawRate / steadyGains(system)[1];
  const t = timeGrid(horizon, h);
  const [vy, r] = simulate(A, B.map((x) => [x]), h, t.length, () => [steer]);
  const flags = envelope(p, limits, v, 1, vy, r, new Array(t.length).fill(steer));
  const error = Array.from(r, (x) => x - yawRate);
  return {
    ...out,
    state: flags.slipExceeded || flags.ayExceeded ? "range" : "ok",
    steer, t, vy, r,
    overshootPct: (100 * Math.max(0, ...error)) / yawRate,
    settling: lastExit(t, error, band * yawRate),
  };
}
