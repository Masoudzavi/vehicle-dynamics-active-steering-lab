// Sampled predictor: xh[k+1] = Ad xh[k] + Bd delta[k] + L (y[k] - r_hat[k]).
import { dot, expm, mul, placeReal, solve, transpose, zeros, zoh } from "./linalg.js";
import { matrices } from "./model.js";

export function estimate(p, v, Ts, L, delta, y) {
  const { A, B } = matrices(p, v);
  const { Ad, Bd } = zoh(A, [[B[0]], [B[1]]], Ts);
  const out = [[0, 0]];
  for (let k = 0; k < y.length - 1; k += 1) {
    const x = out[k];
    out.push([0, 1].map((i) => dot(Ad[i], x) + Bd[i][0] * delta[k] + L[i] * (y[k] - x[1])));
  }
  return out;
}

/** Exact discretisation with a yaw-torque input and the process covariance of intensity W (Van Loan). */
export function discretise(p, v, mu, Ts, W) {
  const { A, B } = matrices(p, v, mu);
  const { Ad, Bd } = zoh(A, [[B[0], 0], [B[1], 1 / p.J]], Ts);
  const block = zeros(4, 4);
  for (let i = 0; i < 2; i += 1) {
    for (let j = 0; j < 2; j += 1) {
      block[i][j] = -A[i][j] * Ts;
      block[2 + i][2 + j] = A[j][i] * Ts;
    }
  }
  block[1][3] = (W / p.J ** 2) * Ts;
  const E = expm(block);
  const lower = E.slice(2).map((row) => row.slice(2));
  const upper = E.slice(0, 2).map((row) => row.slice(2));
  const Q = mul(transpose(lower), upper);
  const off = (Q[0][1] + Q[1][0]) / 2;
  return { Ad, Bd, Qd: [[Q[0][0], off], [off, Q[1][1]]] };
}

/** Steady-state Kalman predictor gain for measurement variance R, by iterating the Riccati equation. */
export function kalmanGain(Ad, Qd, R) {
  let P = Qd;
  let L = [0, 0];
  for (let k = 0; k < 100000; k += 1) {
    const S = P[1][1] + R;
    L = [0, 1].map((i) => (Ad[i][0] * P[0][1] + Ad[i][1] * P[1][1]) / S);
    const APA = mul(mul(Ad, P), transpose(Ad));
    const next = APA.map((row, i) => row.map((v, j) => v - L[i] * L[j] * S + Qd[i][j]));
    const change = Math.max(...next.flat().map((v, i) => Math.abs(v - P.flat()[i]) / (Math.abs(v) + 1e-30)));
    P = next;
    if (change < 1e-13) break;
  }
  return L;
}

/** Luenberger predictor gain: continuous design poles mapped by exp(s Ts). */
export function luenbergerGain(Ad, Ts, poles) {
  return placeReal(transpose(Ad), [0, 1], poles.map((s) => Math.exp(s * Ts)));
}

/** Small seeded generator with normal output. Its seeds do not correspond to NumPy's. */
export function normals(seed) {
  let a = seed >>> 0;
  const uniform = () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  return () => Math.sqrt(-2 * Math.log(1 - uniform())) * Math.cos(2 * Math.PI * uniform());
}

/** One plant record: true states and noisy yaw rate. */
export function record(p, v, settings, options) {
  const { sensor = 1, process = 1, mu = 1, torque = 0, initialVy = 0, seed = 0 } = options;
  const Ts = settings.sample_time;
  const W = (process * settings.torque_noise_std) ** 2 * Ts;
  const deviation = sensor * settings.yaw_noise_std;
  const { Ad, Bd, Qd } = discretise(p, v, mu, Ts, W);
  const c0 = Math.sqrt(Qd[0][0]);
  const c1 = c0 > 0 ? Qd[0][1] / c0 : 0;
  const c2 = Math.sqrt(Math.max(0, Qd[1][1] - c1 ** 2));
  const draw = normals(seed);
  const n = Math.round(settings.horizon / Ts) + 1;
  const out = { t: [], delta: [], vy: [], r: [], y: [] };
  let x = [initialVy, settings.initial_r];
  for (let k = 0; k < n; k += 1) {
    const t = k * Ts;
    const delta = settings.steer_amplitude * Math.sin(2 * Math.PI * settings.steer_frequency * t);
    const mz = t >= settings.torque_step_time - 1e-9 ? torque : 0;
    out.t.push(t);
    out.delta.push(delta);
    out.vy.push(x[0]);
    out.r.push(x[1]);
    out.y.push(x[1] + deviation * draw());
    const [w0, w1] = [draw(), draw()];
    const w = [c0 * w0, c1 * w0 + c2 * w1];
    x = [0, 1].map((i) => dot(Ad[i], x) + Bd[i][0] * delta + Bd[i][1] * mz + w[i]);
  }
  return out;
}

/** Steady error covariance of a stable predictor gain: P = F P F' + Qd + R L L', by doubling. */
export function errorCovariance(Ad, Qd, R, L) {
  let F = Ad.map((row, i) => [row[0], row[1] - L[i]]);
  let P = Qd.map((row, i) => row.map((q, j) => q + R * L[i] * L[j]));
  for (let k = 0; k < 40; k += 1) {
    const step = mul(mul(F, P), transpose(F));
    P = P.map((row, i) => row.map((v, j) => v + step[i][j]));
    F = mul(F, F);
    if (Math.max(...F.flat().map(Math.abs)) < 1e-9) return P;
  }
  throw new RangeError("the estimator is not stable");
}

/** Steady error x - xh of a sampled predictor while an unknown yaw moment M acts. */
export function torqueBias(Ad, Gd, L, M) {
  const E = [[1 - Ad[0][0], L[0] - Ad[0][1]], [-Ad[1][0], 1 - (Ad[1][1] - L[1])]];
  return solve(E, [Gd[0] * M, Gd[1] * M]);
}
