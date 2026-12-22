// Sampled predictor: xh[k+1] = Ad xh[k] + Bd delta[k] + L (y[k] - r_hat[k]).
import { dot, zoh } from "./linalg.js";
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
