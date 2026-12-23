// The controllers of src/vdlab/controllers.py in the same common form:
//   command = Cc xc + Dx x + Dr ref,   xc' = Ac xc + Ax x + Br ref + Bd applied
import { add, dot, growthRate, placeReal, zeros, zoh } from "./linalg.js";
import { matrices, poles } from "./model.js";
import { simulate, timeGrid } from "./sim.js";

const fixed = (Dx, Dr) => ({ Ac: [], Ax: [], Br: [], Bd: [], Cc: [], Dx, Dr, integrator: null });

function observer(d, integrateEstimate, knowsTorque, J) {
  const A = d.A;
  const B = [d.B[0][0], d.B[1][0]];
  const [K1, K2, Ki] = d.K;
  const Ac = [[A[0][0], A[0][1] - d.L[0], 0], [A[1][0], A[1][1] - d.L[1], 0], [0, integrateEstimate ? 1 : 0, 0]];
  return {
    Ac,
    Ax: [[0, d.L[0]], [0, d.L[1]], [0, integrateEstimate ? 0 : 1]],
    Br: [0, 0, -1],
    Bd: [B[0], B[1], 0],
    Cc: [-K1, -K2, -Ki],
    Dx: [0, 0],
    Dr: 0,
    integrator: 2,
    observer: true,
    knowsTorque: knowsTorque ? [0, 1 / J, 0] : null,
  };
}

export function suite(data) {
  const d = data.design;
  const feedforward = 1 / d.dc_yaw;
  const k = d.k_yaw;
  const [a, b] = [d.A, [d.B[0][0], d.B[1][0]]];
  const damped = [[a[0][0], a[0][1] - k * b[0]], [a[1][0], a[1][1] - k * b[1]]];
  const det = damped[0][0] * damped[1][1] - damped[0][1] * damped[1][0];
  const dampedGain = -(damped[0][0] * b[1] - damped[1][0] * b[0]) / det;
  const J = data.vehicle.J;
  return {
    feedforward: fixed([0, 0], feedforward),
    yaw_damping: fixed([0, -k], (d.dc_yaw / dampedGain) * feedforward),
    state_feedback: fixed([-d.K2[0], -d.K2[1]], d.Kr),
    yaw_pi: { Ac: [[0]], Ax: [[0, -1]], Br: [1], Bd: [0], Cc: [d.ki], Dx: [0, -d.kp], Dr: d.kp, integrator: 0 },
    integral_state_feedback: {
      Ac: [[0]], Ax: [[0, 1]], Br: [-1], Bd: [0], Cc: [-d.K[2]], Dx: [-d.K[0], -d.K[1]], Dr: 0, integrator: 0,
    },
    observer_integral: observer(d, false, false, J),
    observer_estimated_integral: observer(d, true, false, J),
    observer_known_torque: observer(d, true, true, J),
  };
}

const torqueAt = (experiment, k) => (k * experiment.dt >= experiment.torque_time - 1e-9 ? experiment.torque : 0);

/** Gains for another design choice, at the nominal plant of the data file. */
export function redesign(data, { kp = data.design.kp, speedUp = 1 } = {}) {
  const d = data.design;
  const A = d.A;
  const b = [d.B[0][0], d.B[1][0]];
  const real = poles(A)[0].re;
  const wanted = data.pole_factors.map((f) => f * real * speedUp);
  const K = placeReal([[A[0][0], A[0][1], 0], [A[1][0], A[1][1], 0], [0, 1, 0]], [b[0], b[1], 0], wanted);
  // the law without integrator takes the first two of the same poles, with the prefilter that goes with them
  const K2 = placeReal(A, b, wanted.slice(0, 2));
  const [a00, a01] = [A[0][0] - b[0] * K2[0], A[0][1] - b[0] * K2[1]];
  const [a10, a11] = [A[1][0] - b[1] * K2[0], A[1][1] - b[1] * K2[1]];
  const Kr = -(a00 * a11 - a01 * a10) / (a00 * b[1] - a10 * b[0]);
  const [a1, a0] = [-(A[0][0] + A[1][1]), A[0][0] * A[1][1] - A[0][1] * A[1][0]];
  const [b1, b0] = [b[1], A[1][0] * b[0] - A[0][0] * b[1]];
  const s = real;
  const ki = -(s ** 3 + (a1 + b1 * kp) * s ** 2 + (a0 + b0 * kp) * s) / (b1 * s + b0);
  return { ...data, design: { ...d, K, K2, Kr, kp, ki } };
}

/** State matrix and inputs [reference, torque] of the continuous closed loop [x, xc]. */
export function assemble(p, v, mu, c) {
  const { A, B } = matrices(p, v, mu);
  const n = c.Cc.length;
  const M = zeros(2 + n, 2 + n);
  for (let i = 0; i < 2; i += 1) {
    for (let j = 0; j < 2; j += 1) M[i][j] = A[i][j] + B[i] * c.Dx[j];
    for (let j = 0; j < n; j += 1) M[i][2 + j] = B[i] * c.Cc[j];
  }
  const N = zeros(2 + n, 2);
  N[0][0] = B[0] * c.Dr;
  N[1][0] = B[1] * c.Dr;
  N[1][1] = 1 / p.J;
  for (let i = 0; i < n; i += 1) {
    for (let j = 0; j < 2; j += 1) M[2 + i][j] = c.Ax[i][j] + c.Bd[i] * c.Dx[j];
    for (let j = 0; j < n; j += 1) M[2 + i][2 + j] = c.Ac[i][j] + c.Bd[i] * c.Cc[j];
    N[2 + i][0] = c.Br[i] + c.Bd[i] * c.Dr;
    if (c.knowsTorque) N[2 + i][1] = c.knowsTorque[i];
  }
  return { M, N };
}

/** Fastest growth rate [1/s] of the closed loop; negative means stable. */
export function abscissa(p, v, mu, c) {
  const { M } = assemble(p, v, mu, c);
  const h = 0.01;
  return growthRate(zoh(M, M.map(() => [0]), h).Ad, h);
}

/** Continuous closed loop, exact for held reference and torque. */
export function runLinear(p, v, mu, c, experiment) {
  const { M, N } = assemble(p, v, mu, c);
  const t = timeGrid(experiment.horizon, experiment.dt);
  const z = simulate(M, N, experiment.dt, t.length, (k) => [experiment.reference, torqueAt(experiment, k)]);
  const delta = t.map((_, k) => c.Dr * experiment.reference + c.Dx[0] * z[0][k] + c.Dx[1] * z[1][k]
    + c.Cc.reduce((s, g, j) => s + g * z[2 + j][k], 0));
  return { t, vy: z[0], r: z[1], delta, command: delta };
}

/** Sampled controller with angle [rad] and rate [rad/s] limits and conditional-integration anti-windup. */
export function runSampled(p, v, mu, c, experiment, options = {}) {
  const { angle = Infinity, rate = Infinity, antiWindup = true, observerInput = "applied" } = options;
  if (observerInput !== "applied" && observerInput !== "command") {
    throw new RangeError("observerInput must be 'applied' or 'command'");
  }
  const { A, B } = matrices(p, v, mu);
  const h = experiment.dt;
  const plant = zoh(A, [[B[0], 0], [B[1], 1 / p.J]], h);
  const n = c.Cc.length;
  const controller = n
    ? zoh(c.Ac, c.Ac.map((_, i) => [c.Ax[i][0], c.Ax[i][1], c.Br[i], c.Bd[i], c.knowsTorque?.[i] ?? 0]), h)
    : null;
  const t = timeGrid(experiment.horizon, h);
  const out = { t, vy: [], r: [], delta: [], command: [], vyHat: [] };
  let x = [0, 0];
  let xc = new Array(n).fill(0);
  let previous = 0;
  for (let k = 0; k < t.length; k += 1) {
    const torque = torqueAt(experiment, k);
    const wanted = dot(c.Cc, xc) + dot(c.Dx, x) + c.Dr * experiment.reference;
    const clipped = Math.min(Math.max(wanted, -angle), angle);
    const applied = Math.min(Math.max(clipped, previous - rate * h), previous + rate * h);
    out.vy.push(x[0]);
    out.r.push(x[1]);
    out.command.push(wanted);
    out.delta.push(applied);
    if (c.observer) out.vyHat.push(xc[0]);
    if (n) {
      const drive = [x[0], x[1], experiment.reference, observerInput === "applied" ? applied : wanted, torque];
      const next = controller.Ad.map((row, i) => dot(row, xc) + dot(controller.Bd[i], drive));
      const i = c.integrator;
      if (antiWindup && i !== null && Math.abs(wanted - applied) > 1e-12
        && (next[i] - xc[i]) * c.Cc[i] * (wanted - applied) > 0) {
        next[i] = xc[i];
      }
      xc = next;
    }
    x = add(plant.Ad.map((row) => [dot(row, x)]), plant.Bd.map((row) => [dot(row, [applied, torque])])).map((r) => r[0]);
    previous = applied;
  }
  return out;
}
