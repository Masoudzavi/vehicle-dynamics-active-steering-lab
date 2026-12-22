// Every number quoted in a lesson is computed here from the tested core.
import { runLinear, suite } from "../core/control.js";
import { metrics } from "../core/metrics.js";
import { G, matrices, poles, signals, steadyGains } from "../core/model.js";
import { simulate, timeGrid } from "../core/sim.js";

const DEG = Math.PI / 180;

export function lateralZeroSpeed(p) {
  return Math.sqrt((p.cr * (p.lf + p.lr) * p.lr) / (p.m * p.lf));
}

/** Speed at which steering can no longer move vy and r independently; null if there is none. */
export function singularSpeed(p) {
  const excess = p.m * p.lf * p.lr - p.J;
  return excess > 0 ? Math.sqrt(p.cr * (p.lf + p.lr) * excess) / (p.m * p.lf) : null;
}

export function reachability({ A, B }) {
  return A[1][0] * B[0] ** 2 + (A[1][1] - A[0][0]) * B[0] * B[1] - A[0][1] * B[1] ** 2;
}

export function complexOnsetSpeed(p) {
  const alpha = (p.cf + p.cr) / p.m;
  const beta = p.cr * p.lr - p.cf * p.lf;
  const gamma = (p.cf * p.lf ** 2 + p.cr * p.lr ** 2) / p.J;
  return beta > 0 ? Math.sqrt((((alpha - gamma) ** 2 / 4 + beta ** 2 / (p.m * p.J)) * p.J) / beta) : null;
}

/** Zeros of the two steering responses: yaw rate and lateral velocity. */
export function zeros(p, v) {
  const L = p.lf + p.lr;
  return { yaw: -(p.cr * L) / (p.m * v * p.lf), lateral: (p.m * p.lf * v ** 2 - p.cr * p.lr * L) / (p.J * v) };
}

/** Frequency response of yaw rate to steering at omega [rad/s], as [re, im]. */
export function yawResponse({ A, B }, omega) {
  const [n1, n0] = [B[1], A[1][0] * B[0] - A[0][0] * B[1]];
  const det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
  const [dRe, dIm] = [det - omega ** 2, -(A[0][0] + A[1][1]) * omega];
  const norm = dRe ** 2 + dIm ** 2;
  return [(n0 * dRe + n1 * omega * dIm) / norm, (n1 * omega * dRe - n0 * dIm) / norm];
}

export function understeer(p) {
  const L = p.lf + p.lr;
  const K = (p.m / L) * (p.lr / p.cf - p.lf / p.cr);
  return { K, speed: K === 0 ? null : Math.sqrt(L / Math.abs(K)) };
}

/** Plant under yaw damping: delta = N delta_d - k r. */
export function damped({ A, B }, k) {
  return { A: [[A[0][0], A[0][1] - k * B[0]], [A[1][0], A[1][1] - k * B[1]]], B };
}

/** Yaw-rate step response per unit of its final value, and its measured metrics. */
export function yawStep(p, v, band = 0.02, k = 0) {
  const system = damped(matrices(p, v), k);
  const h = 0.001;
  const t = timeGrid(5, h);
  const [, r] = simulate(system.A, system.B.map((b) => [b]), h, t.length, () => [1]);
  const final = steadyGains(system)[1];
  const normalised = Array.from(r, (x) => x / final);
  let last = -1;
  for (let i = 0; i < t.length; i += 1) if (Math.abs(normalised[i] - 1) > band) last = i;
  return { t, r, final, normalised, overshootPct: 100 * (Math.max(...normalised) - 1),
    settling: last === t.length - 1 ? null : t[last + 1] };
}

export function facts(data) {
  const p = data.vehicle;
  const v = data.nominal.v;
  const r = data.experiment.reference;
  const limit = data.envelope.ay_max_g;
  const system = matrices(p, v);
  const [a, b] = poles(system.A);
  const trace = system.A[0][0] + system.A[1][1];
  const det = system.A[0][0] * system.A[1][1] - system.A[0][1] * system.A[1][0];
  const wn = Math.sqrt(det);
  const zeta = -trace / (2 * wn);
  const sigma = -Math.max(a.re, b.re);
  const step = yawStep(p, v);
  const L = p.lf + p.lr;
  const unit = signals(p, v, 1, 0, 0, DEG);
  const frontForce = (p.m * v * r * p.lr) / L;
  const rearForce = (p.m * v * r * p.lf) / L;
  const rLimit = (limit * G) / v;
  const controllers = suite(data);
  const experiment = { ...data.experiment };
  const pi = metrics(runLinear(p, v, 1, controllers.yaw_pi, experiment), experiment);
  const isf = metrics(runLinear(p, v, 1, controllers.integral_state_feedback, experiment), experiment);
  const k = data.design.k_yaw;
  const closed = damped(system, k);
  const closedDet = closed.A[0][0] * closed.A[1][1] - closed.A[0][1] * closed.A[1][0];
  const closedDc = steadyGains(closed)[1];
  const dc = steadyGains(system)[1];
  const gradient = understeer(p);
  // steady steering that holds the reference yaw rate against the outside moment
  const torque = data.experiment.torque / p.J;
  const det2 = system.A[0][0] * system.B[1] - system.B[0] * system.A[1][0];
  const rhs = [-system.A[0][1] * r, -system.A[1][1] * r - torque];
  const steerWithTorque = (system.A[0][0] * rhs[1] - system.A[1][0] * rhs[0]) / det2;
  return {
    yawZero: zeros(p, v).yaw,
    lateralZero: zeros(p, v).lateral,
    dcYaw: dc,
    understeerK: gradient.K,
    understeerDegPerG: (gradient.K * G) / DEG,
    characteristicSpeed: gradient.speed,
    turnSteerDeg: (L / 100 + (gradient.K * 20 ** 2) / 100) / DEG,
    neutralRearStiffness: (p.cf * p.lf) / p.lr,
    closedDc,
    prefilter: dc / closedDc,
    closedWn: Math.sqrt(closedDet),
    closedZeta: -(closed.A[0][0] + closed.A[1][1]) / (2 * Math.sqrt(closedDet)),
    closedOvershootPct: yawStep(p, v, 0.02, k).overshootPct,
    piKi: data.design.ki,
    steerNoTorqueDeg: r / dc / DEG,
    steerTorqueDeg: steerWithTorque / DEG,
    piPeakPct: pi.torque_peak_pct,
    isfPeakPct: isf.torque_peak_pct,
    piSteerDeg: pi.peak_steer_deg,
    isfSteerDeg: isf.peak_steer_deg,
    exSideslipDeg: Math.atan(-0.5 / 20) / DEG,
    exRadius: Math.hypot(20, -0.5) / 0.2,
    exAy: v * r,
    exAyG: (v * r) / G,
    vyZeroSpeed: lateralZeroSpeed(p),
    unitSlipForce: p.cf * unit.slipFront,
    unitSlipAccel: (p.cf * unit.slipFront) / p.m,
    frontForce,
    rearForce,
    frontSlipDeg: frontForce / p.cf / DEG,
    rearSlipDeg: rearForce / p.cr / DEG,
    limitYawDeg: rLimit / DEG,
    limitFrontSlipDeg: (p.m * v * rLimit * p.lr) / L / p.cf / DEG,
    singularSpeed: singularSpeed(p),
    criticalInertia: p.m * p.lf * p.lr,
    neutralFrontStiffness: (p.cr * p.lr) / p.lf,
    observability: -system.A[1][0],
    wn,
    zeta,
    sigma,
    fourOverSigma: 4 / sigma,
    settling: step.settling,
    overshootPct: step.overshootPct,
    formulaOvershootPct: zeta < 1 ? 100 * Math.exp((-Math.PI * zeta) / Math.sqrt(1 - zeta ** 2)) : 0,
    complexOnset: complexOnsetSpeed(p),
  };
}
