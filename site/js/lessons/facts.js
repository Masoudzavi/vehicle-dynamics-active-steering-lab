// Every number quoted in a lesson is computed here from the tested core.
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

/** Yaw-rate step response per unit of its final value, and its measured metrics. */
export function yawStep(p, v, band = 0.02) {
  const system = matrices(p, v);
  const h = 0.001;
  const t = timeGrid(5, h);
  const [, r] = simulate(system.A, system.B.map((b) => [b]), h, t.length, () => [1]);
  const final = steadyGains(system)[1];
  const normalised = Array.from(r, (x) => x / final);
  let last = -1;
  for (let k = 0; k < t.length; k += 1) if (Math.abs(normalised[k] - 1) > band) last = k;
  return { t, normalised, overshootPct: 100 * (Math.max(...normalised) - 1),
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
  return {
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
