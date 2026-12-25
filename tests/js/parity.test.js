import { tireState } from "../../site/js/views/vehicle.js";
// The browser core against the Python reference. Tolerances were set before the first comparison:
// signals 1e-9 of their own peak (plus 1e-12), metrics 1e-6 relative.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import { abscissa, assemble, redesign, runLinear, runSampled, suite } from "../../site/js/core/control.js";
import { record as runRecord, toCsv } from "../../site/js/core/export.js";
import { discretise, estimate, kalmanGain, luenbergerGain, record } from "../../site/js/core/estimate.js";
import { eigenvalues, zoh } from "../../site/js/core/linalg.js";
import { handling, scaledGramian } from "../../site/js/core/handling.js";
import { metrics, outcome } from "../../site/js/core/metrics.js";
import { envelope, matrices, steadyGains } from "../../site/js/core/model.js";
import { pose, simulate, timeGrid } from "../../site/js/core/sim.js";

import { facts, reachability, singularSpeed, yawResponse, zeros } from "../../site/js/lessons/facts.js";
import l1 from "../../site/js/lessons/l1.js";
import l2 from "../../site/js/lessons/l2.js";
import l3 from "../../site/js/lessons/l3.js";
import l4 from "../../site/js/lessons/l4.js";
import l5 from "../../site/js/lessons/l5.js";
import l6 from "../../site/js/lessons/l6.js";
import l7 from "../../site/js/lessons/l7.js";
import l8 from "../../site/js/lessons/l8.js";
import l9 from "../../site/js/lessons/l9.js";
import l10 from "../../site/js/lessons/l10.js";
import l11 from "../../site/js/lessons/l11.js";
import l12 from "../../site/js/lessons/l12.js";
import { tex } from "../../site/js/lessons/tex.js";

const read = (path) => JSON.parse(readFileSync(new URL(path, import.meta.url), "utf8"));
const data = read("../../site/data/model.json");
const fixtures = read("../fixtures/parity.json");
const experiment = data.experiment;
const controllers = suite(data);

function scaled(change = {}) {
  const vehicle = { ...data.vehicle };
  for (const key of ["m", "J", "cf", "cr"]) if (change[key] !== undefined) vehicle[key] *= change[key];
  return { vehicle, v: change.v ?? data.nominal.v };
}

function close(actual, expected, label, stride = 1) {
  const peak = Math.max(...expected.map(Math.abs));
  expected.forEach((value, k) => {
    const got = actual[k * stride];
    assert.ok(Math.abs(got - value) <= 1e-9 * peak + 1e-12, `${label}[${k}]: ${got} is not ${value}`);
  });
}

test("matrices, discretisation and open-loop response", () => {
  for (const f of fixtures.open_loop) {
    const { vehicle, v } = scaled(f.case);
    const { A, B } = matrices(vehicle, v);
    close(A.flat(), f.A.flat(), "A");
    close(B, f.B, "B");
    const d = zoh(A, [[B[0]], [B[1]]], experiment.dt);
    close(d.Ad.flat(), f.Ad.flat(), "Ad");
    close(d.Bd.flat(), f.Bd, "Bd");
    const t = timeGrid(2, experiment.dt);
    const [vy, r] = simulate(A, [[B[0]], [B[1]]], experiment.dt, t.length, () => [f.delta]);
    close(vy, f.vy_mps, "vy", fixtures.stride);
    close(r, f.r_radps, "r", fixtures.stride);
  }
});

test("eight controllers, nominal and off design, signals and metrics", () => {
  for (const f of fixtures.closed_loop) {
    const { vehicle, v } = scaled(f.case);
    const run = runLinear(vehicle, v, 1, controllers[f.controller], experiment);
    close(run.r, f.signals.r_radps, `${f.controller} r`, fixtures.stride);
    close(run.vy, f.signals.vy_mps, `${f.controller} vy`, fixtures.stride);
    close(run.delta, f.signals.delta_rad, `${f.controller} delta`, fixtures.stride);
    const got = metrics(run, experiment);
    for (const [key, value] of Object.entries(got)) {
      const expected = f.metrics[key];
      if (value === null || expected === null) assert.equal(value, expected, `${f.controller} ${key}`);
      else assert.ok(Math.abs(value - expected) <= 1e-6 * Math.abs(expected) + 1e-9, `${f.controller} ${key}`);
    }
  }
});

test("actuator limits, anti-windup and observer input", () => {
  const limits = {
    angle: (experiment.limits_stress.angle * Math.PI) / 180,
    rate: (experiment.limits_stress.rate * Math.PI) / 180,
  };
  for (const f of fixtures.limited) {
    const run = runSampled(data.vehicle, data.nominal.v, 1, controllers[f.controller], experiment,
      { ...limits, antiWindup: f.anti_windup, observerInput: f.observer_input });
    close(run.r, f.signals.r_radps, "r", fixtures.stride);
    close(run.delta, f.signals.delta_rad, "delta", fixtures.stride);
    close(run.command, f.signals.delta_cmd_rad, "command", fixtures.stride);
  }
});

test("estimator on the recorded measurements", () => {
  const f = fixtures.estimator;
  const out = estimate(data.vehicle, data.nominal.v, f.Ts, f.L, f.delta_rad, f.y);
  for (const i of [0, 1]) close(out.map((x) => x[i]), f.estimate.map((x) => x[i]), `state ${i}`, 10);
});

const near = (a, b, tol, label) => assert.ok(Math.abs(a - b) <= tol * Math.abs(b) + 1e-12, `${label}: ${a} vs ${b}`);

test("redesigned gains match pole placement in Python", () => {
  for (const f of fixtures.design) {
    const d = redesign(data, { kp: f.kp, speedUp: f.speed_up }).design;
    near(d.ki, f.ki, 1e-9, "ki");
    f.K.forEach((v, i) => near(d.K[i], v, 1e-8, `K${i}`));
  }
});

test("closed-loop growth rate matches the eigenvalues", () => {
  for (const f of fixtures.abscissa) {
    const { vehicle, v } = scaled(f.case);
    const got = abscissa(vehicle, v, 1, controllers[f.controller]);
    assert.ok(Math.abs(got - f.value) <= 1e-5 * Math.abs(f.value) + 1e-5, `${f.controller}: ${got} vs ${f.value}`);
    assert.equal(got < 0, f.value < 0);
  }
});

test("estimator gains and process covariance", () => {
  const e = data.estimation;
  for (const f of fixtures.gains) {
    const Ts = e.sample_time;
    const W = (f.process * e.torque_noise_std) ** 2 * Ts;
    const { Ad, Qd } = discretise(data.vehicle, data.nominal.v, 1, Ts, W);
    Qd.flat().forEach((v, i) => near(v, f.Qd.flat()[i], 1e-9, "Qd"));
    kalmanGain(Ad, Qd, (f.sensor * e.yaw_noise_std) ** 2).forEach((v, i) => near(v, f.kalman[i], 1e-7, "kalman"));
    luenbergerGain(Ad, Ts, data.observer_poles.map((s) => s * f.pole_scale))
      .forEach((v, i) => near(v, f.luenberger[i], 1e-7, "luenberger"));
  }
});

test("seeded records repeat, and the noise has the requested size", () => {
  const options = { seed: 5, sensor: 1, process: 0 };
  const [a, b] = [0, 1].map(() => record(data.vehicle, 30, data.estimation, options));
  assert.deepEqual(a.y, b.y);
  assert.notDeepEqual(a.y, record(data.vehicle, 30, data.estimation, { ...options, seed: 6 }).y);
  const noise = a.y.map((v, k) => v - a.r[k]);
  const rms = Math.sqrt(noise.reduce((s, v) => s + v * v, 0) / noise.length);
  assert.ok(Math.abs(rms / data.estimation.yaw_noise_std - 1) < 0.08, `${rms}`);
});

test("every number the lessons quote matches Python", () => {
  const got = facts(data);
  assert.deepEqual(Object.keys(got).sort(), Object.keys(fixtures.lessons).sort());
  for (const [name, expected] of Object.entries(fixtures.lessons)) near(got[name], expected, 1e-6, name);
});

test("the unreachable speed really is unreachable, and only there", () => {
  const speed = singularSpeed(data.vehicle);
  const at = (v) => Math.abs(reachability(matrices(data.vehicle, v)));
  assert.ok(at(speed) < 1e-9 * at(2 * speed));
  assert.equal(singularSpeed({ ...data.vehicle, J: 1.01 * data.vehicle.m * data.vehicle.lf * data.vehicle.lr }), null);
});

test("frequency response agrees with its zero and its steady gain", () => {
  const system = matrices(data.vehicle, 30);
  const [re, im] = yawResponse(system, 0);
  near(re, facts(data).dcYaw, 1e-12, "steady gain");
  assert.equal(Math.abs(im), 0);
  // far above the poles the response falls as B2 / s
  const omega = 1e6;
  near(yawResponse(system, omega)[1], -system.B[1] / omega, 1e-4, "high frequency");
  assert.ok(zeros(data.vehicle, 10).lateral < 0 && zeros(data.vehicle, 30).lateral > 0);
});

test("an observer told the moment behaves like full state feedback", () => {
  const known = facts(data);
  near(known.knownPeakPct, known.isfPeakPct, 1e-6, "peak");
  assert.ok(known.peakSensitivity <= 1);
});

test("drawn tire forces balance in a steady turn", () => {
  const [vyGain, rGain] = steadyGains(matrices(data.vehicle, data.nominal.v));
  const [delta, v] = [0.01, data.nominal.v];
  const s = tireState(data.vehicle, v, vyGain * delta, rGain * delta, delta);
  near(s.forceFront + s.forceRear, data.vehicle.m * v * rGain * delta, 1e-6, "lateral force");
  near(data.vehicle.lf * s.forceFront, data.vehicle.lr * s.forceRear, 1e-6, "yaw moment");
});

test("equations become MathML and unknown commands are refused", () => {
  const out = tex("\\frac{v_y}{v} = \\matrix{{1 & 0;;0 & 1}}");
  assert.match(out, /^<math display="block">.*<mfrac><mrow><msub><mi>v<\/mi><mi>y<\/mi><\/msub><\/mrow>/);
  assert.equal(out.split("<mtr>").length, 3);
  assert.throws(() => tex("\\nonsense"), SyntaxError);
});

test("every lesson has the required parts and its equations parse", () => {
  const known = facts(data);
  for (const lesson of [l1, l2, l3, l4, l5, l6, l7, l8, l9, l10, l11, l12]) {
    assert.match(lesson.source, /^Original (vehicle dynamics|active steering) study, §/);
    for (const html of [lesson.derivation(), lesson.notice(known), lesson.insight(known)]) assert.doesNotMatch(html, /\\[a-z]|undefined|NaN/);
    const exercises = lesson.exercises(known);
    assert.ok(exercises.length >= 3 && exercises.length <= 4 && lesson.mistakes.length >= 3);
    for (const [, answer] of exercises) assert.doesNotMatch(answer, /undefined|NaN/);
  }
});

test("the car without feedback: modes, step response and scaled conditioning", () => {
  const within = (got, expected, label) => assert.ok(Math.abs(got - expected) <= 1e-6 * Math.abs(expected) + 1e-9,
    `${label}: ${got} is not ${expected}`);
  for (const f of fixtures.handling) {
    const p = { ...data.vehicle, cr: data.vehicle.cr * f.cr };
    const got = handling(p, data.envelope, f.v, f.turn);
    within(got.steer, f.steer, "steer");
    within(got.zeta, f.zeta, "zeta");
    within(got.zeros.lateral, f.zero_lateral, "lateral zero");
    within(got.zeros.yaw, f.zero_yaw, "yaw zero");
    within(got.overshootPct, f.overshoot_pct, "overshoot");
    within(got.settling, f.settling_s, "settling");
    const gramian = scaledGramian(p, f.v, data.gramian);
    within(gramian.minEig, f.gramian.min_eig, "smallest eigenvalue");
    within(gramian.cond, f.gramian.cond, "condition number");
  }
  const soft = { ...data.vehicle, cr: 0.3 * data.vehicle.cr };
  assert.equal(handling(soft, data.envelope, 60, 0.05).state, "unstable");
  assert.equal(handling(data.vehicle, data.envelope, 60, 0.05).state, "ok");
  assert.equal(handling(data.vehicle, data.envelope, 60, 0.2).state, "range");
  const singular = singularSpeed(data.vehicle);
  assert.ok(scaledGramian(data.vehicle, singular, data.gramian).cond
    > 1e6 * scaledGramian(data.vehicle, 30, data.gramian).cond);
});

test("closed-loop poles of every controller match Python", () => {
  for (const f of fixtures.abscissa) {
    const { vehicle, v } = scaled(f.case);
    const got = eigenvalues(assemble(vehicle, v, 1, controllers[f.controller]).M);
    assert.equal(got.length, f.poles.length);
    for (const [re, im] of f.poles) {
      const nearest = Math.min(...got.map((z) => Math.hypot(z.re - re, z.im - im)));
      assert.ok(nearest <= 1e-5 * (1 + Math.hypot(re, im)), `${f.controller}: no pole near ${re} ${im}`);
    }
  }
});

test("the comparison can fail", () => {
  assert.throws(() => close([1.000001], [1], "x"));
});

test("invalid inputs are refused", () => {
  assert.throws(() => matrices(data.vehicle, 0), RangeError);
  assert.throws(() => matrices(data.vehicle, 30, 1.2), RangeError);
  assert.throws(() => runSampled(data.vehicle, 30, 1, controllers.yaw_pi, experiment, { observerInput: "x" }),
    RangeError);
});

test("path of a steady turn is a circle of radius about v / r", () => {
  const h = 0.001;
  const [v, r] = [20, 0.1];
  const n = Math.round((2 * Math.PI) / r / h) + 1;
  const path = pose(v, new Array(n).fill(0), new Array(n).fill(r), h);
  assert.ok(Math.abs(Math.max(...path.y) - (2 * v) / r) < 0.01);
});

test("envelope flags the course step at speed and not a small one", () => {
  const flags = (delta) => {
    const { A, B } = matrices(data.vehicle, 30);
    const [vy, r] = simulate(A, [[B[0]], [B[1]]], 0.01, 200, () => [delta]);
    return envelope(data.vehicle, data.envelope, 30, 1, vy, r, new Array(200).fill(delta));
  };
  assert.ok(flags(0.05).ayExceeded);
  assert.ok(!flags(0.01).ayExceeded && !flags(0.01).slipExceeded);
});

test("the pole-speed control redesigns every controller that uses those poles", () => {
  const base = suite(data);
  const faster = suite(redesign(data, { speedUp: 2 }));
  for (const name of ["state_feedback", "integral_state_feedback", "observer_integral"]) {
    const gains = (c) => JSON.stringify([c.Dx, c.Dr, c.Cc]);
    assert.notEqual(gains(faster[name]), gains(base[name]), name);
  }
});

test("an exported run keeps its settings, status and samples", () => {
  const run = runRecord({ lab: "x", version: data.version, settings: { v: 30 }, model: {}, law: {}, validity: "unstable",
    metrics: {}, signals: { t_s: new Float64Array([0, 1]), r_radps: [0.5, null] } });
  assert.deepEqual(JSON.parse(JSON.stringify(run)).signals, { t_s: [0, 1], r_radps: [0.5, null] });
  const lines = toCsv(run).trimEnd().split("\n");
  assert.ok(lines.includes('# validity: "unstable"') && lines.includes('# settings: {"v":30}'));
  assert.deepEqual(lines.slice(-3), ["t_s,r_radps", "0,0.5", "1,"]);
  assert.throws(() => runRecord({ signals: { a: [1], b: [] } }), RangeError);
});

test("a time derivative dots the letter and keeps its subscript outside", () => {
  assert.match(tex("\\dot{e_x}"), /<msub><mover accent="true"><mi>e<\/mi><mo>˙<\/mo><\/mover><mi>x<\/mi><\/msub>/);
  assert.match(tex("\\dot{\\psi}"), /<mspace height="0\.95em"\/><mrow><mi>ψ<\/mi>/);
});

// Regressions from the independent review of 1.0.0.
const stressed = (angle, rate, torque) => {
  const ex = { ...experiment, torque };
  const run = runSampled(data.vehicle, data.nominal.v, 1, controllers.observer_integral, ex,
    { angle: (angle * Math.PI) / 180, rate: (rate * Math.PI) / 180 });
  return metrics(run, ex);
};

test("a run that never reaches the reference is not called recovered", () => {
  const m = stressed(0.35, 5, 0);
  assert.equal(m.settling_s, null);
  assert.equal(m.recovery_s, null);
  assert.ok(m.final_error_pct > 40);
  assert.equal(outcome(m, 0).code, "not_reached");
});

test("failing to reach before the moment and recovering after it are kept apart", () => {
  const m = stressed(0.5, 5, 1000);
  assert.equal(m.settling_s, null);
  assert.ok(Math.abs(m.recovery_s - 0.411) < 1e-9);
  assert.equal(outcome(m, 1000).code, "reached_after_push");
  assert.equal(outcome(stressed(3, 15, 1000), 1000).code, "recovered");
  assert.equal(outcome(stressed(3, 15, 0), 0).code, "reached");
});

test("an unknown starting side velocity can take the simulated car outside the model's range", () => {
  const truth = record(data.vehicle, data.nominal.v, data.estimation, { torque: 0, mu: 1, initialVy: 1 });
  const flags = envelope(data.vehicle, data.envelope, data.nominal.v, 1, truth.vy, truth.r, truth.delta);
  assert.ok(flags.ayExceeded && flags.maxAy > 5.5 && flags.maxAy < 5.55);
});

test("redesigning the feedback poles changes observer feedback gains and leaves the estimation poles", () => {
  const faster = redesign(data, { speedUp: 2 });
  assert.notDeepEqual(suite(faster).observer_integral.Cc, controllers.observer_integral.Cc);
  assert.deepEqual(faster.design.L, data.design.L);
});

test("a record without signals is still a record", () => {
  const empty = runRecord({ lab: "control-studio", version: "x", settings: {}, model: {}, experiment: { torque: 1 },
    law: {}, validity: { a: "unstable" }, metrics: {}, signals: {} });
  assert.deepEqual(empty.signals, {});
  assert.match(toCsv(empty), /# experiment: \{"torque":1\}\n# law/);
});
