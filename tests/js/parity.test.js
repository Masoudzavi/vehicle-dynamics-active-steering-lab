// The browser core against the Python reference. Tolerances were set before the first comparison:
// signals 1e-9 of their own peak (plus 1e-12), metrics 1e-6 relative.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import { runLinear, runSampled, suite } from "../../site/js/core/control.js";
import { estimate } from "../../site/js/core/estimate.js";
import { zoh } from "../../site/js/core/linalg.js";
import { metrics } from "../../site/js/core/metrics.js";
import { envelope, matrices } from "../../site/js/core/model.js";
import { pose, simulate, timeGrid } from "../../site/js/core/sim.js";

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
