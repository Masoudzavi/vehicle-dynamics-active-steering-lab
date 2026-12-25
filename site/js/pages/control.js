import { abscissa, redesign, runLinear, suite } from "../core/control.js";
import { metrics } from "../core/metrics.js";
import { envelope } from "../core/model.js";
import { exportButtons } from "../views/export.js";
import { record as runRecord } from "../core/export.js";
import { chart } from "../views/plot.js";
import { fail, load, shell } from "../views/shell.js";
import { $, DEG, form, NAMES, status, table } from "../views/ui.js";

shell();

try {
  const data = await load("model");
  const options = Object.entries(NAMES);
  const times = (v) => `× ${v.toFixed(2)}`;
  let current = null;
  form($("controls"), [
    { id: "a", label: "Controller A", options, value: "state_feedback" },
    { id: "b", label: "Controller B", options, value: "yaw_pi" },
    { id: "c", label: "Controller C", options: [["", "None"], ...options], value: "integral_state_feedback" },
    { id: "torque", label: "Outside yaw moment", min: 0, max: 3000, step: 100, value: data.experiment.torque,
      format: (v) => `${v} N·m` },
    { id: "v", label: "Speed", min: 5, max: 60, step: 1, value: data.nominal.v, format: (v) => `${v} m/s` },
    { id: "cf", label: "Front tire stiffness", min: 0.3, max: 1.3, step: 0.05, value: 1, format: times },
    { id: "cr", label: "Rear tire stiffness", min: 0.3, max: 1.3, step: 0.05, value: 1, format: times },
    { id: "kp", label: "PI proportional gain", min: 0.2, max: 3, step: 0.1, value: data.design.kp,
      format: (v) => v.toFixed(1) },
    { id: "speedUp", label: "Feedback pole speed (observer poles fixed)", min: 0.5, max: 3, step: 0.1, value: 1, format: times },
  ], (u) => {
    const controllers = suite(redesign(data, { kp: u.kp, speedUp: u.speedUp }));
    const p = { ...data.vehicle, cf: data.vehicle.cf * u.cf, cr: data.vehicle.cr * u.cr };
    const experiment = { ...data.experiment, torque: u.torque, dt: 0.005 };
    const runs = [u.a, u.b, u.c].filter(Boolean).map((key, i) => {
      const c = controllers[key];
      const unstable = abscissa(p, u.v, 1, c) >= 0;
      const run = unstable ? null : runLinear(p, u.v, 1, c, experiment);
      const flags = run && envelope(p, data.envelope, u.v, 1, run.vy, run.r, run.delta);
      const outside = Boolean(flags && (flags.slipExceeded || flags.ayExceeded));
      return { key, name: `${"ABC"[i]}: ${NAMES[key]}`, unstable, outside, run, m: run && metrics(run, experiment) };
    });

    const unstable = runs.filter((r) => r.unstable);
    const outside = runs.filter((r) => r.outside);
    if (unstable.length) {
      status("bad", "Unstable", `${unstable.map((r) => r.name).join(", ")} diverges on this car; no curve is drawn.`);
    } else if (outside.length) {
      status("warn", "Outside the model's range", `${outside.map((r) => r.name).join(", ")} needs more slip or `
        + "lateral acceleration than the linear tire assumption allows.");
    } else {
      status("ok", "Within the model's range", "All selected loops are stable and stay inside the assumed limits.");
    }

    const shown = runs.filter((r) => r.run);
    // with every selected loop unstable the record still says what was tried; it simply has no signals
    const t0 = shown[0]?.run.t;
    current = runRecord({
      lab: "control-studio", version: data.version, settings: u, model: { vehicle: p, speed_mps: u.v, envelope: data.envelope },
      experiment,
      law: Object.fromEntries(runs.map((r) => [r.key, controllers[r.key]])),
      validity: Object.fromEntries(runs.map((r) => [r.key, r.unstable ? "unstable" : r.outside ? "outside model range" : "within model range"])),
      metrics: Object.fromEntries(shown.map((r) => [r.key, r.m])),
      signals: t0 ? { t_s: t0, r_ref_radps: t0.map(() => experiment.reference),
        torque_nm: t0.map((t) => (t >= experiment.torque_time - 1e-9 ? experiment.torque : 0)),
        ...Object.fromEntries(shown.flatMap((r) => [[`${r.key}_r_radps`, r.run.r], [`${r.key}_vy_mps`, r.run.vy],
          [`${r.key}_sideslip_rad`, Array.from(r.run.vy, (x) => Math.atan2(x, u.v))],
          [`${r.key}_steer_rad`, r.run.delta]])) } : {},
    });
    const cell = (r, value) => (r.unstable ? "unstable" : value(r.m));
    const fixed = (v, digits, none) => (v === null ? none : v.toFixed(digits));
    table($("metrics"), [
      ["Measure", ...runs.map((r) => (r.outside ? `${r.name} (outside range)` : r.name))],
      ["Settles to the reference [s]", ...runs.map((r) => cell(r, (m) => fixed(m.settling_s, 2, "not settled before the push")))],
      ["Overshoot [%]", ...runs.map((r) => cell(r, (m) => m.tracking_overshoot_pct.toFixed(1)))],
      ["Peak yaw-rate error after the push [% of reference]", ...runs.map((r) => cell(r, (m) => m.torque_peak_pct.toFixed(1)))],
      ["Recovery [s]", ...runs.map((r) => cell(r, (m) => (u.torque > 0
        ? fixed(m.recovery_s, 2, "not recovered within the simulation horizon") : "no outside moment")))],
      ["Error at the end [%]", ...runs.map((r) => cell(r, (m) => m.final_error_pct.toFixed(1)))],
      ["Largest steering [°]", ...runs.map((r) => cell(r, (m) => m.peak_steer_deg.toFixed(2)))],
      ["Steering jump at t = 0 [°]", ...runs.map((r) => cell(r, (m) => m.initial_steer_step_deg.toFixed(2)))],
      ["Peak steering rate after t = 0, sampled [°/s]",
        ...runs.map((r) => cell(r, (m) => m.peak_steer_rate_degps.toFixed(1)))],
      ["Steering effort, RMS [°]", ...runs.map((r) => (r.unstable ? "unstable"
        : (Math.sqrt(r.run.delta.reduce((s, d) => s + d * d, 0) / r.run.delta.length) / DEG).toFixed(2)))],
    ]);

    const drawn = runs.filter((r) => r.run)
      .map((r) => (r.outside ? { ...r, name: `${r.name}, outside range` } : r));
    const series = (pick) => drawn.map((r) => ({ name: r.name, values: Array.from(pick(r.run), (v) => v / DEG) }));
    if (drawn.length) {
      const t = drawn[0].run.t;
      chart($("chart-r"), { title: "Yaw rate", unit: "°/s", t, series: series((r) => r.r),
        reference: experiment.reference / DEG });
      chart($("chart-delta"), { title: "Steering angle", unit: "°", t, series: series((r) => r.delta) });
      chart($("chart-vy"), { title: "Lateral velocity", unit: "m/s", t,
        series: drawn.map((r) => ({ name: r.name, values: r.run.vy })) });
      chart($("chart-slip"), { title: "Sideslip angle", unit: "°", t,
        series: series((r) => Array.from(r.vy, (x) => Math.atan2(x, u.v))) });
    } else {
      for (const id of ["chart-r", "chart-delta", "chart-vy", "chart-slip"]) $(id).textContent = "Every selected loop is unstable.";
    }
  });
  exportButtons($("controls"), () => current);
} catch (error) {
  fail(error);
}
