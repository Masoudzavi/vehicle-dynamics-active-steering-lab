import { abscissa, assemble, runLinear, suite } from "../core/control.js";
import { eigenvalues } from "../core/linalg.js";
import { metrics } from "../core/metrics.js";
import { envelope } from "../core/model.js";
import { exportButtons } from "../views/export.js";
import { record as runRecord } from "../core/export.js";
import { locus } from "../views/locus.js";
import { chart } from "../views/plot.js";
import { fail, load, shell } from "../views/shell.js";
import { $, DEG, form, heatmap, NAMES, readouts, status, table } from "../views/ui.js";

shell();

try {
  const [data, studies] = await Promise.all([load("model"), load("studies")]);
  const controllers = suite(data);
  let current = null;
  const unique = (rows, key) => [...new Set(rows.map((r) => r[key]))].sort((a, b) => a - b);
  const mapped = [...new Set(studies.stiffness.map((r) => r.controller))];
  const times = (v) => `× ${v.toFixed(2)}`;

  table($("monte"), [
    [`${studies.uncertainty.samples} sampled cars`, "Within range: cars", "median [%]", "95th percentile [%]",
      "Stable, outside range: cars", "median [%]", "95th percentile [%]", "Unstable: cars"],
    ...Object.entries(studies.uncertainty.controllers).map(([name, u]) => [NAMES[name] ?? name,
      ...[u.within_range, u.stable_outside_range].flatMap((g) => [String(g.count),
        g.count ? g.torque_peak_pct.median.toFixed(1) : "–", g.count ? g.torque_peak_pct.p95.toFixed(1) : "–"]),
      String(u.unstable)]),
  ]);

  form($("controls"), [
    { id: "name", label: "Controller", options: mapped.map((k) => [k, NAMES[k]]) },
    { id: "v", label: "Speed", min: 5, max: 60, step: 1, value: data.nominal.v, format: (v) => `${v} m/s` },
    { id: "cf", label: "Front tire stiffness", min: 0.3, max: 1.3, step: 0.1, value: 1, format: times },
    { id: "cr", label: "Rear tire stiffness", min: 0.3, max: 1.3, step: 0.1, value: 1, format: times },
    { id: "m", label: "Mass", min: 0.8, max: 1.3, step: 0.05, value: 1, format: times },
    { id: "map", label: "Grid computed at", options: unique(studies.stiffness, "v_mps")
      .map((v) => [String(v), `${v} m/s`]) },
  ], (u) => {
    const c = controllers[u.name];
    const p = { ...data.vehicle, cf: data.vehicle.cf * u.cf, cr: data.vehicle.cr * u.cr, m: data.vehicle.m * u.m };
    const growth = abscissa(p, u.v, 1, c);
    const experiment = { ...data.experiment, dt: 0.005 };
    const run = growth < 0 ? runLinear(p, u.v, 1, c, experiment) : null;
    const flags = run && envelope(p, data.envelope, u.v, 1, run.vy, run.r, run.delta);
    const m = run && metrics(run, experiment);
    const outside = Boolean(flags && (flags.slipExceeded || flags.ayExceeded));

    if (!run) {
      status("bad", "Unstable", `An error grows by a factor of e every ${(1 / growth).toFixed(2)} s.`);
    } else if (outside) {
      status("warn", "Stable, outside the model's range", "The loop converges, but it asks for more slip or lateral "
        + "acceleration than the linear tire assumption allows.");
    } else {
      status("ok", "Stable and within range", "For this one case the loop converges inside the model's assumed "
        + "limits. That says nothing about other cars or about a real one.");
    }
    current = runRecord({
      lab: "robustness", version: data.version, settings: u,
      model: { vehicle: p, speed_mps: u.v, envelope: data.envelope }, experiment, law: { [u.name]: c },
      validity: !run ? "unstable" : outside ? "outside model range" : "within model range",
      metrics: { growth_rate_per_s: growth, ...(m ?? {}) },
      signals: run ? { t_s: run.t, r_ref_radps: run.t.map(() => experiment.reference),
        torque_nm: run.t.map((t) => (t >= experiment.torque_time - 1e-9 ? experiment.torque : 0)), r_radps: run.r,
        vy_mps: run.vy, steer_rad: run.delta } : {},
    });
    readouts($("readouts"), [
      ["Slowest decay rate [1/s]", run ? (-growth).toFixed(2) : "grows"],
      [outside ? "Peak yaw-rate error, outside range [%]" : "Peak yaw-rate error [%]", m ? m.torque_peak_pct.toFixed(1) : "–"],
      ["Error at the end [%]", m ? m.final_error_pct.toFixed(1) : "–"],
      ["Largest steering [°]", m ? m.peak_steer_deg.toFixed(2) : "–"],
    ]);

    const roots = (car, speed) => eigenvalues(assemble(car, speed, 1, c).M).map((z) => [z.re, z.im]);
    locus($("poles"), { title: "Closed-loop poles", series: [
      { name: "this car", markers: true, points: roots(p, u.v) },
      { name: "design car", markers: true, points: roots(data.vehicle, data.nominal.v) }] });

    const rows = studies.stiffness.filter((r) => r.controller === u.name && r.v_mps === Number(u.map));
    heatmap($("grid"), {
      caption: `${NAMES[u.name]} at ${u.map} m/s, gains fixed at the ${data.nominal.v} m/s design, nominal mass and `
        + "yaw inertia (the speed and mass sliders do not change this grid). Peak yaw-rate error [%]. "
        + "“unstable” diverges; “range” is stable but outside the model's range; “ref.” means the reference itself is outside it. "
        + "The outlined cell is the stiffness chosen on the left.",
      rowName: "rear", columnName: "front", rows: unique(rows, "cr"), columns: unique(rows, "cf"),
      cell: (cr, cf) => {
        const found = rows.find((r) => r.cr === cr && r.cf === cf);
        if (!found) return null;
        const marked = Math.abs(cr - u.cr) < 0.01 && Math.abs(cf - u.cf) < 0.01;
        if (found.status === "unstable") return { text: "unstable", state: "bad", marked };
        if (found.status !== "valid") {
          return { text: found.status === "outside_envelope" ? "range" : "ref.", state: "warn", marked };
        }
        return { text: found.torque_peak_pct.toFixed(0), value: found.torque_peak_pct, marked };
      },
    });

    const sweep = studies.speed.filter((r) => r.controller === u.name);
    const speeds = unique(sweep, "v_mps");
    const at = (design, v) => sweep.find((r) => r.design === design && r.v_mps === v);
    // only a case inside the model's range is drawn as a line; a stable case outside it is a hollow point
    const line = (design, inside) => speeds.map((v) => {
      const found = at(design, v);
      return found && found.status !== "unstable" && (found.status === "valid") === inside
        ? found.torque_peak_pct : null;
    });
    const bands = speeds.filter((v) => at("fixed", v)?.status === "unstable")
      .map((v) => ({ from: v - 1.25, to: v + 1.25 }));
    const series = [["fixed", "one fixed design", "var(--s1)", ""], ["redesigned", "redesigned at each speed",
      "var(--s2)", "7 3"]].flatMap(([design, name, color, dash]) => [
      { name: `${name}, within range`, values: line(design, true), color, dash, markers: "solid" },
      { name: `${name}, stable but outside range`, values: line(design, false), color, markers: "hollow" },
    ]).filter((s) => s.values.some((v) => v !== null));
    chart($("chart-speed"), { title: "Peak yaw-rate error against speed, nominal mass and stiffness", unit: "%", t: speeds, xName: "speed",
      xUnit: "m/s", series, bands, bandName: "fixed design unstable" });
    if (run) {
      chart($("chart-r"), { title: outside ? "Yaw rate, this car (outside the model's range)" : "Yaw rate, this car", unit: "°/s", t: run.t, reference: experiment.reference / DEG,
        series: [{ name: "yaw rate", values: Array.from(run.r, (x) => x / DEG) }] });
    } else {
      $("chart-r").textContent = "No response is drawn for an unstable loop.";
    }
  });
  exportButtons($("controls"), () => current);
} catch (error) {
  fail(error);
}
