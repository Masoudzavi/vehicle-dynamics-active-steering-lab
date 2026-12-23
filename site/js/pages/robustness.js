import { abscissa, assemble, runLinear, suite } from "../core/control.js";
import { eigenvalues } from "../core/linalg.js";
import { metrics } from "../core/metrics.js";
import { envelope } from "../core/model.js";
import { locus } from "../views/locus.js";
import { chart } from "../views/plot.js";
import { fail, load, shell } from "../views/shell.js";
import { $, DEG, form, heatmap, NAMES, readouts, status, table } from "../views/ui.js";

shell();

try {
  const [data, studies] = await Promise.all([load("model"), load("studies")]);
  const controllers = suite(data);
  const unique = (rows, key) => [...new Set(rows.map((r) => r[key]))].sort((a, b) => a - b);
  const mapped = [...new Set(studies.stiffness.map((r) => r.controller))];
  const times = (v) => `× ${v.toFixed(2)}`;

  table($("monte"), [
    [`${studies.uncertainty.samples} sampled cars`, "Within range", "Outside range", "Unstable",
      "Push peak, median [%]", "95th percentile [%]"],
    ...Object.entries(studies.uncertainty.controllers).map(([name, u]) => [NAMES[name] ?? name, String(u.valid),
      String(u.outside_envelope + u.reference_outside_envelope), String(u.unstable),
      u.torque_peak_pct.median.toFixed(1), u.torque_peak_pct.p95.toFixed(1)]),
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

    if (!run) {
      status("bad", "Unstable", `An error grows by a factor of e every ${(1 / growth).toFixed(2)} s.`);
    } else if (flags.slipExceeded || flags.ayExceeded) {
      status("warn", "Stable, outside the model's range", "The loop converges, but it asks for more slip or lateral "
        + "acceleration than the linear tire assumption allows.");
    } else {
      status("ok", "Stable and within range", "For this one case the loop converges inside the model's assumed "
        + "limits. That says nothing about other cars or about a real one.");
    }
    readouts($("readouts"), [
      ["Slowest decay rate [1/s]", run ? (-growth).toFixed(2) : "grows"],
      ["Push peak [%]", m ? m.torque_peak_pct.toFixed(1) : "–"],
      ["Error at the end [%]", m ? m.final_error_pct.toFixed(1) : "–"],
      ["Largest steering [°]", m ? m.peak_steer_deg.toFixed(2) : "–"],
    ]);

    const roots = (car, speed) => eigenvalues(assemble(car, speed, 1, c).M).map((z) => [z.re, z.im]);
    locus($("poles"), { title: "Closed-loop poles", series: [
      { name: "this car", markers: true, points: roots(p, u.v) },
      { name: "design car", markers: true, points: roots(data.vehicle, data.nominal.v) }] });

    const rows = studies.stiffness.filter((r) => r.controller === u.name && r.v_mps === Number(u.map));
    heatmap($("grid"), {
      caption: `${NAMES[u.name]} at ${u.map} m/s. “unstable” and “range” replace the number where it has no meaning. `
        + "The outlined cell is the stiffness chosen on the left.",
      rowName: "rear", columnName: "front", rows: unique(rows, "cr"), columns: unique(rows, "cf"),
      cell: (cr, cf) => {
        const found = rows.find((r) => r.cr === cr && r.cf === cf);
        if (!found) return null;
        const marked = Math.abs(cr - u.cr) < 0.01 && Math.abs(cf - u.cf) < 0.01;
        if (found.status === "unstable") return { text: "unstable", state: "bad", marked };
        if (found.status !== "valid") return { text: "range", state: "warn", marked };
        return { text: found.torque_peak_pct.toFixed(0), value: found.torque_peak_pct, marked };
      },
    });

    const sweep = studies.speed.filter((r) => r.controller === u.name);
    const speeds = unique(sweep, "v_mps");
    const line = (design) => speeds.map((v) => {
      const found = sweep.find((r) => r.design === design && r.v_mps === v);
      return found && found.status !== "unstable" ? found.torque_peak_pct : null;
    });
    chart($("chart-speed"), { title: "Push peak against speed", unit: "%", t: speeds, xName: "speed", xUnit: "m/s",
      series: [{ name: "one fixed design", values: line("fixed") },
        { name: "redesigned at each speed", values: line("redesigned") }] });
    if (run) {
      chart($("chart-r"), { title: "Yaw rate, this car", unit: "°/s", t: run.t, reference: experiment.reference / DEG,
        series: [{ name: "yaw rate", values: Array.from(run.r, (x) => x / DEG) }] });
    } else {
      $("chart-r").textContent = "No response is drawn for an unstable loop.";
    }
  });
} catch (error) {
  fail(error);
}
