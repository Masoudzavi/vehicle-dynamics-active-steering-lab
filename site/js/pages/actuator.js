import { runLinear, runSampled, suite } from "../core/control.js";
import { metrics } from "../core/metrics.js";
import { envelope } from "../core/model.js";
import { chart } from "../views/plot.js";
import { fail, load, shell } from "../views/shell.js";
import { $, DEG, form, heatmap, NAMES, readouts, status } from "../views/ui.js";

shell();

try {
  const [data, studies] = await Promise.all([load("model"), load("studies")]);
  const controllers = suite(data);
  form($("controls"), [
    { id: "name", label: "Controller", options: Object.entries(NAMES), value: "observer_integral" },
    { id: "angle", label: "Largest steering angle", min: 0.35, max: 4, step: 0.05, value: data.experiment.limits_stress.angle,
      format: (v) => `${v.toFixed(2)}°` },
    { id: "rate", label: "Largest steering rate", min: 2, max: 80, step: 1, value: data.experiment.limits_stress.rate,
      format: (v) => `${v} °/s` },
    { id: "torque", label: "Outside yaw moment", min: 0, max: 3000, step: 100, value: data.experiment.torque,
      format: (v) => `${v} N·m` },
    { id: "antiWindup", label: "Anti-windup", check: true },
    { id: "observerInput", label: "Observer is told", options: [["applied", "the applied angle"],
      ["command", "the command"]] },
  ], (u) => {
    const c = controllers[u.name];
    const experiment = { ...data.experiment, torque: u.torque };
    const ideal = runLinear(data.vehicle, data.nominal.v, 1, c, experiment);
    const run = runSampled(data.vehicle, data.nominal.v, 1, c, experiment, {
      angle: u.angle * DEG, rate: u.rate * DEG, antiWindup: u.antiWindup, observerInput: u.observerInput });
    const [m, free] = [metrics(run, experiment), metrics(ideal, experiment)];
    const limited = run.command.filter((v, k) => Math.abs(v - run.delta[k]) > 1e-9).length / run.t.length;
    const flags = envelope(data.vehicle, data.envelope, data.nominal.v, 1, run.vy, run.r, run.delta);

    if (flags.slipExceeded || flags.ayExceeded) {
      status("warn", "Outside the model's range", "The motion needs more slip or lateral acceleration than the "
        + "linear tire assumption allows.");
    } else if (m.recovery_s === null && u.torque > 0) {
      status("warn", "Does not recover", "The yaw rate is still outside the settling band when the run ends.");
    } else {
      status("ok", limited > 0 ? "Limit reached, then recovered" : "Limits not reached",
        `The steering is at a limit for ${(100 * limited).toFixed(1)}% of the run.`);
    }
    readouts($("readouts"), [
      ["Push peak, limited [%]", m.torque_peak_pct.toFixed(1)],
      ["Push peak, no limits [%]", free.torque_peak_pct.toFixed(1)],
      ["Recovery [s]", m.recovery_s === null ? "never" : m.recovery_s.toFixed(2)],
      ["Largest steering [°]", m.peak_steer_deg.toFixed(2)],
    ]);
    const degrees = (values) => Array.from(values, (v) => v / DEG);
    chart($("chart-r"), { title: "Yaw rate", unit: "°/s", t: run.t, reference: experiment.reference / DEG,
      series: [{ name: "with limits", values: degrees(run.r) }, { name: "no limits", values: degrees(ideal.r) }] });
    chart($("chart-delta"), { title: "Steering angle", unit: "°", t: run.t, limit: u.angle, limitName: "actuator limit",
      series: [{ name: "applied", values: degrees(run.delta) }, { name: "command", values: degrees(run.command) }] });

    const study = studies.actuator_map[u.name];
    if (!study) {
      $("map").textContent = `The study covers ${Object.keys(studies.actuator_map).map((k) => NAMES[k]).join(" and ")}. `
        + "Choose one of them to see the map.";
      return;
    }
    const unique = (key) => [...new Set(study.map((r) => r[key]))].sort((a, b) => a - b);
    heatmap($("map"), {
      caption: `Push peak [% of reference] for ${NAMES[u.name]} with anti-windup, at the study's own push. An asterisk `
        + "marks runs that had not settled at the end.",
      rowName: "angle [°]", columnName: "rate [°/s]", rows: unique("angle_deg"), columns: unique("rate_degps"),
      cell: (a, r) => {
        const found = study.find((x) => x.angle_deg === a && x.rate_degps === r);
        return found && { value: found.torque_peak_pct,
          text: `${found.torque_peak_pct.toFixed(0)}${found.settled ? "" : "*"}` };
      },
    });
  });
} catch (error) {
  fail(error);
}
