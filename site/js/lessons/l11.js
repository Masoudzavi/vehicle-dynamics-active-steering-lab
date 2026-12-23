import { runSampled, suite } from "../core/control.js";
import { metrics } from "../core/metrics.js";
import { chart } from "../views/plot.js";
import { DEG, form, NAMES, readouts } from "../views/ui.js";
import { outputs, outsideRange, times } from "./parts.js";
import { tex } from "./tex.js";

export default {
  title: "Observer-based steering",
  summary: "Steer from an estimate, and learn which signal the integrator must see.",
  intuition: `<p>State feedback needs lateral velocity. Lesson 9 gives an estimate of it. Connect the two: the
    observer watches the yaw rate, and the controller steers from the estimate. The surprise is how little the
    two designs interfere when the model is right, and how much when it is not.</p>`,
  derivation: () => `<p>Write the controller with the estimate h = x − e and an integrator of the measured
    error:</p>
    ${tex("\\delta = -K h - K_3 z \\quad \\dot{z} = r - r_{ref}")}
    <p>In the coordinates of the true state, the integral and the error, the closed loop is block
    triangular:</p>
    ${tex("\\matrix{{\\dot{q};;\\dot{e}}} = \\matrix{{F & G;;0 & A - L C}} \\matrix{{q;;e}} + \\text{inputs}")}
    <p>F is the state-feedback loop. The poles of the whole are those of F together with those of A − LC. This is
    the <b>separation principle</b>. It needs the right model and an observer that is told the applied
    steering.</p>
    <p>An outside moment enters both rows. Because z integrates the <em>measured</em> yaw rate, r still reaches
    the reference. Integrating the <em>estimated</em> yaw rate would only drive the estimate there.</p>`,
  code: ["core/control.js: suite(), runSampled()", "src/vdlab/controllers.py: observer_controller()",
    "src/vdlab/loops.py: analyse()"],
  example: "lesson11.py",
  demo(box, data) {
    const [values, rate, side] = outputs(box, 2);
    const controllers = suite(data);
    form(box.controls, [
      { id: "name", label: "Controller", options: ["observer_integral", "observer_estimated_integral",
        "observer_known_torque"].map((k) => [k, NAMES[k]]) },
      { id: "torque", label: "Outside yaw moment", min: 0, max: 3000, step: 100, value: data.experiment.torque,
        format: (x) => `${x} N·m` },
      { id: "rear", label: "True rear tire stiffness", min: 0.6, max: 1.3, step: 0.05, value: 1, format: times },
    ], (u) => {
      const p = { ...data.vehicle, cr: data.vehicle.cr * u.rear };
      const experiment = { ...data.experiment, torque: u.torque, dt: 0.002 };
      const run = runSampled(p, data.nominal.v, 1, controllers[u.name], experiment);
      const m = metrics(run, experiment);
      chart(rate, { title: "Yaw rate", unit: "°/s", t: run.t, reference: experiment.reference / DEG,
        series: [{ name: "yaw rate", values: run.r.map((x) => x / DEG) }] });
      chart(side, { title: "Lateral velocity", unit: "m/s", t: run.t,
        series: [{ name: "true", values: run.vy }, { name: "estimate", values: run.vyHat }] });
      readouts(values, [
        ["Peak yaw-rate error [%]", m.torque_peak_pct.toFixed(1)],
        ["Model range", outsideRange(data, p, run) ? "outside" : "within"],
        ["Yaw error at the end [%]", m.final_error_pct.toFixed(1)],
        ["Estimate error at the end [m/s]", (run.vy.at(-1) - run.vyHat.at(-1)).toFixed(3)],
      ]);
    });
    return () => {};
  },
  notice: (f) => `<p>The observer-based loop peaks at ${f.observerPeakPct.toFixed(1)} % under the push, lower than
    the ${f.isfPeakPct.toFixed(1)} % of the ideal loop that measures lateral velocity. This is not an
    improvement to claim. The observer's estimate is biased by the unknown moment, and the bias happens to act
    like extra steering in the helpful direction. Give the observer the moment and the peak returns to
    ${f.knownPeakPct.toFixed(1)} %.</p>`,
  insight: () => `<p>Separation places the poles but promises no robustness. A full-state optimal
    regulator has guaranteed margins; add an estimator and the guarantee is gone (J. C. Doyle, "Guaranteed margins
    for LQG regulators", IEEE Transactions on Automatic Control, 23(4), 756–757, 1978). Every observer-based design
    needs its own margin check.</p>
    <p>This project's state feedback was designed by pole placement, not LQR, so even the full-state loop has no
    guaranteed margins; its margins were computed.</p>`,
  source: "Original active steering study, §3.1–3.4",
  mistakes: ["Quoting separation when the observer is told the command while the actuator is at a limit.",
    "Integrating the estimated yaw rate and expecting zero offset under a disturbance.",
    "Reading good nominal poles as robustness. Margins at the steering input must be computed for this loop."],
  exercises: (f) => [
    ["List the five poles of the observer-based loop.",
      `${[f.pole1, f.pole2, f.pole3, f.pole4, f.pole5].map((x) => x.toFixed(2)).join(", ")} 1/s: the two `
      + "observer poles and the three of the state-feedback design."],
    ["What bias does a 1000 N·m moment leave in the lateral-velocity estimate of the continuous design?",
      `Solve 0 = (A − LC) e + E M: the true value minus the estimate is ${f.designBias.toFixed(3)} m/s.`],
    ["What yaw error remains if the integrator uses the estimated yaw rate?",
      `${f.estimatedFinalPct.toFixed(1)} % of the reference.`],
    ["Why does the steering reference not excite the estimation error?",
      "The error equation has no steering term. With a matched model and equal starting states the error stays zero "
      + "while the reference changes."],
  ],
};
