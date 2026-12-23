import { runSampled, suite } from "../core/control.js";
import { metrics } from "../core/metrics.js";
import { chart } from "../views/plot.js";
import { DEG, form, NAMES, readouts } from "../views/ui.js";
import { outputs, outsideRange } from "./parts.js";
import { tex } from "./tex.js";

export default {
  title: "Integral control and torque rejection",
  summary: "How to bring the yaw rate back exactly while something keeps pushing, and what it costs.",
  intuition: `<p>A side wind or an uneven brake puts a steady twisting moment on the car. Proportional feedback
    needs an error to produce a correction, so some error always remains. An <em>integrator</em> accumulates the
    error and keeps adding steering until there is none.</p>`,
  derivation: () => `<p>Add the integral of the yaw-rate error as a state:</p>
    ${tex("\\dot{z} = r - r_{ref}")}
    <p>If the loop is stable and everything settles, z stops changing, so r equals the reference whatever constant
    moment M acts. Two designs use it. <b>Yaw-rate PI</b> needs only the yaw rate:</p>
    ${tex("\\delta = k_p (r_{ref} - r) - k_i z")}
    <p>It has two gains and the loop has three poles, so only some pole sets can be reached. Here
    k<sub>p</sub> is chosen and k<sub>i</sub> places one pole on the open-loop real part. <b>Integral state
    feedback</b> also uses the lateral velocity:</p>
    ${tex("\\delta = -K_1 v_y - K_2 r - K_3 z")}
    <p>Three gains place all three poles, but v<sub>y</sub> is rarely measured: lessons 9 and 10 estimate it.</p>
    <p>An actuator with limits cannot always deliver what the integrator asks. <em>Anti-windup</em> stops the
    integral from growing while a limit holds the steering.</p>`,
  code: ["core/control.js: suite(), runSampled()", "src/vdlab/controllers.py: pi_integral_gain(), design()"],
  example: "lesson8.py",
  demo(box, data) {
    const [values, rate, steer] = outputs(box, 2);
    const controllers = suite(data);
    form(box.controls, [
      { id: "name", label: "Controller", options: ["yaw_pi", "integral_state_feedback", "state_feedback"]
        .map((k) => [k, NAMES[k]]) },
      { id: "torque", label: "Outside yaw moment", min: 0, max: 3000, step: 100, value: data.experiment.torque,
        format: (x) => `${x} N·m` },
      { id: "angle", label: "Largest steering angle", min: 0.4, max: 4, step: 0.1, value: 3, format: (x) => `${x.toFixed(1)}°` },
      { id: "antiWindup", label: "Anti-windup", check: true },
    ], (u) => {
      const experiment = { ...data.experiment, torque: u.torque, dt: 0.005 };
      const run = runSampled(data.vehicle, data.nominal.v, 1, controllers[u.name], experiment,
        { angle: u.angle * DEG, antiWindup: u.antiWindup });
      const m = metrics(run, experiment);
      chart(rate, { title: "Yaw rate", unit: "°/s", t: run.t, reference: experiment.reference / DEG,
        series: [{ name: "yaw rate", values: run.r.map((x) => x / DEG) }] });
      chart(steer, { title: "Steering angle", unit: "°", t: run.t, limit: u.angle, limitName: "actuator limit",
        series: [{ name: "applied", values: run.delta.map((x) => x / DEG) }] });
      readouts(values, [
        ["Peak yaw-rate error [%]", m.torque_peak_pct.toFixed(1)],
        ["Model range", outsideRange(data, data.vehicle, run) ? "outside" : "within"],
        ["Error at the end [%]", m.final_error_pct.toFixed(1)],
        ["Largest steering [°]", m.peak_steer_deg.toFixed(2)],
      ]);
    });
    return () => {};
  },
  notice: (f) => `<p>PI holds the push to ${f.piPeakPct.toFixed(1)} % of the reference and integral state feedback
    to ${f.isfPeakPct.toFixed(1)} %. PI pays for it with a large steering kick at the start,
    ${f.piSteerDeg.toFixed(2)}° against ${f.isfSteerDeg.toFixed(2)}°, because its proportional term sees the
    whole reference step at once. State feedback without an integrator keeps a constant error.</p>`,
  insight: () => `<p>An integrator rejects a constant moment because it contains a model of a constant: this
    is the internal model principle. It does not follow that it rejects a gust that oscillates or a moment that
    ramps. For those, the controller needs a model of that signal, or enough bandwidth to make the error small
    rather than zero.</p>`,
  source: "Original active steering study, §1.2–1.9",
  mistakes: ["Calling a feedback design disturbance-rejecting because it is stable. Without integral action the "
      + "offset stays.",
  "Comparing controllers by disturbance peak alone and ignoring the steering they demand.",
  "Testing an integrator only with an ideal actuator. Windup appears only when a limit is reached."],
  exercises: (f) => [
    ["Why does the yaw rate reach the reference exactly when the loop settles?",
      "At rest the derivative of z is zero, and that derivative is r − r<sub>ref</sub>."],
    ["What steady steering angle holds 0.05 rad/s at 30 m/s, without and with the 1000 N·m push?",
      `Without: r / G(0) = ${f.steerNoTorqueDeg.toFixed(2)}°. With the moment, solve the two equilibrium equations `
      + `for v<sub>y</sub> and δ: ${f.steerTorqueDeg.toFixed(2)}°. The push does part of the turning.`],
    ["Which integral gain does the PI design use for a proportional gain of 1?",
      `k<sub>i</sub> = ${f.piKi.toFixed(2)}, the value that puts one pole on the open-loop real part.`],
    ["Why can the PI loop not place all three poles freely?",
      "The closed loop has three states and only two free gains, so the three coefficients of its characteristic "
      + "polynomial cannot be set independently."],
  ],
};
