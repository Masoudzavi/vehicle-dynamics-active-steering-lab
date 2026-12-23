import { matrices, poles, steadyGains } from "../core/model.js";
import { locus } from "../views/locus.js";
import { chart } from "../views/plot.js";
import { form, readouts } from "../views/ui.js";
import { damped, yawStep } from "./facts.js";
import { outputs, speed } from "./parts.js";
import { tex } from "./tex.js";

export default {
  title: "Active yaw feedback",
  summary: "Feeding the yaw rate back moves the poles, and also changes how much the car turns.",
  intuition: `<p>Measure the yaw rate and take a little steering away in proportion to it. The car now resists
    its own rotation, like extra damping. It also turns less for the same steering wheel angle, and a fair
    comparison has to correct for that.</p>`,
  derivation: () => `${tex("\\delta = N \\delta_d - k r")}
    <p>Substituting into the model changes only the second column of A:</p>
    ${tex("A_c = A - k B C \\quad C = \\matrix{{0 & 1}}")}
    <p>With G(0) the open-loop steady yaw gain, the closed-loop gain before correction is</p>
    ${tex("G_c(0) = \\frac{G(0)}{1 + k G(0)}")}
    <p>so choosing N = 1 + k G(0) restores the open-loop steady value. Feedback moves the poles. It does not move
    the zero of r/δ<sub>d</sub>, and N only scales the result.</p>`,
  code: ["js/lessons/facts.js: damped()", "src/vdlab/controllers.py: yaw_damping()"],
  example: "lesson7.py",
  demo(box, data) {
    const [values, response, plane] = outputs(box, 2);
    form(box.controls, [
      { id: "k", label: "Feedback gain k", min: 0, max: 1.5, step: 0.05, value: data.design.k_yaw, format: (x) => x.toFixed(2) },
      speed(data.nominal.v),
    ], (u) => {
      const system = matrices(data.vehicle, u.v);
      const open = yawStep(data.vehicle, u.v);
      const closed = yawStep(data.vehicle, u.v, 0.02, u.k);
      const asRate = (x) => Array.from(x);
      chart(response, { title: "Yaw rate per radian of steering", unit: "1/s", t: open.t, series: [
        { name: "open loop", values: asRate(open.r) },
        { name: "feedback, same command", values: asRate(closed.r) },
        { name: "feedback, matched gain", values: closed.normalised.map((x) => x * open.final) }] });
      const gains = Array.from({ length: 1501 }, (_, i) => i * 0.001);
      const paths = [0, 1].map((n) => gains.map((k) => {
        const z = poles(damped(system, k).A)[n];
        return [z.re, z.im];
      }));
      const now = poles(damped(system, u.k).A).map((z) => [z.re, z.im]);
      locus(plane, { title: "Poles as k runs from 0 to 1.5", series: [
        { name: "first pole", points: paths[0] }, { name: "second pole", points: paths[1] },
        { name: "at the chosen k", points: now, markers: true }] });
      readouts(values, [
        ["Steady gain without N [1/s]", steadyGains(damped(system, u.k))[1].toFixed(2)],
        ["Needed prefilter N", (open.final / closed.final).toFixed(2)],
        ["Overshoot, open [%]", open.overshootPct.toFixed(1)],
        ["Overshoot, feedback [%]", closed.overshootPct.toFixed(1)],
      ]);
    });
    return () => {};
  },
  notice: (f) => `<p>With the same command the feedback loop turns far less: ${f.closedDc.toFixed(2)} instead of
    ${f.dcYaw.toFixed(2)} radians per second per radian. Comparing those two curves directly flatters the
    controller, because a smaller turn has smaller excursions. Compare the matched curve with the open loop.</p>`,
  insight: () => `<p>Yaw-rate feedback has one gain, and it moves both coefficients of the characteristic
    polynomial together. Damping and natural frequency therefore travel along a single line in that plane: you
    can pick a point on the line, not an arbitrary pair. Placing both freely needs lateral velocity too, measured
    or estimated.</p>`,
  source: "Original vehicle dynamics study, §6.1–6.5",
  mistakes: ["Comparing open and closed loop with the same command and reading the smaller response as better "
      + "damping.",
  "Raising k without looking at the steering it demands or at the actuator that must deliver it.",
  "Expecting damping to remove a constant disturbance. It only reduces it; lesson 8 removes it."],
  exercises: (f) => [
    ["What is the steady yaw gain with k = 0.5 and no prefilter, at 30 m/s?",
      `G(0) / (1 + k G(0)) = ${f.closedDc.toFixed(2)} 1/s.`],
    ["Which prefilter restores the open-loop value?", `N = 1 + k G(0) = ${f.prefilter.toFixed(2)}.`],
    ["Find the natural frequency and damping ratio of the loop, and compare with lesson 4.",
      `ω<sub>n</sub> = ${f.closedWn.toFixed(2)} rad/s (open ${f.wn.toFixed(2)}), ζ = ${f.closedZeta.toFixed(2)} `
      + `(open ${f.zeta.toFixed(2)}).`],
    ["How do the measured overshoots compare when the steady values are matched?",
      `Open loop ${f.overshootPct.toFixed(1)} %, with feedback ${f.closedOvershootPct.toFixed(1)} %.`],
  ],
};
