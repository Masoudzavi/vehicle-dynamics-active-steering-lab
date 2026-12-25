import { matrices } from "../core/model.js";
import { simulate, timeGrid } from "../core/sim.js";
import { locus } from "../views/locus.js";
import { chart } from "../views/plot.js";
import { DEG, form, readouts } from "../views/ui.js";
import { yawResponse, zeros } from "./facts.js";
import { outputs, speed } from "./parts.js";
import { tex } from "./tex.js";

export default {
  title: "Zeros, inverse response and frequency response",
  summary: "Why lateral velocity first takes the opposite sign, and how the car answers steering that keeps changing.",
  intuition: `<p>Poles say how the car settles. <em>Zeros</em> say how an input is shared out among the outputs.
    Above a certain speed, after a steering step the lateral velocity in the car's own frame first points toward the
    turn and then settles pointing away from it. That <em>inverse response</em> is the signature of a zero in the right
    half of the complex plane. It is a statement about this body-frame velocity, not about the car's position over the
    ground, which still curves into the turn.</p>`,
  derivation: () => `<p>Solving the model for the two outputs gives transfer functions with a common
    denominator:</p>
    ${tex("\\frac{r}{\\delta} = \\frac{B_2 s + A_{21} B_1 - A_{11} B_2}{s^2 - (A_{11} + A_{22}) s + \\det A}")}
    ${tex("\\frac{v_y}{\\delta} = \\frac{B_1 s + A_{12} B_2 - A_{22} B_1}{s^2 - (A_{11} + A_{22}) s + \\det A}")}
    <p>Setting each numerator to zero, with L = l<sub>f</sub> + l<sub>r</sub>:</p>
    ${tex("z_r = -\\frac{C_r L}{m v l_f} \\quad z_v = \\frac{m l_f v^2 - C_r l_r L}{J v}")}
    <p>The yaw zero is always negative. The lateral-velocity zero changes sign: above the speed where
    m l<sub>f</sub> v² exceeds C<sub>r</sub> l<sub>r</sub> L it is positive, and the lateral velocity starts with the
    opposite sign to the one it ends with.</p>
    <p>For a steering angle that varies as a sine of frequency ω, set s = jω. The magnitude of the result is how
    much the amplitude is scaled, and its angle is how far the response lags. A plot of the complex value as ω
    runs from zero upward is the <b>Nyquist</b> curve; the two quantities against ω separately are the
    <b>Bode</b> plots.</p>`,
  code: ["js/lessons/facts.js: zeros(), yawResponse()", "src/vdlab/properties.py: zeros(), transfer_polynomials()"],
  example: "lesson5.py",
  demo(box, data) {
    const [values, vy, gain, phase, plane] = outputs(box, 4);
    form(box.controls, [speed(data.nominal.v)], (u) => {
      const system = matrices(data.vehicle, u.v);
      const z = zeros(data.vehicle, u.v);
      const t = timeGrid(1.5, 0.005);
      const [lateral] = simulate(system.A, system.B.map((b) => [b]), 0.005, t.length, () => [DEG]);
      chart(vy, { title: "Lateral velocity after a 1° step", unit: "m/s", t,
        series: [{ name: "lateral velocity", values: lateral }] });
      const hertz = Array.from({ length: 101 }, (_, k) => k * 0.04);
      const response = hertz.map((f) => yawResponse(system, 2 * Math.PI * f));
      chart(gain, { title: "Yaw-rate gain", unit: "1/s", t: hertz, xName: "frequency", xUnit: "Hz",
        series: [{ name: "gain", values: response.map(([a, b]) => Math.hypot(a, b)) }] });
      chart(phase, { title: "Yaw-rate phase", unit: "°", t: hertz, xName: "frequency", xUnit: "Hz",
        series: [{ name: "phase", values: response.map(([a, b]) => Math.atan2(b, a) / DEG) }] });
      const k = data.design.k_yaw;
      const loop = Array.from({ length: 400 }, (_, i) => yawResponse(system, 0.01 * 1.025 ** i));
      locus(plane, { title: "Nyquist curve of the yaw-damping loop",
        series: [{ name: `k times r/δ, k = ${k}`, points: loop.map(([a, b]) => [k * a, k * b]) }],
        marks: [{ at: [-1, 0], label: "−1" }] });
      readouts(values, [
        ["Yaw zero [1/s]", z.yaw.toFixed(2)],
        ["Lateral zero [1/s]", z.lateral.toFixed(2)],
        ["Inverse response", z.lateral > 0 ? "yes" : "no"],
      ]);
    });
    return () => {};
  },
  notice: (f) => `<p>The lateral zero changes sign at ${f.vyZeroSpeed.toFixed(2)} m/s, the same speed at which
    the steady lateral velocity changes sign (lesson 1). Below it the lateral velocity keeps one sign after a step.
    Above it it starts toward the turn and ends away from it. The Nyquist curve stays well away from −1,
    so this loop has a comfortable margin. That says nothing about delay or an actuator it does not model.</p>`,
  insight: (f) => `<p>A zero in the right half plane limits every controller of that output, not just a poor
    one. As a rule of thumb, a loop that controls lateral velocity cannot usefully be much faster than the zero,
    here near ${f.lateralZero.toFixed(1)} rad/s. The yaw-rate zero stays in the left half plane, which is one reason
    steering control is built around yaw rate.</p>`,
  source: "Original vehicle dynamics study, §3.2–3.5",
  mistakes: ["Expecting an inverse response in yaw rate. Its zero is in the left half plane.",
    "Calling every zero harmful. A left-half-plane zero mainly adds lead and overshoot.",
    "Trying to cancel a right-half-plane zero in the controller. It would hide an unstable internal motion."],
  exercises: (f) => [
    ["Where is the yaw-rate zero at 30 m/s?",
      `z = −C<sub>r</sub> L / (m v l<sub>f</sub>) = ${f.yawZero.toFixed(2)} 1/s.`],
    ["Above which speed does the lateral velocity show an inverse response?",
      `v = √(C<sub>r</sub> l<sub>r</sub> L / (m l<sub>f</sub>)) = ${f.vyZeroSpeed.toFixed(2)} m/s.`],
    ["What is the steady yaw-rate gain from steering at 30 m/s?",
      `Set s = 0: the gain is ${f.dcYaw.toFixed(2)} 1/s, so each radian of steering gives that many radians per `
      + "second of yaw."],
    ["Why does the yaw-rate response overshoot more than its damping ratio suggests?",
      "Its zero adds a multiple of the derivative of the no-zero response to that response. The derivative is "
      + "positive during the rise, so the peak is higher."],
  ],
};
