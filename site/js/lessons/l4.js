import { matrices, poles } from "../core/model.js";
import { chart } from "../views/plot.js";
import { form, readouts } from "../views/ui.js";
import { yawStep } from "./facts.js";
import { tex } from "./tex.js";

export default {
  title: "Poles, damping and transient behaviour",
  summary: "Two numbers from the matrix A set how quickly the car answers and whether it rings.",
  intuition: `<p>Disturb a car and let go. The motion that follows is built from <em>modes</em>, each one an
    exponential set by a pole of the system. Real poles fade away. A complex pair oscillates while it fades.
    A pole with positive real part grows.</p>`,
  derivation: () => `<p>The poles are the roots of the characteristic polynomial</p>
    ${tex("\\det(s I - A) = s^2 - (A_{11} + A_{22}) s + \\det A = s^2 + 2 \\zeta \\omega_n s + \\omega_n^2")}
    <p>so that</p>
    ${tex("\\omega_n = \\sqrt{\\det A} \\quad \\zeta = -\\frac{A_{11} + A_{22}}{2 \\omega_n}")}
    <p>The trace is always negative here, so the car is stable exactly when det A is positive. For ζ below one
    the poles are complex:</p>
    ${tex("s = -\\sigma \\pm j \\omega_d \\quad \\sigma = \\zeta \\omega_n \\quad \\omega_d = \\omega_n \\sqrt{1 - \\zeta^2}")}
    <p>Textbooks give an overshoot of exp(−πζ/√(1−ζ²)) and a settling time near 4/σ. Both assume a system
    with no zero. The yaw-rate response has a zero, which changes them, so measure them from the response.</p>`,
  code: ["core/model.js: poles()", "js/lessons/facts.js: yawStep()", "src/vdlab/properties.py: damping_ratio(), modal_time_constant()"],
  example: "lesson4.py",
  demo(box, data) {
    const values = document.createElement("dl");
    values.className = "readouts";
    const response = Object.assign(document.createElement("section"), { className: "panel chart" });
    box.views.append(values, response);
    form(box.controls, [
      { id: "v", label: "Speed", min: 3, max: 60, step: 1, value: data.nominal.v, format: (x) => `${x} m/s` },
      { id: "rear", label: "Rear tire stiffness", min: 0.3, max: 1.3, step: 0.05, value: 1, format: (x) => `× ${x.toFixed(2)}` },
    ], (u) => {
      const p = { ...data.vehicle, cr: data.vehicle.cr * u.rear };
      const roots = poles(matrices(p, u.v).A);
      const text = roots[0].im === 0 ? roots.map((z) => z.re.toFixed(2)).join(" and ")
        : `${roots[0].re.toFixed(2)} ± ${Math.abs(roots[0].im).toFixed(2)}j`;
      if (roots.some((z) => z.re >= 0)) {
        readouts(values, [["Poles [1/s]", text], ["Behaviour", "unstable"]]);
        response.textContent = "An unstable car has no final value, so no step response is normalised.";
        return;
      }
      const step = yawStep(p, u.v);
      readouts(values, [
        ["Poles [1/s]", text],
        ["Overshoot, measured [%]", step.overshootPct.toFixed(1)],
        ["2 % settling, measured [s]", step.settling === null ? "after 5 s" : step.settling.toFixed(2)],
      ]);
      chart(response, { title: "Yaw rate after a steering step", unit: "of final value", t: step.t, reference: 1,
        series: [{ name: "yaw rate", values: step.normalised }] });
    });
    return () => {};
  },
  notice: (f) => `<p>At the nominal speed the damping ratio is ${f.zeta.toFixed(2)}. The formula for a system without
    zeros predicts ${f.formulaOvershootPct.toFixed(1)} % overshoot; the response actually overshoots
    ${f.overshootPct.toFixed(1)} %. The zero is the reason, and lesson 5 takes it up.</p>`,
  insight: (f) => `<p>While the poles are complex, their real part is half the trace of A, and
    every term of that trace is divided by the speed. The decay rate therefore falls exactly as one over the
    speed: ${f.sigma.toFixed(2)} 1/s at the design speed and ${f.doubleSpeedDecay.toFixed(2)} 1/s at twice it.
    Lost damping at speed is a property of the model's structure, not of these particular numbers.</p>`,
  source: "Original vehicle dynamics study, §2.3, §3.6 and §4.2–4.3",
  mistakes: ["Applying the no-zero overshoot formula to the yaw-rate response.",
    "Calling 4/σ the settling time. It is a modal estimate, not a measurement.",
    "Assuming stability from damping at one speed. Both change with speed and tires."],
  exercises: (f) => [
    ["Find the natural frequency and damping ratio at 30 m/s.",
      `ω<sub>n</sub> = √det A = ${f.wn.toFixed(2)} rad/s and ζ = ${f.zeta.toFixed(2)}.`],
    ["Estimate the settling time from the poles, then compare with the measured 2 % settling time of the yaw rate.",
      `σ = ${f.sigma.toFixed(2)} 1/s, so 4/σ = ${f.fourOverSigma.toFixed(2)} s. The response settles in `
      + `${f.settling.toFixed(2)} s.`],
    ["Above which speed do the poles of this car become complex?",
      "Set the discriminant of the polynomial to zero and solve for v: "
      + `${f.complexOnset.toFixed(2)} m/s. Below it there is no oscillating mode.`],
    ["Why can this understeering car never become unstable as speed rises?",
      "det A = (positive term) / v² + (C<sub>r</sub> l<sub>r</sub> − C<sub>f</sub> l<sub>f</sub>) / J. For an "
      + "understeering car the second term is positive, so det A stays positive while the damping falls."],
  ],
};
