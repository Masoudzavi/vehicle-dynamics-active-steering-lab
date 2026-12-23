import { scaledGramian } from "../core/handling.js";
import { matrices } from "../core/model.js";
import { chart } from "../views/plot.js";
import { form, readouts } from "../views/ui.js";
import { reachability, singularSpeed } from "./facts.js";
import { tex } from "./tex.js";

export default {
  title: "State space, reachability and observability",
  summary: "What one steering input can move, and what one sensor can reveal.",
  intuition: `<p>The <em>state</em> is what you must know now to predict the future from the inputs: here
    lateral velocity and yaw rate. Two questions follow. Can the steering drive the state anywhere in that
    plane? And can the history of the yaw-rate sensor alone tell you both numbers?</p>`,
  derivation: () => `${tex("\\dot{x} = A x + B \\delta \\quad y = C x")}
    ${tex("x = \\matrix{{v_y;;r}} \\quad C = \\matrix{{0 & 1}}")}
    <p><b>Reachability.</b> With two states, the steering can reach every state exactly when B and AB point in
    different directions:</p>
    ${tex("\\det \\matrix{{B & A B}} \\ne 0")}
    <p>It fails when B is an eigenvector of A. Then the state can only move along one line. Writing that
    condition out and solving for speed gives</p>
    ${tex("v^2 = \\frac{C_r (l_f + l_r) (m l_f l_r - J)}{m^2 l_f^2}")}
    <p>The <b>PBH test</b> says the same thing mode by mode: the pair is reachable if the matrix
    [A − λI, B] keeps full rank at every eigenvalue λ.</p>
    <p><b>Observability.</b> With yaw rate as the only measurement,</p>
    ${tex("\\det \\matrix{{C;;C A}} = -A_{21} = \\frac{C_f l_f - C_r l_r}{J v}")}
    <p>Lateral velocity shows up in the yaw rate only through the difference between the two axle moments.</p>`,
  code: ["js/lessons/facts.js: singularSpeed(), reachability()", "src/vdlab/properties.py: reachability_determinant(), pbh_margin(), scaled_gramian()"],
  example: "lesson3.py",
  demo(box, data) {
    const values = document.createElement("dl");
    values.className = "readouts";
    const [reach, see, lopsided] = [0, 1, 2].map(() => Object.assign(document.createElement("section"), { className: "panel chart" }));
    box.views.append(values, reach, see, lopsided);
    form(box.controls, [
      { id: "inertia", label: "Yaw inertia", min: 0.7, max: 1.2, step: 0.01, value: 1, format: (x) => `× ${x.toFixed(2)}` },
      { id: "front", label: "Front tire stiffness", min: 0.5, max: 2.2, step: 0.05, value: 1, format: (x) => `× ${x.toFixed(2)}` },
    ], (u) => {
      const p = { ...data.vehicle, J: data.vehicle.J * u.inertia, cf: data.vehicle.cf * u.front };
      const speeds = Array.from({ length: 91 }, (_, k) => 1 + k * 0.1);
      const systems = speeds.map((v) => matrices(p, v));
      chart(reach, { title: "det [B AB]", unit: "SI", t: speeds, xName: "speed", xUnit: "m/s", xLo: 1,
        series: [{ name: "determinant", values: systems.map(reachability) }] });
      chart(see, { title: "det [C; CA]", unit: "1/s", t: speeds, xName: "speed", xUnit: "m/s", xLo: 1,
        series: [{ name: "determinant", values: systems.map((s) => -s.A[1][0]) }] });
      chart(lopsided, { title: "Scaled Gramian, condition number", unit: "log₁₀", t: speeds, xName: "speed",
        xUnit: "m/s", xLo: 1, series: [{ name: "condition number",
          values: speeds.map((v) => Math.log10(scaledGramian(p, v, data.gramian).cond)) }] });
      const speed = singularSpeed(p);
      readouts(values, [
        ["Unreachable speed [m/s]", speed === null ? "none" : speed.toFixed(2)],
        ["m lf lr − J [kg·m²]", (p.m * p.lf * p.lr - p.J).toFixed(0)],
      ]);
    });
    return () => {};
  },
  notice: (f) => `<p>For this car the unreachable speed is ${f.singularSpeed.toFixed(2)} m/s. It depends on the
    rear stiffness and on how close the yaw inertia is to m l<sub>f</sub> l<sub>r</sub>, and not at all on the
    front stiffness. A yaw-rate sensor keeps some sight of the lateral velocity at every speed, but less and
    less of it as speed rises. The third chart is the comparison that does not depend on units: the condition
    number of the reachability Gramian with each state and the steering divided by a declared typical size. It peaks
    where the determinant crosses zero.</p>`,
  insight: (f) => `<p>A rank test answers yes or no, while engineering needs "how close". Near
    ${f.singularSpeed.toFixed(2)} m/s the model is still reachable on paper but steering some directions costs a
    great deal of input. A determinant or a condition number also changes when you change units, although the
    rank does not. Compare such numbers only after scaling the states to sizes that matter.</p>`,
  source: "Original vehicle dynamics study, §2.1–2.2",
  mistakes: ["Reading a small determinant as “nearly unreachable”. Its size depends on the units; a scaled "
      + "Gramian is needed to compare conditioning.",
  "Believing that one input can only move one state. Away from the singular speed, steering reaches both.",
  "Concluding that observable means easy to estimate. Noise decides how well it works (lessons 9 and 10)."],
  exercises: (f) => [
    ["At which speed does this car lose reachability?",
      `v = √(C<sub>r</sub> L (m l<sub>f</sub> l<sub>r</sub> − J)) / (m l<sub>f</sub>) = ${f.singularSpeed.toFixed(2)} m/s.`],
    ["Which yaw inertia would remove that speed altogether?",
      `Any J of at least m l<sub>f</sub> l<sub>r</sub> = ${f.criticalInertia.toFixed(0)} kg·m² leaves no positive speed `
      + "that solves the condition."],
    ["For which front stiffness would the yaw-rate sensor be blind to lateral velocity?",
      `When C<sub>f</sub> l<sub>f</sub> = C<sub>r</sub> l<sub>r</sub>, that is C<sub>f</sub> = `
      + `${f.neutralFrontStiffness.toFixed(0)} N/rad: a neutral-steering car.`],
    ["At the singular speed, is the car impossible to steer?",
      "No. The steering still moves the state, but lateral velocity and yaw rate stay in a fixed ratio when starting "
      + "from rest. They cannot be set independently."],
  ],
};
