import { form, readouts, DEG } from "../views/ui.js";
import { chart } from "../views/plot.js";
import { G } from "../core/model.js";
import { understeer } from "./facts.js";
import { outputs, times } from "./parts.js";
import { tex } from "./tex.js";

export default {
  title: "Understeer, oversteer and road conditions",
  summary: "One number from the tires and the geometry decides how steering demand changes with speed.",
  intuition: `<p>Drive a circle of fixed radius faster and faster. If you must keep adding steering, the car
    <em>understeers</em>. If you must take steering away, it <em>oversteers</em>. The difference comes from which
    axle needs the larger slip angle to supply its share of the force.</p>`,
  derivation: () => `<p>In a steady turn of radius R the steering angle is the geometric angle plus the
    difference of the slip angles:</p>
    ${tex("\\delta = \\frac{L}{R} + \\alpha_f - \\alpha_r")}
    <p>Each axle carries its share of m a<sub>y</sub>, so</p>
    ${tex("\\delta = \\frac{L}{R} + K a_y \\quad K = \\frac{m}{L} (\\frac{l_r}{C_f} - \\frac{l_f}{C_r})")}
    <p>With a<sub>y</sub> = v²/R and r = v/R the yaw-rate gain is</p>
    ${tex("\\frac{r}{\\delta} = \\frac{v}{L + K v^2}")}
    <p>For positive K the gain peaks at the <em>characteristic speed</em> √(L/K). For negative K the
    denominator reaches zero at the <em>critical speed</em> √(−L/K), beyond which the car is unstable. Scaling
    both stiffnesses by the same factor μ (not a friction law) divides K by μ: the sign does not change. Losing
    the stiffness of one axle relative to the other can change it.</p>`,
  code: ["js/lessons/facts.js: understeer()", "src/vdlab/properties.py: understeer_gradient(), yaw_gain_from_gradient()"],
  example: "lesson6.py",
  demo(box, data) {
    const [values, gain] = outputs(box, 1);
    form(box.controls, ["front", "rear"].map((id) => ({ id, label: `${id === "front" ? "Front" : "Rear"} tire stiffness`,
      min: 0.3, max: 1.3, step: 0.05, value: 1, format: times })), (u) => {
      const p = { ...data.vehicle, cf: data.vehicle.cf * u.front, cr: data.vehicle.cr * u.rear };
      const L = p.lf + p.lr;
      const g = understeer(p);
      const speeds = Array.from({ length: 56 }, (_, k) => 5 + k);
      chart(gain, { title: "Steady yaw-rate gain", unit: "1/s", t: speeds, xName: "speed", xUnit: "m/s", xLo: 5,
        series: [{ name: "gain", values: speeds.map((v) => (L + g.K * v ** 2 > 0.15 * L ? v / (L + g.K * v ** 2) : null)) }] });
      readouts(values, [
        ["Understeer gradient [°/g]", ((g.K * G) / DEG).toFixed(2)],
        ["Behaviour", g.K > 0 ? "understeer" : "oversteer"],
        [g.K > 0 ? "Characteristic speed [m/s]" : "Critical speed [m/s]", g.speed === null ? "none" : g.speed.toFixed(1)],
      ]);
    });
    return () => {};
  },
  notice: (f) => `<p>This car understeers, with ${f.understeerDegPerG.toFixed(2)} degrees of extra steering per g
    and a characteristic speed of ${f.characteristicSpeed.toFixed(1)} m/s. Soften the rear far enough and the
    sign flips: the curve then climbs without limit toward the critical speed, where it is cut off here.</p>`,
  insight: (f) => `<p>An understeering car has a speed at which its steady yaw gain is largest, the
    characteristic speed: ${f.characteristicSpeed.toFixed(1)} m/s here, with a gain of
    ${f.peakYawGain.toFixed(2)} 1/s. The driver gets the most rotation per degree there and less on either side.
    A speed-dependent steering ratio is one way to flatten this curve.</p>`,
  source: "Original vehicle dynamics study, §4.1 and §5.1–5.2",
  mistakes: ["Judging handling from the sign of the steady lateral velocity. That crossing is geometric and is "
      + "not the understeer gradient.",
  "Saying that a wet road causes oversteer in this model. Scaling both axles equally cannot.",
  "Treating the characteristic speed as a limit. The car is stable on both sides of it."],
  exercises: (f) => [
    ["Compute the understeer gradient of this car.",
      `K = ${f.understeerK.toFixed(5)} rad per m/s², or ${f.understeerDegPerG.toFixed(2)} °/g.`],
    ["At which speed is its yaw-rate gain largest?",
      `At the characteristic speed √(L/K) = ${f.characteristicSpeed.toFixed(2)} m/s.`],
    ["What steering angle holds a 100 m radius at 20 m/s?",
      `δ = L/R + K v²/R = ${f.turnSteerDeg.toFixed(2)}°.`],
    ["Which rear stiffness would make the car neutral?",
      `K is zero when C<sub>r</sub> l<sub>r</sub> = C<sub>f</sub> l<sub>f</sub>, so C<sub>r</sub> = `
      + `${f.neutralRearStiffness.toFixed(0)} N/rad.`],
  ],
};
