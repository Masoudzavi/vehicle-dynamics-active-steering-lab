import { G, matrices, signals, steadyGains } from "../core/model.js";
import { simulate, timeGrid } from "../core/sim.js";
import { chart } from "../views/plot.js";
import { DEG, form, readouts } from "../views/ui.js";
import { tex } from "./tex.js";

export default {
  title: "Tire forces and the dynamic bicycle model",
  summary: "Slip angles make forces; forces and their moment arms move the car.",
  intuition: `<p>A rolling tire that is pointed slightly away from where it is travelling pushes sideways. The
    angle between the two is the <em>slip angle</em>. For small angles the push grows in proportion to it, and
    the constant of proportion is the <em>cornering stiffness</em>.</p>
    <p>Lump the two wheels of each axle into one and the car becomes a “bicycle” with a front force and a rear
    force. Their sum moves the car sideways. Their difference, weighted by distance from the centre of gravity,
    turns it.</p>`,
  derivation: () => `<p>The velocity of each axle is the velocity of the centre of gravity plus the rotation.
    For small angles the slip angles are</p>
    ${tex("\\alpha_f = \\delta - \\frac{v_y + l_f r}{v} \\quad \\alpha_r = -\\frac{v_y - l_r r}{v}")}
    ${tex("F_f = C_f \\alpha_f \\quad F_r = C_r \\alpha_r")}
    <p>Newton and Euler, neglecting the small cosine of the steering angle:</p>
    ${tex("m (\\dot{v_y} + v r) = F_f + F_r")}
    ${tex("J \\dot{r} = l_f F_f - l_r F_r")}
    <p>Substituting the forces gives two linear equations:</p>
    ${tex("\\dot{v_y} = -\\frac{C_f + C_r}{m v} v_y + (\\frac{C_r l_r - C_f l_f}{m v} - v) r + \\frac{C_f}{m} \\delta")}
    ${tex("\\dot{r} = \\frac{C_r l_r - C_f l_f}{J v} v_y - \\frac{C_f l_f^2 + C_r l_r^2}{J v} r + \\frac{C_f l_f}{J} \\delta")}
    <p>The assumptions are constant forward speed, small angles, forces proportional to slip, and no roll or
    load transfer. Real tires saturate; this model does not.</p>`,
  code: ["core/model.js: matrices(), signals()", "src/vdlab/model.py: matrices()"],
  example: "lesson2.py",
  demo(box, data) {
    const values = document.createElement("dl");
    values.className = "readouts";
    const [slip, force] = [0, 1].map(() => Object.assign(document.createElement("section"), { className: "panel chart" }));
    box.views.append(values, slip, force);
    form(box.controls, [
      { id: "v", label: "Speed", min: 5, max: 50, step: 1, value: data.nominal.v, format: (x) => `${x} m/s` },
      { id: "steer", label: "Steering step", min: 0.1, max: 3, step: 0.1, value: 0.6, format: (x) => `${x.toFixed(1)}°` },
    ], (u) => {
      const p = data.vehicle;
      const system = matrices(p, u.v);
      const t = timeGrid(2, 0.01);
      const delta = u.steer * DEG;
      const [vy, r] = simulate(system.A, system.B.map((b) => [b]), 0.01, t.length, () => [delta]);
      const slips = t.map((_, k) => signals(p, u.v, 1, vy[k], r[k], delta));
      chart(slip, { title: "Slip angles after a steering step", unit: "°", t, limit: data.envelope.slip_max,
        series: [{ name: "front", values: slips.map((s) => s.slipFront / DEG) },
          { name: "rear", values: slips.map((s) => s.slipRear / DEG) }] });
      chart(force, { title: "Axle forces", unit: "kN", t,
        series: [{ name: "front", values: slips.map((s) => (p.cf * s.slipFront) / 1000) },
          { name: "rear", values: slips.map((s) => (p.cr * s.slipRear) / 1000) }] });
      const [vyGain, rGain] = steadyGains(system);
      const steady = signals(p, u.v, 1, vyGain * delta, rGain * delta, delta);
      readouts(values, [
        ["Steady front slip [°]", (steady.slipFront / DEG).toFixed(2)],
        ["Steady rear slip [°]", (steady.slipRear / DEG).toFixed(2)],
        ["Steady lateral acceleration [g]", ((u.v * rGain * delta) / G).toFixed(2)],
      ]);
    });
    return () => {};
  },
  notice: () => `<p>The rear force starts at zero. Just after the step only the front axle pushes, so the car
    begins to move <em>toward</em> the turn; the rear force arrives once the body has rotated and drifted
    enough to give the rear tires a slip angle.</p>`,
  insight: () => `<p>Steady turns cannot identify the two tires separately. The steady yaw gain depends on the
    stiffnesses only through the understeer gradient, so many pairs of front and rear stiffness give the same
    steady turning. Telling them apart needs transient data, and enough excitation in it.</p>`,
  source: "Original vehicle dynamics study, §1.2–1.4",
  mistakes: ["Using the stiffness of one tire where the model needs the whole axle.",
    "Mixing degrees and radians: stiffness is in newtons per radian.",
    "Trusting the straight line at large slip angles, where a real tire has already levelled off."],
  exercises: (f) => [
    ["The car runs straight and the front wheels are turned 1° at once. What are the front force and the lateral "
      + "acceleration it causes at that instant?",
    `The slip angle equals the steering angle, so F = C<sub>f</sub> α = ${f.unitSlipForce.toFixed(0)} N and `
      + `F / m = ${f.unitSlipAccel.toFixed(2)} m/s².`],
    ["In a steady turn at 30 m/s and 0.05 rad/s, how is the lateral force shared between the axles?",
      "Zero yaw acceleration needs l<sub>f</sub> F<sub>f</sub> = l<sub>r</sub> F<sub>r</sub>, and their sum is m v r. "
      + `So F<sub>f</sub> = ${f.frontForce.toFixed(0)} N and F<sub>r</sub> = ${f.rearForce.toFixed(0)} N.`],
    ["Which slip angles produce those forces?",
      `α = F / C for each axle: front ${f.frontSlipDeg.toFixed(2)}°, rear ${f.rearSlipDeg.toFixed(2)}°.`],
    ["At 30 m/s, which assumed limit is reached first as the turn tightens: slip angle or lateral acceleration?",
      `The acceleration limit is reached at a yaw rate of ${f.limitYawDeg.toFixed(1)} °/s, where the front slip is `
      + `only ${f.limitFrontSlipDeg.toFixed(2)}°. Acceleration is reached first.`],
  ],
};
