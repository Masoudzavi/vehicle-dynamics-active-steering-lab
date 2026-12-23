import { G } from "../core/model.js";
import { pose } from "../core/sim.js";
import { road } from "../views/road.js";
import { $, DEG, form, readouts } from "../views/ui.js";
import { tex } from "./tex.js";

export default {
  title: "Why vehicles yaw and sideslip",
  summary: "Two velocities and one rotation rate describe how a car moves in the plane.",
  intuition: `<p>A car in a bend does two things at once. It <em>rotates</em> about a vertical axis, and its
    centre of gravity moves in a direction that is not quite where the nose points. The rotation rate is the
    <em>yaw rate</em>. The angle between the nose and the direction of travel is the <em>sideslip angle</em>.</p>
    <p>Because the car carries its own directions with it, it helps to measure velocity in the body frame:
    forward speed v along the nose, lateral velocity v<sub>y</sub> to the left.</p>`,
  derivation: () => `<p>Let ψ be the heading. The body unit vectors turn with the car:</p>
    ${tex("\\dot{e_x} = r e_y \\quad \\dot{e_y} = -r e_x \\quad r = \\dot{\\psi}")}
    <p>Differentiate the velocity, holding the forward speed constant:</p>
    ${tex("V = v e_x + v_y e_y")}
    ${tex("\\dot{V} = -r v_y e_x + (\\dot{v_y} + v r) e_y")}
    <p>The sideways acceleration is therefore not just the change of lateral velocity. The term v r comes from
    turning the forward velocity. The sideslip angle and the path over the ground are</p>
    ${tex("\\beta = \\atan(\\frac{v_y}{v})")}
    ${tex("\\dot{X} = v \\cos\\psi - v_y \\sin\\psi \\quad \\dot{Y} = v \\sin\\psi + v_y \\cos\\psi")}`,
  code: ["core/sim.js: pose()", "core/model.js: signals()"],
  example: "lesson1.py",
  demo(box) {
    const canvas = document.createElement("canvas");
    canvas.setAttribute("role", "img");
    canvas.setAttribute("aria-label", "Path of a vehicle with constant lateral velocity and yaw rate, top view");
    const values = document.createElement("dl");
    values.className = "readouts";
    box.views.append(values, canvas);
    let draw = () => {};
    form(box.controls, [
      { id: "v", label: "Forward speed", min: 5, max: 40, step: 1, value: 20, format: (x) => `${x} m/s` },
      { id: "vy", label: "Lateral velocity", min: -3, max: 3, step: 0.1, value: -0.5, format: (x) => `${x.toFixed(1)} m/s` },
      { id: "r", label: "Yaw rate", min: -20, max: 20, step: 1, value: 11, format: (x) => `${x} °/s` },
    ], (u) => {
      const rate = u.r * DEG;
      const h = 0.01;
      const n = 401;
      const path = pose(u.v, new Array(n).fill(u.vy), new Array(n).fill(rate), h);
      draw = () => road(canvas, path, n - 1, 0);
      draw();
      readouts(values, [
        ["Sideslip angle [°]", (Math.atan2(u.vy, u.v) / DEG).toFixed(2)],
        ["Turn radius [m]", rate === 0 ? "straight" : (Math.hypot(u.v, u.vy) / Math.abs(rate)).toFixed(0)],
        ["Lateral acceleration [g]", ((u.v * rate) / G).toFixed(2)],
      ]);
    });
    return () => draw();
  },
  notice: (f) => `<p>Sideslip has no fixed sign in a bend. In a steady turn of this car, the lateral velocity
    points outward at high speed and inward at low speed, and it is zero at ${f.vyZeroSpeed.toFixed(2)} m/s.
    That speed follows from the rear tire stiffness and the geometry:</p>
    ${tex("v^2 = \\frac{C_r (l_f + l_r) l_r}{m l_f}")}
    <p>It is a geometric crossing, not a handling limit.</p>`,
  insight: (f) => `<p>There is one speed, ${f.vyZeroSpeed.toFixed(2)} m/s for this car, at which a steady turn has
    no lateral velocity at the centre of gravity: the body points exactly along its path. Below it the velocity
    there leans toward the inside of the turn, above it toward the outside. A sideslip angle therefore has no
    fixed sign to check an estimator against; it depends on speed.</p>`,
  source: "Original vehicle dynamics study, §1.1–1.3",
  mistakes: ["Writing the lateral acceleration as the derivative of lateral velocity alone and losing v r.",
    "Confusing heading with direction of travel. They differ by the sideslip angle.",
    "Reading the path plot as lane keeping. The model knows nothing about a road."],
  exercises: (f) => [
    ["A car has forward speed 20 m/s and lateral velocity −0.5 m/s. What is its sideslip angle?",
      `β = atan(−0.5 / 20) = ${f.exSideslipDeg.toFixed(2)}°. The minus sign means it drifts to the right of the nose.`],
    ["The same car has a constant yaw rate of 0.2 rad/s. What radius does its centre of gravity follow?",
      `The speed over the ground is √(20² + 0.5²) and R = speed / r = ${f.exRadius.toFixed(1)} m.`],
    ["In a steady turn at 30 m/s with a yaw rate of 0.05 rad/s, what is the lateral acceleration?",
      `v<sub>y</sub> is constant, so a = v r = ${f.exAy.toFixed(2)} m/s², which is ${f.exAyG.toFixed(3)} g.`],
    ["Can the lateral velocity be zero while the car is turning?",
      "Yes. The rear axle then still has a slip angle of l<sub>r</sub> r / v, which gives the force the turn needs. "
      + "It happens at one particular speed for a given car."],
  ],
};
