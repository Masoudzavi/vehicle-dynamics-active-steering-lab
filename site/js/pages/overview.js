import { matrices } from "../core/model.js";
import { pose, simulate, timeGrid } from "../core/sim.js";
import { road } from "../views/road.js";
import { fail, load, shell } from "../views/shell.js";
import { magnification, tireState, vehicle } from "../views/vehicle.js";

const DEG = Math.PI / 180;
const [STEER, START, END, H] = [0.6 * DEG, 0.2, 4, 0.01];
let redraw = () => {};
shell(() => redraw());
window.addEventListener("resize", () => redraw());

try {
  const [data, gallery] = await Promise.all([load("model"), load("gallery")]);
  const { v } = data.nominal;
  const { A, B } = matrices(data.vehicle, v);
  const t = timeGrid(END, H);
  const delta = t.map((time) => (time >= START ? STEER : 0));
  const [vy, r] = simulate(A, [[B[0]], [B[1]]], H, t.length, (k) => [delta[k]]);
  const path = pose(v, vy, r, H);
  const last = t.length - 1;
  const s = tireState(data.vehicle, v, vy[last], r[last], STEER);
  const found = (key) => gallery.find((e) => e.key === key);
  const card = (title, text, href, action) => `<section class="panel"><h3>${title}</h3><p>${text}</p>
    <a href="${href}">${action}</a></section>`;

  document.getElementById("content").innerHTML = `
    <h1>What happens between a steering command and the motion of a vehicle?</h1>
    <p class="lede">The front wheels turn, the tires slip and push sideways, and the car begins to rotate and drift.
      This site follows that chain in a single-track model, then asks how feedback and state estimation change it.</p>
    <p class="go"><a class="primary" href="drive.html">Open the Drive Lab</a><a href="academy.html">Start the
      Academy</a><a href="research.html">See the findings</a></p>
    <div class="hero">
      <section class="panel" aria-labelledby="car-title"><h2 id="car-title">The forces at the end of the turn</h2>
        <div id="car"></div></section>
      <section class="panel" aria-labelledby="path-title"><h2 id="path-title">The path that steering step produces</h2>
        <canvas id="road" role="img" aria-label="Computed path of the car, top view, true to scale"></canvas>
        <p class="note">${v} m/s, a ${(STEER / DEG).toFixed(1)}° step at ${START} s, ${END} s of motion, drawn to
          scale. After ${END} s the car has turned ${(path.psi[last] / DEG).toFixed(0)}°. The car symbol is not to
          scale.</p></section>
    </div>
    <h2>Three findings</h2>
    <div class="cards">${["zeros", "push_yaw", "speed_stability"].map(found).map((e) => card(e.title, e.finding,
    `research.html#${e.key}`, "See the figure and data")).join("")}</div>
    <h2>Follow the chain</h2>
    <div class="cards">
      ${card("Tires and motion", "Change speed, stiffness, mass and steering, and watch forces and response.",
    "drive.html", "Drive Lab")}
      ${card("Handling and stability", "Map damping, settling and overshoot across speed and tire stiffness, and follow "
      + "the poles as speed rises.", "handling.html", "Handling & Stability")}
      ${card("Feedback", "Compare controllers under the same push, then limit the steering actuator.",
    "control.html", "Control Studio")}
      ${card("Estimation", "Reconstruct lateral velocity from the one measured signal.", "estimation.html",
    "Estimation")}
      ${card("Robustness", "Find where a design leaves the model's range or becomes unstable.",
    "robustness.html", "Robustness")}
    </div>`;

  let peak = Math.max(STEER, Math.abs(s.directionFront), Math.abs(s.directionRear));
  peak = Math.max(peak, Math.abs(s.sideslip));
  redraw = () => {
    road(document.getElementById("road"), path, last, STEER);
    vehicle(document.getElementById("car"), { p: data.vehicle, v, vy: vy[last], r: r[last], delta: STEER,
      scale: magnification(peak), forceScale: Math.max(Math.abs(s.forceFront), Math.abs(s.forceRear)) });
  };
  redraw();
} catch (error) {
  fail(error);
}
