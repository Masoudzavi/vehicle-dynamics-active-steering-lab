import { envelope, G, matrices, poles, signals } from "../core/model.js";
import { exportButtons } from "../views/export.js";
import { record as runRecord } from "../core/export.js";
import { pose, simulate, timeGrid } from "../core/sim.js";
import { chart } from "../views/plot.js";
import { understeer } from "../lessons/facts.js";
import { road } from "../views/road.js";
import { shell } from "../views/shell.js";
import { magnification, tireState, vehicle } from "../views/vehicle.js";

const $ = (id) => document.getElementById(id);
const DEG = Math.PI / 180;
const [H, END] = [0.01, 4];
const still = window.matchMedia("(prefers-reduced-motion: reduce)");
let data;
let scene;
let frame;
let current = null;

function inputs() {
  return Object.fromEntries(["v", "steer", "cf", "cr", "m"].map((id) => [id, Number($(id).value)])
    .concat([["shape", $("shape").value]]));
}

function setStatus(state, title, text) {
  $("status").dataset.state = state;
  $("status").querySelector("strong").textContent = title;
  $("status").querySelector("span").textContent = text;
}

function update() {
  cancelAnimationFrame(frame);
  const u = inputs();
  $("v-out").textContent = `${u.v} m/s · ${Math.round(u.v * 3.6)} km/h`;
  $("steer-out").textContent = `${u.steer.toFixed(1)}°`;
  for (const id of ["cf", "cr", "m"]) $(`${id}-out`).textContent = `× ${u[id].toFixed(2)}`;

  for (const id of ["v", "steer", "cf", "cr", "m"]) $(id).setAttribute("aria-valuetext", $(`${id}-out`).textContent);

  const p = { ...data.vehicle, cf: data.vehicle.cf * u.cf, cr: data.vehicle.cr * u.cr, m: data.vehicle.m * u.m };
  const { A, B } = matrices(p, u.v);
  let t = timeGrid(END, H);
  let delta = t.map((time) => {
    if (u.shape === "step") return time >= 0.2 ? u.steer * DEG : 0;
    return time >= 0.2 && time <= 2.2 ? u.steer * DEG * Math.sin(Math.PI * (time - 0.2)) : 0;
  });
  let [vy, r] = simulate(A, [[B[0]], [B[1]]], H, t.length, (k) => [delta[k]]);
  const roots = poles(A);
  const unstable = roots.some((z) => z.re >= 0);
  // a diverging run is cut where the numbers stop meaning anything: twice the slip limit
  let cut = t.length;
  if (unstable) {
    const stop = 2 * data.envelope.slip_max * DEG;
    const first = t.findIndex((_, k) => {
      const s = signals(p, u.v, 1, vy[k], r[k], delta[k]);
      return Math.max(Math.abs(s.slipFront), Math.abs(s.slipRear)) > stop;
    });
    if (first > 1) cut = first;
    [t, delta, vy, r] = [t, delta, vy, r].map((values) => values.slice(0, cut));
  }
  const slip = [[], []];
  const ay = [];
  for (let k = 0; k < t.length; k += 1) {
    const s = signals(p, u.v, 1, vy[k], r[k], delta[k]);
    slip[0].push(s.slipFront / DEG);
    slip[1].push(s.slipRear / DEG);
    ay.push(s.ay / G);
  }
  const det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
  const zeta = det > 0 ? -(A[0][0] + A[1][1]) / (2 * Math.sqrt(det)) : null;
  const flags = envelope(p, data.envelope, u.v, 1, vy, r, delta);

  if (unstable) {
    setStatus("bad", "Unstable", "At this speed and stiffness balance the linear model diverges. "
      + (cut < Math.round(END / H) + 1 ? `The curves stop at ${t[cut - 1].toFixed(1)} s, where slip passes `
        + `${2 * data.envelope.slip_max}°.` : `It grows slowly here and has not passed ${2 * data.envelope.slip_max}° `
        + `within ${END} s.`));
  } else if (flags.slipExceeded || flags.ayExceeded) {
    setStatus("warn", "Outside the model's range", "Slip is above "
      + `${data.envelope.slip_max}° or lateral acceleration above ${data.envelope.ay_max_g} g. Real tires would `
      + "saturate; treat the numbers as an extrapolation.");
  } else {
    setStatus("ok", "Within the model's range", "Small slip angles: the linear tire assumption is reasonable here.");
  }

  const max = (values) => values.reduce((m, v) => Math.max(m, Math.abs(v)), 0);
  $("r-peak").textContent = unstable ? "diverges" : (max(r) / DEG).toFixed(1);
  $("ay-peak").textContent = unstable ? "diverges" : (flags.maxAy / G).toFixed(2);
  $("slip-peak").textContent = unstable ? "diverges" : flags.maxSlipDeg.toFixed(2);
  $("zeta").textContent = zeta === null ? "none" : zeta.toFixed(2);
  $("understeer").textContent = ((understeer(p).K * G) / DEG).toFixed(2);
  $("sideslip").textContent = unstable ? "diverges" : (Math.atan2(vy[vy.length - 1], u.v) / DEG).toFixed(2);

  current = runRecord({
    lab: "drive", version: data.version, settings: u, model: { vehicle: p, speed_mps: u.v, envelope: data.envelope },
    law: "no feedback: the steering is the input",
    validity: unstable ? "unstable" : flags.slipExceeded || flags.ayExceeded ? "outside model range" : "within model range",
    metrics: { max_slip_deg: flags.maxSlipDeg, max_ay_mps2: flags.maxAy, damping_ratio: zeta },
    experiment: { steering_shape: u.shape, steering_amplitude_deg: u.steer, horizon_s: END, sample_time_s: H },
    signals: { t_s: t, steer_rad: delta, r_radps: r, vy_mps: vy, slip_front_rad: slip[0].map((x) => x * DEG),
      slip_rear_rad: slip[1].map((x) => x * DEG), ay_mps2: ay.map((x) => x * G) },
  });
  const degrees = (values) => Array.from(values, (v) => v / DEG);
  chart($("chart-delta"), { title: "Steering angle", unit: "°", t, series: [{ name: "steering", values: degrees(delta) }] });
  chart($("chart-r"), { title: "Yaw rate", unit: "°/s", t, series: [{ name: "yaw rate", values: degrees(r) }] });
  chart($("chart-vy"), { title: "Lateral velocity", unit: "m/s", t, series: [{ name: "lateral velocity", values: vy }] });
  chart($("chart-slip"), { title: "Slip angles", unit: "°", t, limit: data.envelope.slip_max,
    series: [{ name: "front", values: slip[0] }, { name: "rear", values: slip[1] }] });

  const rows = [["t [s]", "steering [°]", "yaw rate [°/s]", "v_y [m/s]", "lat. acc. [g]"]];
  for (let k = 0; k < t.length; k += 25) {
    rows.push([t[k].toFixed(2), (delta[k] / DEG).toFixed(2), (r[k] / DEG).toFixed(2), vy[k].toFixed(3), ay[k].toFixed(3)]);
  }
  $("table").replaceChildren(...rows.map((cells, i) => {
    const tr = document.createElement("tr");
    tr.append(...cells.map((text) => Object.assign(document.createElement(i ? "td" : "th"), { textContent: text })));
    return tr;
  }));

  let peakAngle = 0;
  let forceScale = 1;
  for (let k = 0; k < t.length; k += 1) {
    const s = tireState(p, u.v, vy[k], r[k], delta[k]);
    peakAngle = Math.max(peakAngle, Math.abs(delta[k]), Math.abs(s.directionFront), Math.abs(s.directionRear),
      Math.abs(s.sideslip));
    forceScale = Math.max(forceScale, Math.abs(s.forceFront), Math.abs(s.forceRear));
  }
  scene = { path: pose(u.v, vy, r, H), delta, vy, r, p, v: u.v, scale: magnification(peakAngle), forceScale };
  draw(t.length - 1);
}

function draw(k) {
  road($("road"), scene.path, k, scene.delta[k]);
  vehicle($("forces"), { ...scene, vy: scene.vy[k], r: scene.r[k], delta: scene.delta[k] });
}

function play() {
  cancelAnimationFrame(frame);
  const last = scene.delta.length - 1;
  if (still.matches) { draw(last); return; }
  const start = performance.now();
  const step = (now) => {
    const k = Math.min(last, Math.round((now - start) / (H * 1000)));
    draw(k);
    if (k < last) frame = requestAnimationFrame(step);
  };
  frame = requestAnimationFrame(step);
}

function defaults() {
  Object.assign($("v"), { value: data.nominal.v });
  $("steer").value = 0.6;
  $("shape").value = "step";
  for (const id of ["cf", "cr", "m"]) $(id).value = 1;
  update();
}

shell(() => { if (scene) draw(scene.delta.length - 1); });

try {
  const response = await fetch("data/model.json");
  if (!response.ok) throw new Error(`data/model.json: ${response.status}`);
  data = await response.json();
  $("limit-slip").textContent = `${data.envelope.slip_max}°`;
  $("limit-ay").textContent = `${data.envelope.ay_max_g} g`;
  $("controls").addEventListener("input", update);
  $("controls").addEventListener("reset", (e) => { e.preventDefault(); defaults(); });
  $("controls").addEventListener("submit", (e) => e.preventDefault());
  $("play").addEventListener("click", play);
  exportButtons($("controls"), () => current);
  window.addEventListener("resize", () => draw(scene.delta.length - 1));
  defaults();
} catch (error) {
  $("error").hidden = false;
  $("error").textContent = `The vehicle data could not be loaded (${error.message}). Serve the site folder over `
    + "HTTP; opening the file directly does not work.";
  setStatus("bad", "No data", "");
}
