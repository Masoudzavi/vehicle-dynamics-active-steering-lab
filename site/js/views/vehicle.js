// Top view of the single-track car with its tire forces. x forward is drawn to the right, y left upwards.
import { signals } from "../core/model.js";

const NS = "http://www.w3.org/2000/svg";
const [W, H, S, CX, CY] = [420, 245, 68, 170, 130];
const DEG = Math.PI / 180;

function node(name, attributes, text) {
  const el = document.createElementNS(NS, name);
  for (const [k, v] of Object.entries(attributes)) el.setAttribute(k, v);
  if (text !== undefined) el.textContent = text;
  return el;
}

const at = (x, y) => [CX + x * S, CY - y * S];
const along = (x, y, length, angle) => [x + length * Math.cos(angle), y + length * Math.sin(angle)];

function arrow(from, to, kind) {
  const [a, b] = [at(...from), at(...to)];
  const d = Math.atan2(b[1] - a[1], b[0] - a[0]);
  const head = [2.6, -2.6].map((turn) => `${b[0] + 8 * Math.cos(d + turn)},${b[1] + 8 * Math.sin(d + turn)}`);
  const g = node("g", { class: kind });
  g.append(node("line", { x1: a[0], y1: a[1], x2: b[0], y2: b[1] }),
    node("path", { d: `M${b[0]},${b[1]}L${head[0]}L${head[1]}Z` }));
  return g;
}

const label = (point, text, anchor = "start") => {
  const [x, y] = at(...point);
  return node("text", { x, y, "text-anchor": anchor }, text);
};

/** Quantities the drawing shows, from the model: forces in newtons, angles in radians. */
export function tireState(p, v, vy, r, delta) {
  const s = signals(p, v, 1, vy, r, delta);
  return { slipFront: s.slipFront, slipRear: s.slipRear, forceFront: p.cf * s.slipFront,
    forceRear: p.cr * s.slipRear, sideslip: s.sideslip, directionFront: delta - s.slipFront,
    directionRear: -s.slipRear };
}

/** How much to enlarge angles so that the largest one is visible and still below 35 degrees. */
export const magnification = (peak) => Math.max(1, Math.min(10, Math.floor((35 * DEG) / Math.max(peak, 1e-6))));

/** forceScale is the force, in newtons, drawn 1.3 m long. */
export function vehicle(container, { p, v, vy, r, delta, scale, forceScale }) {
  const s = tireState(p, v, vy, r, delta);
  const wheel = delta * scale;
  const svg = node("svg", { viewBox: `0 0 ${W} ${H}`, role: "img",
    "aria-label": "Top view of the car with wheel directions, velocities and tire forces. Values follow." });
  const [x0, y0] = at(-p.lr - 0.55, 0.8);
  svg.append(node("rect", { x: x0, y: y0, width: (p.lf + p.lr + 1.1) * S, height: 1.6 * S, rx: 26, class: "body" }));
  const [ax0, ay] = at(-p.lr - 0.8, 0);
  svg.append(node("line", { x1: ax0, x2: at(p.lf + 1.9, 0)[0], y1: ay, y2: ay, class: "heading" }));
  for (const [x, angle] of [[p.lf, wheel], [-p.lr, 0]]) {
    const [px, py] = at(x, 0);
    svg.append(node("rect", { x: px - 24, y: py - 8, width: 48, height: 16, rx: 4, class: "wheel",
      transform: `rotate(${-angle / DEG} ${px} ${py})` }));
  }
  const front = [p.lf, 0];
  const rear = [-p.lr, 0];
  const [fx, fy] = at(...front);
  const tip = at(...along(...front, 1.5, wheel));
  svg.append(node("line", { x1: fx, y1: fy, x2: tip[0], y2: tip[1], class: "pointing" }));
  for (const [point, direction] of [[front, s.directionFront], [rear, s.directionRear]]) {
    svg.append(arrow(point, along(...point, 1, direction * scale), "velocity"));
  }
  svg.append(arrow([0, 0], along(0, 0, 0.85, s.sideslip * scale), "velocity"));
  const forces = [[front, s.forceFront, wheel + Math.PI / 2, "F front"], [rear, s.forceRear, Math.PI / 2, "F rear"]];
  for (const [point, force, direction, name] of forces) {
    const length = (1.3 * force) / forceScale;
    const end = along(...point, length, direction);
    if (Math.abs(length) > 0.05) svg.append(arrow(point, end, "force"));
    svg.append(label([end[0], end[1] + (length >= 0 ? 0.14 : -0.3)], name, "middle"));
  }
  const [cx, cy] = at(0, 0);
  svg.append(node("circle", { cx, cy, r: 7, class: "cg" }), label([-0.1, -0.4], "CG", "middle"),
    label([p.lf + 1.95, -0.06], "x"), label([0.8, -0.42], "velocity", "middle"));
  for (const [x1, x2, name] of [[0, p.lf, "lf"], [-p.lr, 0, "lr"]]) {
    const [a, y] = at(x1, -1.12);
    const [b] = at(x2, -1.12);
    svg.append(node("path", { d: `M${a},${y - 5}v10M${a},${y}H${b}M${b},${y - 5}v10`, class: "measure" }),
      label([(x1 + x2) / 2, -1.4], `${name} ${p[name]} m`, "middle"));
  }

  const values = document.createElement("dl");
  values.className = "readouts";
  for (const [name, value] of [["Front slip angle [°]", (s.slipFront / DEG).toFixed(2)],
    ["Rear slip angle [°]", (s.slipRear / DEG).toFixed(2)], ["Front axle force [kN]", (s.forceFront / 1000).toFixed(2)],
    ["Rear axle force [kN]", (s.forceRear / 1000).toFixed(2)], ["Steering angle [°]", (delta / DEG).toFixed(2)],
    ["Sideslip angle [°]", (s.sideslip / DEG).toFixed(2)]]) {
    const item = document.createElement("div");
    item.append(Object.assign(document.createElement("dt"), { textContent: name }),
      Object.assign(document.createElement("dd"), { textContent: value }));
    values.append(item);
  }
  const note = document.createElement("p");
  note.className = "note";
  note.textContent = `Angles are drawn ${scale} times larger than they are. Force arrows are to scale with each `
    + "other. The dotted line is where the front wheel points; the arrows show where each point actually moves.";
  const drawing = document.createElement("div");
  drawing.className = "car";
  drawing.append(svg);
  container.replaceChildren(drawing, note, values);
}
