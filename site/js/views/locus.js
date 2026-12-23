// Curves in the complex plane, drawn with equal scales so that distances and angles are true.
const NS = "http://www.w3.org/2000/svg";
const [W, H] = [420, 300];

function node(name, attributes, text) {
  const el = document.createElementNS(NS, name);
  for (const [k, v] of Object.entries(attributes)) el.setAttribute(k, v);
  if (text !== undefined) el.textContent = text;
  return el;
}

/** series: [{name, points: [[re, im]], markers}] ; marks: [{at: [re, im], label}] */
export function locus(container, { title, series, marks = [] }) {
  const all = [...series.flatMap((s) => s.points), ...marks.map((m) => m.at), [0, 0]];
  const range = (i) => [Math.min(...all.map((p) => p[i])), Math.max(...all.map((p) => p[i]))];
  const [[x0, x1], [y0, y1]] = [range(0), range(1)];
  const scale = Math.min((W - 60) / Math.max(x1 - x0, 1e-9), (H - 50) / Math.max(y1 - y0, 1e-9));
  const px = (x) => W / 2 + (x - (x0 + x1) / 2) * scale;
  const py = (y) => H / 2 - (y - (y0 + y1) / 2) * scale;
  const svg = node("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": `${title}, complex plane` });
  svg.append(node("line", { x1: 0, x2: W, y1: py(0), y2: py(0), class: "zero" }),
    node("line", { x1: px(0), x2: px(0), y1: 0, y2: H, class: "zero" }),
    node("text", { x: W - 4, y: py(0) - 6, "text-anchor": "end" }, "real"),
    node("text", px(0) > W - 80 ? { x: px(0) - 6, y: 12, "text-anchor": "end" } : { x: px(0) + 6, y: 12 },
      "imaginary"));
  series.forEach((s, i) => {
    const colour = `var(--s${i + 1})`;
    if (s.markers) {
      for (const [x, y] of s.points) svg.append(node("circle", { cx: px(x), cy: py(y), r: 5, fill: colour }));
    } else {
      const d = s.points.map(([x, y], k) => `${k ? "L" : "M"}${px(x).toFixed(1)},${py(y).toFixed(1)}`).join("");
      svg.append(node("path", { d, fill: "none", stroke: colour, "stroke-width": 2 }));
    }
  });
  for (const m of marks) {
    const [x, y] = [px(m.at[0]), py(m.at[1])];
    svg.append(node("path", { d: `M${x - 4},${y - 4}l8,8m0,-8l-8,8`, class: "cursor", "stroke-width": 2 }),
      // at the right edge the axis name is already above the axis
      node("text", x > W - 70 ? { x, y: y + 18, "text-anchor": "middle" } : { x: x + 6, y: y - 6 }, m.label));
  }
  const heading = document.createElement("h2");
  heading.textContent = title;
  const legend = document.createElement("p");
  legend.className = "legend";
  for (const [i, s] of series.entries()) {
    const item = document.createElement("span");
    const key = document.createElement("i");
    key.style.borderTopColor = `var(--s${i + 1})`;
    item.append(key, s.name);
    legend.append(item);
  }
  container.replaceChildren(heading, legend, svg);
}
