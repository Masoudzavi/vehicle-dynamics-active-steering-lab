// Small SVG line chart: one axis, zero drawn, optional limit lines, pointer and keyboard cursor.
const NS = "http://www.w3.org/2000/svg";
const [W, H, LEFT, RIGHT, TOP, BOTTOM] = [420, 210, 46, 8, 10, 26];

function node(name, attributes, text) {
  const el = document.createElementNS(NS, name);
  for (const [k, v] of Object.entries(attributes)) el.setAttribute(k, v);
  if (text !== undefined) el.textContent = text;
  return el;
}

function ticks(lo, hi, count = 4) {
  const raw = (hi - lo) / count;
  const power = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 5, 10].map((m) => m * power).find((s) => s >= raw);
  const out = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi + step * 1e-9; v += step) out.push(Math.abs(v) < step / 1e6 ? 0 : v);
  return out;
}

export function chart(container, { title, unit, t, series, limit }) {
  const values = series.flatMap((s) => Array.from(s.values));
  let lo = Math.min(0, ...values);
  let hi = Math.max(0, ...values);
  // show the limit when the signal comes near it; otherwise it would flatten the curve
  const near = limit !== undefined && Math.max(hi, -lo) > 0.6 * limit;
  if (near) { hi = Math.max(hi, limit); if (lo < 0) lo = Math.min(lo, -limit); }
  if (hi === lo) hi = lo + 1;
  const pad = 0.06 * (hi - lo);
  hi += pad;
  if (lo < 0) lo -= pad;
  const end = t[t.length - 1];
  const px = (v) => LEFT + (v / end) * (W - LEFT - RIGHT);
  const py = (v) => TOP + ((hi - v) / (hi - lo)) * (H - TOP - BOTTOM);

  const svg = node("svg", { viewBox: `0 0 ${W} ${H}`, tabindex: "0", role: "img",
    "aria-label": `${title} in ${unit} against time. Use left and right arrows to read values.` });
  for (const v of ticks(lo, hi)) {
    svg.append(node("line", { x1: LEFT, x2: W - RIGHT, y1: py(v), y2: py(v), class: v === 0 ? "zero" : "grid" }));
    svg.append(node("text", { x: LEFT - 6, y: py(v) + 4, "text-anchor": "end" }, Number(v.toPrecision(3))));
  }
  for (const v of ticks(0, end)) {
    svg.append(node("text", { x: px(v), y: H - 8, "text-anchor": "middle" }, `${Number(v.toPrecision(3))} s`));
  }
  if (near) {
    for (const v of [limit, -limit].filter((x) => x <= hi && x >= lo)) {
      svg.append(node("line", { x1: LEFT, x2: W - RIGHT, y1: py(v), y2: py(v), class: "limit" }));
    }
    svg.append(node("text", { x: W - RIGHT, y: py(limit) - 4, "text-anchor": "end" }, "model limit"));
  }
  series.forEach((s, i) => {
    const d = Array.from(s.values, (v, k) => `${k ? "L" : "M"}${px(t[k]).toFixed(1)},${py(v).toFixed(1)}`).join("");
    svg.append(node("path", { d, fill: "none", stroke: `var(--s${i + 1})`, "stroke-width": 2,
      "stroke-dasharray": i ? "7 3" : "" }));
  });
  const cursor = node("line", { y1: TOP, y2: H - BOTTOM, class: "cursor", visibility: "hidden" });
  svg.append(cursor);

  const readline = document.createElement("p");
  readline.className = "readline";
  let index = 0;
  const show = (k) => {
    index = Math.min(t.length - 1, Math.max(0, k));
    cursor.setAttribute("x1", px(t[index]));
    cursor.setAttribute("x2", px(t[index]));
    cursor.setAttribute("visibility", "visible");
    readline.textContent = `t = ${t[index].toFixed(2)} s · `
      + series.map((s) => `${s.name} ${s.values[index].toFixed(3)} ${unit}`).join(" · ");
  };
  svg.addEventListener("pointermove", (e) => {
    const box = svg.getBoundingClientRect();
    const x = ((e.clientX - box.left) / box.width) * W;
    show(Math.round(((x - LEFT) / (W - LEFT - RIGHT)) * (t.length - 1)));
  });
  svg.addEventListener("keydown", (e) => {
    const step = { ArrowLeft: -1, ArrowRight: 1 }[e.key];
    if (!step) return;
    e.preventDefault();
    show(index + step * Math.max(1, Math.round(t.length / 100)));
  });

  const heading = document.createElement("h2");
  heading.textContent = `${title} [${unit}]`;
  const parts = [heading];
  if (series.length > 1) {
    const legend = document.createElement("p");
    legend.className = "legend";
    series.forEach((s, i) => {
      const item = document.createElement("span");
      const key = document.createElement("i");
      key.style.borderTopColor = `var(--s${i + 1})`;
      if (i) key.style.borderTopStyle = "dashed";
      item.append(key, s.name);
      legend.append(item);
    });
    parts.push(legend);
  }
  container.replaceChildren(...parts, svg, readline);
}
