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

export function chart(container, options) {
  const { title, unit, t, series, limit, limitName = "model limit", reference, xName = "t", xUnit = "s", xLo = 0 } = options;
  const values = series.flatMap((s) => Array.from(s.values)).filter((v) => v !== null);
  if (reference !== undefined) values.push(reference);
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
  const px = (v) => LEFT + ((v - xLo) / (end - xLo)) * (W - LEFT - RIGHT);
  const py = (v) => TOP + ((hi - v) / (hi - lo)) * (H - TOP - BOTTOM);

  const svg = node("svg", { viewBox: `0 0 ${W} ${H}`, tabindex: "0", role: "group",
    "aria-label": `${title} in ${unit} against ${xName === "t" ? "time" : xName}. Use left and right arrows to read values.` });
  for (const v of ticks(lo, hi)) {
    svg.append(node("line", { x1: LEFT, x2: W - RIGHT, y1: py(v), y2: py(v), class: v === 0 ? "zero" : "grid" }));
    svg.append(node("text", { x: LEFT - 6, y: py(v) + 4, "text-anchor": "end" }, Number(v.toPrecision(3))));
  }
  for (const v of ticks(xLo, end)) {
    svg.append(node("text", { x: px(v), y: H - 8, "text-anchor": px(v) > W - 30 ? "end" : "middle" }, `${Number(v.toPrecision(3))} ${xUnit}`));
  }
  if (near) {
    for (const v of [limit, -limit].filter((x) => x <= hi && x >= lo)) {
      svg.append(node("line", { x1: LEFT, x2: W - RIGHT, y1: py(v), y2: py(v), class: "limit" }));
    }
    svg.append(node("text", { x: W - RIGHT, y: py(limit) - 4, "text-anchor": "end" }, limitName));
  }
  if (reference !== undefined) {
    svg.append(node("line", { x1: LEFT, x2: W - RIGHT, y1: py(reference), y2: py(reference), class: "reference" }));
    svg.append(node("text", { x: W - RIGHT, y: py(reference) - 4, "text-anchor": "end" }, "reference"));
  }
  for (const band of options.bands ?? []) {
    const [from, to] = [Math.max(xLo, band.from), Math.min(end, band.to)];
    if (to > from) svg.append(node("rect", { x: px(from), y: TOP, width: px(to) - px(from), height: H - TOP - BOTTOM, class: "band" }));
  }
  const paint = (s, i) => s.color ?? `var(--s${i + 1})`;
  const stroke = (s, i) => s.dash ?? ["", "7 3", "2 3"][i];
  series.forEach((s, i) => {
    let pen = false; // a null value breaks the line
    const d = Array.from(s.values, (v, k) => {
      if (v === null) { pen = false; return ""; }
      const command = pen ? "L" : "M";
      pen = true;
      return `${command}${px(t[k]).toFixed(1)},${py(v).toFixed(1)}`;
    }).join("");
    if (s.markers !== "hollow") {
      svg.append(node("path", { d, fill: "none", stroke: paint(s, i), "stroke-width": 2, "stroke-dasharray": stroke(s, i) }));
    }
    if (s.markers) {
      s.values.forEach((v, k) => {
        if (v === null) return;
        svg.append(node("circle", { cx: px(t[k]), cy: py(v), r: s.markers === "hollow" ? 4 : 2.5,
          fill: s.markers === "hollow" ? "var(--surface)" : paint(s, i), stroke: paint(s, i), "stroke-width": 1.5 }));
      });
    }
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
    readline.textContent = `${xName} = ${Number(t[index].toFixed(2))} ${xUnit} · `
      + series.map((s) => `${s.name} ${s.values[index] == null ? "none"
        : `${Number(s.values[index].toPrecision(4))} ${unit}`}`).join(" · ");
  };
  svg.addEventListener("pointermove", (e) => {
    readline.removeAttribute("aria-live");
    const box = svg.getBoundingClientRect();
    const x = ((e.clientX - box.left) / box.width) * W;
    const at = xLo + ((x - LEFT) / (W - LEFT - RIGHT)) * (end - xLo);
    let k = 0;
    while (k < t.length - 1 && Math.abs(t[k + 1] - at) <= Math.abs(t[k] - at)) k += 1;
    show(k);
  });
  svg.addEventListener("keydown", (e) => {
    const step = { ArrowLeft: -1, ArrowRight: 1 }[e.key];
    if (!step) return;
    e.preventDefault();
    readline.setAttribute("aria-live", "polite");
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
      key.style.borderTopColor = paint(s, i);
      if (s.markers === "hollow") key.style.borderTopStyle = "dotted";
      else if (stroke(s, i)) key.style.borderTopStyle = stroke(s, i) === "2 3" ? "dotted" : "dashed";
      item.append(key, s.markers === "hollow" ? `${s.name} (hollow points)` : s.name);
      legend.append(item);
    });
    if (options.bands?.length) {
      const item = document.createElement("span");
      item.append(Object.assign(document.createElement("i"), { className: "band-key" }), `shaded: ${options.bandName}`);
      legend.append(item);
    }
    parts.push(legend);
  }
  const open = container.querySelector(":scope > details")?.open ?? false;
  container.replaceChildren(...parts, svg, readline, values_table(title, unit, t, series, xName, xUnit, open));
}

// The same numbers as a table, for reading without the drawing. Rows are filled when it is opened.
function values_table(title, unit, t, series, xName, xUnit, open) {
  const details = document.createElement("details");
  const summary = document.createElement("summary");
  summary.textContent = "Values";
  summary.setAttribute("aria-label", `Values of ${title}`);
  const box = document.createElement("div");
  box.className = "scroll";
  details.append(summary, box);
  const fill = () => {
    if (!details.open || box.firstChild) return;
    const table = document.createElement("table");
    const step = Math.max(1, Math.round((t.length - 1) / 20));
    const rows = [[`${xName} [${xUnit}]`, ...series.map((s) => `${s.name} [${unit}]`)]];
    for (let k = 0; k < t.length; k += step) {
      rows.push([Number(t[k].toFixed(2)), ...series.map((s) => (s.values[k] == null ? "none"
        : Number(s.values[k].toPrecision(4))))]);
    }
    table.append(...rows.map((cells, i) => {
      const row = document.createElement("tr");
      row.append(...cells.map((text) => Object.assign(document.createElement(i ? "td" : "th"), { textContent: text })));
      return row;
    }));
    box.append(table);
  };
  details.addEventListener("toggle", fill);
  details.open = open;
  fill();
  return details;
}
