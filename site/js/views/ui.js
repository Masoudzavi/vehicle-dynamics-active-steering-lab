// Form fields, status line, readouts and tables.
export const $ = (id) => document.getElementById(id);
export const DEG = Math.PI / 180;
export const NAMES = {
  feedforward: "Feedforward", yaw_damping: "Yaw damping", state_feedback: "State feedback (vy measured)", yaw_pi: "Yaw-rate PI",
  integral_state_feedback: "Integral state feedback (vy measured)", observer_integral: "Observer integral",
  observer_estimated_integral: "Observer, estimated integral", observer_known_torque: "Observer, known torque",
};

const el = (tag, properties = {}, ...children) => {
  const node = Object.assign(document.createElement(tag), properties);
  node.append(...children);
  return node;
};

/** Build a form from [{id, label, min, max, step, value, format} | {id, label, options} | {id, label, check}]. */
export function form(container, fields, onChange) {
  const formats = new Map();
  for (const f of fields) {
    let input;
    const box = el("div", { className: "field" });
    if (f.options) {
      input = el("select", { id: f.id }, ...f.options.map(([value, text]) => el("option", { value }, text)));
      input.value = f.value ?? f.options[0][0];
      input.defaultValue = input.value;
      for (const option of input.options) option.defaultSelected = option.value === input.value;
      box.append(el("label", { htmlFor: f.id }, f.label), input);
    } else if (f.check !== undefined) {
      input = el("input", { type: "checkbox", id: f.id, defaultChecked: f.check });
      box.append(el("label", { className: "check", htmlFor: f.id }, input, f.label));
    } else {
      input = el("input", { type: "range", id: f.id, min: f.min, max: f.max, step: f.step });
      input.defaultValue = f.value;
      input.value = f.value;
      formats.set(f.id, f.format);
      box.append(el("label", { htmlFor: f.id }, f.label, el("output", { id: `${f.id}-out` })), input);
    }
    container.append(box);
  }
  container.append(el("div", { className: "actions" }, el("button", { type: "reset" }, "Reset")));
  const read = () => Object.fromEntries(fields.map((f) => {
    const input = $(f.id);
    if (f.check !== undefined) return [f.id, input.checked];
    return [f.id, f.options ? input.value : Number(input.value)];
  }));
  const update = () => {
    const values = read();
    for (const [id, format] of formats) {
      $(`${id}-out`).textContent = format(values[id]);
      $(id).setAttribute("aria-valuetext", format(values[id]));
    }
    onChange(values);
  };
  container.addEventListener("input", update);
  container.addEventListener("reset", () => setTimeout(update));
  container.addEventListener("submit", (e) => e.preventDefault());
  update();
}

export function status(state, title, text) {
  $("status").dataset.state = state;
  $("status").querySelector("strong").textContent = title;
  $("status").querySelector("span").textContent = text;
}

export function readouts(container, pairs) {
  container.replaceChildren(...pairs.map(([name, value]) => el("div", {}, el("dt", {}, name), el("dd", {}, value))));
}

/** rows[0] is the header; the first cell of the other rows names the row. */
export function table(container, rows) {
  container.replaceChildren(...rows.map((cells, i) => el("tr", {}, ...cells.map((text, j) => (i && j
    ? el("td", {}, text) : el("th", { scope: i ? "row" : "col" }, text))))));
}

/** A grid of values as a table: shade follows the value, words mark what has none. */
export function heatmap(container, { caption, rowName, columnName, rows, columns, cell }) {
  const values = rows.flatMap((r) => columns.map((c) => cell(r, c))).map((c) => c?.value).filter(Number.isFinite);
  const [lo, hi] = [Math.min(...values), Math.max(...values)];
  const head = el("tr", {}, el("th", { scope: "col" }, `${rowName} ↓ ${columnName} →`),
    ...columns.map((c) => el("th", { scope: "col" }, String(c))));
  const body = rows.map((r) => el("tr", {}, el("th", { scope: "row" }, String(r)), ...columns.map((c) => {
    const data = cell(r, c);
    const td = el("td", {}, data ? data.text : "–");
    if (data?.state) td.dataset.state = data.state;
    else if (Number.isFinite(data?.value)) {
      const share = hi > lo ? (data.value - lo) / (hi - lo) : 0;
      td.style.background = `color-mix(in srgb, var(--s1) ${Math.round(8 + 47 * share)}%, var(--surface))`;
    }
    if (data?.marked) td.classList.add("marked");
    return td;
  })));
  // the caption sits outside the scrolling box, so that a wide grid does not carry its text off a small screen
  const note = el("p", { className: "note", id: `${container.id}-caption` }, caption);
  const table = el("table", { className: "heat" }, head, ...body);
  table.setAttribute("aria-labelledby", note.id);
  container.replaceChildren(note, el("div", { className: "scroll tall" }, table));
}
