// A lab run as a record: what was set, what was computed and whether it lies inside the model's range.
// SI units throughout; each signal name ends in its unit.

/** signals: {name: array}; every array has the length of the first. Missing values stay empty. */
export function record({ lab, version, settings, model, experiment, law, validity, metrics, signals }) {
  const columns = Object.fromEntries(Object.entries(signals).map(([name, values]) => [name, Array.from(values)]));
  const [length] = Object.values(columns).map((v) => v.length);
  for (const [name, values] of Object.entries(columns)) {
    if (values.length !== length) throw new RangeError(`signal ${name} has ${values.length} samples, not ${length}`);
  }
  return { format: "vdlab-run", version, lab, settings, model, ...(experiment && { experiment }), law, validity, metrics,
    signals: columns };
}

/** One row per sample, preceded by the rest of the record as comment lines. */
export function toCsv(run) {
  const { signals, ...about } = run;
  const head = Object.entries(about).map(([key, value]) => `# ${key}: ${JSON.stringify(value)}`);
  const names = Object.keys(signals);
  const rows = names.length ? signals[names[0]].map((_, k) => names.map((n) => signals[n][k] ?? "").join(",")) : [];
  return `${[...head, names.join(","), ...rows].join("\n")}\n`;
}
