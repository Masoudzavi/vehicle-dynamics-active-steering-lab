// The two export buttons of a lab. The record is taken from the run on screen when a button is pressed.
import { toCsv } from "../core/export.js";

const FORMATS = [["json", "application/json", (run) => `${JSON.stringify(run, null, 1)}\n`], ["csv", "text/csv", toCsv]];

export function exportButtons(form, current) {
  const box = document.createElement("div");
  box.className = "actions export";
  box.append(...FORMATS.map(([kind, type, write]) => {
    const button = Object.assign(document.createElement("button"), { type: "button", id: `export-${kind}`,
      textContent: `Export run (${kind.toUpperCase()})` });
    button.addEventListener("click", () => {
      const run = current();
      if (!run) return;
      const link = document.createElement("a");
      link.href = URL.createObjectURL(new Blob([write(run)], { type }));
      link.download = `vdlab-${run.lab}.${kind}`;
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href), 1000);
    });
    return button;
  }));
  form.append(box);
}
