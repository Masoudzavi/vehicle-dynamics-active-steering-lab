import { envelope } from "../core/model.js";

// Containers a lesson demo fills.
export function outputs(box, panels) {
  const values = document.createElement("dl");
  values.className = "readouts";
  const sections = Array.from({ length: panels },
    () => Object.assign(document.createElement("section"), { className: "panel chart" }));
  box.views.append(values, ...sections);
  return [values, ...sections];
}

export const times = (x) => `× ${x.toFixed(2)}`;
export const speed = (value) => ({ id: "v", label: "Speed", min: 5, max: 60, step: 1, value, format: (x) => `${x} m/s` });

/** True when a run at the design speed needs more slip or lateral acceleration than the linear model allows. */
export function outsideRange(data, vehicle, run) {
  const flags = envelope(vehicle, data.envelope, data.nominal.v, 1, run.vy, run.r, run.delta);
  return flags.slipExceeded || flags.ayExceeded;
}
