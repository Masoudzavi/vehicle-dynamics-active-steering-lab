import { handling, scaledGramian } from "../core/handling.js";
import { understeer } from "../lessons/facts.js";
import { locus } from "../views/locus.js";
import { chart } from "../views/plot.js";
import { fail, load, shell } from "../views/shell.js";
import { $, DEG, form, heatmap, readouts, status } from "../views/ui.js";

shell();

const SPEEDS = [10, 20, 30, 40, 50, 60];
const REAR = [0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1, 1.1, 1.2, 1.3];
const QUANTITIES = {
  zeta: ["Damping ratio", (c) => c.zeta, 2],
  settling: ["Settling time, 2 % band [s]", (c) => c.settling, 2],
  overshootPct: ["Overshoot of yaw rate [%]", (c) => c.overshootPct, 1],
  decay: ["Slowest decay rate [1/s]", (c) => c.decay, 2],
};

const complex = (z) => (z.im === 0 ? z.re.toFixed(2) : `${z.re.toFixed(2)} ${z.im > 0 ? "+" : "−"} ${Math.abs(z.im).toFixed(2)}j`);

try {
  const data = await load("model");
  const times = (v) => `× ${v.toFixed(2)}`;
  form($("controls"), [
    { id: "v", label: "Speed", min: 5, max: 60, step: 1, value: data.nominal.v, format: (v) => `${v} m/s` },
    { id: "cf", label: "Front tire stiffness", min: 0.3, max: 1.3, step: 0.1, value: 1, format: times },
    { id: "cr", label: "Rear tire stiffness", min: 0.3, max: 1.3, step: 0.1, value: 1, format: times },
    { id: "turn", label: "Steady yaw rate of the turn", min: 1, max: 12, step: 0.5, value: 3,
      format: (v) => `${v.toFixed(1)} °/s` },
    { id: "quantity", label: "Map shows", options: Object.entries(QUANTITIES).map(([k, q]) => [k, q[0]]) },
  ], (u) => {
    const car = (cr) => ({ ...data.vehicle, cf: data.vehicle.cf * u.cf, cr: data.vehicle.cr * cr });
    const p = car(u.cr);
    const here = handling(p, data.envelope, u.v, u.turn * DEG);
    const gradient = understeer(p);
    const limit = gradient.K < 0 ? "Critical speed" : "Characteristic speed";

    if (here.state === "unstable") {
      status("bad", "Unstable", `This car oversteers and is above its critical speed of ${gradient.speed.toFixed(1)} m/s. `
        + "There is no steady turn to reach, so no response is drawn.");
    } else if (here.state === "range") {
      status("warn", "Stable, outside the model's range", "This turn needs more slip or lateral acceleration than the "
        + "linear tire assumption allows. Treat the numbers as an extrapolation.");
    } else {
      status("ok", "Stable and within range", "For this car, speed and turn, the linear tire assumption is reasonable.");
    }

    const stable = here.state !== "unstable";
    const gramian = scaledGramian(p, u.v, data.gramian);
    readouts($("readouts"), [
      ["Poles [1/s]", here.poles.map(complex).join(" , ")],
      ["Damping ratio", here.zeta === null ? "none" : here.zeta.toFixed(2)],
      ["Overshoot [%]", stable ? here.overshootPct.toFixed(1) : "–"],
      ["Settling, 2 % [s]", !stable ? "–" : here.settling === null ? "not within the run" : here.settling.toFixed(2)],
      ["Steering for the turn [°]", stable ? (here.steer / DEG).toFixed(2) : "–"],
      ["Zero of yaw rate [1/s]", here.zeros.yaw.toFixed(2)],
      ["Zero of lateral velocity [1/s]", here.zeros.lateral.toFixed(2)],
      [`${limit} [m/s]`, gradient.speed === null ? "none" : gradient.speed.toFixed(1)],
      ["Scaled condition number", gramian.cond.toPrecision(3)],
    ]);

    const [label, pick, digits] = QUANTITIES[u.quantity];
    heatmap($("map"), {
      caption: `${label}. Rows are speeds, columns the rear stiffness as a share of nominal. “unstable” and “range” `
        + "replace the number where it has no meaning.",
      rowName: "speed [m/s]", columnName: "rear", rows: SPEEDS, columns: REAR,
      cell: (v, cr) => {
        const found = handling(car(cr), data.envelope, v, u.turn * DEG);
        const marked = Math.abs(cr - u.cr) < 0.01 && Math.abs(v - u.v) < 0.5;
        if (found.state === "unstable") return { text: "unstable", state: "bad", marked };
        if (found.state === "range") return { text: "range", state: "warn", marked };
        const value = pick(found);
        return value === null || value === undefined ? { text: "–", marked }
          : { text: value.toFixed(digits), value, marked };
      },
    });

    const speeds = Array.from({ length: 111 }, (_, k) => 5 + k * 0.5);
    const paths = speeds.map((v) => handling(p, data.envelope, v, u.turn * DEG, { horizon: 0 }).poles);
    locus($("poles"), {
      title: "Poles from the lowest to the highest speed",
      series: [
        { name: "first pole", points: paths.map((z) => [z[1].re, z[1].im]) },
        { name: "second pole", points: paths.map((z) => [z[0].re, z[0].im]) },
        { name: "at the chosen speed", markers: true, points: here.poles.map((z) => [z.re, z.im]) },
      ],
      marks: [{ at: [here.zeros.yaw, 0], label: "zero r" }, { at: [here.zeros.lateral, 0], label: "zero vy" }],
    });
    chart($("chart-cond"), { title: "Scaled conditioning against speed", unit: "log₁₀", t: speeds, xName: "speed",
      xUnit: "m/s", xLo: 5, series: [{ name: "condition number",
        values: speeds.map((v) => Math.log10(scaledGramian(p, v, data.gramian).cond)) }] });

    if (stable) {
      chart($("chart-r"), { title: "Yaw rate after the step", unit: "°/s", t: here.t, reference: u.turn,
        series: [{ name: "yaw rate", values: Array.from(here.r, (x) => x / DEG) }] });
      chart($("chart-vy"), { title: "Lateral velocity after the step", unit: "m/s", t: here.t,
        series: [{ name: "lateral velocity", values: here.vy }] });
    } else {
      for (const id of ["chart-r", "chart-vy"]) $(id).textContent = "No response is drawn for an unstable car.";
    }
  });
} catch (error) {
  fail(error);
}
