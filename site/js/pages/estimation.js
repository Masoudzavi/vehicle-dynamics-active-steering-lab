import { discretise, estimate, kalmanGain, luenbergerGain, record } from "../core/estimate.js";
import { chart } from "../views/plot.js";
import { fail, load, shell } from "../views/shell.js";
import { $, DEG, form, readouts, status } from "../views/ui.js";

shell();

try {
  const data = await load("model");
  const e = data.estimation;
  const times = (v) => `× ${v.toFixed(2)}`;
  form($("controls"), [
    { id: "sensor", label: "Sensor noise", min: 0.25, max: 4, step: 0.25, value: 1, format: times },
    { id: "process", label: "Random yaw moments", min: 0.25, max: 4, step: 0.25, value: 1, format: times },
    { id: "speed", label: "Observer speed", min: 0.1, max: 2, step: 0.05, value: 1, format: times },
    { id: "torque", label: "Unknown yaw moment step", min: 0, max: 2000, step: 100, value: e.torque_step,
      format: (v) => `${v} N·m` },
    { id: "mu", label: "True tire grip", min: 0.5, max: 1, step: 0.05, value: 1, format: times },
    { id: "initialVy", label: "Starting side velocity, unknown to both", min: -1, max: 1, step: 0.1, value: 0,
      format: (v) => `${v.toFixed(1)} m/s` },
    { id: "seed", label: "Noise record", min: 0, max: 20, step: 1, value: 0, format: String },
  ], (u) => {
    const v = data.nominal.v;
    const Ts = e.sample_time;
    const W = (u.process * e.torque_noise_std) ** 2 * Ts;
    const { Ad, Qd } = discretise(data.vehicle, v, 1, Ts, W);
    const gains = [kalmanGain(Ad, Qd, (u.sensor * e.yaw_noise_std) ** 2),
      luenbergerGain(Ad, Ts, data.observer_poles.map((s) => s * u.speed))];
    const truth = record(data.vehicle, v, e, u);
    const [kalman, luenberger] = gains.map((L) => estimate(data.vehicle, v, Ts, L, truth.delta, truth.y));
    const error = (x) => x.map((s, k) => s[0] - truth.vy[k]);
    const rms = (x) => {
      const values = error(x).filter((_, k) => truth.t[k] >= e.statistics_from);
      return Math.sqrt(values.reduce((s, d) => s + d * d, 0) / values.length);
    };
    const [k, l] = [rms(kalman), rms(luenberger)];
    const better = k < l ? "Kalman filter" : "observer";
    const unmodelled = u.torque > 0 || u.mu < 1;
    status(unmodelled ? "warn" : "ok", `Smaller error here: ${better}`, unmodelled
      ? "The car does something the estimators' model does not include, so both are biased."
      : "The estimators' model matches the car; only the noise separates them.");
    readouts($("readouts"), [
      ["Kalman error, RMS [m/s]", k.toFixed(4)],
      ["Observer error, RMS [m/s]", l.toFixed(4)],
      ["Sensor noise, one sigma [°/s]", ((u.sensor * e.yaw_noise_std) / DEG).toFixed(3)],
    ]);
    const column = (x) => x.map((s) => s[0]);
    chart($("chart-vy"), { title: "Lateral velocity", unit: "m/s", t: truth.t, series: [
      { name: "true", values: truth.vy }, { name: "Kalman", values: column(kalman) },
      { name: "observer", values: column(luenberger) }] });
    chart($("chart-error"), { title: "Estimation error", unit: "m/s", t: truth.t, series: [
      { name: "Kalman", values: error(kalman) }, { name: "observer", values: error(luenberger) }] });
    chart($("chart-y"), { title: "Yaw rate", unit: "°/s", t: truth.t, series: [
      { name: "measured", values: truth.y.map((x) => x / DEG) }, { name: "true", values: truth.r.map((x) => x / DEG) }] });
    chart($("chart-delta"), { title: "Steering angle", unit: "°", t: truth.t,
      series: [{ name: "steering", values: truth.delta.map((x) => x / DEG) }] });
  });
} catch (error) {
  fail(error);
}
