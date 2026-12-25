import { discretise, estimate, kalmanGain, luenbergerGain, record } from "../core/estimate.js";
import { envelope } from "../core/model.js";
import { exportButtons } from "../views/export.js";
import { record as runRecord } from "../core/export.js";
import { chart } from "../views/plot.js";
import { fail, load, shell } from "../views/shell.js";
import { $, DEG, form, readouts, status, table } from "../views/ui.js";

shell();

try {
  const data = await load("model");
  const e = data.estimation;
  const times = (v) => `× ${v.toFixed(2)}`;
  let current = null;
  form($("controls"), [
    { id: "sensor", label: "Sensor noise", min: 0.25, max: 4, step: 0.25, value: 1, format: times },
    { id: "process", label: "Random yaw moments", min: 0.25, max: 4, step: 0.25, value: 1, format: times },
    { id: "speed", label: "Observer speed", min: 0.1, max: 2, step: 0.05, value: 1, format: times },
    { id: "torque", label: "Unknown yaw moment step", min: 0, max: 2000, step: 100, value: e.torque_step,
      format: (v) => `${v} N·m` },
    { id: "mu", label: "True tire stiffness (both axles)", min: 0.5, max: 1, step: 0.05, value: 1, format: times },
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
    // two separate questions: is the simulated car inside the linear model's range, and do the estimators know it
    const flags = envelope(data.vehicle, data.envelope, v, u.mu, truth.vy, truth.r, truth.delta);
    const outside = flags.slipExceeded || flags.ayExceeded;
    const mismatch = unmodelled
      ? "The car does something the estimators' model does not include, so both are biased."
      : "The estimators' model matches the car. They still start from rest while the car does not, so noise is not "
        + "the only difference at the start.";
    status(outside || unmodelled ? "warn" : "ok",
      outside ? "The simulated car is outside the model's range" : `Smaller error here: ${better}`,
      outside ? `It needs more slip or lateral acceleration than the linear tire assumption allows. ${mismatch}` : mismatch);
    readouts($("readouts"), [
      ["Kalman error, RMS [m/s]", k.toFixed(4)],
      ["Observer error, RMS [m/s]", l.toFixed(4)],
      ["Sensor noise, one sigma [°/s]", ((u.sensor * e.yaw_noise_std) / DEG).toFixed(3)],
      ["Car: largest lateral acceleration [m/s²]", flags.maxAy.toFixed(2)],
      ["Car: largest slip angle [°]", flags.maxSlipDeg.toFixed(2)],
      ["Smaller lateral-velocity error", better],
    ]);
    current = runRecord({
      lab: "estimation", version: data.version, settings: u,
      model: { vehicle: data.vehicle, speed_mps: v, sample_time_s: Ts, true_stiffness_multiplier: u.mu,
        envelope: data.envelope },
      experiment: { ...e, torque_step: u.torque, initial_vy_mps: u.initialVy, estimator_initial_state: [0, 0] },
      law: { kalman_gain: gains[0], observer_gain: gains[1] },
      validity: { vehicle_model: outside ? "outside model range" : "within model range",
        estimator_model: unmodelled ? "does not include what the car does" : "matches the car",
        max_slip_deg: flags.maxSlipDeg, max_ay_mps2: flags.maxAy },
      metrics: { kalman_vy_rms_mps: k, observer_vy_rms_mps: l, from_s: e.statistics_from },
      signals: { t_s: truth.t, steer_rad: truth.delta,
        torque_nm: truth.t.map((t) => (t >= e.torque_step_time - 1e-9 ? u.torque : 0)), r_measured_radps: truth.y,
        r_true_radps: truth.r, r_kalman_radps: kalman.map((s) => s[1]), r_observer_radps: luenberger.map((s) => s[1]),
        vy_true_mps: truth.vy, vy_kalman_mps: kalman.map((s) => s[0]), vy_observer_mps: luenberger.map((s) => s[0]),
        innovation_kalman_radps: kalman.map((s, i) => truth.y[i] - s[1]),
        innovation_observer_radps: luenberger.map((s, i) => truth.y[i] - s[1]) },
    });
    const column = (x) => x.map((s) => s[0]);
    const settled = (values) => values.filter((_, i) => truth.t[i] >= e.statistics_from);
    const mean = (values) => values.reduce((s, d) => s + d, 0) / values.length;
    const rmsOf = (values) => Math.sqrt(mean(values.map((d) => d * d)));
    const innovation = (x) => x.map((s, i) => (truth.y[i] - s[1]) / DEG);
    table($("stats"), [
      ["Estimator", "vy error, RMS [m/s]", "vy bias [m/s]", "r error, RMS [°/s]", "r bias [°/s]", "Innovation mean [°/s]"],
      ...[["Kalman", kalman], ["Observer", luenberger]].map(([name, x]) => {
        const vy = settled(error(x));
        const r = settled(x.map((s, i) => (s[1] - truth.r[i]) / DEG));
        return [name, rmsOf(vy).toFixed(4), mean(vy).toFixed(4), rmsOf(r).toFixed(3), mean(r).toFixed(3),
          mean(settled(innovation(x))).toFixed(3)];
      }),
    ]);
    chart($("chart-r"), { title: "Estimated yaw rate", unit: "°/s", t: truth.t, series: [
      { name: "true", values: truth.r.map((x) => x / DEG) }, { name: "Kalman", values: kalman.map((s) => s[1] / DEG) },
      { name: "observer", values: luenberger.map((s) => s[1] / DEG) }] });
    chart($("chart-innovation"), { title: "Innovation", unit: "°/s", t: truth.t, series: [
      { name: "Kalman", values: innovation(kalman) }, { name: "observer", values: innovation(luenberger) }] });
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
  exportButtons($("controls"), () => current);
} catch (error) {
  fail(error);
}
