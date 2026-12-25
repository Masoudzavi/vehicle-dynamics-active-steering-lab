// Windowed closed-loop metrics, same definitions as src/vdlab/closed_loop.py.
/** First time after which |error| stays within band; null if it is outside at the end. */
export function lastExit(t, error, band) {
  let last = -1;
  for (let k = 0; k < error.length; k += 1) if (Math.abs(error[k]) > band) last = k;
  if (last === -1) return t[0];
  return last === error.length - 1 ? null : t[last + 1];
}

export function metrics(run, experiment) {
  const { t, r, delta } = run;
  const ref = experiment.reference;
  const band = experiment.settling_band * ref;
  const onset = experiment.torque_time;
  let split = t.findIndex((v) => v >= onset - 1e-9);
  if (split < 0) split = t.length;
  const error = Array.from(r, (v) => v - ref);
  const pre = error.slice(0, split);
  const post = error.slice(split);
  const settled = lastExit(t.slice(0, split), pre, band);
  const recovered = post.length ? lastExit(t.slice(split), post, band) : null;
  return {
    settling_s: settled,
    tracking_overshoot_pct: (Math.max(0, ...pre) / ref) * 100,
    torque_peak_pct: post.length ? (Math.max(...post.map(Math.abs)) / ref) * 100 : null,
    recovery_s: recovered === null ? null : Math.max(0, recovered - onset),
    final_error_pct: (Math.abs(error[error.length - 1]) / ref) * 100,
    peak_steer_deg: (Math.max(...Array.from(delta, Math.abs)) * 180) / Math.PI,
    initial_steer_step_deg: (Math.abs(delta[0]) * 180) / Math.PI,
    peak_steer_rate_degps: (delta.reduce((m, v, k) => (k ? Math.max(m, Math.abs(v - delta[k - 1])) : m), 0)
      / (t[1] - t[0]) * 180) / Math.PI,
  };
}

/**
 * What an actuator run did, from its metrics. Reaching the reference before the outside moment and recovering
 * after it are separate questions; without a moment there is nothing to recover from.
 */
export function outcome(m, torque) {
  const off = `The yaw rate ends ${m.final_error_pct.toFixed(1)}% from the reference.`;
  if (torque === 0) {
    return m.recovery_s === null
      ? { code: "not_reached", title: "Reference not reached", detail: `${off} No outside moment acts.` }
      : { code: "reached", title: "Reference reached", detail: "No outside moment acts." };
  }
  if (m.recovery_s === null) {
    return { code: "not_recovered", title: "Not recovered within the simulation horizon",
      detail: `${off} Before the outside moment it ${m.settling_s === null ? "had not" : "had"} reached the reference.` };
  }
  if (m.settling_s === null) {
    return { code: "reached_after_push", title: "Reference reached only after the outside moment",
      detail: "It was not reached before the moment acted. The moment turns the car the way that was asked and "
        + "supplies part of the yaw rate, so holding it takes different, here attainable, steering." };
  }
  return { code: "recovered", title: "Reference reached, then recovered",
    detail: "It was reached before the outside moment and again after it." };
}
