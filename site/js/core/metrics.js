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
