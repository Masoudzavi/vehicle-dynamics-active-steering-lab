import { discretise, estimate, record } from "../core/estimate.js";
import { chart } from "../views/plot.js";
import { form, readouts } from "../views/ui.js";
import { estimators } from "./facts.js";
import { outputs, times } from "./parts.js";
import { tex } from "./tex.js";

export default {
  title: "Kalman estimation",
  summary: "Choose the correction gain from how much you trust the model and the sensor.",
  intuition: `<p>If the sensor is noisy, believe the model more. If unknown moments keep shoving the car, believe
    the sensor more. A Kalman filter turns those two statements into a gain, and also says how large its own
    error should be.</p>`,
  derivation: () => `<p>Sample the model and describe what is unknown as noise:</p>
    ${tex("x_{k+1} = A_d x_k + B_d \\delta_k + w_k \\quad y_k = C x_k + n_k")}
    <p>w has covariance Q<sub>d</sub> and n has variance R. Q<sub>d</sub> comes from the intensity of the random
    yaw moment integrated over one sample; it is not the continuous value times the sample time. For any stable
    gain the error covariance satisfies</p>
    ${tex("P = (A_d - L C) P (A_d - L C)^T + Q_d + L R L^T")}
    <p>The gain that makes P smallest solves the Riccati equation</p>
    ${tex("S = C P C^T + R \\quad L = A_d P C^T S^{-1} \\quad P = A_d P A_d^T + Q_d - L S L^T")}
    <p>The continuous form of the same problem is the Kalman–Bucy filter. To compare a Kalman filter with an
    observer fairly, give both the same records and compute both errors under the same noise.</p>`,
  code: ["core/estimate.js: discretise(), kalmanGain(), errorCovariance()",
    "src/vdlab/estimation.py: kalman_gain(), kalman_bucy(), predicted_covariance()"],
  example: "lesson10.py",
  demo(box, data) {
    const [values, one, sweep] = outputs(box, 2);
    const factors = Array.from({ length: 16 }, (_, i) => 0.25 * (i + 1));
    const settings = data.estimation;
    form(box.controls, [
      { id: "sensor", label: "Sensor noise", min: 0.25, max: 4, step: 0.25, value: 1, format: times },
      { id: "process", label: "Random yaw moments", min: 0.25, max: 4, step: 0.25, value: 1, format: times },
      { id: "seed", label: "Noise record", min: 0, max: 20, step: 1, value: 0, format: String },
    ], (u) => {
      const v = data.nominal.v;
      const both = estimators(data, u);
      const truth = record(data.vehicle, v, settings, u);
      const hat = estimate(data.vehicle, v, settings.sample_time, both.kalman.L, truth.delta, truth.y);
      const errors = truth.vy.map((x, k) => x - hat[k][0]);
      const used = errors.filter((_, k) => truth.t[k] >= settings.statistics_from);
      const measured = Math.sqrt(used.reduce((s, x) => s + x * x, 0) / used.length);
      chart(one, { title: "Kalman error in one record", unit: "m/s", t: truth.t,
        series: [{ name: "error", values: errors }] });
      const curves = factors.map((sensor) => estimators(data, { sensor, process: u.process }));
      chart(sweep, { title: "Predicted error against sensor noise", unit: "m/s", t: factors, xName: "sensor",
        xUnit: "×", xLo: 0.25, series: [{ name: "Kalman", values: curves.map((c) => c.kalman.std) },
          { name: "observer", values: curves.map((c) => c.observer.std) }] });
      readouts(values, [
        ["Gain", both.kalman.L.map((x) => x.toFixed(3)).join(", ")],
        ["Predicted error, one sigma [m/s]", both.kalman.std.toFixed(4)],
        ["Measured in this record [m/s]", measured.toFixed(4)],
      ]);
    });
    return () => {};
  },
  notice: (f) => `<p>With the nominal noise the Kalman filter predicts an error of ${f.kalmanStd.toFixed(4)} m/s
    against ${f.observerStd.toFixed(4)} m/s for the observer of lesson 9. That is a statement about the assumed
    noise and a correct model. One record scatters around the prediction, so compare several before concluding
    anything.</p>`,
  insight: () => `<p>If the model were right, the innovation of the Kalman filter would be white
    with zero mean. A lasting mean or a pattern is evidence that the model is wrong, for example that an unknown
    moment is acting. Watching the innovation is often more useful in practice than the covariance, which only
    repeats what was assumed.</p>`,
  source: "Original active steering study, §2.4–2.5 and §2.7",
  mistakes: ["Treating a sensor standard deviation as a variance, or a continuous intensity as a sampled "
      + "covariance.",
    "Judging two estimators from one noise record.",
    "Calling the filter optimal when the noise is not white or the model is wrong."],
  exercises: (f) => [
    ["What gain does the filter choose at the nominal noise levels?",
      `L = [${f.kalmanGain1.toFixed(3)}, ${f.kalmanGain2.toFixed(3)}]. The first entry is negative: a yaw rate `
      + "higher than predicted means the lateral velocity is lower than predicted."],
    ["How much lateral-velocity noise comes from the sensor alone, compared with the observer?",
      `${f.kalmanNoiseStd.toFixed(4)} m/s against ${f.observerNoiseStd.toFixed(4)} m/s.`],
    ["What bias does a steady 1000 N·m moment leave in the filter?",
      `${f.kalmanBias.toFixed(3)} m/s. It is smaller than the observer's, but nothing in the filter's own `
      + "covariance predicts it."],
    ["What happens to the gain as the random yaw moments go to zero?",
      "It goes to zero for a stable car: a perfect model with no disturbance needs no sensor after the start-up "
      + "error has died away."],
  ],
};
