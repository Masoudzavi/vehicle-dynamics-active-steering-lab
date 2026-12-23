import { discretise, estimate, luenbergerGain, record } from "../core/estimate.js";
import { chart } from "../views/plot.js";
import { form, readouts } from "../views/ui.js";
import { estimators } from "./facts.js";
import { outputs } from "./parts.js";
import { tex } from "./tex.js";

export default {
  title: "Luenberger state estimation",
  summary: "Run the model beside the car and correct it with what the one sensor says.",
  intuition: `<p>Lateral velocity is hard to measure. So run a copy of the model on the same steering angle. Left
    alone, the copy drifts from the car. Compare its yaw rate with the measured one and nudge both of its states
    by the difference. That difference is the <em>innovation</em>.</p>`,
  derivation: () => `${tex("\\dot{x} = A x + B \\delta + E M \\quad y = C x + n")}
    ${tex("\\dot{h} = A h + B \\delta + L (y - C h)")}
    <p>Here h is the estimate, M an outside yaw moment and n sensor noise. Subtracting gives the error e = x − h:</p>
    ${tex("\\dot{e} = (A - L C) e + E M - L n")}
    <p>The steering has dropped out. Observability (lesson 3) lets us choose L so that the two eigenvalues of
    A − LC are wherever we like: that is <b>pole placement</b>. Two other terms remain. The moment M, which the
    observer does not know about, leaves a constant <em>bias</em>. The noise n passes through L. A sampled
    observer works the same way with poles z = exp(s T<sub>s</sub>).</p>`,
  code: ["core/estimate.js: luenbergerGain(), estimate(), torqueBias()",
    "src/vdlab/estimation.py: luenberger_gain()"],
  example: "lesson9.py",
  demo(box, data) {
    const [values, error, bias, noise] = outputs(box, 3);
    const speeds = Array.from({ length: 39 }, (_, i) => 0.1 + i * 0.05);
    const sweep = speeds.map((speedUp) => estimators(data, { speedUp }).observer);
    const settings = { ...data.estimation, horizon: 2, initial_r: 0, torque_step_time: 1 };
    form(box.controls, [
      { id: "speedUp", label: "Observer speed", min: 0.1, max: 2, step: 0.05, value: 1, format: (x) => `× ${x.toFixed(2)}` },
      { id: "initialVy", label: "Starting error", min: -1, max: 1, step: 0.1, value: 0.5, format: (x) => `${x.toFixed(1)} m/s` },
      { id: "torque", label: "Yaw moment from 1 s", min: 0, max: 2000, step: 100, value: data.experiment.torque,
        format: (x) => `${x} N·m` },
    ], (u) => {
      const v = data.nominal.v;
      const Ts = settings.sample_time;
      const { Ad } = discretise(data.vehicle, v, 1, Ts, 0);
      const L = luenbergerGain(Ad, Ts, data.observer_poles.map((s) => s * u.speedUp));
      const truth = record(data.vehicle, v, settings, { sensor: 0, process: 0, torque: u.torque, initialVy: u.initialVy });
      const hat = estimate(data.vehicle, v, Ts, L, truth.delta, truth.y);
      chart(error, { title: "Error in lateral velocity, no noise", unit: "m/s", t: truth.t,
        series: [{ name: "error", values: truth.vy.map((x, k) => x - hat[k][0]) }] });
      const scale = u.torque / data.experiment.torque;
      chart(bias, { title: "Bias from the moment, against observer speed", unit: "m/s", t: speeds, xName: "speed",
        xUnit: "×", xLo: 0.1, series: [{ name: "bias", values: sweep.map((s) => s.bias * scale) }] });
      chart(noise, { title: "Noise passed to the estimate, one sigma", unit: "m/s", t: speeds, xName: "speed",
        xUnit: "×", xLo: 0.1, series: [{ name: "noise", values: sweep.map((s) => s.noiseStd) }] });
      const now = estimators(data, { speedUp: u.speedUp }).observer;
      readouts(values, [
        ["Bias [m/s]", (now.bias * scale).toFixed(3)],
        ["Noise, one sigma [m/s]", now.noiseStd.toFixed(4)],
      ]);
    });
    return () => {};
  },
  notice: () => `<p>A faster observer forgets a wrong start sooner. It does not remove the bias from an outside
    moment, and it passes more noise. No choice of pole speed is best at all three, which is why the pole speed
    is a design decision and not a setting to push to the limit.</p>`,
  insight: () => `<p>The bias can be removed by estimating the moment too: add it as a third state
    that is assumed constant. That larger system is still observable from the yaw rate here, so the observer can
    find all three. The price is another state to tune and more noise in the estimates. This project does not
    build it; it is the natural next step.</p>`,
  source: "Original active steering study, §2.1–2.3 and §2.10",
  mistakes: ["Getting the sign of the innovation term wrong. The error then grows instead of decaying.",
    "Testing an estimator with the same initial state as the plant and no disturbance. The error is zero by "
      + "construction and proves nothing.",
    "Expecting faster poles to fix a model error."],
  exercises: (f) => [
    ["With a 10 ms sample time, where do continuous poles at −50 and −60 land?",
      `z = exp(s T<sub>s</sub>): ${f.sampledPole1.toFixed(3)} and ${f.sampledPole2.toFixed(3)}.`],
    ["What bias in lateral velocity does a 1000 N·m moment leave in that observer?",
      `Solve e = (A<sub>d</sub> − LC) e + G<sub>d</sub> M for e. The first component is ${f.observerBias.toFixed(3)} m/s.`],
    ["How much of the sensor noise reaches the lateral-velocity estimate?",
      `One sigma of ${f.observerNoiseStd.toFixed(4)} m/s for the nominal sensor, from the noise-only error covariance.`],
    ["Why does the steering angle not appear in the error equation?",
      "The car and the observer receive the same steering through the same matrix B, so it cancels in the difference. "
      + "This needs the observer to be told the angle actually applied."],
  ],
};
