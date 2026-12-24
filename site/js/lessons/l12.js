import { abscissa, suite } from "../core/control.js";
import { matrices } from "../core/model.js";
import { locus } from "../views/locus.js";
import { chart } from "../views/plot.js";
import { DEG, form, readouts } from "../views/ui.js";
import { loopGain, margins } from "./facts.js";
import { outputs, speed, times } from "./parts.js";
import { tex } from "./tex.js";

export default {
  title: "Robustness and engineering verification",
  summary: "Ask how wrong the model may be, and how you would know that your own results are right.",
  intuition: `<p>A design is computed for one car and used on many. Two questions remain after it works in
    simulation. How far can the car differ before it fails? And what evidence shows that the simulation itself is
    correct?</p>`,
  derivation: () => `<p>Break the loop at the steering input and follow a signal once around it. That gives the
    return ratio L(s). The <b>sensitivity</b></p>
    ${tex("S(s) = \\frac{1}{1 + L(s)}")}
    <p>says how much feedback shrinks (|S| below one) or amplifies (above one) a disturbance at that frequency.
    Its largest value is large when the Nyquist curve of L passes close to −1. The <b>phase margin</b> is the
    extra lag the loop tolerates where |L| = 1, and dividing it by that frequency gives the <b>delay
    margin</b>.</p>
    <p>Margins describe small changes at one point of the loop. Changes of speed, mass or tires must be tested
    directly, by moving them and checking the closed-loop poles.</p>`,
  code: ["js/lessons/facts.js: loopGain(), margins(), stabilityLimit()", "src/vdlab/loops.py: return_ratio(), analyse()",
    "src/vdlab/robustness.py", "tests/", "docs/REPLAY.md"],
  example: "lesson12.py",
  demo(box, data) {
    const [values, sensitivity, plane] = outputs(box, 2);
    const controller = suite(data).integral_state_feedback;
    form(box.controls, [speed(data.nominal.v),
      { id: "rear", label: "Rear tire stiffness", min: 0.3, max: 1.3, step: 0.05, value: 1, format: times }], (u) => {
      const p = { ...data.vehicle, cr: data.vehicle.cr * u.rear };
      if (abscissa(p, u.v, 1, controller) >= 0) {
        readouts(values, [["Loop", "unstable"]]);
        sensitivity.textContent = "Margins mean nothing for an unstable loop.";
        plane.textContent = "";
        return;
      }
      const system = matrices(p, u.v);
      const m = margins(system, data.design.K);
      const hertz = Array.from({ length: 200 }, (_, i) => 0.05 + i * 0.1);
      chart(sensitivity, { title: "Sensitivity", unit: "gain", t: hertz, xName: "frequency", xUnit: "Hz", reference: 1,
        series: [{ name: "|S|", values: hertz.map((f) => {
          const [re, im] = loopGain(system, data.design.K, 2 * Math.PI * f);
          return 1 / Math.hypot(1 + re, im);
        }) }] });
      const points = Array.from({ length: 300 }, (_, i) => loopGain(system, data.design.K, 4 * 1.022 ** i))
        .filter(([re, im]) => Math.hypot(re, im) <= 3);
      locus(plane, { title: "Nyquist curve near −1", series: [{ name: "L(jω) where |L| is at most 3", points }],
        marks: [{ at: [-1, 0], label: "−1" }] });
      readouts(values, [
        ["Phase margin [°]", m.phase === null ? "none" : m.phase.toFixed(1)],
        ["Delay margin [ms]", m.delay === null ? "none" : (1000 * m.delay).toFixed(1)],
        ["Peak sensitivity", m.peak.toFixed(2)],
      ]);
    });
    return () => {};
  },
  notice: (f) => `<p>The nominal loop has a phase margin of ${f.phaseMarginDeg.toFixed(1)}° and tolerates
    ${f.delayMarginMs.toFixed(0)} ms of delay. A different fixed design, plain state feedback, is comfortable
    here and yet unstable above ${f.speedLimit.toFixed(1)} m/s. A good margin at one operating point says nothing
    about another.</p>
    <p>At the nominal point the sensitivity of this loop stays below one at every frequency, so it amplifies no
    disturbance entering at the steering. That belongs to this design with ideal measurements; do not expect it
    of every controller.</p>
    <p>Running a calculation again does not reveal an error built into it. Independent checks look for these: a
    zero of the lateral-velocity response read as a handling boundary, overshoot taken from a formula that ignores
    the zero, comparisons between unmatched systems, an estimator tested where its error must be zero, and an
    observer handed the disturbance it has to cope with. The historical replay keeps the original calculations,
    labelled; the verified model corrects them.</p>`,
  insight: () => `<p>Sweeps and random samples show how often a design fails among the cases tried.
    They cannot show that no worse case exists. Methods for structured uncertainty, such as the structured
    singular value, give guarantees for a stated uncertainty set; this project samples and does not prove.</p>`,
  source: "Original active steering study, §1.8 and §3.5–3.6",
  mistakes: ["Reporting a margin from a simplified loop as if it belonged to the implemented one.",
    "Calling a simulation validated because it agrees with itself. Agreement with an independent calculation is "
      + "stronger, and only a measurement on a vehicle tests the model.",
    "Tuning until the plot looks good and then presenting the tuning cases as evidence."],
  exercises: (f) => [
    ["What delay margin does the integral state-feedback loop have at 30 m/s?",
      `The phase margin is ${f.phaseMarginDeg.toFixed(1)}°; divided by the crossover frequency this is `
      + `${f.delayMarginMs.toFixed(1)} ms.`],
    ["Up to which speed does the plain state-feedback design stay stable?",
      `${f.speedLimit.toFixed(1)} m/s. The gains were computed at 30 m/s and never changed.`],
    ["Reproduce it: run the whole study into a new folder and compare with the committed results.",
      "Run <code>python scripts/run.py --out reproduced</code> and then the test suite. It takes several minutes. "
      + "The tests compare numbers, and report anything they could not check as skipped, not as passed."],
    ["Name one thing no test in this repository can show.",
      "That the linear model predicts a real car. That needs measured data from a vehicle, which this project "
      + "does not have."],
  ],
};
