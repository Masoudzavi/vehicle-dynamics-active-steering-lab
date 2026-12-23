import { matrices, poles } from "../core/model.js";
import { singularSpeed } from "../lessons/facts.js";
import { tex } from "../lessons/tex.js";
import { fail, load, shell } from "../views/shell.js";

shell();

const SECTIONS = [["methods", "Methods"], ["findings", "Findings"], ["replay", "Historical replay"],
  ["errata", "Errata"], ["downloads", "Downloads"]];

const table = (caption, head, rows) => `<div class="wide"><table class="text"><caption>${caption}</caption>
  <tr>${head.map((h) => `<th scope="col">${h}</th>`).join("")}</tr>
  ${rows.map((r) => `<tr><th scope="row">${r[0]}</th>${r.slice(1).map((c) => `<td>${c}</td>`).join("")}</tr>`).join("")}
  </table></div>`;

const methods = () => `<h2>Methods</h2>
  <p>A front-steered single-track model at constant forward speed. The state is the lateral velocity
    v<sub>y</sub> and the yaw rate r; the inputs are the front steering angle δ and an outside yaw moment M.</p>
  <div class="equation">${tex("m (\\dot{v_y} + v r) = F_f + F_r \\quad J \\dot{r} = l_f F_f - l_r F_r + M")}
  ${tex("F_f = C_f (\\delta - \\frac{v_y + l_f r}{v}) \\quad F_r = - C_r \\frac{v_y - l_r r}{v}")}</div>
  <p>C<sub>f</sub> and C<sub>r</sub> are the cornering stiffnesses of whole axles. Gains are designed once, at the
    nominal speed and stiffness, and reused unchanged when the car is altered.</p>
  ${table("Controllers", ["Controller", "Law", "Measures"], [
    ["Feedforward", "Reference divided by the steady yaw gain", "nothing"],
    ["Yaw damping", "The original study's yaw-rate gain, reference scaled to the same steady gain", "r"],
    ["State feedback", "Two poles placed, with a prefilter", "v<sub>y</sub>, r"],
    ["Yaw-rate PI", "Proportional gain chosen; integral gain places one pole", "r"],
    ["Integral state feedback", "Three poles placed, integrating the yaw-rate error", "v<sub>y</sub>, r"],
    ["Observer integral", "The same gains on the estimate, integrating the measured error", "r"]])}
  <p><b>Estimators.</b> A Luenberger observer and a steady-state Kalman filter share one predictor form and receive
    the same steering and the same noisy yaw rate. Noise levels are assumptions, not sensor data.</p>
  <p><b>Margins.</b> The loop is broken at the steering actuator. Reference, moment and noise paths come from the
    closed-loop state space.</p>
  <p><b>Actuator.</b> Angle and rate limits are assumed values fixed before the results were produced, with a
    sampled controller and anti-windup.</p>
  <p><b>Checks.</b> The browser code is compared with the Python model, and the committed results are regenerated
    and compared by the test suite. Neither is a comparison with a vehicle.</p>
  <p><b>Limits.</b> Small slip angles, no tire saturation, no roll or load transfer, constant speed. The warning
    thresholds are engineering assumptions, not identified tire data and not safety limits.</p>`;

const findings = (entries) => `<h2>Findings</h2>
  <p>Figures from the corrected study, each with the settings behind it and the plotted numbers.</p>
  ${[...new Set(entries.map((e) => e.group))].map((group) => `<h3>${group}</h3><div class="gallery">${entries
    .filter((e) => e.group === group).map((e) => `<figure class="panel" id="${e.key}">
      <h4>${e.title}</h4>
      <a href="gallery/${e.key}.svg" aria-label="Open the figure ${e.title} at full size"><img
        src="gallery/${e.key}.svg" alt="Figure: ${e.title}. The finding and the data follow." loading="lazy"
        width="360" height="${e.key.endsWith("_map") ? 331 : 259}"></a>
      <figcaption><p><strong>${e.finding}</strong></p><p class="note">${e.settings}</p>
        <a class="data" href="gallery/data/${e.key}.csv" download>Download the data (CSV)<span class="hidden">
          for ${e.title}</span></a></figcaption></figure>`).join("")}</div>`).join("")}`;

const PLOTS = [
  ["s1_a07_vy_dc_gain", "Script 1: steady lateral velocity per radian of steering",
    "The script read the zero crossing as neutral steer. It is not a handling boundary."],
  ["s2_torque", "Script 2: response to a yaw moment",
    "The open-loop comparison in this script does not use matched inputs."],
  ["s4_sensitivity_as_coded_wrong_sign", "Script 4: observer sensitivity as coded",
    "The loop sign is wrong. The curve is kept to show what was computed, not as a property of the design."],
];

function replay(record) {
  const { counts, gates } = record;
  return `<h2>Historical replay</h2>
    <p>The four MATLAB scripts of the original study are reimplemented in Python as written, defects included,
      so that later work can be compared with what was first computed. MATLAB was not run. The only comparison is
      with the values the scripts printed.</p>
    <p>Of ${gates.length} printed values, ${counts.match} match at their printed precision and
      ${counts.grid_difference} differ in the last digits. The differences are attributed to the time grid MATLAB
      uses for step measurements. A single fitted sample spacing reproduces them, which supports that explanation
      but is not a MATLAB run. The third script printed no values to compare.</p>
    <details class="panel"><summary>All printed values</summary>${table("Printed value against replay",
    ["Value", "Printed", "Replay", "Verdict"], gates.map((g) => [`<code>${g.id}</code>`, g.saved.toFixed(g.places),
      g.replay.toFixed(g.places + 1), g.verdict === "match" ? "match" : "grid difference"]))}</details>
    <div class="gallery">${PLOTS.map(([file, title, warning]) => `<figure class="panel historical">
      <h3>${title}</h3><img src="research/plots/${file}.svg" alt="${title}. ${warning}" loading="lazy">
      <figcaption><p><strong>Historical replay.</strong> ${warning}</p></figcaption></figure>`).join("")}</div>`;
}

const GEMINI = `4<br><span class="note">header names Gemini AI as author</span>`;

// The two numbers quoted below, computed from the nominal car rather than typed.
function findingsInModel(model) {
  const { A, B } = matrices(model.vehicle, model.nominal.v);
  const unity = [[A[0][0] - B[0], A[0][1]], [A[1][0] - B[1], A[1][1]]];
  return { singular: singularSpeed(model.vehicle), unityPole: Math.max(...poles(unity).map((z) => z.re)),
    speed: model.nominal.v };
}

const errata = (found, record) => `<h2>Errata</h2>
  <p>Historical corrections: where the verified work departs from the original scripts and reports. The replay keeps each
    them so that it can be inspected.</p>
  ${table("Original study", ["Script", "What it did", "Why it matters", "Corrected work"], [
    ["1", "Called the zero of the lateral-velocity gain neutral steer",
      "Handling balance follows from the understeer gradient, not from that zero", "Reports the two separately"],
    ["1", "Estimated overshoot and settling from a second-order formula",
      "The response has a zero, which the formula ignores", "Measures them on the simulated response"],
    ["1", "Reported a closed-loop damping that saturates at one",
      "The value stops describing the response once the poles are real", "Reports poles and step measures"],
    ["1, report", "Gave a reachability determinant that is wrong",
      `It hides that the steering cannot reach both states at ${found.singular.toFixed(3)} m/s`,
      "Uses the correct determinant, a rank test and a scaled Gramian"],
    ["1, report", "Stated that unity feedback on lateral velocity is stable",
      `At ${found.speed} m/s that loop has a pole at +${found.unityPole.toFixed(2)}`,
      "Computes the closed-loop poles"],
    ["2", "Counted settling at the first entry into the band", "The response can leave the band again",
      "Uses the last exit from the band"],
    ["2", "Compared open and closed loop with unmatched inputs", "The difference mixes two effects",
      "Gives every controller the same reference and moment"],
    ["2", "Quoted margins of an approximate loop", "They do not belong to the implemented controller",
      "Computes margins of the actual loop at the actuator"],
    ["3", "Steered front and rear wheels, with a reference far outside the model",
      "It answers a different problem, beyond where the model holds", "Front steering only, small reference"],
    ["3", "Tested the estimator where its error is zero by construction", "The test cannot fail",
      "Uses noise, unknown moments and wrong initial states"],
    ["3", "Ran a noisy helper that diverges with the saved gain and sign", "Its output is not a valid estimate",
      "One predictor form, checked for stability"],
    ["3", `Scaled the disturbance by ${record.s3_disturbance_scale} to match the peaks of a reference plot`,
      "The input was tuned to a picture, not taken from a physical case", "States the yaw moment in N m"],
    ["3, report", "Showed a bounded noisy-observer figure", "The saved code diverges and cannot produce it",
      "The figure and the claim are not reused"],
    [GEMINI, "Gave the observer the true disturbance", "A real observer does not know it",
      "Treats the moment as unknown and reports the bias"],
    [GEMINI, "Printed a recovery time of zero", "The measure did not measure recovery",
      "Measures the return into the band"],
    [GEMINI, "Computed observer sensitivity with the wrong loop sign", "The curve is not the sensitivity of the loop",
      "Derives the return ratio of the implemented loop"]])}`;

const downloads = (record) => `<h2>Downloads</h2>
  <p>Plain CSV, JSON and YAML files. Long replay series keep every k-th sample; the stride of each is listed in
    <code>replay_index.json</code>. Files with <code>unverified_noise</code> in their name use random numbers that
    could not be matched to MATLAB's. Each figure above also has its own data file.</p>
  ${record.groups.map((g) => `<details class="panel"><summary>${g.title} (${g.files.length} files)</summary>
    <ul class="files">${g.files.map((f) => `<li><a href="${f.href}" download>${f.name}</a>
      <span class="note">${f.kb} kB</span></li>`).join("")}</ul></details>`).join("")}`;

try {
  const [entries, record, model] = await Promise.all([load("gallery"), load("research"), load("model")]);
  const parts = { methods: methods(), findings: findings(entries), replay: replay(record), errata: errata(findingsInModel(model), record),
    downloads: downloads(record) };
  document.getElementById("content").innerHTML = `<h1>Research</h1>
    <p class="lede">Methods, findings, historical corrections and the numbers behind them. All of it comes from a
      model, not from a test vehicle.</p>
    <p class="note">This project builds on two studies from an MSc in Mechatronics Engineering at the University of
      Rome Tor Vergata; the 2026 development checks and extends them.</p>
    <nav aria-label="On this page"><p class="go">${SECTIONS.map(([id, name]) => `<a href="#${id}">${name}</a>`)
    .join("")}</p></nav>
    ${SECTIONS.map(([id]) => `<section class="hub" id="${id}">${parts[id]}</section>`).join("")}`;
  // the page is drawn after loading, so a link to a part of it has to be followed here
  if (location.hash.length > 1) document.getElementById(location.hash.slice(1))?.scrollIntoView();
} catch (error) {
  fail(error);
}
