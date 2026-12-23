import { facts } from "../lessons/facts.js";
import l1 from "../lessons/l1.js";
import l2 from "../lessons/l2.js";
import l3 from "../lessons/l3.js";
import l4 from "../lessons/l4.js";
import l5 from "../lessons/l5.js";
import l6 from "../lessons/l6.js";
import l7 from "../lessons/l7.js";
import l8 from "../lessons/l8.js";
import l9 from "../lessons/l9.js";
import l10 from "../lessons/l10.js";
import l11 from "../lessons/l11.js";
import l12 from "../lessons/l12.js";
import { fail, load, shell } from "../views/shell.js";

const LESSONS = [l1, l2, l3, l4, l5, l6, l7, l8, l9, l10, l11, l12];
const content = document.getElementById("content");
let redraw = () => {};
shell(() => redraw());
window.addEventListener("resize", () => redraw());

function index() {
  content.innerHTML = `<h1>Academy</h1>
    <p class="lede">From the first velocity vector to a verified steering design. Each lesson builds the
      intuition, derives the equations, lets you experiment and ends with exercises.</p>
    <ol class="lessons">${LESSONS.map((l, i) => `<li class="panel"><a href="#l${i + 1}">${l.title}</a>
      <p>${l.summary}</p></li>`).join("")}</ol>`;
  redraw = () => {};
}

async function lesson(number, data, focus) {
  const l = LESSONS[number - 1];
  const f = facts(data);
  const step = (n, text) => (LESSONS[n - 1] ? `<a href="#l${n}">${text}: ${LESSONS[n - 1].title}</a>` : "<span></span>");
  content.innerHTML = `<article class="lesson">
    <p><a href="#">All lessons</a> · Lesson ${number} of 12</p>
    <h1>${l.title}</h1><p class="lede">${l.summary}</p>
    <h2>Intuition</h2>${l.intuition}
    <h2>Derivation</h2><div class="equation">${l.derivation()}</div>
    <h2>Try it</h2>
    <div class="lab"><form class="panel controls" aria-label="Experiment settings"></form><div class="views"></div></div>
    <h2>What to notice</h2>${l.notice(f)}
    <h2>Going further</h2>${l.insight(f)}
    <h2>Common mistakes</h2><ul>${l.mistakes.map((m) => `<li>${m}</li>`).join("")}</ul>
    <h2>Exercises</h2><ol class="exercises">${l.exercises(f).map(([q, a]) => `<li><p>${q}</p>
      <details><summary>Show the solution</summary><p>${a}</p></details></li>`).join("")}</ol>
    <h2>In the code</h2><ul>${l.code.map((c) => `<li><code>${c}</code></li>`).join("")}</ul>
    <p>From the repository, with its requirements installed: <code>python site/examples/${l.example}</code></p><pre><code id="example"></code></pre>
    <h2>Where it comes from</h2><p>${l.source}. The two reports are the author's coursework and are not published
      here; where the work on this site departs from them, the <a href="research.html#errata">errata</a> says why.</p>
    <nav class="pager" aria-label="Lessons">${step(number - 1, "Previous")}${step(number + 1, "Next")}</nav>
  </article>`;
  const box = { controls: content.querySelector(".lab form"), views: content.querySelector(".lab .views") };
  redraw = l.demo(box, data);
  if (focus) {
    const heading = content.querySelector("h1");
    heading.tabIndex = -1;
    heading.focus({ preventScroll: true });
  }
  const source = await fetch(`examples/${l.example}`);
  const code = content.querySelector("#example");
  if (code) code.textContent = source.ok ? await source.text() : `examples/${l.example} could not be loaded.`;
}

try {
  const data = await load("model");
  const route = (event) => {
    const match = /^#l([1-9]\d*)$/.exec(location.hash);
    if (match && LESSONS[match[1] - 1]) lesson(Number(match[1]), data, Boolean(event)).catch(fail);
    else if (location.hash !== "#main") index();
    else if (!content.firstChild) index();
  };
  window.addEventListener("hashchange", (event) => {
    route(event);
    if (location.hash !== "#main") window.scrollTo(0, 0);
  });
  route();
} catch (error) {
  fail(error);
}
