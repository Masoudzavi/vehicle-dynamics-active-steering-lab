// Header, navigation, theme toggle and data loading shared by every lab.
const PAGES = [["index.html", "Overview"], ["drive.html", "Drive Lab"], ["control.html", "Control Studio"],
  ["academy.html", "Academy"], ["research.html", "Research"]];
// further studies that belong to the Control Studio
const STUDIO = [["actuator.html", "Actuator limits"], ["estimation.html", "Estimation"],
  ["robustness.html", "Robustness"]];

function navigation(label, pages, current, parent) {
  const nav = document.createElement("nav");
  nav.setAttribute("aria-label", label);
  const list = document.createElement("ul");
  for (const [href, name] of pages) {
    const item = document.createElement("li");
    const link = Object.assign(document.createElement("a"), { href, textContent: name });
    if (href === current) link.setAttribute("aria-current", "page");
    else if (href === parent) link.setAttribute("aria-current", "true");
    item.append(link);
    list.append(item);
  }
  nav.append(list);
  return nav;
}

// A box that scrolls must take focus, or a keyboard user cannot see the rest of it.
function reachScrollers() {
  let queued = false;
  const mark = () => {
    queued = false;
    for (const box of document.querySelectorAll(".scroll, .wide, .equation, pre")) {
      if (box.scrollWidth > box.clientWidth + 1 || box.scrollHeight > box.clientHeight + 1) box.tabIndex = 0;
      else box.removeAttribute("tabindex");
    }
  };
  const queue = () => {
    if (queued) return;
    queued = true;
    setTimeout(mark, 50);
  };
  new MutationObserver(queue).observe(document.getElementById("main"), { childList: true, subtree: true });
  window.addEventListener("resize", queue);
  document.addEventListener("toggle", queue, true);
  queue();
}

export function shell(onTheme = () => {}) {
  reachScrollers();
  const current = location.pathname.split("/").pop() || "index.html";
  const header = document.querySelector("header.top");
  const brand = Object.assign(document.createElement("span"), { className: "brand",
    textContent: "Vehicle Dynamics & Active Steering Lab" });
  const button = Object.assign(document.createElement("button"), { type: "button", id: "theme", textContent: "Theme" });
  const inStudio = STUDIO.some(([href]) => href === current);
  const navs = [navigation("Main", PAGES, current, inStudio ? PAGES[2][0] : null)];
  if (inStudio || current === PAGES[2][0]) {
    const studio = navigation("Control Studio", [[PAGES[2][0], "Controllers"], ...STUDIO], current);
    studio.className = "studio";
    navs.push(studio);
  }
  header.replaceChildren(brand, button, ...navs);
  button.addEventListener("click", () => {
    const root = document.documentElement;
    const dark = root.dataset.theme ? root.dataset.theme === "dark"
      : !matchMedia("(prefers-color-scheme: light)").matches;
    root.dataset.theme = dark ? "light" : "dark";
    onTheme();
  });
  for (const nav of navs) {
    const link = nav.querySelector("[aria-current]");
    if (link) nav.scrollLeft = link.offsetLeft - nav.offsetLeft - 16;
  }
}

export async function load(name) {
  const response = await fetch(`data/${name}.json`);
  if (!response.ok) throw new Error(`data/${name}.json: ${response.status}`);
  return response.json();
}

export function fail(error) {
  const box = document.getElementById("error");
  box.hidden = false;
  box.textContent = `The page could not start (${error.message}). Serve the site folder over HTTP; opening the file `
    + "directly does not work.";
}
