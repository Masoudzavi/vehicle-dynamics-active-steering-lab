// Header, navigation, theme toggle and data loading shared by every lab.
const PAGES = [["drive.html", "Drive Lab"], ["control.html", "Control Studio"], ["actuator.html", "Actuator"],
  ["estimation.html", "Estimation"], ["robustness.html", "Robustness"],
  ["academy.html", "Academy"], ["research.html", "Research"]];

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
  const current = location.pathname.split("/").pop();
  const header = document.querySelector("header.top");
  const brand = Object.assign(document.createElement("span"), { className: "brand",
    textContent: "Vehicle Dynamics & Active Steering Lab" });
  const button = Object.assign(document.createElement("button"), { type: "button", id: "theme", textContent: "Theme" });
  const nav = document.createElement("nav");
  nav.setAttribute("aria-label", "Laboratories");
  const list = document.createElement("ul");
  for (const [href, name] of PAGES) {
    const item = document.createElement("li");
    const link = document.createElement(href ? "a" : "span");
    link.textContent = name;
    if (href) link.href = href;
    else link.append(Object.assign(document.createElement("small"), { textContent: "planned" }));
    if (href === current) link.setAttribute("aria-current", "page");
    item.append(link);
    list.append(item);
  }
  nav.append(list);
  header.replaceChildren(brand, button, nav);
  button.addEventListener("click", () => {
    const root = document.documentElement;
    const dark = root.dataset.theme ? root.dataset.theme === "dark"
      : !matchMedia("(prefers-color-scheme: light)").matches;
    root.dataset.theme = dark ? "light" : "dark";
    onTheme();
  });
  const current_link = nav.querySelector("[aria-current]");
  if (current_link) nav.scrollLeft = current_link.offsetLeft - nav.offsetLeft - 16;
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
