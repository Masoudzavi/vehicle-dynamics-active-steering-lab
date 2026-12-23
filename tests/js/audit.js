// Runs inside the page. Returns one line per problem found.
export async function audit() {
  for (const img of document.images) { img.loading = "eager"; await img.decode().catch(() => {}); }
  const found = [];
  const root = document.documentElement;
  const shown = (el) => {
    const box = el.getBoundingClientRect();
    const style = getComputedStyle(el);
    return box.width > 1 && box.height > 1 && style.visibility !== "hidden" && box.right > 0;
  };
  const label = (el) => `${el.tagName.toLowerCase()}${el.id ? `#${el.id}` : ""} "${(el.textContent || "").trim().slice(0, 30)}"`;

  if (root.scrollWidth - root.clientWidth > 0) found.push(`overflow of ${root.scrollWidth - root.clientWidth}px`);

  const channels = (colour) => {
    const n = (colour.match(/-?[\d.]+(e-?\d+)?/g) || []).map(Number);
    const scale = colour.startsWith("color(") ? 255 : 1;
    return [n[0] * scale, n[1] * scale, n[2] * scale, n.length > 3 ? n[3] : 1];
  };
  const luminance = ([r, g, b]) => [r, g, b].map((c) => c / 255).map((c) => (c <= 0.04045 ? c / 12.92
    : ((c + 0.055) / 1.055) ** 2.4)).reduce((s, c, i) => s + c * [0.2126, 0.7152, 0.0722][i], 0);
  const background = (el) => {
    for (let node = el; node; node = node.parentElement) {
      const c = channels(getComputedStyle(node).backgroundColor);
      if (c[3] > 0.5) return c;
    }
    return channels(getComputedStyle(document.body).backgroundColor);
  };
  for (const el of document.body.querySelectorAll("*")) {
    if (el.closest(".skip, .hidden, title, desc, script, style") || !shown(el)) continue;
    if (![...el.childNodes].some((n) => n.nodeType === 3 && n.textContent.trim())) continue;
    const style = getComputedStyle(el);
    const svg = el instanceof SVGElement;
    const [a, b] = [luminance(channels(svg ? style.fill : style.color)), luminance(background(el))];
    const ratio = (Math.max(a, b) + 0.05) / (Math.min(a, b) + 0.05);
    const size = parseFloat(style.fontSize);
    const need = size >= 24 || (size >= 18.66 && Number(style.fontWeight) >= 700) ? 3 : 4.5;
    if (ratio < need) found.push(`contrast ${ratio.toFixed(2)} on ${label(el)}`);
  }

  for (const el of document.querySelectorAll("a[href], button, input, select, summary")) {
    if (el.classList.contains("skip") || !shown(el)) continue;
    const name = el.getAttribute("aria-label") || el.labels?.[0]?.textContent || el.textContent
      || el.querySelector("img")?.alt;
    if (!name?.trim()) found.push(`unnamed ${label(el)}`);
    // links inside running text are exempt; everything else is a 44 px target
    if (el.tagName === "A" && el.parentElement.closest("p, li, td, footer, dd")
      && getComputedStyle(el).display === "inline") continue;
    const target = el.type === "checkbox" ? el.closest("label") ?? el : el;
    if (target.getBoundingClientRect().height < 43.5) found.push(`target ${Math.round(target.getBoundingClientRect().height)}px: ${label(el)}`);
  }

  const ids = [...document.querySelectorAll("[id]")].map((el) => el.id);
  for (const id of new Set(ids.filter((x, i) => ids.indexOf(x) !== i))) found.push(`duplicate id ${id}`);

  let level = 0;
  for (const h of document.querySelectorAll("h1, h2, h3, h4, h5, h6")) {
    const next = Number(h.tagName[1]);
    if (shown(h) && level && next > level + 1) found.push(`heading jumps from ${level} to ${next}: ${label(h)}`);
    if (shown(h)) level = next;
  }
  if (document.querySelectorAll("h1").length !== 1) found.push("not exactly one h1");

  for (const box of document.querySelectorAll(".scroll, .wide, .equation, pre")) {
    const scrolls = box.scrollWidth > box.clientWidth + 1 || box.scrollHeight > box.clientHeight + 1;
    if (shown(box) && scrolls && box.tabIndex < 0) found.push(`scroll box not reachable: ${label(box)}`);
  }
  for (const img of document.images) if (!img.naturalWidth) found.push(`broken image ${img.src}`);
  if (/\bNaN\b|\bundefined\b/.test(document.getElementById("main").innerText)) found.push("not a number shown");
  return found;
}
