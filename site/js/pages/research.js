import { fail, load, shell } from "../views/shell.js";

shell();

try {
  const entries = await load("gallery");
  const groups = [...new Set(entries.map((e) => e.group))];
  document.getElementById("content").innerHTML = `<h1>Research</h1>
    <p class="lede">What the study found, one figure at a time. Each figure states the settings behind it and offers
      the plotted numbers. All of it comes from a model, not from a test vehicle.</p>
    ${groups.map((group) => `<h2>${group}</h2><div class="gallery">${entries.filter((e) => e.group === group)
    .map((e) => `<figure class="panel" id="${e.key}">
      <h3>${e.title}</h3>
      <a href="gallery/${e.key}.svg" aria-label="Open the figure ${e.title} at full size"><img
        src="gallery/${e.key}.svg" alt="Figure: ${e.title}. The finding and the data follow." loading="lazy"
        width="360" height="${e.key.endsWith("_map") ? 331 : 259}"></a>
      <figcaption><p><strong>${e.finding}</strong></p><p class="note">${e.settings}</p>
        <a class="data" href="gallery/data/${e.key}.csv" download>Download the data (CSV)<span class="hidden">
          for ${e.title}</span></a></figcaption></figure>`).join("")}</div>`).join("")}`;
  // the figures are drawn after loading, so a link to one of them has to be followed here
  if (location.hash.length > 1) document.getElementById(location.hash.slice(1))?.scrollIntoView();
} catch (error) {
  fail(error);
}
