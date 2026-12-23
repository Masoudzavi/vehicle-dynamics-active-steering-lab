// A plain script, so that it runs even from a file:// address, where the page's modules are blocked.
if (location.protocol === "file:") {
  const box = document.createElement("p");
  box.className = "panel status";
  box.dataset.state = "bad";
  box.textContent = "This page needs a local web server. From the site folder run: python -m http.server, "
    + "then open the address it prints.";
  document.getElementById("main").prepend(box);
}
