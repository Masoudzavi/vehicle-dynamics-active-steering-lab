// Top view of the path, true to scale in both directions, with the vehicle drawn at sample k.
export function road(canvas, path, k, wheel) {
  const ratio = window.devicePixelRatio || 1;
  const { clientWidth: w, clientHeight: h } = canvas;
  canvas.width = w * ratio;
  canvas.height = h * ratio;
  const g = canvas.getContext("2d");
  g.scale(ratio, ratio);
  const css = getComputedStyle(document.documentElement);
  const colour = (name) => css.getPropertyValue(name).trim();

  const xs = Array.from(path.x);
  const ys = Array.from(path.y);
  const [x0, x1] = [Math.min(...xs), Math.max(...xs)];
  const [y0, y1] = [Math.min(...ys), Math.max(...ys)];
  const scale = Math.min((w - 70) / Math.max(x1 - x0, 1), (h - 70) / Math.max(y1 - y0, 1));
  const px = (x) => w / 2 + (x - (x0 + x1) / 2) * scale;
  const py = (y) => h / 2 - (y - (y0 + y1) / 2) * scale;

  g.strokeStyle = colour("--axis");
  g.setLineDash([6, 6]);
  g.beginPath();
  g.moveTo(px(0), py(0));
  g.lineTo(px(x1), py(0));
  g.stroke();
  g.setLineDash([]);
  g.strokeStyle = colour("--s1");
  g.lineWidth = 2.5;
  g.beginPath();
  xs.forEach((x, i) => (i ? g.lineTo(px(x), py(ys[i])) : g.moveTo(px(x), py(ys[i]))));
  g.stroke();

  // the vehicle symbol is not to scale
  g.save();
  g.translate(px(path.x[k]), py(path.y[k]));
  g.rotate(-path.psi[k]);
  g.fillStyle = colour("--ink");
  g.fillRect(-13, -6, 26, 12);
  g.fillStyle = colour("--s2");
  for (const [x, turn] of [[-9, 0], [9, wheel]]) {
    for (const y of [-8, 8]) {
      g.save();
      g.translate(x, y);
      g.rotate(-turn);
      g.fillRect(-4, -2, 8, 4);
      g.restore();
    }
  }
  g.restore();

  // scale bar
  const metres = [1, 2, 5, 10, 20, 50, 100].find((m) => m * scale > 50) ?? 100;
  g.fillStyle = colour("--ink-2");
  g.fillRect(14, h - 18, metres * scale, 2);
  g.font = "12px ui-monospace, Consolas, monospace";
  g.fillText(`${metres} m`, 14, h - 24);
}
