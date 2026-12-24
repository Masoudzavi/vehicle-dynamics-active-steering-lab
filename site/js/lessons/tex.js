// A small subset of TeX turned into native MathML, so the lessons need no math library.
const SYMBOLS = { alpha: "α", beta: "β", gamma: "γ", delta: "δ", zeta: "ζ", sigma: "σ", omega: "ω", psi: "ψ",
  lambda: "λ", mu: "μ" };
const OPERATORS = { cdot: "⋅", approx: "≈", ne: "≠", iff: "⟺", pm: "±", le: "≤" };
const NAMES = new Set(["cos", "sin", "atan", "det", "sqrt"]);

export function tex(source) {
  let i = 0;
  const peek = () => source[i];
  const group = () => {
    while (source[i] === " ") i += 1;
    if (source[i] !== "{") return atom();
    i += 1;
    const inner = row("}");
    i += 1;
    return `<mrow>${inner}</mrow>`;
  };
  function command() {
    const name = /^[a-zA-Z]+|^./.exec(source.slice(i))[0];
    i += name.length;
    if (name === "frac") return `<mfrac>${group()}${group()}</mfrac>`;
    if (name === "sqrt") return `<msqrt>${group()}</msqrt>`;
    if (name === "dot") {
      // the dot belongs on the letter, not over the letter and its subscript; ψ is tall and needs room
      const inner = group();
      const indexed = /^<mrow><msub>(<mi>[^<]+<\/mi>)(.*)<\/msub><\/mrow>$/.exec(inner);
      let base = indexed ? indexed[1] : inner;
      if (base.includes("ψ")) base = `<mrow><mspace height="0.95em"/>${base}</mrow>`;
      const dotted = `<mover accent="true">${base}<mo>˙</mo></mover>`;
      return indexed ? `<msub>${dotted}${indexed[2]}</msub>` : dotted;
    }
    if (name === "text") {
      const end = source.indexOf("}", i);
      const text = source.slice(i + 1, end);
      i = end + 1;
      return `<mtext>${text}</mtext>`;
    }
    if (name === "matrix") {
      const end = source.indexOf("}}", i);
      const cells = source.slice(i + 2, end).split(";;").map((line) => `<mtr>${line.split("&")
        .map((cell) => `<mtd>${tex.inner(cell)}</mtd>`).join("")}</mtr>`).join("");
      i = end + 2;
      return `<mrow><mo>[</mo><mtable>${cells}</mtable><mo>]</mo></mrow>`;
    }
    if (name === "quad") return '<mspace width="1.5em"/>';
    if (SYMBOLS[name]) return `<mi>${SYMBOLS[name]}</mi>`;
    if (OPERATORS[name]) return `<mo>${OPERATORS[name]}</mo>`;
    if (NAMES.has(name)) return `<mi>${name}</mi>`;
    throw new SyntaxError(`unknown command \\${name}`);
  }
  function atom() {
    while (source[i] === " ") i += 1;
    const ch = source[i];
    if (ch === "\\") { i += 1; return command(); }
    if (ch === "{") return group();
    const number = /^\d+(\.\d+)?/.exec(source.slice(i));
    if (number) { i += number[0].length; return `<mn>${number[0]}</mn>`; }
    i += 1;
    if (/[a-zA-Z]/.test(ch)) return `<mi>${ch}</mi>`;
    return `<mo>${{ "-": "−", "<": "&lt;", ">": "&gt;" }[ch] ?? ch}</mo>`;
  }
  function row(until) {
    let out = "";
    while (i < source.length && peek() !== until) {
      let base = atom();
      let sub = null;
      let sup = null;
      while (peek() === "_" || peek() === "^") {
        const kind = source[i];
        i += 1;
        if (kind === "_") sub = group();
        else sup = group();
      }
      if (sub && sup) base = `<msubsup>${base}${sub}${sup}</msubsup>`;
      else if (sub) base = `<msub>${base}${sub}</msub>`;
      else if (sup) base = `<msup>${base}${sup}</msup>`;
      out += base;
      while (source[i] === " ") i += 1;
    }
    return out;
  }
  return `<math display="block"><mrow>${row()}</mrow></math>`;
}
tex.inner = (source) => tex(source).replace(/^<math display="block">|<\/math>$/g, "");
