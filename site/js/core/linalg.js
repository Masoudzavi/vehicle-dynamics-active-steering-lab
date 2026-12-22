// Small dense matrices as arrays of rows. Sizes here never exceed about ten.
export const zeros = (n, m) => Array.from({ length: n }, () => new Array(m).fill(0));
export const identity = (n) => zeros(n, n).map((row, i) => (row[i] = 1, row));
export const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
export const mulVec = (M, x) => M.map((row) => dot(row, x));
export const mul = (A, B) => A.map((row) => B[0].map((_, j) => row.reduce((s, v, k) => s + v * B[k][j], 0)));
export const add = (A, B) => A.map((row, i) => row.map((v, j) => v + B[i][j]));
export const scale = (A, s) => A.map((row) => row.map((v) => v * s));

export const transpose = (A) => A[0].map((_, j) => A.map((row) => row[j]));

/** Solve M x = b by elimination with partial pivoting. */
export function solve(M, b) {
  const n = b.length;
  const a = M.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c += 1) {
    let pivot = c;
    for (let r = c + 1; r < n; r += 1) if (Math.abs(a[r][c]) > Math.abs(a[pivot][c])) pivot = r;
    [a[c], a[pivot]] = [a[pivot], a[c]];
    if (a[c][c] === 0) throw new RangeError("singular system");
    for (let r = c + 1; r < n; r += 1) {
      const f = a[r][c] / a[c][c];
      for (let k = c; k <= n; k += 1) a[r][k] -= f * a[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r -= 1) {
    x[r] = (a[r][n] - a[r].slice(r + 1, n).reduce((s, v, k) => s + v * x[r + 1 + k], 0)) / a[r][r];
  }
  return x;
}

/** Single-input pole placement (Ackermann) for real poles. */
export function placeReal(A, b, poles) {
  const n = b.length;
  const columns = [b];
  for (let k = 1; k < n; k += 1) columns.push(mulVec(A, columns[k - 1]));
  let phi = identity(n);
  for (const p of poles) phi = mul(phi, add(A, scale(identity(n), -p)));
  // columns are the rows of the transposed reachability matrix
  const last = solve(columns, new Array(n).fill(0).map((_, i) => (i === n - 1 ? 1 : 0)));
  return transpose(phi).map((column) => dot(last, column));
}

/** log(spectral radius) / h of a discrete matrix, by repeated squaring with rescaling. */
export function growthRate(Ad, h, squarings = 32) {
  let M = Ad;
  let logScale = 0;
  for (let k = 0; k < squarings; k += 1) {
    const size = Math.max(...M.flat().map(Math.abs));
    M = scale(M, 1 / size);
    M = mul(M, M);
    logScale = 2 * (logScale + Math.log(size));
  }
  return (logScale + Math.log(Math.max(...M.flat().map(Math.abs)))) / 2 ** squarings / h;
}

/** Matrix exponential by scaling and squaring with a Taylor series. */
export function expm(M) {
  const norm = Math.max(0, ...M.map((row) => row.reduce((s, v) => s + Math.abs(v), 0)));
  const squarings = norm > 0.5 ? Math.ceil(Math.log2(norm / 0.5)) : 0;
  const A = scale(M, 2 ** -squarings);
  let term = identity(M.length);
  let sum = identity(M.length);
  for (let k = 1; k <= 16; k += 1) {
    term = scale(mul(term, A), 1 / k);
    sum = add(sum, term);
  }
  for (let k = 0; k < squarings; k += 1) sum = mul(sum, sum);
  return sum;
}

/** Exact discretisation of x' = Ax + Bu for u held over h. B has one column per input. */
export function zoh(A, B, h) {
  const n = A.length;
  const m = B[0].length;
  const block = zeros(n + m, n + m);
  for (let i = 0; i < n; i += 1) {
    for (let j = 0; j < n; j += 1) block[i][j] = A[i][j] * h;
    for (let j = 0; j < m; j += 1) block[i][n + j] = B[i][j] * h;
  }
  const E = expm(block);
  return { Ad: E.slice(0, n).map((r) => r.slice(0, n)), Bd: E.slice(0, n).map((r) => r.slice(n)) };
}
