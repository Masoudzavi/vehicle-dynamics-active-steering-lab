// Small dense matrices as arrays of rows. Sizes here never exceed about ten.
export const zeros = (n, m) => Array.from({ length: n }, () => new Array(m).fill(0));
export const identity = (n) => zeros(n, n).map((row, i) => (row[i] = 1, row));
export const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
export const mulVec = (M, x) => M.map((row) => dot(row, x));
export const mul = (A, B) => A.map((row) => B[0].map((_, j) => row.reduce((s, v, k) => s + v * B[k][j], 0)));
export const add = (A, B) => A.map((row, i) => row.map((v, j) => v + B[i][j]));
export const scale = (A, s) => A.map((row) => row.map((v) => v * s));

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
