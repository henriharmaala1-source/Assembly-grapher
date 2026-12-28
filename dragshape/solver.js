// Drag of a smooth round (axisymmetric) body flying straight, in milliseconds.
// 1. Potential flow: source rings on the surface (Hess & Smith).  2. Turbulent boundary layer along it (momentum integral with Head's entrainment and
// Ludwieg-Tillmann friction).  3. Total drag from the momentum left in the wake (Squire-Young).  Lengths in m, speeds in m/s. Drag area = drag / (0.5 rho U^2).
(function (root) {
'use strict';
const G8x = [0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363], G8w = [0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
const GX = [...G8x.map(v => -v).reverse(), ...G8x], GW = [...G8w.slice().reverse(), ...G8w];
function ellip(m) {                                              // complete elliptic integrals K and E, parameter m = k^2
  let a = 1, b = Math.sqrt(1 - m), c2 = m, s = 0, p = 1; for (let i = 0; i < 12; i++) { s += p * c2; if (c2 < 1e-15) break; const an = (a + b) / 2, c = (a - b) / 2; b = Math.sqrt(a * b); a = an; c2 = c * c; p *= 2; }
  const K = Math.PI / (2 * a); return [K, K * (1 - s / 2)];
}
function ring(x, r, xs, rs) {                                    // velocity at (x, r) of a unit-strength source ring at (xs, rs)
  const dx = x - xs, A = (r + rs) ** 2 + dx * dx, B = (r - rs) ** 2 + dx * dx, m = Math.min(4 * r * rs / A, 1 - 1e-14), [K, E] = ellip(m), sA = Math.sqrt(A);
  return [4 * rs * dx * E / (sA * B), 2 * rs / (r * sA) * (K + (r * r - rs * rs - dx * dx) / B * E)];
}
function resample(x, r, n) {                                     // n panels, finer at both tips and where the outline bends
  const N = x.length, s = [0]; for (let i = 1; i < N; i++) s.push(s[i - 1] + Math.hypot(x[i] - x[i - 1], r[i] - r[i - 1])); const S = s[N - 1], X = [], R = []; let j = 0;
  for (let i = 0; i <= n; i++) { const u = i / n, t = S * (.45 * u + .55 * (1 - Math.cos(Math.PI * u)) / 2); while (j < N - 2 && s[j + 1] < t) j++; const f = Math.min(Math.max((t - s[j]) / (s[j + 1] - s[j] || 1), 0), 1); X.push(x[j] + f * (x[j + 1] - x[j])); R.push(r[j] + f * (r[j + 1] - r[j])); }
  R[0] = R[n] = 0; return [X, R];
}
function solveLU(A, b, n) {
  for (let k = 0; k < n; k++) { let p = k; for (let i = k + 1; i < n; i++) if (Math.abs(A[i][k]) > Math.abs(A[p][k])) p = i; if (p !== k) { [A[k], A[p]] = [A[p], A[k]]; [b[k], b[p]] = [b[p], b[k]]; }
    const Ak = A[k]; for (let i = k + 1; i < n; i++) { const Ai = A[i], f = Ai[k] / Ak[k]; if (f) { for (let j = k + 1; j < n; j++) Ai[j] -= f * Ak[j]; b[i] -= f * b[k]; } } }
  for (let i = n - 1; i >= 0; i--) { let t = b[i]; for (let j = i + 1; j < n; j++) t -= A[i][j] * b[j]; b[i] = t / A[i][i]; } return b;
}
function potential(X, R) {                                       // surface speed / flight speed at panel centres
  const n = X.length - 1, xc = [], rc = [], tx = [], tr = [], L = [], A = [], T = [];
  for (let i = 0; i < n; i++) { const dx = X[i + 1] - X[i], dr = R[i + 1] - R[i], l = Math.hypot(dx, dr); xc.push((X[i] + X[i + 1]) / 2); rc.push((R[i] + R[i + 1]) / 2); tx.push(dx / l); tr.push(dr / l); L.push(l); }
  for (let i = 0; i < n; i++) { const a = new Float64Array(n), t = new Float64Array(n), nx = -tr[i], nr = tx[i];
    for (let j = 0; j < n; j++) { let u = 0, v = 0; const h = L[j] / 2, d = Math.hypot(xc[i] - xc[j], rc[i] - rc[j]) / L[j];
      if (i === j) for (let k = 0; k < 8; k++) { const q = (GX[k] + 1) / 2, e = q * q * q, w = 1.5 * q * q * GW[k] * h;      // graded towards the centre; the 1/distance part cancels by symmetry
          for (const sg of [-1, 1]) { const [p, o] = ring(xc[i], rc[i], xc[j] + sg * e * h * tx[j], rc[j] + sg * e * h * tr[j]); u += w * p; v += w * o; } }
      else if (d > 6) { const [p, o] = ring(xc[i], rc[i], xc[j], rc[j]); u = p * L[j]; v = o * L[j]; }
      else { const m = d < 1.5 ? 3 : 1; for (let q = 0; q < m; q++) for (let k = 0; k < 8; k++) { const e = ((GX[k] + 1 + 2 * q) / m - 1) * h, [p, o] = ring(xc[i], rc[i], xc[j] + e * tx[j], rc[j] + e * tr[j]), w = GW[k] * h / m; u += w * p; v += w * o; } }
      a[j] = u * nx + v * nr + (i === j ? 2 * Math.PI : 0); t[j] = u * tx[i] + v * tr[i]; }
    A.push(a); T.push(t); }
  const s = solveLU(A, tr.slice(), n), V = []; for (let i = 0; i < n; i++) { let q = tx[i]; for (let j = 0; j < n; j++) q += T[i][j] * s[j]; V.push(q); }      // onset flow along x has normal part -tr, which the sources cancel
  return { V, xc, rc, L, tx, tr };
}
const H1of = H => H <= 1.6 ? .8234 * Math.pow(Math.max(H - 1.1, 1e-3), -1.287) + 3.3 : 1.5501 * Math.pow(H - .6778, -3.064) + 3.3;
const Hof = h => h >= 5.3 ? 1.1 + Math.pow((h - 3.3) / .8234, -1 / 1.287) : .6778 + Math.pow(Math.max(h - 3.3, .02) / 1.5501, -1 / 3.064);
const cfLT = (H, Rt) => .246 * Math.pow(10, -.678 * H) * Math.pow(Math.max(Rt, 60), -.268);
const DEF = { n: 90, kThick: .6, cfK: .94, sEnd: .94, Hsep: 2.4 };
function layer(p, U, nu, o) {                                    // boundary layer from nose to tail, turbulent from the start (rough printed skin)
  const n = p.V.length, s = [], out = { th: [], H: [], cf: [], Th: [] }; let S = 0; for (let i = 0; i < n; i++) { s.push(S + p.L[i] / 2); S += p.L[i]; }
  let i0 = 0; while (i0 < n - 5 && p.rc[i0] < .02 * Math.max(...p.rc)) i0++; let Ue = Math.max(p.V[i0], .05) * U, th = .036 * s[i0] * Math.pow(Ue * s[i0] / nu, -.2), H = 1.45, Th = p.rc[i0] * th, M = Th * H1of(H) * Ue, sep = null;
  const thick = (T, r) => (-r + Math.sqrt(r * r + 4 * o.kThick * T)) / (2 * o.kThick);
  for (let i = 0; i < i0; i++) { out.th.push(th); out.H.push(H); out.cf.push(0); out.Th.push(0); }
  const f = (T, M, r, u, du) => { const t = thick(T, r), H = Math.min(Hof(M / (T * u)), 2.8), cf = o.cfK * cfLT(H, u * t / nu); return [r * cf / 2 - T * (H + 2) * du / u, u * (r + o.kThick * t) * .0306 * Math.pow(Math.max(H1of(H) - 3, .05), -.6169), t, H, cf]; };
  for (let i = i0; i < n; i++) { const u0 = Math.max(p.V[i], .03) * U, q = f(Th, M, p.rc[i], u0, 0); out.th.push(q[2]); out.H.push(q[3]); out.cf.push(q[4] * (u0 / U) ** 2); out.Th.push(Th); if (sep === null && q[3] > o.Hsep && s[i] > .3 * S) sep = s[i] / S;
    if (i === n - 1) break; const u1 = Math.max(p.V[i + 1], .03) * U, m = 6, h = (s[i + 1] - s[i]) / m, du = (u1 - u0) / (s[i + 1] - s[i]);
    for (let k = 0; k < m; k++) { const g = q => [p.rc[i] + (p.rc[i + 1] - p.rc[i]) * q, u0 + (u1 - u0) * q], [ra, ua] = g(k / m), [rb, ub] = g((k + .5) / m), a = f(Th, M, ra, ua, du), b = f(Th + a[0] * h / 2, M + a[1] * h / 2, rb, ub, du); Th += b[0] * h; M += b[1] * h; } }
  return Object.assign(out, { s, S, sep });
}
function drag(x, r, U, opt) {                                    // outline in m -> drag area in m2, split into friction and pressure, with everything along the surface
  const o = Object.assign({ nu: 1.516e-5 }, DEF, opt), [X, R] = resample(x, r, o.n), p = potential(X, R), n = p.V.length; const b = layer(p, U, o.nu, o); let e = n - 1; while (e > 0 && b.s[e] > o.sEnd * b.S) e--;
  const ue = Math.max(p.V[e], .05), CdA = 4 * Math.PI * b.Th[e] * Math.pow(ue, (Math.min(b.H[e], 2.8) + 5) / 2); let F = 0; for (let i = 0; i < n; i++) F += b.cf[i] * 2 * Math.PI * p.rc[i] * p.L[i] * p.tx[i];
  return { CdA, friction: F, pressure: CdA - F, V: p.V, xc: p.xc, rc: p.rc, L: p.L, tx: p.tx, ...b };
}
root.DragShape = {drag, DEF,  resample, potential, H1of, Hof, cfLT, ellip, solveLU };
})(typeof module !== 'undefined' ? module.exports : window);
