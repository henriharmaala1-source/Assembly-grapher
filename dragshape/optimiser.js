// Lowest-drag round shape around a list of parts. Lengths in mm here.
// job = { parts: [{name, x0, x1, r | w, h, outer}], wall, maxLength, maxRadius, tailCone, tailAngle, speed (m/s) }.  outer: the part IS the outer surface there and may not be covered.
(function (root) {
'use strict';
const D = root.DragShape || (typeof require !== 'undefined' && require('./solver.js').DragShape), NU = [.25, .6], TV = [.2, .4, .6, .8];
const radiusOf = p => p.r != null && p.r !== '' ? +p.r : Math.hypot(+p.w, +p.h) / 2;
function spline(x, y, d0, d1) {                                  // cubic spline; d0, d1 = end slope, or null for a free end
  const n = x.length, A = Array.from({ length: n }, () => new Float64Array(n)), b = new Array(n).fill(0), h = i => x[i + 1] - x[i];
  if (d0 == null) A[0][0] = 1; else { A[0][0] = 2 * h(0); A[0][1] = h(0); b[0] = 6 * ((y[1] - y[0]) / h(0) - d0); } if (d1 == null) A[n - 1][n - 1] = 1; else { A[n - 1][n - 1] = 2 * h(n - 2); A[n - 1][n - 2] = h(n - 2); b[n - 1] = 6 * (d1 - (y[n - 1] - y[n - 2]) / h(n - 2)); }
  for (let i = 1; i < n - 1; i++) { A[i][i - 1] = h(i - 1); A[i][i] = 2 * (h(i - 1) + h(i)); A[i][i + 1] = h(i); b[i] = 6 * ((y[i + 1] - y[i]) / h(i) - (y[i] - y[i - 1]) / h(i - 1)); }
  const m = D.solveLU(A, b, n), at = q => { let i = 0; while (i < n - 2 && q > x[i + 1]) i++; return i; };
  return { f: q => { const i = at(q), k = h(i), a = (x[i + 1] - q) / k, c = 1 - a; return a * y[i] + c * y[i + 1] + ((a ** 3 - a) * m[i] + (c ** 3 - c) * m[i + 1]) * k * k / 6; }, d: q => { const i = at(q), k = h(i), a = (x[i + 1] - q) / k, c = 1 - a; return (y[i + 1] - y[i]) / k + ((1 - 3 * a * a) * m[i] + (3 * c * c - 1) * m[i + 1]) * k / 6; } };
}
function problem(job) {
  const J = Object.assign({ wall: 1.2, maxLength: 1e4, maxRadius: 1e3, tailCone: .12, tailAngle: 45, speed: 40 }, job), P = J.parts.map(p => ({ name: p.name, x0: Math.min(+p.x0, +p.x1), x1: Math.max(+p.x0, +p.x1), r: radiusOf(p), outer: !!p.outer })), fx = P.find(p => p.outer) || null, ko = P.filter(p => p !== fx), all = ko.length ? ko : [fx];
  const a = Math.min(...all.map(p => p.x0)), b = Math.max(...all.map(p => p.x1)), rk = Math.max(...all.map(p => p.r)) + (fx ? 0 : J.wall), V = {}, r = fx ? fx.r : rk;
  if (!fx) { V.xs = [a, a + .6 * (b - a)]; V.mid = [1, b - a]; V.R = [rk, Math.max(Math.min(J.maxRadius, 1.6 * rk), rk + .01)]; }
  V.nose = [.8 * r, Math.max(5 * r, 1.3 * ((fx ? fx.x0 : a) - a) + 2 * r)]; V.tail = [1.5 * r, Math.max(9 * r, 1.3 * (b - (fx ? fx.x1 : a)))]; NU.forEach((u, k) => { const q = 1 - (1 - u) ** 2; V['n' + k] = [.6 * q, Math.min(1.25 * q, .99)]; }); TV.forEach((v, k) => V['t' + k] = [Math.max(.08, 1 - 1.35 * v), 1 - .45 * v * v]);
  const names = Object.keys(V), lo = names.map(n => V[n][0]), hi = names.map(n => V[n][1]), val = z => Object.fromEntries(names.map((n, i) => [n, lo[i] + z[i] * (hi[i] - lo[i])])), unval = d => names.map((n, i) => Math.min(Math.max((d[n] - lo[i]) / (hi[i] - lo[i]), 0), 1));
  function build(d) {                                            // values -> outline functions
    const xs = fx ? fx.x0 : d.xs, xe = fx ? fx.x1 : d.xs + d.mid, R = fx ? fx.r : d.R, h = spline([0, ...NU, 1], [0, ...NU.map((_, k) => d['n' + k]), 1], null, 0), g = spline([0, ...TV, 1], [1, ...TV.map((_, k) => d['t' + k]), 0], 0, null), tip = xs - d.nose, end = xe + d.tail;
    const rad = x => x < xs ? (x > tip ? R * Math.sqrt(Math.max(h.f((x - tip) / d.nose), 0)) : x - tip) : x > xe ? (x < end ? R * g.f((x - xe) / d.tail) : end - x) : R; return { xs, xe, R, tip, end, h, g, rad, d };
  }
  function room(S) {                                             // mm to spare for every limit; negative = broken
    const o = []; for (const p of ko) { let m = 1e9; for (let i = 0; i <= 10; i++) m = Math.min(m, S.rad(p.x0 + (p.x1 - p.x0) * i / 10) - p.r - J.wall); o.push([p.name, m, 'part']); }
    let w = 1e9, a = 1e9, c = 1e9, n = 1e9, t = 1e9; const tan = Math.tan(J.tailAngle * Math.PI / 180); for (let i = 0; i <= 30; i++) { const q = i / 30, s = S.g.d(q), y = S.R * S.g.f(q); w = Math.min(w, J.maxRadius - y); a = Math.min(a, (tan + S.R / S.d.tail * s) * 10); if (i < 30) { c = Math.min(c, y - J.tailCone * (1 - q) * S.d.tail); n = Math.min(n, S.h.d(q) * S.R / 2); } if (i) t = Math.min(t, -s * S.R / 10); }
    o.push(['longest allowed', J.maxLength - (S.end - S.tip), 'size'], ['widest allowed', fx ? Math.max(w, 0) : w, 'size'], ['tail steepness for printing', a, 'shape'], ['no thin spike at the tail', c, 'shape'], ['smooth nose', n, 'shape'], ['smooth tail', t, 'shape']); return o;
  }
  function outline(S, n = 60) { const x = [], r = [], m = Math.max(Math.round(n / 2), 2); for (let i = 0; i <= n; i++) x.push(S.tip + (S.xs - S.tip) * (1 - Math.cos(Math.PI / 2 * i / n))); for (let i = 1; i < m; i++) x.push(S.xs + (S.xe - S.xs) * i / m); for (let i = 0; i <= n; i++) x.push(S.xe + (S.end - S.xe) * i / n); for (const q of x) r.push(Math.max(S.rad(q), 0)); r[0] = r[r.length - 1] = 0; return [x, r]; }
  function run(S, opt) { const [x, r] = outline(S); return D.drag(x.map(v => v / 1e3), r.map(v => v / 1e3), J.speed, opt); }
  function score(z) {                                            // allowed shapes: drag, with separated flow punished because the solver cannot be trusted there. Others: how far outside they are
    const S = build(val(z)); let bad = 0; for (const q of room(S)) if (q[1] < 0) bad -= q[1]; if (bad > 1e-9) return 1e6 + bad; const o = run(S, { n: 70 }), c = o.CdA * 1e6; return Number.isFinite(c) && c > 0 ? c * (1 + (o.sep && o.sep < .97 ? 3 * (.97 - o.sep) + .02 : 0)) : 1e5;
  }
  return { J, names, val, unval, build, room, outline, run, score, fx, ko, n: names.length };
}
function rng(s) { return () => { s |= 0; s = s + 0x6D2B79F5 | 0; let t = Math.imul(s ^ s >>> 15, 1 | s); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
function* search(P, { gens = 110, pop = 0, seed = 1, start = null, sigma = .25 } = {}) {      // CMA-ES with separable + rank-one learning is not enough here, so the full matrix is used (n is about 10)
  const n = P.n, R = rng(seed), N = () => Math.sqrt(-2 * Math.log(R() + 1e-300)) * Math.cos(2 * Math.PI * R()), L = pop || 4 + Math.floor(3 * Math.log(n)) + 5, mu = L >> 1, w0 = Array.from({ length: mu }, (_, i) => Math.log(mu + .5) - Math.log(i + 1)), sw = w0.reduce((a, b) => a + b), w = w0.map(v => v / sw), me = 1 / w.reduce((a, b) => a + b * b, 0);
  const cs = (me + 2) / (n + me + 5), ds = 1 + cs + 2 * Math.max(0, Math.sqrt((me - 1) / (n + 1)) - 1), cc = (4 + me / n) / (n + 4 + 2 * me / n), c1 = 2 / ((n + 1.3) ** 2 + me), cm = Math.min(1 - c1, 2 * (me - 2 + 1 / me) / ((n + 2) ** 2 + me)), chi = Math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n));
  let m = start ? start.slice() : null; if (!m) { let b = 1e99; for (let i = 0; i < 400; i++) { const z = Array.from({ length: n }, R), S = P.build(P.val(z)); let q = 0; for (const c of P.room(S)) if (c[1] < 0) q -= c[1]; if (q < b) { b = q; m = z; } } }
  let C = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => +(i === j))), ps = new Array(n).fill(0), pc = new Array(n).fill(0), sg = sigma, best = { f: P.score(m), z: m.slice() }, evals = 1;
  const chol = A => { const G = A.map(r => r.map(() => 0)); for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) { let s = A[i][j]; for (let k = 0; k < j; k++) s -= G[i][k] * G[j][k]; G[i][j] = i === j ? Math.sqrt(Math.max(s, 1e-14)) : s / G[j][j]; } return G; };
  for (let g = 0; g < gens; g++) {
    const G = chol(C), Q = []; for (let k = 0; k < L; k++) { const u = Array.from({ length: n }, N), y = u.map((_, i) => { let s = 0; for (let j = 0; j <= i; j++) s += G[i][j] * u[j]; return s; }), z = m.map((v, i) => Math.min(Math.max(v + sg * y[i], 0), 1)); Q.push({ z, y: z.map((v, i) => (v - m[i]) / sg), f: P.score(z) }); evals++; }
    Q.sort((a, b) => a.f - b.f); if (Q[0].f < best.f) best = { f: Q[0].f, z: Q[0].z }; const yw = m.map((_, i) => w.reduce((a, v, k) => a + v * Q[k].y[i], 0)); m = m.map((v, i) => v + sg * yw[i]);
    const t = []; for (let i = 0; i < n; i++) { let s = yw[i]; for (let j = 0; j < i; j++) s -= G[i][j] * t[j]; t.push(s / G[i][i]); } ps = ps.map((v, i) => (1 - cs) * v + Math.sqrt(cs * (2 - cs) * me) * t[i]); const l = Math.hypot(...ps), hs = l / Math.sqrt(1 - (1 - cs) ** (2 * g + 2)) < (1.4 + 2 / (n + 1)) * chi ? 1 : 0; pc = pc.map((v, i) => (1 - cc) * v + hs * Math.sqrt(cc * (2 - cc) * me) * yw[i]);
    C = C.map((r, i) => r.map((v, j) => (1 - c1 - cm) * v + c1 * pc[i] * pc[j] + cm * w.reduce((a, q, k) => a + q * Q[k].y[i] * Q[k].y[j], 0))); sg *= Math.exp(cs / ds * (l / chi - 1)); sg = Math.min(sg, .5); yield { gen: g + 1, gens, evals, best }; if (sg < 4e-4) break; }
}
function optimise(P, o) { let q; for (q of search(P, o)); return q.best; }
root.DragOpt = { problem, search, optimise, radiusOf, spline };
})(typeof module !== 'undefined' ? module.exports : window);
