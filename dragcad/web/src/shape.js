// Shapes as plain numbers in mm: outlines, extrusions, round bodies, and turning a bar into an aerofoil. No drawing code here.
// World axes: air blows along +X, Z is up. An extrusion has its own axes u (chord), v (thickness) and w (the way it is pulled); M holds them as columns.
import { ShapeUtils, Vector2 } from 'three';
export const add = (a, b, s = 1) => [a[0]+s*b[0], a[1]+s*b[1], a[2]+s*b[2]], dot = (a, b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2], cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]], len = a => Math.hypot(...a), unit = a => { const l = len(a) || 1; return a.map(v => v/l); };
export const PLANES = { side: { u: [1, 0, 0], v: [0, 0, 1] }, top: { u: [1, 0, 0], v: [0, 1, 0] }, front: { u: [0, 1, 0], v: [0, 0, 1] } };
export const spin = (P, deg) => { const a = deg*Math.PI/180, c = Math.cos(a), s = Math.sin(a); return { u: add(P.u.map(v => v*c), P.v, s), v: add(P.v.map(v => v*c), P.u, -s) }; };      // turn the outline axes round the pull axis

// ---- aerofoils: half thickness and camber line at x = 0..1
export const FOILS = {
  classic: { name: 'Classic (NACA 4-digit)', at: .30, y: x => 5*(.2969*Math.sqrt(x)-.126*x-.3516*x*x+.2843*x**3-.1036*x**4) },
  laminar: { name: 'Thickest at 45 % (NACA 00xx-6)', at: .45, y: modified(.45) }
};
function modified(m) {                                           // NACA modified 4-digit, normal nose radius, thickest at m
  const T = [[.2, .2], [.3, .234], [.4, .315], [.5, .465], [.6, .7]]; let i = 0; while (i < 3 && T[i+1][0] < m) i++; const f = (m-T[i][0])/(T[i+1][0]-T[i][0]), d1 = T[i][1]+f*(T[i+1][1]-T[i][1]), q = 1-m, d2 = (.294-2*q*d1)/q**2, d3 = (-.196+q*d1)/q**3, a0 = .296904, r = q*q/5/(.588-2*d1*q);
  const a1 = .3/m-15/8*a0/Math.sqrt(m)-m/(10*r), a2 = -.3/m**2+1.25*a0/m**1.5+1/(5*r), a3 = .1/m**3-.375*a0/m**2.5-1/(10*r*m); return x => (x < m ? a0*Math.sqrt(x)+a1*x+a2*x*x+a3*x**3 : .002+d1*(1-x)+d2*(1-x)**2+d3*(1-x)**3)*5;
}
export function halfThick(p, x) {                                // in mm; te = smallest trailing-edge thickness that can be made
  const F = FOILS[p.foil || 'classic'], k = p.t/100*p.c, w = Math.max(0, (p.te ?? 0)/2-F.y(1)*k), b = Math.max(0, (x-F.at)/(1-F.at)); return Math.max(0, F.y(x)*k+w*b*b);      // only the part behind the thickest point is filled out
}
export function camber(p, x) { const m = (p.m || 0)/100, q = (p.p || 40)/100; if (!m) return [0, 0]; return x < q ? [m/q**2*(2*q*x-x*x)*p.c, 2*m/q**2*(q-x)] : [m/(1-q)**2*(1-2*q+2*q*x-x*x)*p.c, 2*m/(1-q)**2*(q-x)]; }
export function outline(p, n = 60) {                             // counter-clockwise points [u, v], centred on the origin, nose at -u
  const P = [];
  if (p.kind === 'rect') { const a = p.w/2, b = p.h/2, r = Math.min(p.r || 0, a*.999, b*.999); if (r < .01) return [[-a, -b], [a, -b], [a, b], [-a, b]]; for (const [cx, cy, s] of [[a-r, -b+r, -90], [a-r, b-r, 0], [-a+r, b-r, 90], [-a+r, -b+r, 180]]) for (let i = 0; i <= 8; i++) { const t = (s+90*i/8)*Math.PI/180; P.push([cx+r*Math.cos(t), cy+r*Math.sin(t)]); } return P; }
  if (p.kind === 'ellipse') { for (let i = 0; i < 96; i++) { const t = 2*Math.PI*i/96; P.push([p.w/2*Math.cos(t), p.h/2*Math.sin(t)]); } return P; }
  if (p.kind === 'custom') return p.pts.map(([x, y]) => [(x-.5)*p.c, y*p.c]);
  const at = (x, s) => { const h = halfThick(p, x), [y, d] = camber(p, x), a = Math.atan(d); return [(x-.5)*p.c-s*h*Math.sin(a), y+s*h*Math.cos(a)]; };
  for (let i = 0; i <= n; i++) P.push(at((1+Math.cos(Math.PI*i/n))/2, 1)); for (let i = 1; i <= n; i++) P.push(at((1-Math.cos(Math.PI*i/n))/2, -1));
  return P.filter((q, i) => { const o = P[(i+1)%P.length]; return Math.hypot(q[0]-o[0], q[1]-o[1]) > 1e-4*p.c; });
}
export function section(P) {                                     // area, perimeter, size, and stiffness against bending across the thickness (second moment about u)
  let A = 0, cv = 0, I = 0, J = 0, cu = 0, L = 0, lo = [1e9, 1e9], hi = [-1e9, -1e9]; P.forEach((a, i) => { const b = P[(i+1)%P.length], k = a[0]*b[1]-b[0]*a[1]; A += k/2; cu += (a[0]+b[0])*k/6; cv += (a[1]+b[1])*k/6; I += (a[1]**2+a[1]*b[1]+b[1]**2)*k/12; J += (a[0]**2+a[0]*b[0]+b[0]**2)*k/12; L += Math.hypot(b[0]-a[0], b[1]-a[1]); for (const q of [0, 1]) { lo[q] = Math.min(lo[q], a[q]); hi[q] = Math.max(hi[q], a[q]); } });
  return { A, L, w: hi[0]-lo[0], h: hi[1]-lo[1], I: I-cv*cv/A, J: J-cu*cu/A, cu: cu/A, cv: cv/A };
}
export function fits(p, w, h) {                                  // does a w x h bar fit inside this aerofoil, and where along the chord?
  let best = null; for (let i = 1; i < 60; i++) { const x0 = i/100, x1 = x0+w/p.c; if (x1 > .98) break; let g = 1e9; for (const x of [x0, x1]) { const t = halfThick(p, x), y = camber(p, x)[0]; g = Math.min(g, t-Math.abs(y)-h/2); } if (!best || g > best.gap) best = { gap: g, x: (x0+x1)/2 }; } return best && best.gap >= 0 ? best : null;
}
// Which way must an extrusion be turned so that the chord follows the air? null when the bar itself points into the wind.
export function facing(part, wind = [1, 0, 0]) { const w = cross(part.u, part.v), a = dot(part.u, wind), b = dot(part.v, wind), c = Math.abs(dot(w, wind)); if (c > .8) return null; return Math.abs(a) >= Math.abs(b)-1e-9 ? (a >= 0 ? 0 : 180) : (b >= 0 ? 90 : 270); }
/** Turn a bar into an aerofoil. keep: 'thick' (same thickness, best chord), 'size' (same outside size), 'wrap' (bar fits inside). Returns the changed fields, or {error}. */
export function toFoil(part, { keep = 'thick', ratio = 25, foil = 'classic', te = .6, wall = 1, maxChord = 0 } = {}, wind) {
  const turn = facing(part, wind); if (turn === null) return { error: 'This bar points into the wind, so an aerofoil section would not help. Use a round body, or turn the bar across the air.' };
  const q = part.profile, S = section(outline(q)), sw = turn%180 === 90, W = sw ? S.h : S.w, H = sw ? S.w : S.h, ax = spin(part, turn), mk = (c, t) => ({ kind: 'foil', foil, c, t, m: 0, p: 40, te: Math.min(te, .5*t/100*c) });
  let pr, shift = 0;
  if (keep === 'size') pr = mk(W, 100*H/W);
  else if (keep === 'wrap') { let lo = W, hi = 40*Math.max(W, H*4); const ok = c => fits(mk(c, ratio), W+2*wall, H+2*wall); if (!ok(hi)) return { error: 'That bar does not fit inside this aerofoil at any length. Try a thicker one.' }; for (let i = 0; i < 40; i++) { const m = (lo+hi)/2; ok(m) ? hi = m : lo = m; } pr = mk(hi, ratio); shift = -(ok(hi).x-.5)*hi; }
  else pr = mk(H*100/ratio, ratio);
  if (maxChord && pr.c > maxChord) { if (keep === 'wrap') return { error: `It needs a chord of ${pr.c.toFixed(0)} mm to go round the bar, more than your limit.` }; const T = pr.t/100*pr.c; pr = mk(maxChord, keep === 'size' ? pr.t : 100*T/maxChord); }
  if (pr.t > 60) return { error: `It would be ${pr.t.toFixed(0)} % thick, which is not an aerofoil any more. Allow a longer chord.` };
  const round = v => Math.round(v*100)/100; pr.c = round(pr.c); pr.t = round(pr.t); pr.te = round(pr.te);
  return { u: ax.u, v: ax.v, profile: pr, pos: add(part.pos, ax.u, shift), was: part.was || { profile: q, u: part.u, v: part.v, pos: part.pos } };
}
export function readDat(text) {                                  // aerofoil coordinate file (Selig or Lednicer), chord 0..1
  let R = text.split(/\r?\n/).map(l => l.trim().split(/[\s,]+/).map(Number)).filter(r => r.length >= 2 && r.slice(0, 2).every(Number.isFinite)).map(r => r.slice(0, 2)); if (R.length && R[0][0] > 1.5) { const n = Math.round(R[0][0]); R = R.slice(1); R = [...R.slice(0, n).reverse(), ...R.slice(n+1)]; }
  if (R.length < 10) throw new Error('No aerofoil points found in this file.'); const a = Math.min(...R.map(r => r[0])), c = Math.max(...R.map(r => r[0]))-a; let P = R.map(([x, y]) => [(x-a)/c, y/c]); P = P.filter((p, i) => i === 0 || Math.hypot(p[0]-P[i-1][0], p[1]-P[i-1][1]) > 1e-6); if (Math.hypot(P[0][0]-P.at(-1)[0], P[0][1]-P.at(-1)[1]) < 1e-6) P.pop(); if (section(P).A < 0) P.reverse(); return P;
}
// ---- round bodies
export function bodyOutline(b, n = 70) {                         // x from the nose, radius. nose: elliptic, tail: smooth taper
  const R = b.d/2, Ln = b.len*b.nose/100, Lt = b.len*b.tail/100, re = Math.min(b.end ?? 0, b.d)/2, P = []; for (let i = 0; i <= n; i++) { const t = i/n*Math.PI/2, x = Ln*(1-Math.cos(t)); P.push([x, R*Math.pow(Math.sin(t), b.blunt ?? 1)]); }
  if (b.len-Ln-Lt > 1e-6) P.push([b.len-Lt, R]); for (let i = 1; i <= n; i++) { const s = i/n; P.push([b.len-Lt+Lt*s, re+(R-re)*(1-s*s*(b.full ?? 1.5)+s*s*s*((b.full ?? 1.5)-1))]); } if (re > .01) P.push([b.len, 0]); P[0][1] = 0; P.at(-1)[1] = 0; return P;
}
// ---- triangles: flat list of 9 numbers each, in world mm, outward
export function triangles(part, seg = 72) {
  const T = [], w = cross(part.u, part.v), put = (a, b, c) => T.push(...a, ...b, ...c), at = (p, h) => add(add(add(part.pos, part.u, p[0]), part.v, p[1]), w, h);
  if (part.type === 'stl') { const L = part.tri; for (let i = 0; i < L.length; i += 3) { const q = at([L[i]*(part.scale || 1), L[i+1]*(part.scale || 1)], L[i+2]*(part.scale || 1)); T.push(...q); } }
  else if (part.type === 'body') { const P = bodyOutline(part.body), g = (p, k) => { const a = 2*Math.PI*(k%seg)/seg; return at([p[0]-part.body.len/2, p[1]*Math.cos(a)], p[1]*Math.sin(a)); }; for (let i = 0; i+1 < P.length; i++) for (let k = 0; k < seg; k++) { const a = g(P[i], k), b = g(P[i+1], k), c = g(P[i+1], k+1), d = g(P[i], k+1); if (P[i+1][1] > 0) put(a, c, b); if (P[i][1] > 0) put(a, d, c); } }
  else { const P = outline(part.profile), n = P.length, tw = part.twist || 0, ts = (part.taper ?? 100)/100, sh = part.sweep || 0, N = tw ? 12 : 1, L = part.len, h0 = part.both ? -L/2 : 0, rings = [], quarter = part.profile.kind === 'foil' || part.profile.kind === 'custom' ? -.25*part.profile.c : 0;
    for (let s = 0; s <= N; s++) { const f = s/N, g = part.both ? Math.abs(2*f-1) : f, k = 1+(ts-1)*g, a = -tw*g*Math.PI/180, c = Math.cos(a), q = Math.sin(a); rings.push(P.map(([x, y]) => { const X = (x-quarter)*k, Y = y*k; return at([quarter+X*c-Y*q+sh*g, X*q+Y*c], h0+L*f); })); }
    if (part.both && (tw || ts !== 1 || sh)) { const f = .5; rings.splice(1, N-1, ...(N > 1 ? rings.slice(1, N) : [P.map(p => at(p, h0+L*f))])); }
    const F = ShapeUtils.triangulateShape(P.map(p => new Vector2(...p)), []); for (const [a, b, c] of F) { put(rings[0][a], rings[0][c], rings[0][b]); const e = rings.at(-1); put(e[a], e[b], e[c]); }
    for (let s = 0; s+1 < rings.length; s++) for (let i = 0; i < n; i++) { const j = (i+1)%n, A = rings[s], B = rings[s+1]; put(A[i], A[j], B[j]); put(A[i], B[j], B[i]); }
    if (L < 0) for (let i = 0; i < T.length; i += 9) for (let k = 0; k < 3; k++) [T[i+3+k], T[i+6+k]] = [T[i+6+k], T[i+3+k]]; }
  for (const ax of [1, 2]) if (part.mirror?.[ax === 1 ? 'y' : 'z']) { const n = T.length; for (let i = 0; i < n; i += 9) for (const j of [0, 6, 3]) for (let k = 0; k < 3; k++) T.push(k === ax ? -T[i+j+k] : T[i+j+k]); }
  return T;
}
export function volume(T) { let v = 0, A = 0; for (let i = 0; i < T.length; i += 9) { const a = T.slice(i, i+3), b = T.slice(i+3, i+6), c = T.slice(i+6, i+9); v += dot(a, cross(b, c))/6; A += len(cross(add(b, a, -1), add(c, a, -1)))/2; } return { v, A }; }
export function frontal(T, n = 260) {                            // area seen from the front, counted on a raster
  let a = [1e9, 1e9], b = [-1e9, -1e9]; for (let i = 0; i < T.length; i += 3) for (const k of [0, 1]) { a[k] = Math.min(a[k], T[i+1+k]); b[k] = Math.max(b[k], T[i+1+k]); } const d = Math.max(b[0]-a[0], b[1]-a[1])/n; if (!(d > 0)) return 0; const G = new Uint8Array((n+2)*(n+2));
  for (let i = 0; i < T.length; i += 9) { const p = [0, 3, 6].map(j => [(T[i+j+1]-a[0])/d, (T[i+j+2]-a[1])/d]), ar = (p[1][0]-p[0][0])*(p[2][1]-p[0][1])-(p[2][0]-p[0][0])*(p[1][1]-p[0][1]); if (Math.abs(ar) < 1e-9) continue; for (let y = Math.max(0, Math.floor(Math.min(...p.map(q => q[1])))); y <= Math.min(n, Math.max(...p.map(q => q[1]))); y++) for (let x = Math.max(0, Math.floor(Math.min(...p.map(q => q[0])))); x <= Math.min(n, Math.max(...p.map(q => q[0]))); x++) { const X = x+.5, Y = y+.5, w1 = ((X-p[0][0])*(p[2][1]-p[0][1])-(p[2][0]-p[0][0])*(Y-p[0][1]))/ar, w2 = ((p[1][0]-p[0][0])*(Y-p[0][1])-(X-p[0][0])*(p[1][1]-p[0][1]))/ar; if (w1 >= 0 && w2 >= 0 && w1+w2 <= 1) G[x+(n+2)*y] = 1; } }
  let c = 0; for (const g of G) c += g; return c*d*d;
}
export function stl(list) { const n = list.reduce((s, T) => s+T.length/9, 0), b = new DataView(new ArrayBuffer(84+50*n)); b.setUint32(80, n, true); let o = 84; for (const T of list) for (let i = 0; i < T.length; i += 9) { const N = unit(cross([0, 1, 2].map(k => T[i+3+k]-T[i+k]), [0, 1, 2].map(k => T[i+6+k]-T[i+k]))); for (let k = 0; k < 3; k++) b.setFloat32(o+4*k, N[k], true); for (let k = 0; k < 9; k++) b.setFloat32(o+12+4*k, T[i+k], true); o += 50; } return b.buffer; }
export function readStl(buf) { const d = new DataView(buf), n = buf.byteLength > 84 ? d.getUint32(80, true) : -1, T = []; if (84+50*n === buf.byteLength) for (let i = 0; i < n; i++) for (let k = 0; k < 9; k++) T.push(d.getFloat32(84+50*i+12+4*k, true)); else for (const m of new TextDecoder().decode(buf).matchAll(/vertex\s+(\S+)\s+(\S+)\s+(\S+)/g)) T.push(+m[1], +m[2], +m[3]); if (!T.length || T.some(v => !Number.isFinite(v))) throw new Error('This is not a readable STL file.'); return T; }
