// Instant drag estimate per part from textbook formulas, so there is a number while you draw. Drag areas in mm2 (force / dynamic pressure). The CFD run is the real check.
import { outline, section, cross, dot, add, facing, spin, bodyOutline } from './shape.js';
import R from './round.js';
export const NU = 1.516e-5, RHO = 1.204;
const lin = (T, x) => { if (x <= T[0][0]) return T[0][1]; for (let i = 1; i < T.length; i++) if (x <= T[i][0]) return T[i-1][1]+(T[i][1]-T[i-1][1])*(x-T[i-1][0])/(T[i][0]-T[i-1][0]); return T.at(-1)[1]; };
export const cf = Re => .455/Math.log10(Math.max(Re, 2e4))**2.58;                           // turbulent flat plate (Schlichting), one side
const BAR = [[.1, 1.9], [.4, 2.3], [.7, 2.7], [1.2, 2.1], [2, 1.8], [2.5, 1.4], [3, 1.3], [6, .9]];      // Cd on thickness against length/thickness, sharp corners (White, Fluid Mechanics, table 7.2)
const SPAN = [[1, .56], [2, .6], [5, .62], [10, .67], [20, .8], [40, .87], [1e3, 1]];                     // finite length loses drag round the ends
export function sectionCd(pr, U, cosA = 1) {                    // drag per span / (q * thickness), section across the wind, chord along it
  const S = section(outline(pr)), Re = U*S.w*1e-3/NU, t = S.h/S.w;
  if (pr.kind === 'foil' || pr.kind === 'custom') return { cd: 2*cf(Re)*(1+2*t+60*t**4)/t+(pr.te || 0)/S.h*.12, how: 'aerofoil' };
  if (pr.kind === 'ellipse') { const blunt = Re*t < 3e5 ? 1.2 : .45; return { cd: 2*cf(Re)*(1+t)/t+blunt*t**1.3*(t > 1 ? 1.25 : 1)*(t < .35 ? t/.35 : 1), how: 'ellipse' }; }
  const r = Math.min((pr.r || 0)/S.h, .5), L = lin(BAR, S.w/S.h); return { cd: L*(1-1.3*r)+2*cf(Re)*S.w/S.h, how: 'bar' };
}
export function estimate(part, U, alpha = 0) {                   // {area, how} or {area: null, why}
  const a = alpha*Math.PI/180, wind = [Math.cos(a), 0, Math.sin(a)], w = cross(part.u, part.v), copies = (part.mirror?.y ? 2 : 1)*(part.mirror?.z ? 2 : 1);
  if (part.type === 'stl') return { area: null, why: 'Imported shape: run the CFD' };
  if (part.type === 'body') { if (dot(part.u, wind) < .985) return { area: null, why: 'Body at an angle: run the CFD' }; const P = bodyOutline(part.body), d = R.drag(P.map(p => p[0]*1e-3), P.map(p => p[1]*1e-3), U); if (d.sep !== null || (part.body.end || 0) > .15*part.body.d) return { area: null, why: 'Air may break away here: run the CFD' }; return { area: d.CdA*1e6*copies, how: 'round body' }; }
  const L = Math.abs(part.len), ts = (part.taper ?? 100)/100, f = facing(part, wind);
  if (f === null) { const S = section(outline(part.profile)), D = Math.sqrt(S.A); return { area: ((L > D ? .9 : 1.1)*S.A+cf(U*L*1e-3/NU)*S.L*L)*copies, how: 'blunt end' }; }
  const ax = spin(part, f), off = Math.asin(Math.max(-1, Math.min(1, dot(ax.v, wind))))*180/Math.PI, foil = part.profile.kind === 'foil' || part.profile.kind === 'custom';
  if (foil && f !== 0) return { area: null, why: 'The tail of this aerofoil points into the wind' }; if (Math.abs(off) > (foil ? 8 : 15)) return { area: null, why: 'Too steep for a formula: run the CFD' };
  const pr = f%180 === 90 ? { ...part.profile, w: part.profile.h, h: part.profile.w } : part.profile, S = section(outline(pr)); let A = 0; for (let i = 0; i < 6; i++) { const k = 1+(ts-1)*(i+.5)/6, q = foil ? { ...pr, c: pr.c*k } : { ...pr, w: pr.w*k, h: pr.h*k, r: (pr.r || 0)*k }; A += sectionCd(q, U).cd*S.h*k*L/6; }
  if (!foil) A *= lin(SPAN, L*(part.mirror?.y && Math.abs(part.pos[1]) < 1 ? 2 : 1)/S.h); return { area: A*copies*(1+(foil ? .006*off*off : 0)), how: sectionCd(pr, U).how };
}
