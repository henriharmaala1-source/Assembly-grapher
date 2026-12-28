// Run the browser optimiser on the two real jobs and save its outlines, so CFD can check them.   node check/optimum.js
const fs = require('fs'), { DragOpt: O } = require('../optimiser.js'), out = [];
for (const [k, max] of [['pod'], ['round_body']]) { const L = JSON.parse(fs.readFileSync(`${__dirname}/../../speedshell/limits/${k}.json`)), parts = L.keep_out.map(p => ({ ...p })); if (L.fixed) parts.push({ ...L.fixed, outer: true });
  const P = O.problem({ parts, wall: L.wall, maxLength: L.max_length, maxRadius: L.max_radius, tailCone: L.min_tail_cone, tailAngle: L.max_tail_angle, speed: L.speed });
  for (const seed of [1, 2, 3]) { const t = Date.now(), b = O.optimise(P, { seed }), S = P.build(P.val(b.z)), o = P.run(S); console.log(k, 'seed', seed, b.f.toFixed(2), 'mm2, separation', o.sep, (Date.now() - t) / 1e3, 's', 'length', (S.end - S.tip).toFixed(0), P.room(S).filter(q => q[1] < .15).map(q => q[0]).join(', ')); if (seed === 1) { const [x, r] = P.outline(S, 100); out.push({ name: k, U: L.speed, x: x.map(v => v - x[0]), r }); } } }
fs.writeFileSync(__dirname + '/optimum.json', JSON.stringify(out));
