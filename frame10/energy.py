"""Modal strain-energy share per part group: shows where added material raises a frequency."""
import sys; from frames import *
fr, ov = sys.argv[1], eval(sys.argv[2]); kw = ov.pop('kw', dict(h=6.5)); m = (build_p10 if fr == 'p10' else build_mk4)(dict(dict(p10=P10, mk4s=MK4S)[fr], **ov), **kw); f, U = m.modes(16)
G = {}; ms = {}
for n, p in m.parts.items():
    g = n.rstrip('0123456789'); d = (3*p['e'][:, :, None]+np.arange(3)).reshape(-1, 30); E = np.zeros(16)
    for q in GP:
        B = Bmat(p['G'], q); eps = np.einsum('nij,njk->nik', B, U[d]); E += np.einsum('nik,nik,n->k', eps, np.matmul(m.Ce(p), eps), p['V']/8, optimize=True)
    G[g] = G.get(g, 0)+E; ms[g] = ms.get(g, 0)+p['V'].sum()*p['rho']*1e6
T = sum(G.values()); print(fr, ov, round(m.frame_mass*1e6), 'g; mass', {k: round(v) for k, v in ms.items()})
for i in range(6, 15): print(f'{f[i]:6.0f} Hz', {k: f'{100*v[i]/T[i]:.0f}%' for k, v in G.items() if v[i]/T[i] > .02}, 'fc_rot %.0f'%(np.linalg.norm(U[m.refdof('fc'), i][3:])*100))
