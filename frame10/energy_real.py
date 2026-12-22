"""Strain-energy share per part for the mk4real models: which part is the soft one."""
import sys; ov = eval(sys.argv[2]); b = sys.argv[1]; sys.argv = sys.argv[:1]; from mk4real import *
m = build(dict(dict(stock=STOCK, new=NEW, sand=SAND)[b], **ov)); f, U = m.modes(13); G = {}; W = {}
for n, p in m.parts.items():
    g = n.rstrip('0123456789'); d = (3*p['e'][:, :, None]+np.arange(3)).reshape(-1, 30); E = 0
    for q in GP: eps = np.matmul(Bmat(p['G'], q), U[d]); E = E+np.einsum('nik,nik,n->k', eps, np.matmul(m.Ce(p), eps), p['V']/8, optimize=True)
    G[g] = G.get(g, 0)+E; W[g] = W.get(g, 0)+p['V'].sum()*p['rho']*1e6
T = sum(G.values()); print(ov, round(m.frame_mass*1e6), 'g', {k: round(v) for k, v in W.items()})
for i in range(6, 12): print(f'{f[i]:6.0f} Hz', {k: f'{100*v[i]/T[i]:.0f}%' for k, v in G.items() if v[i]/T[i] > .03})
