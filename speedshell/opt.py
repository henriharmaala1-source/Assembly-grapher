"""Shape search: space-filling start, then a radial-basis model proposes the next shapes. Every shape is a CFD run."""
import json, os, numpy as np
from multiprocessing import Pool
from scipy.interpolate import RBFInterpolator
from scipy.stats import qmc
import axi; from body import *
def ev(a): i, u = a; x, r = profile(LO+u*(HI-LO)); o = axi.run(f'o{i}', x, r, U=180., its=600, ni=140, nj=62, y0=4.5e-6, root='/tmp/opt'); return dict(i=i, u=list(map(float, u)), **{k: float(o[k]) for k in ('D', 'Dp', 'Dv', 'CdA', 'drift', 'Awet', 'xsep') if k in o})
if __name__ == '__main__':
    rng = np.random.default_rng(3); ok = lambda U: np.array([u for u in U if fits(LO+u*(HI-LO))]); S = ok(qmc.Sobol(7, seed=1).random(4096)); H = []; f = 'results/opt.json'
    with Pool(3) as p:
        B = list(S[:30]); i = 0
        for g in range(22):
            for o in p.imap_unordered(ev, [(i+k, u) for k, u in enumerate(B)]): H.append(o); json.dump(H, open(f, 'w'))
            i += len(B); G = [h for h in H if np.isfinite(h['D']) and h['drift'] < .01]; X, y = np.array([h['u'] for h in G]), np.array([h['CdA'] for h in G])*1e6; b = min(G, key=lambda h: h['CdA']); print(i, len(G), f"best {b['CdA']*1e6:.1f} mm2", dict(zip(NAMES, np.round(LO+np.array(b['u'])*(HI-LO), 3))), flush=True)
            m = RBFInterpolator(X, y, smoothing=.5, kernel='cubic', degree=1); C = ok(np.clip(np.r_[rng.random((4000, 7)), np.array(b['u'])+rng.normal(0, .12, (6000, 7))], 0, 1)); v = m(C); B = []
            for wgt in (0, .3, 1.):
                dm = np.min(np.linalg.norm(C[:, None]-np.r_[X, np.array(B).reshape(-1, 7)][None], axis=2), 1); B.append(C[np.argmin(v-wgt*dm*np.std(y)-(dm < .03)*-1e3)])
