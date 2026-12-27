"""Finer-grid check of the best shape against its neighbours and against simple shapes of the same size."""
import json, sys, numpy as np, axi; from multiprocessing import Pool; from body import *
B = [.085, 1.56, 1.67, .135, 1.8, 1.5, .030]
def v(**k): p = list(B); [p.__setitem__(NAMES.index(a), b) for a, b in k.items()]; return p
def hemi():                                                      # hemisphere nose, straight tube, hemisphere tail: "just a tube"
    t = np.linspace(0, np.pi/2, 400); L = BATL+ESCL+.045; return np.r_[REQ*(1-np.cos(t)), REQ+L+REQ*np.sin(t[1:])], np.r_[REQ*np.sin(t), REQ*np.cos(t[1:])*1.]
CASES = {'final (tail 135)': v(), 'tail 80': v(tail_len=.08), 'tail 180': v(tail_len=.18), 'nose 110': v(nose_len=.11), 'round section, 63.4 mm': (v(), .0317), 'plain tube': None}
def go(k):
    c = CASES[k]; x, r = hemi() if c is None else profile(np.array(c[0]), c[1]) if isinstance(c, tuple) else profile(np.array(c)); r = r.copy(); r[0] = r[-1] = 0; o = axi.run('s_'+k.split(',')[0].replace(' ', '_').replace('(', '').replace(')', ''), x, r, ni=180, nj=80, y0=3.6e-6, its=600, root='/tmp/scan'); return k, dict(CdA_mm2=o['CdA']*1e6, Dp=o['Dp'], Dv=o['Dv'], drift=o['drift'], L=x[-1], xsep=o['xsep']/x[-1])
if __name__ == '__main__':
    with Pool(3) as p: R = dict(p.imap_unordered(go, CASES)); json.dump(R, open('results/scan.json', 'w'), default=float, indent=1)
    for k in CASES: print(f'{k:26s}', {a: float('%.4g' % b) for a, b in R[k].items()})
