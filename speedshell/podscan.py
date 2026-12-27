"""Motor pod shape, fast axisymmetric runs. The 37.2 mm motor can fixes the diameter; spinner and tail are free. Four pods: multiply by 4."""
import json, sys, numpy as np, axi, geom as G; from multiprocessing import Pool
N = dict(G.POD); CASES = dict(start=N, slim=dict(N, R=.0192), slim_nose36=dict(N, R=.0192, nose=.036), slim_ogive=dict(N, R=.0192, nose=.036, a=1.6, b=1.7), slim_tail85=dict(N, R=.0192, tail=.085, at=1.8, bt=1.3), slim_tail140=dict(N, R=.0192, tail=.14), slim_cusp=dict(N, R=.0192, tail=.110, at=1.8, bt=1.5), slim_short_cyl=dict(N, R=.0192, cyl=.046, tail=.110, at=2.1, bt=1.3))
def go(k): x, r = G.podprofile(CASES[k], 400); o = axi.run('pod_'+k, x, r, ni=140, nj=62, y0=4e-6, its=500, root='/tmp/pod'); return k, dict(CdA_mm2=o['CdA']*1e6, Dp=o['Dp'], Dv=o['Dv'], drift=o['drift'], xsep=o['xsep']/x[-1])
if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 1; R = {}
    with Pool(n) as p:
        for k, d in p.imap_unordered(go, CASES): R[k] = d; print(f'{k:16s}', {a: float('%.4g' % b) for a, b in d.items()}, flush=True); json.dump(R, open('results/podscan.json', 'w'), default=float, indent=1)
