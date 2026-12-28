"""CFD (OpenFOAM) on the browser tool's own best shapes, and on shapes of other sizes and speeds.   python3 cfd.py optimum|extra"""
import json, os, sys, numpy as np; from multiprocessing import Pool; D = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, D+'/../../speedshell'); import axi; from fineness import shape
def go(c):
    x, r = np.array(c['x'])/1e3, np.array(c['r'])/1e3; o = axi.run('ds_'+c['name'], x, r, U=c['U'], ni=140, nj=66, y0=4e-6*180/c['U']*(x[-1]/.35)**.1, its=500, root='/tmp/ds'); return dict(c, CdA=o.get('CdA', np.nan)*1e6, drift=float(o.get('drift', 1)))
if __name__ == '__main__':
    if sys.argv[1] == 'optimum': C = json.load(open(D+'/optimum.json'))
    else:
        C = []
        for V, U in ((60e-6, 25.), (60e-6, 60.), (1e-3, 25.), (1e-3, 90.), (6e-3, 40.), (6e-3, 120.)):
            for ld, st in ((4.5, 'teardrop'), (7, 'rounded')): x, r = shape(ld, st, V, 300); i = np.unique(np.r_[0, np.arange(0, len(x), 4), len(x)-1]); C.append(dict(name=f'{st}{ld}_{V*1e6:.0f}cm3_{U:.0f}ms', set='other sizes and speeds', U=U, x=(x[i]*1e3).tolist(), r=(r[i]*1e3).tolist()))
    with Pool(4) as p: R = p.map(go, C, 1)
    [print(q['name'], 'CFD %.2f mm2' % q['CdA'], 'drift %.4f' % q['drift']) for q in R]; json.dump([q for q in R if q['drift'] < .004], open(D+('/optimum_cfd.json' if sys.argv[1] == 'optimum' else '/extra.json'), 'w'))
