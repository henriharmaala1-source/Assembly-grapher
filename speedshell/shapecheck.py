"""python3 shapecheck.py pod|round_body : optimised shape against the hand-tuned one on two meshes, and what 2 mm less of each part would save."""
import copy, json, sys, numpy as np; from multiprocessing import Pool; from shapeopt import Problem, Fit, propose, cfd
import geom as G; from aircraft import P as PF, POD2; from body import profile
HAND = dict(pod=(lambda: G.podprofile(POD2, 400), 28.), round_body=(lambda: profile(PF, .0317, 400), 85.))      # outline, and where the limit file's zero lies on it, mm
MID, FINE = dict(ni=140, nj=62, y0=4e-6, its=500), dict(ni=200, nj=88, y0=3e-6, its=800)
if __name__ == '__main__':
    tag = sys.argv[1]; R = json.load(open(f'results/shapeopt_{tag}.json')); P = Problem(R['spec']); z = np.array(R['z']); U = R['spec']['speed']; Z, y = np.array(R['Z']), np.array(R['y'], float); f, x0 = HAND[tag]; hx, hr = f(); ox, or_ = P.profile(z, 400)
    print('hand-tuned shape, room to each limit:', {k['name']: round(float((np.interp(np.linspace(k['x0'], k['x1'], 30)+x0, hx*1e3, hr*1e3, left=-9, right=-9)-k['r']-P.wall).min()), 1) for k in P.ko}, 'length %.0f, optimised %.0f mm' % (hx[-1]*1e3, ox[-1]*1e3))
    J = [(f'{tag}_{n}_{m}', x, r, U, kw) for m, kw in (('mid', MID), ('fine', FINE)) for n, x, r in (('hand', hx, hr), ('best', ox, or_))]; with_ = P.limits(z); g = np.isfinite(y) & (y < 1.8*np.nanmin(y)); F = Fit(Z[g], np.log(y[g])); rng = np.random.default_rng(3); T = []
    for i, k in enumerate(R['spec']['keep_out']):
        if with_[k['name']].min() < .3:
            s = copy.deepcopy(R['spec']); s['keep_out'][i]['r'] -= 2; Q = Problem(s); Q.lo, Q.hi, Q.names = P.lo.copy(), P.hi, P.names
            if 'R' in P.names: Q.lo[P.names.index('R')] = P.lo[P.names.index('R')]-2                             # same scaling would break the fit, so convert below
            conv = lambda a: (P.lo+np.asarray(a)*(P.hi-P.lo)-Q.lo)/(Q.hi-Q.lo); back = lambda a: (Q.lo+np.asarray(a)*(Q.hi-Q.lo)-P.lo)/(P.hi-P.lo); FF = type('F', (), dict(sd=F.sd, __call__=lambda self, a: F(back(a))))()
            for b in (.06, .15):
                a = propose(Q, FF, np.array([conv(z)]), np.array([1.]), 0, rng, b)
                if a is not None: T.append(k['name']); J.append((f'{tag}_less{i}_{b}', *Q.profile(a), U, MID))
    with Pool(4) as p: O = p.map(cfd, J, 1)
    o = dict(hand_mid=O[0], best_mid=O[1], hand_fine=O[2], best_fine=O[3], two_mm_less={}); b = O[1]['CdA']
    for n, q in zip(T, O[4:]):
        if q['drift'] < .004: o['two_mm_less'][n] = min(o['two_mm_less'].get(n, 1e9), q['CdA'])
    for k in ('hand_mid', 'best_mid', 'hand_fine', 'best_fine'): print(k, {a: round(v, 4) for a, v in o[k].items()})
    print('2 mm less radius:', {k: f'{v:.1f} mm2 ({(v/b-1)*100:+.1f} %)' for k, v in o['two_mm_less'].items()}); json.dump(o, open(f'results/shapecheck_{tag}.json', 'w'), indent=1, default=float)
