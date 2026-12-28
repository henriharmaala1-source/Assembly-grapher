"""Same shapes, but each one is made just big enough for real contents: battery bricks, boards in front, speed controllers behind."""
import json, numpy as np, axi; from multiprocessing import Pool; from fineness import STY, shape
W = 2.35                                                         # wall and gap, mm on the radius (as in the present round body)
hyp = lambda a, b: np.hypot(a, b)/2
PACK = {'one behind the other': (260, hyp(43, 40)), 'side by side': (130, hyp(80, 43)), 'plus-sign (custom)': (260, 26.4), 'four half-length 3S, 2 x 2': (65*1, hyp(86, 80))}
PACK.pop('four half-length 3S, 2 x 2')
def smallest(ld, st, pk):                                        # smallest scale (volume, m3) that holds everything
    Lb, rb = PACK[pk]; x, r = shape(ld, st, 1e-3); x, r = x*1e3, r*1e3; best = None
    for k in np.linspace(.4, 3, 521):
        X, R = x*k, r*k; f = lambda q: np.interp(q, X, R, left=0, right=0)-W
        for s in np.linspace(.05, .8, 60)*X[-1]:                 # s = front of the battery. Boards 45 mm long need 20 mm, controllers 64 mm need 24.7 mm
            if min(f(s), f(s+Lb)) >= rb-1e-9 and f(s-46) >= 19.8 and f(s+Lb+66) >= 24.7: return 1e-3*k**3
    return None
def go(q):
    ld, st, pk = q; V = smallest(*q)
    if V is None: return None
    x, r = shape(ld, st, V); o = axi.run(f'g_{st}_{ld:g}_{pk[:4].strip()}', x, r, U=180., ni=150, nj=70, y0=4e-6, its=450, root='/tmp/fine'); return dict(ld=ld, style=st, pack=pk, D=2e3*r.max(), L=x[-1]*1e3, cm3=V*1e6, CdA_mm2=o['CdA']*1e6, drift=float(o['drift']))
if __name__ == '__main__':
    B = {tuple((o['ld'], o['style'])): o for o in json.load(open('results/fineness.json'))['runs']}; V0 = json.load(open('results/fineness.json'))['volume_cm3']*1e-6; Q = []
    for pk in PACK:
        c = []
        for ld in (3.5, 4.5, 5.5, 7, 9, 11):
            for st in STY:
                V = smallest(ld, st, pk)
                if V: c.append((B[(ld, st)]['CdA_mm2']*(V/V0)**.617, ld, st))          # drag scales with size squared, slightly less for friction
        c.sort(); print(pk, [(round(a), l, s) for a, l, s in c[:4]]); Q += [(l, s, pk) for _, l, s in c[:3]]
    with Pool(4) as p: R = [o for o in p.map(go, Q, 1) if o]
    json.dump(R, open('results/fineness_fit.json', 'w'), indent=1, default=float)
    for o in R: print(f"{o['pack']:22s} {o['ld']:4} {o['style']:9s} {o['D']:5.1f} x {o['L']:4.0f} mm {o['cm3']:5.0f} cm3 drag area {o['CdA_mm2']:.1f} drift {o['drift']:.4f}")
