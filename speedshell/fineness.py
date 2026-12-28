"""Best length-to-width ratio of a round body for a fixed volume. Fast axisymmetric CFD, three shape styles per ratio, 180 m/s."""
import json, sys, numpy as np, axi; from multiprocessing import Pool
VOL = None
STY = dict(teardrop=(.40, 0., 1.9, 2., 1.9, 1.15), rounded=(.30, .25, 1.9, 2., 1.9, 1.2), bullet=(.16, .58, 1.6, 1.7, 1.8, 1.4))      # nose share, straight share, curve exponents
def shape(ld, st, V, n=700):
    fn, fc, a, b, at, bt = STY[st]; t = 1-np.cos(np.linspace(0, np.pi/2, n)); u = np.linspace(0, 1, n); x = np.r_[fn*t, (fn+fc*u)[1:-1] if fc else [], (fn+fc+(1-fn-fc)*u)[0 if fc else 1:]]; r = np.r_[(1-(1-t)**a)**(1/b), np.ones(n-2) if fc else [], ((1-u**at)**bt)[0 if fc else 1:]]/(2*ld); r[0] = r[-1] = 0
    k = (V/np.trapezoid(np.pi*r**2, x))**(1/3); return x*k, r*k
def go(q):
    ld, st, V = q; x, r = shape(ld, st, V); o = axi.run(f'f_{st}_{ld:g}', x, r, U=180., ni=150, nj=70, y0=4e-6, its=500, root='/tmp/fine'); return dict(ld=ld, style=st, L=x[-1]*1e3, D=2e3*r.max(), CdA_mm2=o.get('CdA', np.nan)*1e6, Dp=o.get('Dp', 0), Dv=o.get('Dv', 0), drift=float(o.get('drift', 1)), sep=float(o.get('xsep', 0)/x[-1]))
if __name__ == '__main__':
    import geom as G; from aircraft import P; V = G.volume(G.body(P)); print('volume of the present rounded-square body: %.0f cm3' % (V*1e6)); Q = [(ld, st, V) for ld in (2.5, 3.5, 4.5, 5.5, 7, 9, 11) for st in STY]
    with Pool(4) as p: R = []; [R.append(o) for o in p.imap_unordered(go, Q)]
    R.sort(key=lambda o: (o['ld'], o['style'])); json.dump(dict(volume_cm3=V*1e6, runs=R), open('results/fineness.json', 'w'), indent=1, default=float)
    for o in R: print(f"{o['ld']:5} {o['style']:9s} {o['D']:5.1f} x {o['L']:4.0f} mm  drag area {o['CdA_mm2']:6.1f}  pressure {o['Dp']/(o['Dp']+o['Dv'])*100:3.0f} %  drift {o['drift']:.4f} separation at {o['sep']:.2f}")
