"""Rounded-square against round body on the whole aircraft with the nose raised. python3 angle.py mesh|solve <square|round> [degrees ...]"""
import sys, json, time; from aircraft import *; from cfd3d import *
def turn(F): return np.stack([F[..., 0], F[..., 2], -F[..., 1]], -1)                 # quarter turn: upper arm and pod to the lower ones
def half(kind):
    x0 = x_pod(P); B = body(P, *((REQ, True) if kind == 'square' else (.0317, False))); A, Q = arm(x0, .012, ARM, POD2), pod(x0, POD2); return dict(body=B, arm=np.concatenate([A, turn(A)]), pod=np.concatenate([Q, turn(Q)]))
if __name__ == '__main__':
    a, kind = sys.argv[1:3]; Q = half(kind); case = f'/tmp/c3/half_{kind}'; t = time.time()
    if a == 'mesh': print(kind, mesh(case, Q, .524, fine=('arm',), half=True), round(time.time()-t), 's')
    else:
        for deg in map(float, sys.argv[3:]):
            t = time.time(); al = np.radians(deg); c = f'{case}_{deg:g}'; shutil.rmtree(c, ignore_errors=True); [shutil.copytree(f'{case}/{d}', f'{c}/{d}') for d in ('constant', 'system')]; solve(c, Q, 180., 180, n=4, every=60, aoa=al); H = []
            for n in (60, 120, 180):
                d = drag(c, Q, 180., t=n, mult=2); X = sum(d[k]['D'] for k in Q); Z = sum(d[k]['Fz'] for k in Q); H.append((n, X*np.cos(al)+Z*np.sin(al), Z*np.cos(al)-X*np.sin(al)))
            q = .5*RHO*180**2; o = dict(kind=kind, deg=deg, CdA_mm2=H[-1][1]/q*1e6, D=H[-1][1], L=H[-1][2], history=H, parts={k: dict(X=d[k]['D'], Z=d[k]['Fz'], D=d[k]['D']*np.cos(al)+d[k]['Fz']*np.sin(al)) for k in Q}); json.dump(o, open(f'results/angle_{kind}_{deg:g}.json', 'w'), default=float, indent=1)
            print(kind, deg, 'deg: drag area %.1f mm2, drag %.2f N, lift %.1f N' % (o['CdA_mm2'], o['D'], o['L']), {k: round(float(v['D']), 2) for k, v in o['parts'].items()}, 'drag history', [round(float(h[1]), 2) for h in H], round(time.time()-t), 's', flush=True)
