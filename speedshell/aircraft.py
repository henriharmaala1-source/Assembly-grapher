"""3D runs of the whole aircraft. python3 aircraft.py mesh|solve|report <variant> [iterations] [cores]"""
import sys, time, json, os; from cfd3d import *
P = np.array([.085, 1.56, 1.67, .135, 1.8, 1.5, .030])           # final body, see scan.py
POD2 = dict(R=.0192, nose=.028, cyl=.056, tail=.088, a=1.9, b=2.0, at=2.0, bt=1.3)      # from podscan.py, long enough to reach the motor screws
VAR = dict(base={}, bodyonly=dict(only=['body']), roundbody=dict(only=['body'], Rm=.0317, square=False),
           ref={},                                               # same as base, with the 0.8 mm trailing edge that can be printed
           latetail=dict(p=dict(esc_in_tail=0.)),                # body starts to taper only after the arms
           pod2=dict(pod=POD2), both=dict(pod=POD2, p=dict(esc_in_tail=0.)),      # slimmer, shorter pods (kept); both = not run to the end, latetail gave nothing
           thinarm=dict(pod=POD2, arm=dict(t=.006)), final=dict(pod=POD2), coarse=dict(pod=POD2, h=.1067), fine=dict(pod=POD2, h=.06))
VAR['optthin'] = dict(pod=POD2, outline='pod', arm=dict(t=.0055))  # same with 5.5 mm arms instead of 7.5
VAR['optpod'] = dict(pod=POD2, outline='pod')                    # pod outline from shapeopt.py, motor and arms where they were
G_POD, G_ARM = POD, ARM
def outlined(x0, tag):
    import geom as G; from shapeopt import Problem; R = json.load(open(f'results/shapeopt_{tag}.json')); S = Problem(R['spec']); keep = G.podprofile; G.podprofile = lambda P=None, n=120: S.profile(np.array(R['z']), 60); F = G.pod(x0+POD2['nose']-S.val(R['z'])['nose']*1e-3); G.podprofile = keep; return F
def parts(v):
    c = VAR[v]; pod_ = dict(G_POD, **c.get('pod', {})); arm_ = dict(G_ARM, **c.get('arm', {})); x0 = x_pod(P)+c.get('shift', 0); pp = np.array([c.get('p', {}).get(n, q) for n, q in zip(NAMES, P)]); B = body(pp, c.get('Rm', REQ), c.get('square', True)); o = dict(body=B, arm=arm(x0, .012, arm_, pod_), pod=outlined(x0, c['outline']) if 'outline' in c else pod(x0, pod_)); return {k: o[k] for k in c.get('only', o)}
ROOT = '/tmp/c3/'
if __name__ == '__main__':
    a, v = sys.argv[1:3]; its = int(sys.argv[3]) if len(sys.argv) > 3 else 300; n = int(sys.argv[4]) if len(sys.argv) > 4 else 1; case = ROOT+v; t = time.time(); Q = parts(v)
    if a == 'mesh': print(v, mesh(case, Q, .524, lev=VAR[v].get('lev', 6), h=VAR[v].get('h', .08), fine=('arm',)), round(time.time()-t), 's')
    if a == 'solve': solve(case, Q, 180., its, n=n, every=max(its//4, 1), start=sys.argv[5] if len(sys.argv) > 5 else None); print(v, 'solved', round(time.time()-t), 's')
    if a == 'comp':                                               # compressible air on the same mesh. speed in m/s as the 5th argument
        U = float(sys.argv[5]); c2 = f'{case}_M{U:.0f}'; shutil.rmtree(c2, ignore_errors=True); [shutil.copytree(f'{case}/{d}', f'{c2}/{d}') for d in ('constant', 'system')]; solve(c2, Q, U, its, n=n, comp=True, every=max(its//4, 1), hot=(case, '200') if U == 180 else None); d = drag(c2, Q, U, comp=True); h = history(c2, Q, U, comp=True)
        print(v, U, 'm/s compressible', round(time.time()-t), 's', round(d['CdA_mm2'], 1), {k: (round(q['Dp'], 2), round(q['Dv'], 2)) for k, q in d.items() if isinstance(q, dict)}, [(int(i), float(j)) for i, j in h]); json.dump(dict(U=U, drag=d, history=h), open(f'results/3d_{v}_M{U:.0f}.json', 'w'), default=float, indent=1)
    if a == 'more': more(case, its, n, every=100); print(v, 'continued', round(time.time()-t), 's')
    if a in ('solve', 'more', 'report'): d = drag(case, Q, 180.); h = history(case, Q, 180.); print(v, json.dumps({k: ({a: float('%.4g' % b) for a, b in q.items()} if isinstance(q, dict) else round(float(q), 1)) for k, q in d.items()})); print('  history', [(int(i), float(j)) for i, j in h]); os.makedirs('results', exist_ok=True); json.dump(dict(drag=d, history=h), open(f'results/3d_{v}.json', 'w'), default=float, indent=1)
