"""Lowest-drag round shape that obeys your limits.   python3 shapeopt.py limits/pod.json [more]     (more = continue from the saved runs)
Limits (mm): keep_out = parts that must fit inside, with a wall around them; fixed = a surface that may not move; max_length, max_radius, max_tail_angle,
min_tail_cone = radius / distance from the tail tip must stay above this, so that no thin spike can grow.
The limits are pure geometry, so they are met exactly. Only the drag needs CFD: about 40 shapes are run, a curve fit (Gaussian process) is made through
them, and the fit's best allowed shapes are run in turn until nothing improves."""
import json, os, sys, time, numpy as np; from scipy.interpolate import CubicSpline; from scipy.optimize import minimize
NU, TV = (.25, .6), (.2, .4, .6, .8)                              # where the free points sit along nose and tail
class Problem:
    def __init__(s, spec):
        s.spec = spec; s.fx = spec.get('fixed'); s.wall = spec.get('wall', 0); s.ko = spec['keep_out']; s.Rm, s.Lm = spec['max_radius'], spec['max_length']
        x0, x1 = min(k['x0'] for k in s.ko), max(k['x1'] for k in s.ko); rk = max(k['r'] for k in s.ko)+s.wall; V = {}
        if not s.fx: V.update(xs=(x0, x0+.6*(x1-x0)), mid=(1, x1-x0), R=(rk, s.Rm))
        r = s.fx['r'] if s.fx else rk; V.update(nose=(.8*r, 5*r), tail=(1.5*r, 9*r)); V.update({f'n{k}': (.6*a, min(1.25*a, .99)) for k, a in enumerate(1-(1-u)**2 for u in NU)}); V.update({f't{k}': (max(.08, 1-1.35*v), 1-.45*v**2) for k, v in enumerate(TV)})
        s.names = list(V); s.lo, s.hi = np.array(list(V.values()), float).T
    def val(s, z): return dict(zip(s.names, s.lo+np.asarray(z)*(s.hi-s.lo)))
    def parts(s, z):
        d = s.val(z)
        if s.fx: xs, xe, R = s.fx['x0'], s.fx['x1'], s.fx['r']
        else: xs, R = d['xs'], d['R']; xe = xs+d['mid']
        h = CubicSpline([0, *NU, 1], [0, *(d[f'n{k}'] for k in range(len(NU))), 1], bc_type=('not-a-knot', (1, 0.))); g = CubicSpline([0, *TV, 1], [1, *(d[f't{k}'] for k in range(len(TV))), 0], bc_type=((1, 0.), (2, 0.)))
        return xs, xe, R, d['nose'], d['tail'], h, g                       # nose: r = R sqrt(h), which gives a round tip. Tail: r = R g
    def radius(s, z, x):
        xs, xe, R, N, T, h, g = s.parts(z); x = np.asarray(x, float); u, v = 1+(x-xs)/N, (x-xe)/T; o = np.full(x.shape, float(R))
        o = np.where(x < xs, np.where(u > 0, R*np.sqrt(np.maximum(h(np.clip(u, 0, 1)), 0)), u*N), o); return np.where(x > xe, np.where(v < 1, R*g(np.clip(v, 0, 1)), (1-v)*T), o)
    def limits(s, z):                                             # name -> room to spare, mm (>= 0 means met)
        xs, xe, R, N, T, h, g = s.parts(z); q = np.linspace(0, 1, 40); o = {k['name']: s.radius(z, np.linspace(k['x0'], k['x1'], 9))-s.wall-k['r'] for k in s.ko}
        o['longest allowed'] = np.array([s.Lm-(N+xe-xs+T)]); o['widest allowed'] = s.Rm-R*g(q); o['steepest tail for printing'] = (np.tan(np.radians(s.spec['max_tail_angle']))+R/T*g(q, 1))*10; o['no thin spike'] = ((R*g(q[:-1])-s.spec['min_tail_cone']*(1-q[:-1])*T) if 'min_tail_cone' in s.spec else np.ones(1)); o['nose keeps widening'] = h(q[:-1], 1)*R/2; o['tail keeps narrowing'] = -g(q[1:], 1)*R/10; return o
    def room(s, z): return np.concatenate(list(s.limits(z).values()))
    def ok(s, z, tol=.02): return s.room(z).min() > -tol
    def nearest(s, z): z = np.clip(z, 0, 1); q = minimize(lambda a: np.sum((a-z)**2), z, jac=lambda a: 2*(a-z), method='SLSQP', bounds=[(0, 1)]*len(z), constraints=dict(type='ineq', fun=s.room), options=dict(maxiter=80)); return q.x if s.ok(q.x) else None
    def profile(s, z, n=260):                                     # metres, starting at the nose tip
        xs, xe, R, N, T, h, g = s.parts(z); t = 1-np.cos(np.linspace(0, np.pi/2, n)); x = np.r_[xs-N+N*t, np.linspace(xs, xe, n//2)[1:-1], xe+T*np.linspace(0, 1, n)]; r = s.radius(z, x); r[0] = r[-1] = 0; return (x-x[0])*1e-3, r*1e-3
class Fit:                                                        # smooth curve fit with its own uncertainty
    def __init__(s, X, y):
        s.X, s.m, s.sd = X, y.mean(), y.std(); s.H = np.c_[np.ones(len(X)), X]; s.y = (y-s.m)/s.sd; n = X.shape[1]; f = lambda t: s._ml(t); best = min((minimize(f, t0, method='L-BFGS-B', bounds=[(-1.6, 3)]*n+[(-9, -3)]) for t0 in (np.r_[np.zeros(n)+a, -6] for a in (0, .8))), key=lambda q: q.fun); s._ml(best.x)
    def K(s, A, B): d = (A[:, None]-B[None])/s.l; return np.exp(-.5*(d**2).sum(-1))
    def _ml(s, t):
        s.l, s.nz = np.exp(t[:-1]), np.exp(t[-1]); s.L = np.linalg.cholesky(s.K(s.X, s.X)+s.nz*np.eye(len(s.X))); W = np.linalg.solve(s.L, s.H); q = np.linalg.solve(s.L, s.y); s.b = np.linalg.lstsq(W, q, rcond=1e-8)[0]; e = q-W@s.b; s.s2 = e@e/len(e); s.a = np.linalg.solve(s.L.T, e); return .5*len(e)*np.log(s.s2)+np.log(np.diag(s.L)).sum()
    def __call__(s, z): k = s.K(np.atleast_2d(z), s.X); v = np.linalg.solve(s.L, k.T); return ((np.c_[np.ones(len(k)), np.atleast_2d(z)]@s.b+k@s.a)*s.sd+s.m)[0], float(np.sqrt(max(s.s2*(1-(v**2).sum(0)[0]), 0))*s.sd)
def propose(P, F, Z, y, kappa, rng, box=1., starts=4):            # allowed shape the fit likes best, within `box` of the best one so far; kappa > 0 also explores
    f = lambda a: (lambda m, e: (m-kappa*e)/F.sd)(*F(a)); b = Z[np.argmin(y)]; B = list(zip(np.maximum(b-box, 0), np.minimum(b+box, 1))); S = [b]+[np.clip(b+rng.normal(0, box/2, len(b)), 0, 1) for _ in range(starts-1)]; Q = [minimize(f, np.clip(a, *np.array(B).T), method='SLSQP', bounds=B, constraints=dict(type='ineq', fun=P.room), options=dict(maxiter=60)) for a in S]; Q = [(q.fun, q.x) for q in Q if P.ok(q.x)]; return min(Q, key=lambda q: q[0])[1] if Q else None
def cfd(a):
    import axi; k, x, r, U, kw = a; o = axi.run(k, x, r, U=U, root='/tmp/sopt', **kw); return dict(CdA=o.get('CdA', np.nan)*1e6, Dp=o.get('Dp', 0), Dv=o.get('Dv', 0), drift=float(o.get('drift', 1)))
def optimise(P, evaluate, first=40, rounds=8, seed=1, log=print, known=None):
    rng = np.random.default_rng(seed); Z = list(known[0]) if known else []; n = len(P.names)
    while len(Z) < first:
        z = P.nearest(rng.random(n))
        if z is not None and all(np.linalg.norm(z-a) > .05 for a in Z): Z.append(z)
    y = np.array(known[1], float) if known else evaluate(Z); log(f'{len(Z)} allowed starting shapes, drag area {np.nanmin(y):.2f} to {np.nanmax(y):.2f} mm2'); stall = 0; box = .25
    for k in range(rounds):
        g = np.isfinite(y) & (y < 1.8*np.nanmin(y)); F = Fit(np.array(Z)[g], np.log(y[g])); N = []
        for kap in (0, 1, 2, 3):
            z = propose(P, F, np.array(Z)[g], y[g], kap, rng, box)
            if z is None or any(np.linalg.norm(z-a) < .01 for a in Z+N): z = P.nearest(np.array(Z)[np.nanargmin(y)]+rng.normal(0, box/3, n))
            if z is not None: N.append(z)
        old = np.nanmin(y); new = evaluate(N); y = np.r_[y, new]; Z += N; pred = np.array([np.exp(F(z)[0]) for z in N]); miss = np.nanmedian(np.abs(pred/new-1)); better = old-np.nanmin(y) > .002*old
        log(f'round {k+1}: search box {box:.2f}, predicted {pred[0]:.2f}, got {new[0]:.2f}, typical miss {miss*100:.1f} %, best {np.nanmin(y):.2f}')
        stall = 0 if better or miss > .015 else stall+1; box = float(np.clip(box*(1.4 if better and miss < .03 else .6 if not better else 1), .04, .5))      # stop only when nothing improves AND the predictions are right
        if stall == 2: break
    return np.array(Z), y
if __name__ == '__main__':
    from multiprocessing import Pool; t0 = time.time(); f = sys.argv[1]; spec = json.load(open(f)); P = Problem(spec); tag = os.path.basename(f)[:-5]; c = [0]; U = spec['speed']
    with Pool(4) as pool:
        def ev(Z): c[0] += 1; R = pool.map(cfd, [(f'{tag}_{c[0]}_{k}', *P.profile(z), U, dict(ni=140, nj=62, y0=4e-6, its=500)) for k, z in enumerate(Z)], 1); return np.array([o['CdA'] if o['drift'] < .004 else np.nan for o in R])
        res = f'results/shapeopt_{tag}.json'; old = json.load(open(res)) if 'more' in sys.argv else None; Z, y = optimise(P, ev, known=old and (lambda q: ([a for a, _ in q], [b for _, b in q]))([(np.array(a), b) for a, b in zip(old['Z'], old['y']) if P.ok(np.array(a), .1)]), rounds=12, first=max(40, 5*len(P.names)), log=lambda q: print(f'[{time.time()-t0:4.0f} s]', q, flush=True)); z = Z[np.nanargmin(y)]
    json.dump(dict(spec=spec, names=P.names, z=z.tolist(), values=P.val(z), CdA=float(np.nanmin(y)), room={k: float(v.min()) for k, v in P.limits(z).items()}, Z=Z.tolist(), y=y.tolist()), open(f'results/shapeopt_{tag}.json', 'w'), indent=1)
    print({k: round(v, 2) for k, v in P.val(z).items()}); [print(f'  {k:32s} room {v.min():6.2f} mm', '<- at the limit' if v.min() < .05 else '') for k, v in P.limits(z).items()]
