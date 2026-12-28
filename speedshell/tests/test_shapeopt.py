import json, os, sys, numpy as np; D = os.path.join(os.path.dirname(__file__), '..'); sys.path.insert(0, D); from shapeopt import Problem, optimise
load = lambda n: Problem(json.load(open(f'{D}/limits/{n}.json')))
def test_limits_are_met_by_the_real_outline():                    # checked on the exported outline, not on the optimiser's own numbers
    for n in ('pod', 'round_body'):
        P = load(n); rng = np.random.default_rng(0); Z = [z for z in (P.nearest(rng.random(len(P.names))) for _ in range(12)) if z is not None]; assert len(Z) >= 6
        for z in Z:
            x, r = P.profile(z); xs, xe, R, N, T, *_ = P.parts(z); X = x*1e3+xs-N; assert x[-1]*1e3 <= P.Lm+.05 and r.max()*1e3 <= P.Rm+.05
            for k in P.ko: assert np.interp(np.linspace(k['x0'], k['x1'], 50), X, r*1e3, left=-1, right=-1).min() >= k['r']+P.wall-.15, k['name']
            if P.fx: assert np.allclose(np.interp(np.linspace(P.fx['x0'], P.fx['x1'], 20), X, r*1e3), P.fx['r'], atol=1e-6)
def test_finds_the_answer_on_a_known_problem():                   # fake drag = skin area, so the best shape is the smallest one that still holds the parts
    P = load('pod'); area = lambda z: (lambda x, r: 2e6*np.pi*np.sum((r[1:]+r[:-1])/2*np.hypot(np.diff(x), np.diff(r))))(*P.profile(z)); Z, y = optimise(P, lambda Z: np.array([area(z) for z in Z]), first=30, rounds=6, log=lambda q: None)
    from scipy.optimize import minimize; best = min(minimize(lambda a: area(a)/1e4, z, method='SLSQP', bounds=[(0, 1)]*len(z), constraints=dict(type='ineq', fun=P.room)).fun for z in Z[np.argsort(y)[:4]])*1e4; assert P.ok(Z[np.argmin(y)]) and y.min() < 1.01*best
