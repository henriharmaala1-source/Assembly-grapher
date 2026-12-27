"""Axisymmetric RANS (OpenFOAM simpleFoam, k-omega SST, mesh resolved down to the wall) of a body of revolution.
run(name, x, r) -> dict with pressure / friction drag. Lengths in m, air at 20 C. Forces are integrated here, from p and the wall-cell velocity,
because function objects crash in Ubuntu's OpenFOAM 1912 package."""
import os, re, subprocess, shutil, numpy as np
OF = 'export WM_PROJECT_DIR=/usr/share/openfoam OMP_NUM_THREADS=1; '                 # Ubuntu package: programs are on the PATH
NU, RHO, HALF = 1.516e-5, 1.204, np.radians(2.5)
TU, NUTR = .01, 10.                                                # inflow turbulence. Friction along the wall is turbulent from the nose on, as expected on a printed surface
HEAD = 'FoamFile\n{{ version 2.0; format ascii; class {c}; location "{l}"; object {o}; }}\n'
def w(case, path, txt, cls='dictionary'):
    f = os.path.join(case, path); os.makedirs(os.path.dirname(f), exist_ok=True); open(f, 'w').write(HEAD.format(c=cls, l=os.path.dirname(path), o=os.path.basename(path))+txt)
def solve_ratio(d0, n, T):                                       # growth ratio so that n cells starting at d0 span T
    lo, hi = np.full_like(T, 1.00001), np.full_like(T, 2.)
    for _ in range(80): m = (lo+hi)/2; big = d0*(m**n-1)/(m-1) > T; hi = np.where(big, m, hi); lo = np.where(big, lo, m)
    return (lo+hi)/2
def grid(x, r, ni=220, nj=100, y0=3e-6, far=15.):
    """O-grid from the nose axis round to the tail axis. Returns X, R of shape (ni+1, nj+1)."""
    L = x[-1]-x[0]; s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(r)))]; S = s[-1]; t = np.linspace(0, 1, ni+1)
    # point density follows curvature: turning angle plus arc length, plus clustering at both tips
    th = np.unwrap(np.arctan2(np.gradient(r, s), np.gradient(x, s))); k = np.abs(np.gradient(th, s))*S; k = np.minimum(k, 60); z = s/S
    dens = 1+.5*k**.6+5*np.exp(-z/.03)+5*np.exp(-(1-z)/.03); g = np.hanning(41); g /= g.sum(); zz = np.linspace(0, 1, 2001); dz = np.convolve(np.pad(np.interp(zz, z, dens), 20, 'edge'), g, 'valid')
    c = np.r_[0, np.cumsum((dz[1:]+dz[:-1])/2)]; u = np.interp(t, c/c[-1], zz); xb, rb = np.interp(u*S, s, x), np.interp(u*S, s, r); rb[0] = rb[-1] = 0
    n = np.stack([-np.gradient(rb), np.gradient(xb)], 1); n /= np.linalg.norm(n, axis=1)[:, None]; n[0], n[-1] = (-1, 0), (1, 0)
    for _ in range(6): n[1:-1] = .25*n[:-2]+.5*n[1:-1]+.25*n[2:]; n /= np.linalg.norm(n, axis=1)[:, None]
    xm = (x[0]+x[-1])/2; Rf = far*L; a = np.pi*(1-(.55*t+.45*(1-np.cos(np.pi*u))/2)); xo = xm+Rf*np.cos(a); ro = Rf*np.sin(a); ro[0] = ro[-1] = 0
    T = np.hypot(xo-xb, ro-rb); q = solve_ratio(y0, nj, T)[:, None]; e = (q**np.arange(nj+1)-1)/(q-1)*y0/T[:, None]; e /= e[:, -1:]; d = e*T[:, None]
    b = np.clip(np.log(np.maximum(d, 1e-9)/(.01*L))/np.log(100), 0, 1); b = b*b*(3-2*b); far_dir = np.stack([xo-xb, ro-rb], 1)/T[:, None]
    X, Q = (xb[:, None]+d*((1-b)*n[:, :1]+b*far_dir[:, :1])), (rb[:, None]+d*((1-b)*n[:, 1:]+b*far_dir[:, 1:])); Q[0] = Q[-1] = 0; return X, Q
def folded(X, Q):
    P = np.stack([X, Q], -1); A, B, C, D = P[:-1, :-1], P[1:, :-1], P[1:, 1:], P[:-1, 1:]; cr = lambda u, v: u[..., 0]*v[..., 1]-u[..., 1]*v[..., 0]
    return int(sum(((cr(b-a, c-b) < -1e-20)).sum() for a, b, c in ((A, B, C), (B, C, D), (C, D, A), (D, A, B))))
def polymesh(case, X, Q):
    n0, n1 = X.shape; nc, nj = n0-1, n1-1; ax = Q < 1e-13; idx = np.zeros((n0, n1, 2), int); P = []
    for i in range(n0):
        for j in range(n1):
            if ax[i, j]: idx[i, j] = len(P); P.append((X[i, j], 0, 0))
            else:
                for k, sg in enumerate((-1, 1)): idx[i, j, k] = len(P); P.append((X[i, j], Q[i, j]*np.cos(HALF), sg*Q[i, j]*np.sin(HALF)))
    def face(*v):
        o = []
        for q in v:
            if q not in o: o.append(int(q))
        return o if len(o) > 2 else None
    c = lambda i, j: i*nj+j; I, W = [], dict(body=[], far=[], front=[], back=[])
    for i in range(1, nc):
        for j in range(nj): I.append((face(idx[i, j, 0], idx[i, j+1, 0], idx[i, j+1, 1], idx[i, j, 1]), c(i-1, j), c(i, j)))      # normal along +i
    for i in range(nc):
        for j in range(n1):
            f = face(idx[i, j, 0], idx[i, j, 1], idx[i+1, j, 1], idx[i+1, j, 0])                                                 # normal along +j
            if j == 0: W['body'].append((f[::-1], c(i, 0)))
            elif j == nj: W['far'].append((f, c(i, j-1)))
            else: I.append((f, c(i, j-1), c(i, j)))
        for j in range(nj): W['front'].append((face(idx[i, j, 1], idx[i+1, j, 1], idx[i+1, j+1, 1], idx[i, j+1, 1]), c(i, j))); W['back'].append((face(idx[i, j, 0], idx[i, j+1, 0], idx[i+1, j+1, 0], idx[i+1, j, 0]), c(i, j)))
    I.sort(key=lambda q: (q[1], q[2])); F, O, N, B = [q[0] for q in I], [q[1] for q in I], [q[2] for q in I], []
    for nm, ty in (('body', 'wall'), ('far', 'patch'), ('front', 'wedge'), ('back', 'wedge')): B.append(f'{nm} {{ type {ty}; nFaces {len(W[nm])}; startFace {len(F)}; }}'); F += [f for f, a in W[nm]]; O += [a for f, a in W[nm]]
    d = 'constant/polyMesh/'; J = '\n'.join; w(case, d+'points', f'{len(P)}\n(\n'+J(f'({a:.12g} {b:.12g} {e:.12g})' for a, b, e in P)+'\n)\n', 'vectorField'); w(case, d+'faces', f'{len(F)}\n(\n'+J(f'{len(f)}({" ".join(map(str, f))})' for f in F)+'\n)\n', 'faceList')
    w(case, d+'owner', f'{len(O)}\n(\n'+J(map(str, O))+'\n)\n', 'labelList'); w(case, d+'neighbour', f'{len(N)}\n(\n'+J(map(str, N))+'\n)\n', 'labelList'); w(case, d+'boundary', f'{len(B)}\n(\n'+J(B)+'\n)\n', 'polyBoundaryMesh')
def setup(case, U, its, every):
    k = 1.5*(TU*U)**2; om = k/(NUTR*NU); wd = 'front { type wedge; } back { type wedge; }'; io = lambda v: f'type inletOutlet; inletValue uniform {v}; value uniform {v};'
    def fld(n, dim, val, body, far, cls='volScalarField'): w(case, '0/'+n, f'dimensions {dim}; internalField uniform {val}; boundaryField {{ body {{ {body} }} far {{ {far} }} {wd} }}\n', cls)
    fld('U', '[0 1 -1 0 0 0 0]', f'({U} 0 0)', 'type noSlip;', f'type freestreamVelocity; freestreamValue uniform ({U} 0 0);', 'volVectorField'); fld('p', '[0 2 -2 0 0 0 0]', 0, 'type zeroGradient;', 'type freestreamPressure; freestreamValue uniform 0;')
    fld('k', '[0 2 -2 0 0 0 0]', k, 'type fixedValue; value uniform 1e-12;', io(k)); fld('omega', '[0 0 -1 0 0 0 0]', om, f'type omegaWallFunction; value uniform {om};', io(om)); fld('nut', '[0 2 -1 0 0 0 0]', NU, 'type nutLowReWallFunction; value uniform 0;', 'type calculated; value uniform 0;')
    w(case, 'constant/transportProperties', f'transportModel Newtonian; nu {NU};\n'); w(case, 'constant/turbulenceProperties', 'simulationType RAS; RAS { RASModel kOmegaSST; turbulence on; printCoeffs off; }\n')
    w(case, 'system/controlDict', f'application simpleFoam; startFrom startTime; startTime 0; stopAt endTime; endTime {its}; deltaT 1; writeControl timeStep; writeInterval {every}; purgeWrite 0; writeFormat ascii; writePrecision 9; runTimeModifiable no;\n')
    w(case, 'system/fvSchemes', '''ddtSchemes { default steadyState; } gradSchemes { default Gauss linear; grad(U) cellLimited Gauss linear 1; grad(k) cellLimited Gauss linear 1; grad(omega) cellLimited Gauss linear 1; }
divSchemes { default none; div(phi,U) bounded Gauss linearUpwind grad(U); div(phi,k) bounded Gauss limitedLinear 1; div(phi,omega) bounded Gauss limitedLinear 1; div((nuEff*dev2(T(grad(U))))) Gauss linear; }
laplacianSchemes { default Gauss linear limited 0.5; } interpolationSchemes { default linear; } snGradSchemes { default limited 0.5; } wallDist { method meshWave; }\n''')
    w(case, 'system/fvSolution', '''solvers { p { solver GAMG; smoother DICGaussSeidel; tolerance 1e-10; relTol 0.02; } "(U|k|omega)" { solver PBiCGStab; preconditioner DILU; tolerance 1e-12; relTol 0.02; } }
SIMPLE { nNonOrthogonalCorrectors 0; consistent yes; } relaxationFactors { equations { U 0.8; k 0.6; omega 0.6; } fields { p 0.6; } }\n''')
def field(case, t, n, m):                                        # first m cell values
    s = open(f'{case}/{t}/{n}').read(); s = s[s.index('internalField'):]; s = s[s.index('(')+1:s.index('boundaryField')]; return np.array([float(q) for q in re.findall(r'[-+\d.eE]+', s)]).reshape(m, -1) if n == 'U' else np.array(s.replace(')', ' ').replace(';', ' ').split(), float)
def forces(case, t, X, Q):
    """Drag of the full 360 degrees: pressure and friction parts, N. Also returns Cp-ready wall data."""
    ni, nj = X.shape[0]-1, X.shape[1]-1; U = field(case, t, 'U', ni*nj)[::nj]; p = field(case, t, 'p', ni*nj)[::nj]; dx, dr = np.diff(X[:, 0]), np.diff(Q[:, 0]); ds = np.hypot(dx, dr); rm = (Q[1:, 0]+Q[:-1, 0])/2
    cx, cr = .25*(X[:-1, 0]+X[1:, 0]+X[:-1, 1]+X[1:, 1]), .25*(Q[:-1, 0]+Q[1:, 0]+Q[:-1, 1]+Q[1:, 1]); y = np.abs((cx-X[:-1, 0])*-dr+(cr-Q[:-1, 0])*dx)/ds; ut = (U[:, 0]*dx+U[:, 1]*dr)/ds; tau = RHO*NU*ut/y
    A = 2*np.pi*rm; return float(np.sum(RHO*p*dr*A)), float(np.sum(tau*dx*A)), dict(x=(X[1:, 0]+X[:-1, 0])/2, p=RHO*p, tau=tau, yp=y*np.sqrt(abs(tau)/RHO)/NU)
def run(name, x, r, U=180., its=1200, root='/tmp/axi', full=False, **kw):
    x, r = np.asarray(x, float), np.asarray(r, float); case = f'{root}/{name}'; shutil.rmtree(case, ignore_errors=True); os.makedirs(case); X, Q = grid(x, r, **kw); fo = folded(X, Q); polymesh(case, X, Q); every = max(its//6, 1); setup(case, U, its, every)
    subprocess.run(['bash', '-c', OF+f'cd {case} && simpleFoam > log 2>&1']); ts = sorted((int(d) for d in os.listdir(case) if d.isdigit() and d != '0')); q = .5*RHO*U*U; A = np.pi*r.max()**2
    if not ts: return dict(name=name, D=np.nan, folded=fo)
    h = [forces(case, t, X, Q) for t in ts]; pr, vi, wall = h[-1]; D = [a+b for a, b, _ in h]; s = np.hypot(np.diff(x), np.diff(r)); Aw = float(np.sum(np.pi*(r[1:]+r[:-1])*s)); L = x[-1]-x[0]; d = 2*r.max(); Cf = .455/np.log10(U*L/NU)**2.58
    o = dict(name=name, D=pr+vi, Dp=pr, Dv=vi, CdA=(pr+vi)/q, Cd=(pr+vi)/q/A, Cwet=(pr+vi)/q/Aw, hoerner=Cf*(1+1.5*(d/L)**1.5+7*(d/L)**3), Awet=Aw, drift=abs(D[-1]-D[-2])/D[-1], its=ts[-1], cells=(X.shape[0]-1)*(X.shape[1]-1), folded=fo, yplus=float(wall['yp'].max()), xsep=float(np.min(wall['x'][(wall['tau'] < 0) & (wall['x'] > x[0]+.3*L)], initial=x[-1])))
    if full: o.update(wall=wall, X=X, Q=Q, case=case, t=ts[-1])
    return o
if __name__ == '__main__':                                       # check: 5:1 ellipsoid on three grids against Hoerner's fit to measured data
    from multiprocessing import Pool; import time; t0 = time.time()
    t = np.linspace(0, np.pi, 1500); x, r = .2*(1-np.cos(t)), .04*np.sin(t)
    with Pool(3) as p: R = [q.get() for q in [p.apply_async(run, (f'ell{k}', x, r), dict(ni=int(220*f), nj=int(100*f), y0=3e-6/f, its=n)) for k, (f, n) in enumerate(((.5, 600), (.6, 700), (.75, 700)))]]
    for q in R: print({k: (round(v, 5) if isinstance(v, float) else v) for k, v in q.items()})
    print(round(time.time()-t0), 's')
