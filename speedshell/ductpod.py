"""Motor pod with cooling air through the motor: axisymmetric CFD of the outside and the duct together.   python3 ductpod.py mesh|run <case> [iterations]
Air enters a ring behind the propeller, passes the motor through a ring with the same open area, and leaves backwards through the slot behind the spinning can.
Lengths in mm in the outline, x = 0 at the front face of the motor. The motor's own air passage is a guess (OPEN mm2), blades and struts are left out."""
import json, os, re, shutil, subprocess, sys, time, numpy as np, axi; from axi import w, OF, NU, RHO; from shapeopt import Problem
OPEN = 130.                                                      # open area through the windings, mm2 (guess)
CASES = dict(sealed=None, a=dict(gi=.7, ge=.4), b=dict(gi=.7, ge=.6), c=dict(gi=1.0, ge=.6), d=dict(gi=.5, ge=.4), e=dict(gi=.75, ge=.45, ramp=1), f=dict(gi=.5, ge=.4, ramp=1), g=dict(gi=.5, ge=.3, ramp=1, thick=.1), w3=dict(nose=6., ge=.3, thick=.1), w4=dict(nose=6., ge=.4), k3=dict(gi=1.8, ge=.3, thick=.1), k4=dict(gi=1.8, ge=.4), n4=dict(nose=4., ge=.4), n5=dict(nose=4., ge=.55), n3=dict(nose=3.3, ge=.3, thick=.1), tail=dict(gi=.6, ge=None, hole=2.6, ramp=1))
R_ = json.load(open('results/shapeopt_pod.json')); S_ = Problem(R_['spec']); rad = lambda x: S_.radius(np.array(R_['z']), np.asarray(x, float)); XT, TIP = 128., -S_.val(R_['z'])['nose']
def smooth(P, n=12):                                             # centripetal Catmull-Rom through the points
    P = np.array(P, float); P = np.vstack([2*P[0]-P[1], P, 2*P[-1]-P[-2]]); O = []
    for a, b, c, d in zip(P[:-3], P[1:-2], P[2:-1], P[3:]):
        t = np.r_[0, np.cumsum(np.sqrt([np.linalg.norm(b-a), np.linalg.norm(c-b), np.linalg.norm(d-c)]))]; s = np.linspace(t[1], t[2], n, endpoint=False)[:, None]; L = lambda p, q, i, j: (t[j]-s)/(t[j]-t[i])*p+(s-t[i])/(t[j]-t[i])*q; A1, A2, A3 = L(a, b, 0, 1), L(b, c, 1, 2), L(c, d, 2, 3); B1, B2 = L(A1, A2, 0, 2), L(A2, A3, 1, 3); O.append(L(B1, B2, 1, 2))
    return np.vstack(O+[P[-2:-1]])
def nose(x1): u = 1-np.cos(np.linspace(0, np.pi/2, 60)); x = TIP+(x1-TIP)*u; r = rad(x); r[0] = 0; return np.c_[x, r]
def tail(x0, cut, d0=0., fade=30.):                              # outer skin from x0 back, lowered by d0 at its front; round end
    x = np.linspace(x0, cut, 90); return np.c_[x, rad(x)-d0*np.clip(1-(x-x0)/fade, 0, 1)**2*(1+2*np.clip((x-x0)/fade, 0, 1))]
def cap(x, r): a = np.linspace(0, np.pi/2, 8)[1:]; return np.c_[x+r*np.sin(a)*.9, r*np.cos(a)]
def outline(c):
    """[centre body, ring] as point lists. Ring is None when sealed."""
    if c is None: T = tail(42., XT); A = np.vstack([nose(-.5), [[x, 19.2] for x in np.linspace(0, 40, 20)], T, cap(*T[-1])]); A[-1, 1] = 0; return A, None
    if 'nose' in c: return nosehole(c)
    ri = 13. if c.get('ramp') else 12.; ro = np.sqrt(ri**2+OPEN/np.pi); gi, ge, xl = c['gi'], c['ge'], c.get('xl', -4.); rl = float(rad(xl))-c.get('lip', .5); off = float(rad(xl))-(rl-.3-gi)      # lip front point (xl, rl); spinner ends a gap gi below it
    q = np.clip((nose(xl+.3)[:, 0]-TIP)/(xl-4-TIP), 0, 1); F = nose(xl+.3); F[:, 1] -= off*q*q*(3-2*q); F = F[np.r_[True, np.diff(F[:, 1]) > 0]] if (np.diff(F[:, 1]) <= 0).any() else F; e = F[-1]
    A = [F, smooth([*F[-6::2], (e[0]+.8, e[1]-.15), (e[0]+1.5, e[1]-1.1), (e[0]+2.3, 13.4), (e[0]+3.4, 12.0), (1.4, 11.8), (4.5, ri), (20, ri), (34, ri)])]; A[1] = A[1][np.argmax(A[1][:, 0] > e[0]+.05):]
    o = lambda x: (x, float(rad(x))); lip = [(.0, 19.2), o(-1.), o(-2.), o(xl+1.2), (xl+.4, float(rad(xl+.4))-.08), (xl, rl), (xl+.25, rl-.3), (xl+.9, rl-.36), (xl+1.8, rl-.6), (xl+3., rl-2.0), (xl+4.4, 14.5), (3, ro), (20, ro), (33, ro)]
    if c.get('ramp'):                                            # gentle ramp in and out, as in the P-51: slow the air down smoothly, then speed it up again
        m = lambda t: 3*t*t-2*t**3; X = np.linspace(e[0]+.8, 10, 26); t = m(np.clip((X-X[0])/(X[-1]-X[0]), 0, 1)); lo = (e[1]+.02)*(1-t)+ri*t; A[1] = smooth([*F[-6::2], *np.c_[X, lo], (20, ri), (33, ri)]); A[1] = A[1][np.argmax(A[1][:, 0] > e[0]+.05):]; X = np.linspace(xl+.9, 10.5, 24); t = m(np.clip((X-e[0]-.8)/(10-e[0]-.8), 0, 1)); hi = (rl-.36)*(1-t)+ro*t
        lip = lip[:7]+[*zip(X, hi)]+[(20, ro), (32, ro)]
    if ge and c.get('ramp'):
        X = np.linspace(33, 43.2, 22); t = m((X-33)/10.2); A += [smooth([*np.c_[X, ri*(1-t)+(18.42-ge)*t], (44.5, 18.42-ge), (46.5, 18.3-ge), (48.5, 18.05-ge)])[1:]]; T = tail(48.5, XT, float(rad(48.5))-(18.05-ge)); A += [T[1:], cap(*T[-1])]; X = X[1:]-.3; t = m(np.clip((X-32.7)/10.2, 0, 1)); B = smooth([*lip, *np.c_[X, ro*(1-t)+18.46*t], (43.7, 18.5), (44.0, 18.62), (44.0, 18.85), (43.6, 19.02), (41, 19.17), (30, 19.2), (15, 19.2), (3, 19.2)]); B = B[::-1]
    elif ge:
        A += [smooth([(34, ri), (36.5, ri+.5), (39, 14.6), (41, 17.), (42.6, 18.4-ge), (44.5, 18.42-ge), (46.5, 18.3-ge), (48.5, 18.05-ge)])[1:]]; x0 = 48.5; T = tail(x0, XT, float(rad(x0))-(18.05-ge)); A += [T[1:], cap(*T[-1])]; B = smooth([*lip, (36, ro+.5), (38.2, 15.6), (40, 17.5), (41.8, 18.4), (43.6, 18.5), (44.0, 18.62), (44.0, 18.85), (43.6, 19.02), (41, 19.17), (30, 19.2), (15, 19.2), (3, 19.2)]); B = B[::-1]
    else:                                                        # hollow tail, open at the end
        h = c['hole']; X = np.linspace(80, 127, 900); xe = float(X[np.argmin(np.abs(rad(X)-h-.8))]); A += [smooth([(33.5, ri), (40, 12), (46, 9.5), (52, 6), (56, 2.6), (57.2, 0)])[1:]]; q = np.linspace(48, xe-1.2, 14); inn = np.c_[q, rad(q)-1.2]; out = np.c_[np.linspace(xe-1, 46, 30), rad(np.linspace(xe-1, 46, 30))]
        B = smooth([*lip, (38, ro+.8), (43, 15.8), *inn, (xe, h), (xe+.25, h+.3), (xe, h+.75), *out, (41, 19.2), (20, 19.2), (3, 19.2)])[::-1]
    A = np.vstack(A); A[0, 1] = A[-1, 1] = 0; return A, B
def nosehole(c):
    """Air in through a hole in the spinner tip, round the nut, through openings in the propeller hub (same open area as the motor), out through the slot."""
    h, ge, ri = c['nose'], c['ge'], 12.; ro = np.sqrt(ri**2+OPEN/np.pi); o = lambda x: (x, float(rad(x))); X = np.linspace(-23, -15, 2000); xo = float(X[np.argmin(np.abs(rad(X)-h-.55))]); m = lambda t: 3*t*t-2*t**3
    X = np.linspace(33, 43.2, 22); t = m((X-33)/10.2); a = np.linspace(0, np.pi/2, 7); tip = np.c_[-18.3+.9*(1-np.cos(a)), .8*np.sin(a)]; A = [smooth([*tip, (-15.8, 3.3), (-13.6, 5.5), (-11.2, 7.8), (-9, 8.5), (-5, 8.6), (-1.5, 8.8), (1.5, 9.7), (6, 11.6), (10, ri), (20, ri), *np.c_[X, ri*(1-t)+(18.42-ge)*t], (44.5, 18.42-ge), (46.5, 18.3-ge), (48.5, 18.05-ge)])]; T = tail(48.5, XT, float(rad(48.5))-(18.05-ge)); A += [T[1:], cap(*T[-1])]
    X = X[1:]-.3; t = m(np.clip((X-32.7)/10.2, 0, 1)); B = smooth([o(-14.), o(-16.), o(xo+2.2), o(xo+1.3), (xo+.55, float(rad(xo+.55))-.05), (xo+.12, h+.62), (xo+.05, h+.35), (xo+.35, h+.08), (xo+1.1, h), (-18.2, h+.15), (-15.8, max(6.3, h+1.6)), (-13.6, max(8.3, min(h+2.7, 8.8))), (-11.2, 10.1), (-9, 10.68), (-5, 10.75), (-1.5, 10.9), (1.5, 11.65), (6, 13.2), (10, ro), (20, ro), (32, ro), *np.c_[X, ro*(1-t)+18.46*t], (43.7, 18.5), (44.0, 18.62), (44.0, 18.85), (43.6, 19.02), (41, 19.17), (30, 19.2), (15, 19.2), (3, 19.2), o(0.), o(-1.5), o(-3), o(-5), o(-7.5), o(-10), o(-12)])[::-1]; A = np.vstack(A); A[0, 1] = A[-1, 1] = 0; return A, B
def mesh(case, A, B, y1=.005, thick=.15, h0=.07, far=1500.):
    import gmsh; gmsh.initialize(); gmsh.option.setNumber('General.Verbosity', 1); g = gmsh.model.geo; pt = lambda p: [g.addPoint(float(x), float(r), 0) for x, r in p]
    def thin(P): k = [0]; [k.append(i) for i in range(1, len(P)) if np.linalg.norm(P[i]-P[k[-1]]) > .06 or i == len(P)-1]; return P[k]
    a = pt(thin(A)); la = [g.addLine(p, q) for p, q in zip(a[:-1], a[1:])]; ps = a[:]
    c0 = g.addPoint(50, 0, 0); f1, f2, f3 = g.addPoint(50-far, 0, 0), g.addPoint(50, far, 0), g.addPoint(50+far, 0, 0); arcs = [g.addCircleArc(f1, c0, f2), g.addCircleArc(f2, c0, f3)]; ax = [g.addLine(f1, a[0]), g.addLine(a[-1], f3)]; loops = [g.addCurveLoop([ax[0], *la, ax[1], -arcs[1], -arcs[0]])]; lb = []
    if B is not None: b = pt(thin(B[:-1] if np.linalg.norm(B[0]-B[-1]) < .05 else B)); lb = [g.addLine(p, q) for p, q in zip(b, b[1:]+b[:1])]; loops.append(g.addCurveLoop(lb)); ps += b
    s = g.addPlaneSurface(loops); g.synchronize(); F = gmsh.model.mesh.field; W = la+lb
    d = F.add('Distance'); F.setNumbers(d, 'CurvesList', W); F.setNumber(d, 'Sampling', 3); m = F.add('MathEval'); F.setString(m, 'F', f'Min({h0}*1.6 + 0.13*F{d}, 130)'); tips = F.add('Distance'); F.setNumbers(tips, 'PointsList', [a[0], a[-1]]); m2 = F.add('MathEval'); F.setString(m2, 'F', f'{h0}*0.6+0.12*F{tips}'); mn = F.add('Min'); F.setNumbers(mn, 'FieldsList', [m, m2]); F.setAsBackgroundMesh(mn)
    bl = F.add('BoundaryLayer'); F.setNumbers(bl, 'CurvesList', W); F.setNumber(bl, 'Size', y1); F.setNumber(bl, 'Ratio', 1.3); F.setNumber(bl, 'Thickness', thick); F.setNumber(bl, 'Quads', 1); F.setNumbers(bl, 'PointsList', [a[0], a[-1]]); F.setAsBoundaryLayer(bl)
    for k in ('MeshSizeExtendFromBoundary', 'MeshSizeFromPoints', 'MeshSizeFromCurvature'): gmsh.option.setNumber('Mesh.'+k, 0)
    gmsh.option.setNumber('Mesh.Algorithm', 6); gmsh.model.mesh.generate(2); t, xyz, _ = gmsh.model.mesh.getNodes(); idx = {int(q): i for i, q in enumerate(t)}; X = xyz.reshape(-1, 3)[:, :2]*1e-3; C = []
    for ty, _, n in zip(*gmsh.model.mesh.getElements(2)):
        k = {2: 3, 3: 4}[int(ty)]; C += [[idx[int(v)] for v in q] for q in np.array(n).reshape(-1, k)]
    gmsh.finalize(); return write(case, X, C, A, B)
def write(case, X, C, A, B):                                     # flat mesh -> 5 degree wedge in OpenFOAM's format
    shutil.rmtree(case, ignore_errors=True); os.makedirs(case); X = X.copy(); X[np.abs(X[:, 1]) < 1e-9, 1] = 0; area = lambda c: sum(X[a, 0]*X[b, 1]-X[b, 0]*X[a, 1] for a, b in zip(c, c[1:]+c[:1]))/2; C = [c if area(c) > 0 else c[::-1] for c in C]; used = np.unique(np.concatenate([np.array(c) for c in C])); new = -np.ones(len(X), int); new[used] = np.arange(len(used)); X = X[used]; C = [[int(new[v]) for v in c] for c in C]; cs, sn = np.cos(axi.HALF), np.sin(axi.HALF); P, I = [], np.zeros((len(X), 2), int)
    for i, (x, r) in enumerate(X):
        I[i, 0] = len(P); P.append((x, r*cs, -r*sn))
        if r > 0: I[i, 1] = len(P); P.append((x, r*cs, r*sn))
        else: I[i, 1] = I[i, 0]
    E = {}; [E.setdefault((min(a, b), max(a, b)), []).append((k, a, b)) for k, c in enumerate(C) for a, b in zip(c, c[1:]+c[:1])]; inn, wall, far = [], [], []; cor = np.array([X[c].mean(0) for c in C]); dd = lambda f: [int(v) for i, v in enumerate(f) if v not in f[:i]]
    for (a, b), L in E.items():
        if X[a, 1] == 0 and X[b, 1] == 0: continue                # on the axis: no face
        k, p, q = L[0]; f = dd([I[p, 0], I[q, 0], I[q, 1], I[p, 1]])       # p -> q runs anticlockwise round cell k, so this faces out of it
        if len(L) == 2: o = L[1][0]; inn.append((f if k < o else f[::-1], min(k, o), max(k, o)))
        else: (far if np.hypot(*(X[p]-[.05, 0])) > 1.0 else wall).append((f, k, p, q))
    inn.sort(key=lambda q: (q[1], q[2])); fr = [(dd([I[v, 1] for v in c]), k) for k, c in enumerate(C)]; ba = [(dd([I[v, 0] for v in c])[::-1], k) for k, c in enumerate(C)]
    F, O, N, Bd = [q[0] for q in inn], [q[1] for q in inn], [q[2] for q in inn], []
    for nm, ty, L in (('body', 'wall', wall), ('far', 'patch', far), ('front', 'wedge', fr), ('back', 'wedge', ba)): Bd.append(f'{nm} {{ type {ty}; nFaces {len(L)}; startFace {len(F)}; }}'); F += [q[0] for q in L]; O += [q[1] for q in L]
    d, J = 'constant/polyMesh/', '\n'.join; w(case, d+'points', f'{len(P)}\n(\n'+J('(%.12g %.12g %.12g)' % p for p in P)+'\n)\n', 'vectorField'); w(case, d+'faces', f'{len(F)}\n(\n'+J(f'{len(f)}({" ".join(map(str, f))})' for f in F)+'\n)\n', 'faceList'); w(case, d+'owner', f'{len(O)}\n(\n'+J(map(str, O))+'\n)\n', 'labelList'); w(case, d+'neighbour', f'{len(N)}\n(\n'+J(map(str, N))+'\n)\n', 'labelList'); w(case, d+'boundary', f'{len(Bd)}\n(\n'+J(Bd)+'\n)\n', 'polyBoundaryMesh')
    np.savez(case+'/flat.npz', X=X, wall=np.array([(k, p, q) for _, k, p, q in wall]), cor=cor, C=np.array([c+[-1]*(4-len(c)) for c in C])); return dict(cells=len(C), wall=len(wall), quads=sum(len(c) == 4 for c in C))
def loads(case, t, c):
    """Drag of the full ring from wall pressure and friction, plus the air flow through the duct."""
    m = np.load(case+'/flat.npz'); X, W, cor = m['X'], m['wall'], m['cor']; n = len(cor); U, p = axi.field(case, t, 'U', n), axi.field(case, t, 'p', n); k, a, b = W.T; d = X[b]-X[a]; ds = np.hypot(*d.T); nx = np.c_[d[:, 1], -d[:, 0]]/ds[:, None]; mid = (X[a]+X[b])/2; s = np.sign(((mid-cor[k])*nx).sum(1)); nx *= s[:, None]; y = np.abs(((mid-cor[k])*nx).sum(1)); tx = np.c_[-nx[:, 1], nx[:, 0]]; ut = (U[k, :2]*tx).sum(1); A = 2*np.pi*mid[:, 1]*ds; q = .5*RHO*180**2
    P, V = RHO*p[k]*nx[:, 0]*A, RHO*NU*ut/y*tx[:, 0]*A; o = dict(CdA=(P.sum()+V.sum())/q*1e6, Dp=P.sum()/q*1e6, Dv=V.sum()/q*1e6, yplus=float((y*np.sqrt(np.abs(NU*ut/y))/NU).max()))
    if c is not None:                                            # flow through the motor passage, at x = 10 to 30 mm
        I = (cor[:, 0] > .012) & (cor[:, 0] < .030) & (cor[:, 1] < .0150) & (cor[:, 1] > .0115); C = m['C']; ar = np.array([abs(sum(X[u, 0]*X[v, 1]-X[v, 0]*X[u, 1] for u, v in zip(e, e[1:]+e[:1])))/2 for e in ([int(v) for v in C[i] if v >= 0] for i in np.where(I)[0])]); Q = float((U[I, 0]*ar*2*np.pi*cor[I, 1]).sum()/.018); o.update(flow_g_s=Q*RHO*1e3, capture_mm2=Q/180*1e6, passage_speed=Q/OPEN*1e6)
    return o
if __name__ == '__main__':
    a, name = sys.argv[1:3]; its = int(sys.argv[3]) if len(sys.argv) > 3 else 600; case = '/tmp/duct/'+name; c = CASES[name]; t0 = time.time(); A, B = outline(c)
    if 'mesh' in a: print(name, mesh(case, A, B, thick=(c or {}).get('thick', .15)), round(time.time()-t0), 's'); axi.setup(case, 180., its, its//4); subprocess.run(['bash', '-c', OF+f'cd {case} && checkMesh > log.check 2>&1; grep -E "Mesh OK|\\*\\*\\*|non-orthogonality|skewness" log.check'])
    if 'run' in a:
        axi.setup(case, 180., its, its//4); subprocess.run(['bash', '-c', OF+f'cd {case} && simpleFoam > log 2>&1']); ts = sorted(int(d) for d in os.listdir(case) if d.isdigit() and d != '0'); H = [loads(case, t, c) for t in ts]; print(name, round(time.time()-t0), 's', {k: round(v, 2) for k, v in H[-1].items()}, 'history', [round(h['CdA'], 2) for h in H], flush=True); json.dump(dict(H[-1], history=[h['CdA'] for h in H]), open(f'results/duct_{name}.json', 'w'), indent=1)
