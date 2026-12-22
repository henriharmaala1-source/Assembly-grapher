"""Small 3D FEM core: quadratic tets, orthotropic material, bolted-patch ties,
rigid / load-spreading point masses, free-flight statics (inertia relief), modes.
Units: N, mm, tonne, s, MPa."""
import os, tempfile
import numpy as np, scipy.sparse as sp
from scipy.sparse.linalg import eigsh, LinearOperator
from scipy.spatial import cKDTree
import gmsh, pypardiso

# ---------- materials -------------------------------------------------------
def ortho_C(E1, E2, E3, n12, n13, n23, G12, G13, G23):
    S = np.zeros((6, 6))
    S[0, 0], S[1, 1], S[2, 2] = 1/E1, 1/E2, 1/E3
    S[0, 1] = S[1, 0] = -n12/E1; S[0, 2] = S[2, 0] = -n13/E1; S[1, 2] = S[2, 1] = -n23/E2
    S[3, 3], S[4, 4], S[5, 5] = 1/G12, 1/G23, 1/G13       # order xx yy zz xy yz xz
    return np.linalg.inv(S)

def iso_C(E, n): 
    G = E/2/(1+n); return ortho_C(E, E, E, n, n, n, G, G, G)

def rot_z(a):
    """6x6 T with sigma_global = T sigma_local (engineering order xx yy zz xy yz xz)."""
    c, s = np.cos(a), np.sin(a); R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
    ix = [(0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (0, 2)]; T = np.zeros((6, 6))
    for i, (p, q) in enumerate(ix):
        for j, (m, n) in enumerate(ix):
            T[i, j] = R[p, m]*R[q, n] + (R[p, n]*R[q, m] if m != n else 0)
    return T

def turn(C, a): T = rot_z(a); return T @ C @ T.T
def quasi_iso(C): return np.mean([turn(C, a) for a in np.deg2rad([0, 45, 90, 135])], axis=0)

# ---------- mesh ------------------------------------------------------------
EDG = [(0, 1), (1, 2), (0, 2), (0, 3), (2, 3), (1, 3)]    # gmsh tet10 midside order
CURV = 10                    # elements per full circle
def quality(x, e):
    """normalised tet quality: 1 = regular, 0 = flat."""
    p = x[e[:, :4]]; V = np.linalg.det(p[:, 1:]-p[:, :1])/6
    l2 = sum(((p[:, a]-p[:, b])**2).sum(1) for a, b in EDG); return 12*(3*np.abs(V))**(2/3)/l2
def mesh_shape(shape, h, hmin=None, qmin=.03):
    """remesh with slightly different sizes until no sliver is left."""
    best = None
    for f in (1, .93, 1.06, .87, .8, .74):
        x, e = _mesh(shape, h*f, hmin); q = quality(x, e).min()
        if q > qmin: return x, e
        if best is None or q > best[0]: best = q, x, e
    raise RuntimeError(f'mesh quality too low: {best[0]:.2g}')
def _mesh(shape, h, hmin=None):
    """CadQuery object -> (nodes, tet10)."""
    import cadquery as cq
    f = tempfile.mktemp(suffix=".step"); cq.exporters.export(shape, f)
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.importShapes(f); gmsh.model.occ.synchronize()
    o = gmsh.option.setNumber
    o("Mesh.MeshSizeMax", h); o("Mesh.MeshSizeMin", hmin or h/2.5)
    o("Mesh.MeshSizeFromCurvature", CURV); o("Mesh.Algorithm3D", 10); o("General.NumThreads", 4)
    o("Mesh.SecondOrderLinear", 1)
    gmsh.model.mesh.generate(3); gmsh.model.mesh.optimize(""); gmsh.model.mesh.optimize("Netgen"); gmsh.model.mesh.setOrder(2)
    t, x, _ = gmsh.model.mesh.getNodes(); x = x.reshape(-1, 3)
    m = np.zeros(int(t.max())+1, int); m[t.astype(int)] = np.arange(len(t))
    _, en = gmsh.model.mesh.getElementsByType(11); e = m[en.astype(int)].reshape(-1, 10)
    gmsh.finalize(); os.remove(f)
    u, inv = np.unique(e, return_inverse=True)
    x, e = x[u], inv.reshape(-1, 10)
    J = np.linalg.det(x[e[:, 1:4]]-x[e[:, :1]]); 
    if not (J > 0).all(): e = e[J > 0]
    return x, e

def shape_N(L):
    L = np.atleast_2d(L)
    return np.hstack([L*(2*L-1), np.stack([4*L[:, a]*L[:, b] for a, b in EDG], 1)])
def shape_dNdL(L):
    D = np.zeros((10, 4))
    for i in range(4): D[i, i] = 4*L[i]-1
    for k, (a, b) in enumerate(EDG): D[4+k, a] = 4*L[b]; D[4+k, b] = 4*L[a]
    return D
a_, b_ = 0.5854101966249685, 0.1381966011250105
GP = np.full((4, 4), b_)+np.eye(4)*(a_-b_)
def _mass10():                                      # exact via symbolic-free simplex formula
    from math import factorial as f; from itertools import product
    P = []                                          # N as {exponents: coeff}
    for i in range(4):
        e = [0]*4; e2 = e.copy(); e2[i] = 2; e1 = e.copy(); e1[i] = 1
        P.append({tuple(e2): 2., tuple(e1): -1.})
    for a, b in EDG: e = [0]*4; e[a] = e[b] = 1; P.append({tuple(e): 4.})
    M = np.zeros((10, 10))
    for i, j in product(range(10), repeat=2):
        for (p, c), (q, d) in product(P[i].items(), P[j].items()):
            s = [u+v for u, v in zip(p, q)]
            M[i, j] += c*d*6*np.prod([f(k) for k in s])/f(sum(s)+3)
    return M                                        # times volume
M10 = _mass10()

def grads(x, e):
    X = np.concatenate([np.ones((len(e), 4, 1)), x[e[:, :4]]], 2)
    return np.linalg.inv(X)[:, 1:, :].transpose(0, 2, 1), np.linalg.det(X)/6   # dL/dx (n,4,3)
def Bmat(G, L):
    g = np.einsum('ak,nkd->nad', shape_dNdL(L), G); B = np.zeros((len(G), 6, 30))
    x, y, z = g[..., 0], g[..., 1], g[..., 2]
    B[:, 0, 0::3] = x; B[:, 1, 1::3] = y; B[:, 2, 2::3] = z
    B[:, 3, 0::3] = y; B[:, 3, 1::3] = x; B[:, 4, 1::3] = z; B[:, 4, 2::3] = y
    B[:, 5, 0::3] = z; B[:, 5, 2::3] = x
    return B

class Model:
    def __init__(s): s.parts = {}; s.n = 0; s.X = []; s.rows = {}; s.refs = {}; s.extraM = []; s.nref = 0
    def add(s, name, mesh, C, rho, angle=0., xf=None, zone=None):
        """C in the part's material axes (1 = fibre / bead direction), turned by angle about z."""
        x, e = mesh
        if xf: x = xf(x)
        s.parts[name] = dict(x=x, e=e+s.n, off=s.n, Cl=C, C=turn(C, angle), a=angle, rho=rho)
        if zone is not None:                         # zone = (element mask, C2): second material in part axes, e.g. +-45 skins
            z, C2 = zone; s.parts[name].update(zone=z, Cl2=C2, C2=turn(C2, angle))
        s.X.append(x); s.n += len(x)
    def Ce(s, p):
        if 'zone' not in p: return p['C'][None]
        return np.where(p['zone'][:, None, None], p['C2'], p['C'])
    def nodes_in(s, part, cond):
        p = s.parts[part]; return p['off']+np.where(cond(p['x']))[0]
    # -- constraints: slave dof -> linear combination of others
    def tie(s, slaves, part):
        """glue slave nodes onto part (quadratic interpolation in the nearest element)."""
        p = s.parts[part]; X = np.vstack(s.X); e = p['e']; G, _ = grads(X, e)
        x0 = X[e[:, 0]]; cen = X[e[:, :4]].mean(1); t = cKDTree(cen)
        k = min(60, len(e)); worst = 0
        for n in slaves:
            if n in s.rows: continue
            c = t.query(X[n], k)[1]
            L = np.einsum('nkd,nd->nk', G[c], X[n]-x0[c]); L[:, 0] += 1
            j = np.argmax(L.min(1)); worst = min(worst, L[j].min())
            if L[j].min() < -.03: s.skipped = getattr(s, 'skipped', 0)+1; continue      # no master material there: leave it free
            l = np.clip(L[j], 0, None); l /= l.sum()
            w = shape_N(l)[0]; s.rows[n] = [(m, v) for m, v in zip(e[c[j]], w) if abs(v) > 1e-12]
        return worst
    def ref(s, name, pos, mass, I, nodes, rigid):
        """6-dof mass at pos. rigid: nodes follow it. else: it follows the nodes' mean motion (RBE3)."""
        nodes = np.array(nodes)
        if not rigid and len(nodes) > 80:            # thin out: keeps the coupling block small
            nodes = nodes[np.linspace(0, len(nodes)-1, 80).astype(int)]
        s.refs[name] = dict(pos=np.array(pos, float), m=mass, I=np.diag(I) if np.ndim(I) == 1 else I,
                            nodes=np.array(nodes), rigid=rigid, k=s.nref); s.nref += 1
    def build(s):
        s.x = np.vstack(s.X); N = 3*s.n; tot = N+6*s.nref
        KI, KV, MV, IJ = [], [], [], None; I_, J_ = [], []
        for p in s.parts.values():
            G, V = grads(s.x, p['e']); p['G'], p['V'] = G, V
            CC = s.Ce(p); Ke = sum(np.matmul(B.transpose(0, 2, 1), np.matmul(CC, B))*(V/4)[:, None, None] for B in (Bmat(G, g) for g in GP))
            Me = np.kron(M10, np.eye(3))[None]*(V*p['rho'])[:, None, None]
            d = (3*p['e'][:, :, None]+np.arange(3)).reshape(len(p['e']), 30)
            I_.append(np.repeat(d, 30, 1).ravel()); J_.append(np.tile(d, 30).ravel()); KV.append(Ke.ravel()); MV.append(Me.ravel())
        I_, J_ = np.concatenate(I_), np.concatenate(J_)
        K = sp.csr_matrix((np.concatenate(KV), (I_, J_)), (tot, tot)); M = sp.csr_matrix((np.concatenate(MV), (I_, J_)), (tot, tot))
        D = sp.lil_matrix((tot, tot))
        for r in s.refs.values():
            q = N+6*r['k']
            for i in range(3): D[q+i, q+i] = r['m']
            D[q+3:q+6, q+3:q+6] = r['I']
        M = M+D.tocsr()
        # constraint matrix u = T u_free (ties may point at rigid slaves -> apply twice)
        ri, rj, rv = [], [], []; slave = np.zeros(tot, bool)
        for n, w in s.rows.items():
            for d in range(3):
                slave[3*n+d] = True
                for m, v in w: ri.append(3*n+d); rj.append(3*m+d); rv.append(v)
        for r in s.refs.values():
            q = N+6*r['k']; nn = np.array([n for n in r['nodes'] if n not in s.rows]); a = s.x[nn]-r['pos']
            r['used'] = nn
            R = np.zeros((3*len(nn), 6))                 # node = ref rigid motion
            for d in range(3): R[d::3, d] = 1
            R[0::3, 4], R[0::3, 5] = a[:, 2], -a[:, 1]; R[1::3, 3], R[1::3, 5] = -a[:, 2], a[:, 0]
            R[2::3, 3], R[2::3, 4] = a[:, 1], -a[:, 0]
            dn = (3*nn[:, None]+np.arange(3)).ravel()
            A, r_, c_ = (R, dn, q+np.arange(6)) if r['rigid'] else (np.linalg.pinv(R), q+np.arange(6), dn)
            slave[r_] = True
            ri += list(np.repeat(r_, A.shape[1])); rj += list(np.tile(c_, A.shape[0])); rv += list(A.ravel())
        T = sp.csr_matrix((rv, (ri, rj)), (tot, tot))+sp.diags((~slave).astype(float))
        T = (T@T@T).tocsc()
        s.free = np.where(~slave)[0]; s.T = T[:, s.free].tocsr(); s.tot = tot
        assert abs(T[:, np.where(slave)[0]]).sum() < 1e-9, "unresolved constraint chain"
        s.K = (s.T.T@K@s.T).tocsr(); s.M = (s.T.T@M@s.T).tocsr(); s.K = (s.K+s.K.T)/2; s.M = (s.M+s.M.T)/2
        # rigid modes
        Rg = np.zeros((tot, 6))
        for d in range(3): Rg[d:N:3, d] = 1
        def rr(R, a, o): R[o[0], 4], R[o[0], 5] = a[2], -a[1]; R[o[1], 3], R[o[1], 5] = -a[2], a[0]; R[o[2], 3], R[o[2], 4] = a[1], -a[0]
        X = s.x; Rg[0:N:3, 4], Rg[0:N:3, 5] = X[:, 2], -X[:, 1]; Rg[1:N:3, 3], Rg[1:N:3, 5] = -X[:, 2], X[:, 0]; Rg[2:N:3, 3], Rg[2:N:3, 4] = X[:, 1], -X[:, 0]
        for r in s.refs.values():
            q = N+6*r['k']; Rg[q:q+6] = np.eye(6); rr(Rg, r['pos'], [q, q+1, q+2])
        s.Rf = Rg[s.free]; s.Mr = s.Rf.T@(s.M@s.Rf); s.mass = s.Mr[0, 0]
        return s
    def fac(s, A):
        ps = pypardiso.PyPardisoSolver(mtype=11); A = A.tocsr(); A.sort_indices(); ps.factorize(A); return lambda b: ps.solve(A, b)
    def modes(s, k=20, sigma=-(2*np.pi*20)**2, fixed=None):
        K, M = s.K, s.M; keep = np.arange(len(s.free))
        if fixed is not None:
            f = np.isin(s.free, (3*np.asarray(fixed)[:, None]+np.arange(3)).ravel()); keep = np.where(~f)[0]; K = K[keep][:, keep]; M = M[keep][:, keep]
        f = s.fac(K-sigma*M); n = K.shape[0]
        w, v = eigsh(K, k, M, sigma=sigma, OPinv=LinearOperator((n, n), matvec=lambda b: f(np.asarray(b).ravel().copy())))
        phi = np.zeros((len(s.free), k)); phi[keep] = v; o = np.argsort(w)
        s.res = max(np.linalg.norm(K@v[:, i]-w[i]*(M@v[:, i]))/np.linalg.norm(M@v[:, i])/max(w[i], 1e4) for i in range(k))
        assert s.res < 1e-3 and w.min() > -1e3, f'bad eigen-solution: residual {s.res:.1e}, min {w.min():.1e}'
        f = np.sqrt(np.maximum(w[o], 0))/2/np.pi
        if fixed is None and k > 6: assert f[5] < 1.5, f'false stiffness: rigid-body modes at {np.round(f[:6], 1)}'
        return f, s.T@phi[:, o]
    def static(s, F, fixed=None):
        """F: {('ref',name): 6-vector or ('node',n): 3-vector}. No fixed nodes -> free flight, inertia balances the load."""
        b = np.zeros(s.tot)
        for (k, n), v in F.items():
            if k == 'ref': b[3*s.n+6*s.refs[n]['k']:][:6] += v
            else: b[3*n:3*n+3] += v
        g = s.T.T@b; keep = np.arange(len(s.free)); s.acc = np.zeros(6)
        if fixed is None:
            s.acc = np.linalg.solve(s.Mr, s.Rf.T@g); g = g-s.M@(s.Rf@s.acc)
            K = s.K+1e-6*s.K.diagonal().mean()*sp.eye(len(g))*1e-3
        else:
            f = np.isin(s.free, (3*np.asarray(fixed)[:, None]+np.arange(3)).ravel()); keep = np.where(~f)[0]; K = s.K[keep][:, keep]; g = g[keep]
        ck = None if fixed is None else len(keep)
        if getattr(s, '_sf', (0, 0))[0] != (ck, 1): s._sf = ((ck, 1), s.fac(K))
        u = np.zeros(len(s.free)); u[keep] = s._sf[1](g); s.res = np.linalg.norm(K@u[keep]-g)/np.linalg.norm(g); assert s.res < 1e-5, s.res
        if fixed is None: u -= s.Rf@np.linalg.solve(s.Mr, s.Rf.T@(s.M@u))
        return s.T@u
    def refdof(s, name): return 3*s.n+6*s.refs[name]['k']+np.arange(6)
    def stress(s, part, u):
        """element-mean stress in material axes (n,6): 11 22 33 12 23 13."""
        p = s.parts[part]; d = (3*p['e'][:, :, None]+np.arange(3)).reshape(-1, 30)
        eps = sum(np.einsum('nij,nj->ni', Bmat(p['G'], g), u[d]) for g in GP)/4
        sg = np.matmul(s.Ce(p), eps[:, :, None])[:, :, 0]; return sg@np.linalg.inv(rot_z(p['a'])).T
