"""Outer surfaces of the whole aircraft as closed triangle meshes. Lengths in m, x backwards from the nose, arms on the y = z diagonals."""
import numpy as np
from body import *
MR = .1146                                                       # motor axis distance from the centre: 162 mm between neighbours, 6 in props with 10 mm between tips
POD = dict(R=.0200, nose=.028, cyl=.062, tail=.110, a=1.9, b=2.0, at=1.9, bt=1.05)   # first version: spinner 28, motor can 42 (spins), then the printed fairing
ARM = dict(x=.074, cr=.072, ct=.056, t=.0075, sweep=.012, te=.0004)                            # x = leading edge at the pod, behind the motor can
def x_pod(p): return p[0]+BATL-ARM['x']+.012+.002                                    # arm roots at the speed controllers, just behind the battery
def section(r, Rm, square, m=96):                                # rounded square (square=1) or circle (0), equivalent radius r
    s = (1-r/Rm) if square else 1.; a = r*(.875+.125*s); f = .408+.592*s; th = (np.arange(m)+.5)*2*np.pi/m if 0 else np.arange(m)*2*np.pi/m; c = a*f; e = a-c
    # superposition: point of a rounded square in direction th by ray casting
    ct, st = np.abs(np.cos(th)), np.abs(np.sin(th)); d1 = a/np.maximum(ct, st); hi, lo = np.maximum(ct, st)*d1, np.minimum(ct, st)*d1
    b = e*(ct+st); disc = np.maximum(b*b-2*e*e+c*c, 0); d = np.where(lo > e, b+np.sqrt(disc), d1); return np.stack([d*np.cos(th), d*np.sin(th)], 1)
def tube(x, secs):                                               # sections (n, m, 2); first and last collapse to a point
    n, m = len(x), secs.shape[1]; V = np.concatenate([np.repeat(x, m)[:, None], secs.reshape(-1, 2)], 1); T = []; j = np.arange(m); k = (j+1) % m
    for i in range(n-1): a, b, c, d = i*m+j, i*m+k, (i+1)*m+k, (i+1)*m+j; T += [np.stack([a, b, c], 1), np.stack([a, c, d], 1)]
    F = V[np.concatenate(T)]; A = np.linalg.norm(np.cross(F[:, 1]-F[:, 0], F[:, 2]-F[:, 0]), axis=1); return F[A > 1e-14]
def body(p, Rm=REQ, square=True, n=260):
    x, r = profile(p, Rm); s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(r)))]; u = np.linspace(0, 1, n); u = .6*u+.4*(1-np.cos(np.pi*u))/2; X, R = np.interp(u*s[-1], s, x), np.interp(u*s[-1], s, r); R[0] = R[-1] = 0; return tube(X, np.stack([section(q, Rm, square) for q in R]))
def podprofile(P=None, n=120):
    P = P or POD
    t = 1-np.cos(np.linspace(0, np.pi/2, n)); xn, rn = P['nose']*t, P['R']*(1-(1-t)**P['a'])**(1/P['b']); u = np.linspace(0, 1, n); xt, rt = P['nose']+P['cyl']+P['tail']*u, P['R']*(1-u**P['at'])**P['bt']; x, r = np.r_[xn, xt], np.r_[rn, rt]; r[0] = r[-1] = 0; return x, r
def pod(x0, P=None):
    x, r = podprofile(P); th = np.linspace(0, 2*np.pi, 73)[:-1]; S = r[:, None, None]*np.stack([np.cos(th), np.sin(th)], 1)[None]; F = tube(x, S); F[..., 0] += x0; F[..., 1:] += MR/np.sqrt(2); return F
def naca(t, n=60, te=0.):                                        # symmetric section; te = half thickness of the blunt trailing edge
    u = (1-np.cos(np.linspace(0, np.pi, n)))/2; y = t/.2*(.2969*np.sqrt(u)-.126*u-.3516*u**2+.2843*u**3-.1036*u**4)+te*u**4; return u, y
def arm(x0, r0, A=ARM, P=POD, n=8):                              # from inside the body to inside the pod; x0 = pod nose. Lofted along the diagonal
    u, y = naca(1., te=A['te']/A['t']); k0 = -2 if A['te'] == 0 else None; m = np.r_[u, u[k0:0:-1]]; h = np.r_[y, -y[k0:0:-1]]; S = np.linspace(r0, MR, n); V = []
    for s in S:
        k = (s-r0)/(MR-r0); c = A['cr']+(A['ct']-A['cr'])*k; xl = x0+A['x']+A['sweep']*(k-1); X = xl+m*c; H = h*A['t']; V.append(np.stack([X, (s-H)/np.sqrt(2), (s+H)/np.sqrt(2)], 1))
    V = np.array(V); q = len(m); j = np.arange(q); k = (j+1) % q; F = []
    for i in range(n-1): F += [np.stack([V[i, j], V[i+1, k], V[i, k]], 1), np.stack([V[i, j], V[i+1, j], V[i+1, k]], 1)]
    for i, sg in ((0, 1), (n-1, -1)): c = np.repeat(V[i].mean(0)[None], q, 0); F.append(np.stack([c, V[i, j], V[i, k]][::sg] if sg > 0 else [c, V[i, k], V[i, j]], 1))
    F = np.concatenate(F)[:, ::-1]; A_ = np.linalg.norm(np.cross(F[:, 1]-F[:, 0], F[:, 2]-F[:, 0]), axis=1); return F[A_ > 1e-15]
def volume(F): return float(np.einsum('ij,ij->i', F[:, 0], np.cross(F[:, 1], F[:, 2])).sum()/6)
def stl(F, f, name='s'):
    N = np.cross(F[:, 1]-F[:, 0], F[:, 2]-F[:, 0]); N /= np.linalg.norm(N, axis=1)[:, None]
    with open(f, 'w') as h: h.write(f'solid {name}\n'+''.join(f'facet normal {n[0]:.6g} {n[1]:.6g} {n[2]:.6g}\nouter loop\n'+''.join('vertex %.9g %.9g %.9g\n' % tuple(v) for v in t)+'endloop\nendfacet\n' for n, t in zip(N, F))+f'endsolid {name}\n')
