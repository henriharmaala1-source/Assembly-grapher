"""Speed estimate: shell drag against what four motors and props can deliver. Blade-element momentum model with compressibility losses."""
import numpy as np
RHO, A0 = 1.204, 343.2
def prop(V, rpm, D=.1524, pitch=.300, hub=.012, B=2, n=30):
    """Thrust N and shaft power W. Pitch and diameter in m. Thin racing blade, 9 % thick; drag rises above section Mach 0.78."""
    w = rpm*np.pi/30; R = D/2; r = np.linspace(hub+.003, R*.995, n); c = .017*np.interp(r/R, [.15, .4, .75, .95, 1], [.8, 1.05, 1., .7, .35]); beta = np.arctan(pitch/(2*np.pi*r)); ph = np.arctan2(V, w*r)+.02
    for _ in range(60):                                         # inflow angle by damped iteration
        al = beta+np.radians(2.)-ph; W = V/np.maximum(np.sin(ph), .02) if V > 5 else w*r; M = np.hypot(V, w*r)/A0; pg = 1/np.sqrt(1-np.minimum(M, .8)**2); cl = np.clip(2*np.pi*.9*pg*al, -.9, 1.1); cd = .011+.012*cl**2+20*np.maximum(M-.78+.1*np.abs(cl)*0, 0)**3+.35*np.maximum(np.abs(al)-.2, 0)
        F = 2/np.pi*np.arccos(np.clip(np.exp(-B/2*(R-r)/(r*np.maximum(np.sin(ph), .02))), 0, 1)); s = B*c/(2*np.pi*r); cn, ct = cl*np.cos(ph)-cd*np.sin(ph), cl*np.sin(ph)+cd*np.cos(ph)
        k = s*cn/(4*F*np.sin(ph)**2); a = np.clip(k/(1-np.minimum(k, .7)), -.3, 2.); kp = s*ct/(4*F*np.sin(ph)*np.cos(ph)); b = np.clip(kp/(1+kp), -.3, .5); new = np.arctan2(V*(1+a), w*r*(1-b)); ph = .8*ph+.2*new
    W2 = (V*(1+a))**2+(w*r*(1-b))**2; q = .5*RHO*W2*c*B; T = np.trapezoid(q*cn, r); P = np.trapezoid(q*ct*r, r)*w; return T, P
def table(pitch, D=.1524, rpms=np.arange(16000, 40001, 2000), Vs=np.arange(100, 261, 10)):
    G = np.array([[prop(V, n, D, pitch) for n in rpms] for V in Vs]); return Vs, rpms, G[..., 0], G[..., 1]
def top(CdA, Pmax, tab, rpmmax=36000, D=.1524):
    """Highest speed at which four props still balance the drag, within shaft power per motor and rpm. Returns V, rpm, W per motor, efficiency, tip Mach."""
    Vs, N, T, P = tab; best = None
    for V in np.arange(100, 260, .5):
        t = np.array([np.interp(V, Vs, T[:, j]) for j in range(len(N))]); p = np.array([np.interp(V, Vs, P[:, j]) for j in range(len(N))]); need = .5*RHO*V*V*CdA/4; j = np.argmax(t >= need)
        if t[j] < need or j == 0: continue
        n = np.interp(need, t[j-1:j+1], N[j-1:j+1]); w = np.interp(n, N, p)
        if n > rpmmax or w > Pmax: break
        best = V, n, w, need*V/w, np.hypot(V, n*np.pi/30*D/2)/A0
    return best
if __name__ == '__main__':
    import sys; from multiprocessing import Pool; C = [float(q)*1e-6 for q in sys.argv[1:]] or [800e-6, 1000e-6, 1200e-6]; pit = (.25, .28, .31, .34, .37)
    with Pool(2) as p: Tb = p.map(table, pit)
    for CdA in C:
        for P in (1500, 2000, 2500): print(round(CdA*1e6), 'mm2', P, 'W/motor:', {f'{q*39.37:.1f} in': [float(np.round(z, 2)) for z in t] if (t := top(CdA, P, tb)) else None for q, tb in zip(pit, Tb)})
