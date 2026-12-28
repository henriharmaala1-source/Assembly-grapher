"""Printable CAD of the speed shell, from the same profile as the CFD. Millimetres, x backwards from the nose."""
import sys, os, math, json, numpy as np, cadquery as cq
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.gp import gp_Pnt
import geom as G; from body import *
from aircraft import P as PF, POD2
G.POD = POD2                                                     # final pods
MM = 1000.; W = 1.2; ROUND = 'round' in sys.argv; RM = .0317 if ROUND else REQ; OUT = 'round' if ROUND else 'rounded_square'      # python3 cad.py export [round]
def sec(x, a, c):
    if ROUND: return cq.Workplane('YZ', origin=(x, 0, 0)).circle(a).val()
    e = a-(c := min(max(c, .05), .99*a)); k = c*math.sqrt(.5); w = cq.Workplane('YZ', origin=(x, 0, 0)).moveTo(a, -e).lineTo(a, e).threePointArc((e+k, e+k), (e, a)).lineTo(-e, a).threePointArc((-e-k, e+k), (-a, e)).lineTo(-a, -e).threePointArc((-e-k, -e-k), (-e, -a)).lineTo(e, -a).threePointArc((e+k, -e-k), (a, -e)).close(); return w.val()
def loft(ws, ruled=False):
    b = BRepOffsetAPI_ThruSections(True, ruled, 1e-5)
    for w in ws: b.AddWire(w.wrapped)
    b.CheckCompatibility(False); b.Build(); return cq.Workplane(obj=cq.Shape.cast(b.Shape()))
class Shell:
    def __init__(s, p):
        s.p = np.array(p); s.x, s.r = profile(s.p, RM); s.x, s.r = s.x*MM, s.r*MM; s.L = s.x[-1]; s.Ln = p[0]*MM; s.xc = (p[0]+BATL+ESCL-p[6])*MM; s.xb = s.Ln+BATL*MM; s.xe = s.xb+ESCL*MM; s.x0 = G.x_pod(p)*MM
    def ac(s, x, off=0):                                         # half side and corner radius of the outer skin, less an offset
        r = np.interp(x, s.x, s.r)
        if ROUND: return r-off, r-off
        q = 1-r/(REQ*MM); a = r*(.875+.125*q); return a-off, a*(.408+.592*q)-off
    def solid(s, x1, x2, off=0, n=9):                            # nose, constant middle and tail are lofted separately so the middle stays exactly straight
        if ROUND:                                                # turned shape: curve, straight line, curve
            R = lambda x: float(np.interp(x, s.x, s.r)-off); c = [x1]+[q for q in (s.Ln, s.xc) if x1+1e-6 < q < x2-1e-6]+[x2]; o = cq.Workplane('XY').moveTo(x1, 0).lineTo(x1, R(x1))
            for a, b in zip(c, c[1:]):
                if a >= s.Ln-1e-6 and b <= s.xc+1e-6: o = o.lineTo(b, R(b))
                else: u = np.linspace(0, 1, max(4, n))[1:]; o = o.spline([(q, R(q)) for q in a+(b-a)*(u**1.6 if a < 5 else u)], includeCurrent=True)
            return o.lineTo(x2, 0).close().revolve(360, (0, 0, 0), (1, 0, 0))
        cuts = [x1]+[c for c in (s.Ln, s.xc) if x1+1e-6 < c < x2-1e-6]+[x2]; out = None
        for a, b in zip(cuts, cuts[1:]):
            if a >= s.Ln-1e-6 and b <= s.xc+1e-6: q = loft([sec(a, *s.ac(a, off)), sec(b, *s.ac(b, off))], True)
            else:
                u = np.linspace(0, 1, n); xs = a+(b-a)*(u**1.6 if b <= s.Ln+1e-6 and a < 5 else 1-(1-u)**1.25 if b > s.L-3 else u); q = loft([sec(t, *s.ac(t, off)) for t in xs])
            out = q if out is None else out.union(q)
        return out
def rev(xs, rs, x0=0): return cq.Workplane('XY').polyline([(xs[0]+x0, 0)]+[(a+x0, b) for a, b in zip(xs, rs)]+[(xs[-1]+x0, 0)]).close().revolve(360, (0, 0, 0), (1, 0, 0))
def spun(pts, x0=0):                                             # smooth revolved solid through points
    return cq.Workplane('XY').moveTo(pts[0][0]+x0, 0).lineTo(pts[0][0]+x0, pts[0][1]).spline([(a+x0, b) for a, b in pts[1:]], includeCurrent=True).lineTo(pts[-1][0]+x0, 0).close().revolve(360, (0, 0, 0), (1, 0, 0))
T0 = 1.2; CLR = .15                                              # sleeve thickness and fit clearance
def ring(s, x1, x2, o1, o2, n=5): return s.solid(x1, x2, o1, n).cut(s.solid(x1-1, x2+1, o2, n))
def around(w): return [w.rotate((0, 0, 0), (1, 0, 0), 90*k) for k in range(4)]
def armsolid(s, h=0.):                                           # one arm on the +y+z diagonal, same sections as the CFD
    A = G.ARM; u, y = G.naca(1., n=26, te=A['te']/A['t']); r0, r1 = 20., G.MR*MM-6; ws = []
    for q in (r0, r1):
        k = (q/MM-.012)/(G.MR-.012); c = (A['cr']+(A['ct']-A['cr'])*k)*MM; xl = s.x0+(A['x']+A['sweep']*(k-1))*MM; pl = cq.Plane(origin=(0, 0, 0), xDir=(1, 0, 0), normal=(0, math.sqrt(.5), math.sqrt(.5))); H = y*A['t']*MM
        up = [(xl+a*c, b) for a, b in zip(u, H)]; ws.append(cq.Workplane(pl).workplane(offset=q).moveTo(*up[0]).spline(up[1:], includeCurrent=True).lineTo(up[-1][0], -up[-1][1]).spline([(a, -b) for a, b in up[-2::-1]], includeCurrent=True).close().val())
    return loft(ws, True)
def duct(s, w=16., t=4.3):                                       # wire duct through the arm, motor to speed controllers
    pl = cq.Plane(origin=(0, 0, 0), xDir=(1, 0, 0), normal=(0, math.sqrt(.5), math.sqrt(.5))); xm = s.x0+(G.ARM['x']+.4*.058)*MM; return cq.Workplane(pl).workplane(offset=17).center(xm, 0).slot2D(w, t).extrude(G.MR*MM-17-6)
def podsolid(s, x1, x2, off=0):
    x, r = G.podprofile(n=60); x, r = x*MM+s.x0, r*MM-off; X = np.r_[x1, x[(x > x1+.3) & (x < x2-.3)], x2]; R = np.interp(X, x, r); cyl = X <= s.x0+(G.POD['nose']+G.POD['cyl'])*MM+.5; out = cq.Workplane('XY').moveTo(X[0], 0).lineTo(X[0], R[0])
    a, b = X[cyl], X[~cyl]
    if len(a) > 1: out = out.lineTo(a[-1], R[cyl][-1])
    if len(b): xs = np.linspace(a[-1] if len(a) else b[0], X[-1], max(3, int((X[-1]-X[0])/8)+2))[1:]; out = out.spline([(q, float(np.interp(q, X, R))) for q in xs], includeCurrent=True)
    return out.lineTo(X[-1], 0).close().revolve(360, (0, 0, 0), (1, 0, 0)).translate((0, G.MR*MM/math.sqrt(2), G.MR*MM/math.sqrt(2)))
def at_pod(w): return w.translate((0, G.MR*MM/math.sqrt(2), G.MR*MM/math.sqrt(2)))
def cylx(x1, x2, d): return cq.Workplane('YZ', origin=(x1, 0, 0)).circle(d/2).extrude(x2-x1)
def bx(x1, x2, y, z, cy=0, cz=0): return cq.Workplane('XY').box(x2-x1, y, z).translate(((x1+x2)/2, cy, cz))
def stl_closed(w, f):                                            # export, and try other mesh settings until the surface has no gaps
    import pyvista as pv
    for t, a in ((.03, .08), (.02, .1), (.04, .12), (.015, .06), (.05, .15), (.01, .05)):
        cq.exporters.export(cq.Workplane(obj=w.val().copy()), f, tolerance=t, angularTolerance=a); m = pv.read(f).clean(tolerance=1e-4, absolute=True); e = m.extract_feature_edges(boundary_edges=True, feature_edges=False, manifold_edges=False, non_manifold_edges=True).n_cells
        if e == 0: return
    print('  WARNING', f, e, 'open or doubled edges')
def build(p):
    s = Shell(p); xa, xm, xb, xe, L = 27., 190., s.xb, s.xe+7, s.L; P, B = {}, {}; xp = s.x0+(G.POD['nose']+G.POD['cyl'])*MM; xmot = s.x0+.070*MM; xcap = xmot+62
    s.st = dict(cap=xa, mid=xm, core=xb, tail=xe, motor=xmot, podcap=xcap)
    P['nose_cap'] = s.solid(1., xa, 0, 16).cut(s.solid(3.5, xa+.01, W, 10)).union(ring(s, xa-3, xa, W-.05, W+T0).intersect(ring(s, xa-3, xa, W-.05, W+T0)))
    P['front_shell_a'] = ring(s, xa, xm, 0, W).union(ring(s, xa-.0, xa+4, W-.05, W+T0))
    lip = lambda x, l=10, t=T0: ring(s, x-l, x+4, W+CLR, W+CLR+t).cut(ring(s, x, x+4.01, W+CLR-1, W+CLR+.0)).union(ring(s, x, x+4, W-.05, W+CLR+t))      # sleeve that slides into the part in front
    P['front_shell_b'] = ring(s, xm, xb, 0, W).union(lip(xm))
    core = ring(s, xb, xe, 0, W).union(lip(xb)).union(ring(s, xb, xb+3, W-.05, 10.5))                                                     # ring of 3 mm that carries the battery
    arms = armsolid(s); I = s.solid(xb-5, xe+5, W); pod = podsolid(s, xmot, xcap); podI = podsolid(s, xmot+3.5, xcap+.01, 1.4); one = arms.cut(I).union(pod).cut(podI).cut(duct(s))
    hol = cylx(xmot-1, xmot+5, 9.); [hol := hol.union(cylx(xmot-1, xmot+5, 3.2).translate((0, 9.5*math.cos(a), 9.5*math.sin(a)))) for a in np.radians([45, 135, 225, 315])]; one = one.cut(at_pod(hol)); D = duct(s)
    for a, d in zip(around(one), around(D)): core = core.union(a).cut(d)
    if ROUND:                                                    # four M3 screws into heat-set inserts, in the open space beside the battery
        z = s.ac(xb-6)[0]; h = [cq.Workplane('XY', origin=(xb-5, 0, 0)).circle(d/2).extrude(40) for d in (4., 3.3)]; cs = cq.Workplane('XY', origin=(xb-5, 0, z-1.75)).circle(1.65).workplane(offset=1.8).circle(3.2).loft()
        for b in around(bx(xb-9.6, xb+1, 9, z-W-CLR-.6-24.3, 0, (z-W-CLR-.6+24.3)/2)): core = core.union(b)
        for a, b, c in zip(*map(around, (h[0], h[1], cs))): core = core.cut(a.intersect(cylx(xb-20, xb+20, 80).cut(cylx(xb-20, xb+20, 48)))); P['front_shell_b'] = P['front_shell_b'].cut(b).cut(c)
    else:
        for sg in (1, -1):                                           # screw bosses in the wide gaps above and below the battery
            for y in (-13, 13):
                z = sg*(s.ac(xb-6)[0]); b = bx(xb-9.5, xb+1, 7, 1.75, y, sg*(s.ac(xb-6)[0]-W-CLR-.875-.9)); core = core.union(b); hole = cq.Workplane('XY', origin=(xb-5, y, 0)).circle(1.).extrude(sg*40); core = core.cut(hole); P['front_shell_b'] = P['front_shell_b'].cut(cq.Workplane('XY', origin=(xb-5, y, 0)).circle(1.15).extrude(sg*40)).cut(cq.Workplane('XY', origin=(xb-5, y, sg*(abs(z)-1.05))).circle(1.05).workplane(offset=sg*1.1).circle(2.05).loft())
    room = bx(s.Ln-2, xb, 43.7, 40.7).edges('|X').fillet(3); P['front_shell_b'] = P['front_shell_b'].cut(room); P['core'] = core.cut(room)      # battery corners
    P['tail_cone'] = s.solid(xe, L-1.5, 0, 16).cut(s.solid(xe-1, L-14, W, 16)).union(ring(s, xe-8, xe+4, W+CLR, W+CLR+T0).union(ring(s, xe, xe+4, W-.05, W+CLR+T0)))
    pc = podsolid(s, xcap, s.x0+(G.POD['nose']+G.POD['cyl']+G.POD['tail'])*MM-1.2); pc = pc.cut(podsolid(s, xcap-.01, xcap+34, 1.2)); lipc = podsolid(s, xcap-7, xcap+3, 1.4+CLR).cut(podsolid(s, xcap-7.01, xcap+3.01, 2.6+CLR)); P['pod_cap'] = pc.union(lipc).union(podsolid(s, xcap, xcap+3, 1.15).cut(podsolid(s, xcap-.01, xcap+3.01, 2.6+CLR)))
    sled = s.solid(80, 84.5, W+.25, 4).cut(cylx(79, 86, 14)); [sled := sled.cut(cylx(79, 86, 2.2).translate((0, a, b))) for a in (-10, 10) for b in (-10, 10)]
    for z in (-15.6, 15.6): sled = sled.union(bx(44, 82, 10, 2, 0, z*1.0).intersect(s.solid(30, 84, W+.25, 8)))
    cradle = bx(41.2, 45, 60, 60).intersect(s.solid(30, 60, W+.25, 6)).cut(cylx(40, 46, 9)); [cradle := cradle.union(bx(30, 42, 1.4, 11, sg*7.85)) for sg in (1, -1)]; sled = sled.union(cradle)      # camera holder
    P['avionics_sled'] = sled
    n = 0; B['battery_front'] = bx(s.Ln+.5, s.Ln+130.5, 43, 40).edges('|X').fillet(3); B['battery_rear'] = bx(s.Ln+131, xb-.2, 43, 40).edges('|X').fillet(3)
    for k, e in enumerate(around(bx(xb+4, xb+66, 26, 7.5, 0, 17.3))): B[f'esc_{k+1}'] = e
    for k, x in enumerate((52., 60., 68., 76.)): B[f'board_{k+1}'] = bx(x, x+1.6, 28, 28).edges('|X').fillet(3)
    B['camera'] = bx(27.5, 41, 14, 14).union(cylx(20.5, 27.5, 10))
    mot = cylx(xmot-36, xmot, 37.2).edges('<X').fillet(4).union(cylx(xmot-51, xmot-36, 5)); hub = rev(*(lambda t: (28*t, 18.6*np.sqrt(1-(1-t)**2)))(np.linspace(.004, 1, 24)), s.x0).cut(cylx(s.x0+10, s.x0+30, 5.2)); bl = []
    for k, q in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        o = (0, q[0]*G.MR*MM/math.sqrt(2), q[1]*G.MR*MM/math.sqrt(2)); B[f'motor_{k+1}'] = mot.translate(o); B[f'spinner_{k+1}'] = hub.translate(o)
        for h in (0, 180): blade = loft([cq.Workplane('XY').center(0, 0).transformed(offset=(0, 0, z), rotate=(0, 0, 90-an)).ellipse(c/2, c*.05).val() if 0 else cq.Workplane('XY', origin=(0, 0, z)).transformed(rotate=(0, 0, 90-an if q[0]*q[1] > 0 else an-90)).ellipse(c/2, c*.055).val() for z, c, an in ((15, 13, 18), (35, 18, 37), (55, 16, 50), (75.5, 7, 58))]); B[f'blade_{k+1}{"ab"[h > 0]}'] = blade.rotate((0, 0, 0), (1, 0, 0), h+20).translate((s.x0+17, 0, 0)).translate(o)
    return s, P, B
def deviation(sh):                                               # CAD skin against the CFD surface, mm
    S = sh.solid(1.0, sh.L-1.5); m = 0
    for x in np.linspace(3, sh.L-4, 25):
        bb = S.intersect(cq.Workplane('YZ', origin=(x, 0, 0)).rect(200, 200).extrude(.01)).val().BoundingBox(); m = max(m, abs(bb.ymax-sh.ac(x)[0]))
    return m, S
if __name__ == '__main__':
    import time; t = time.time(); s = Shell(PF); s_, P, B = build(PF); print('built', round(time.time()-t), 's', {k: round(v, 1) for k, v in s_.st.items()}, 'L %.1f' % s.L)
    for k, v in P.items(): b = v.val().BoundingBox(); print(f'{k:15s} solids {v.solids().size()} valid {v.val().isValid()} vol {v.val().Volume()/1000:6.1f} cm3  {b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f}')
    a = cq.Assembly(name='speedshell')
    for k, v in {**P, **B}.items(): a.add(v, name=k)
    A = {**P, **{f'pod_cap_{k+1}': v.translate((0, 0, 0)) for k, v in enumerate(around(P['pod_cap']))}, **B}; del A['pod_cap']; os.makedirs(f'/tmp/cad_{OUT}', exist_ok=True); bad = []; K = list(A); BB = {k: A[k].val().BoundingBox() for k in K}
    for i, a_ in enumerate(K):
        for b_ in K[i+1:]:
            p_, q_ = BB[a_], BB[b_]
            if p_.xmin < q_.xmax and q_.xmin < p_.xmax and p_.ymin < q_.ymax and q_.ymin < p_.ymax and p_.zmin < q_.zmax and q_.zmin < p_.zmax:
                v = A[a_].intersect(A[b_]).val(); v = v.Volume() if v is not None else 0
                if v > .5 and not ('spinner' in a_ and 'blade' in b_): bad.append((a_, b_, round(v, 1)))
    print('clashes mm3:', bad or 'none', round(time.time()-t), 's'); os.makedirs(f'/tmp/cad_{OUT}', exist_ok=True); [cq.exporters.export(cq.Workplane(obj=v.val()), f'/tmp/cad_{OUT}/{k}.stl', tolerance=.05, angularTolerance=.12) for k, v in A.items()]
    # masses in g: printed parts from volume (1.30 g/cm3, core counted at 75 % because the arms are not solid), bought parts from data sheets or marked as assumed in the README
    FILL = dict(core=.75); M = {k: v.val().Volume()/1000*1.30*FILL.get(k, 1) for k, v in A.items() if k in P or k.startswith('pod_cap')}
    M.update({'battery_front': 500, 'battery_rear': 500, 'camera': 8, **{f'motor_{k}': 113.1 for k in range(1, 5)}, **{f'esc_{k}': 45 for k in range(1, 5)}, **{f'board_{k}': 9 for k in range(1, 5)}, **{f'spinner_{k}': 14 for k in range(1, 5)}})
    X = {k: A[k].val().Center().x for k in M}; m = sum(M.values()); extra = 70; print('printed %.0f g, total %.0f g with 70 g wires and screws, balance point %.0f mm from the nose, props at %.0f mm' % (sum(v for k, v in M.items() if k in P or k.startswith('pod_cap')), m+extra, sum(M[k]*X[k] for k in M)/m, s.x0+17))
    if len(sys.argv) > 1 and 'export' in sys.argv:
        os.makedirs(f'cad/{OUT}/stl', exist_ok=True); os.makedirs('results', exist_ok=True); info = {}
        for k, v in P.items(): b = v.val().BoundingBox(); info[k] = dict(size=[round(b.xlen, 1), round(b.ylen, 1), round(b.zlen, 1)], cm3=round(v.val().Volume()/1000, 1), solids=v.solids().size(), valid=v.val().isValid(), qty=4 if k == 'pod_cap' else 1); up = v.rotate((0, 0, 0), (0, 1, 0), 90 if k in ('nose_cap', 'front_shell_a', 'avionics_sled') else -90); up = up.translate((0, 0, -up.val().BoundingBox().zmin)); n = f"cad/{OUT}/stl/{k}_x{info[k]['qty']}.stl"; stl_closed(up, n); cq.exporters.export(cq.Workplane(obj=v.val()), f'cad/{OUT}/{k}.step')
        a = cq.Assembly(name='speedshell'); [a.add(cq.Workplane(obj=v.val()), name=k, color=cq.Color(*((.85, .27, .17) if k.startswith(('front', 'tail', 'pod')) else (.17, .18, .21) if k in ('core',) or 'spinner' in k else (.6, .62, .66)))) for k, v in A.items()]; a.export(f'cad/{OUT}/speedshell_{OUT}.step'); json.dump(info, open(f'results/parts_{OUT}.json', 'w'), indent=1); print('exported', len(A), 'parts')
