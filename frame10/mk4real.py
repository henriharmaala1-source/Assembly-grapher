"""MK4 V2 10in from its real STEP model (frames/mark4-v2-10 on the cad-software-connection branch), stock and brace-free.
Model axes: x right, y forward; everything is shifted so the arm centre (y = -19.085) is the origin."""
import os, sys; from frames import *; import analyse as an
import fem; fem.CURV = 6; Y0 = 19.085; SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mk4_source/mark4_v2_10in.step')
SO_ = [(sx*x, y+Y0) for x, y in ((15.7, 66.4), (12., 16.94), (12., -55.06), (9.5, -117.04)) for sx in (1, -1)]
SD = [(1, 1), (1, -1), (-1, -1), (-1, 1)]                                       # FR, RR, RL, FL: 0-1 one side, 0-2 diagonal
B1, B2 = np.array([12., 36.0]), np.array([18.571, 27.0])                         # stock root bolts of the front right arm (side by side)
MSTOCK = np.array([173.364, 138.507]); M427 = np.array([166.035, 134.09])
AX0 = (B1+B2)/2
def parts():
    S = cq.importers.importStep(SRC).solids().vals(); g = {}
    for v in S:
        b = v.BoundingBox(); k = (round(b.xlen, 1), round(b.ylen, 1)); n = {(40.5, 200.3): 'top', (48.6, 204.4): 'low', (48.6, 83.2): 'belly', (195.4, 131.8): 'arm', (17.7, 213.2): 'brace', (29.2, 12.8): 'tail', (40.8, 22.8): 'chin', (2.5, 41.0): 'cam'}.get(k)
        if n and n not in g and (n not in ('arm', 'brace') or (b.xmin > -1 and (n == 'brace' or b.ymin > 0))): g[n] = cq.Workplane(obj=v.translate(cq.Vector(0, Y0, 0)))
    return g
RAW = parts()
def z0(s): b = s.val().BoundingBox(); return s.translate((0, 0, -b.zmin)), b.zlen
def flat(n, t):
    """original outline re-extruded to thickness t, bottom at z=0"""
    s, h = z0(RAW[n]); return s if abs(h-t) < 1e-6 else cq.Workplane(obj=s.faces('<Z').val()).add(s.faces('<Z').val()).combine() if 0 else cq.Workplane(obj=cq.Solid.extrudeLinear(s.faces('<Z').val(), cq.Vector(0, 0, t)))

def plain(s, amin=100.):
    """analysis copy of a flat part: screw holes and slots smaller than amin (mm2) filled."""
    f = s.faces('<Z').val(); t = s.val().BoundingBox().zlen; big = [w for w in f.innerWires() if cq.Face.makeFromWires(w).Area() > amin]
    return cq.Workplane(obj=cq.Solid.extrudeLinear(f.outerWire(), big, cq.Vector(0, 0, t))).translate((0, 0, f.Center().z))
NEW = dict(t=8., tp=3., tt=3., M=tuple(M427), w0=17., w1=11.5, tip=13.8, ear=0, rb=5.5, brace=False, stockarm=False)
def axis(p): d = np.array(p['M'])-AX0; L = np.hypot(*d); return np.degrees(np.arctan2(d[1], d[0])), L
def place(s, p): return s.rotate((0, 0, 0), (0, 0, 1), axis(p)[0]).translate((AX0[0], AX0[1], 0))
def new_arm(p, holes=False):
    """front right arm. Local x along the arm from the stock bolt pair; flared to 21 mm around the two stock bolts."""
    a, L = axis(p); e = p['ear']; w0, w1 = p['w0']/2, p['w1']/2
    f = max(10.5, w0); c = 3.5 if f < 11 else 4.5; s = hull([(-9, c-f), (c-9, -f), (5, -f), (13, -w0), (e+9, -w0), (L*.85, -w1), (L, -w1), (L, w1), (L*.85, w1), (e+9, w0), (13, w0), (5, f), (c-9, f), (-9, f-c)]).extrude(p['t']).union(cq.Workplane('XY').center(L, 0).circle(p['tip']).extrude(p['t']))
    if holes: s = s.cut(cq.Workplane('XY').center(L, 0).polarArray(9.5, 45, 360, 4).circle(1.6).extrude(p['t'])).cut(cq.Workplane('XY').center(L, 0).circle(3.5).extrude(p['t']))
    s = place(s, p).cut(cq.Workplane('XY').center(-49.95, 0).rect(100, 200).extrude(p['t']))       # 0.05 mm clear of the centreline
    if holes: s = s.cut(cq.Workplane('XY').pushPoints(bolts(p)).circle(1.6).extrude(p['t']))
    return s
def new_core(p, holes=False):
    """hollow printed core between the two carbon skins: side walls, screw bosses, cross ribs. Open top and bottom."""
    T = p['t']-2*p['skin']; a, L = axis(p); o = new_arm(dict(p, t=T)); w = p['cw']; e = p['ear']
    c = cq.Workplane('XY').add(o.faces('<Z').wires().val()).toPending().offset2D(-w).extrude(T)
    loc = cq.Workplane('XY').pushPoints([(0, 5.6), (0, -5.6)]).circle(6).extrude(T).union(cq.Workplane('XY').center(L, 0).polarArray(9.5, 45, 360, 4).circle(5.2).extrude(T))
    ap = [L*f for f in p.get('ap', (.42, .66))]
    if e: loc = loc.union(cq.Workplane('XY').center(e, 0).circle(5.6).extrude(T))
    loc = loc.union(cq.Workplane('XY').pushPoints([(x, 0) for x in ap]).circle(4).extrude(T)).union(cq.Workplane('XY').pushPoints([(x, 0) for x in ap+[L-6.72]+([e] if e else [])]).rect(1.6, 80).extrude(T))
    o = o.cut(c.cut(place(loc, p)))
    if holes:
        o = o.cut(cq.Workplane('XY').pushPoints(bolts(p)).circle(2.6).extrude(T)).cut(place(cq.Workplane('XY').center(L, 0).polarArray(9.5, 45, 360, 4).circle(2.6).extrude(T).union(cq.Workplane('XY').pushPoints([(x, 0) for x in ap]).circle(1.6).extrude(T)), p))
    return o
def new_hub(p):
    """printed spacer that fills the gap between lower and belly plate around the arm roots"""
    s = plain(eared('belly', dict(p, tp=p['t'], bwin=False)))
    A = new_arm(dict(p, w0=p['w0']+1.2, w1=p['w1']+1.2)); big = A
    for a in (A, A.mirror('XZ'), A.mirror('YZ'), A.mirror('XZ').mirror('YZ')): s = s.cut(a)
    n = place(cq.Workplane('XY').center(-8.3, -11.8).rect(8.8, 10.4).extrude(p['t']).edges('|Z').fillet(2.5), p)      # open notch for each FC screw head
    for a in (n, n.mirror('XZ'), n.mirror('YZ'), n.mirror('XZ').mirror('YZ')): s = s.cut(a)
    v = sorted(s.solids().vals(), key=lambda q: -q.Volume())[0]; s = cq.Workplane(obj=v)
    c = cq.Workplane('XY').add(s.faces('<Z').wires().val()).toPending().offset2D(-p['hw']).extrude(p['t'])
    return s.cut(c.cut(cq.Workplane('XY').rect(1.6, 200).extrude(p['t'])).cut(cq.Workplane('XY').rect(200, 1.6).extrude(p['t'])))
def bolts(p):                                                              # front right arm root bolts in frame axes
    b = [tuple(B1), tuple(B2)]
    if p['ear']: a = np.radians(axis(p)[0]); b.append(tuple(AX0+p['ear']*np.array([np.cos(a), np.sin(a)])))
    return b
def mir(P): return [(sx*x, sy*y) for sx, sy in SD for x, y in P]
def stock_holes(n):
    """(x, y, cutter) for every small hole and slot of the original plate"""
    out = []
    for w in RAW[n].faces('<Z').val().innerWires():
        f = cq.Face.makeFromWires(w); c = f.Center()
        if f.Area() < 100: out.append((c.x, c.y, lambda t, f=f.translate(cq.Vector(0, 0, -c.z)): cq.Workplane(obj=cq.Solid.extrudeLinear(f, cq.Vector(0, 0, t)))))
    return out
def eared(n, p, holes=False):
    """stock lower / belly plate + four ears reaching the outer arm bolt"""
    s = flat(n, p['tp'])
    if p['ear']:
        if p.get('waist'): s = s.union(cq.Workplane('XY').rect(p['waist'], 74).extrude(p['tp']).edges('|Z').fillet(4))
        L = p['ear']+8; w = p.get('wear', 13.)
        for sx, sy in SD:
            e = place(cq.Workplane('XY').center(L/2-3, 0).rect(L+6, w).extrude(p['tp']).edges('|Z and >X').fillet(4), p)
            if sx < 0: e = e.mirror('YZ')
            if sy < 0: e = e.mirror('XZ')
            s = s.union(e)
        if n == 'belly' and p.get('bwin', not p.get('waist')): s = s.cut(cq.Workplane('XY').rect(14, 44).extrude(p['tp']).edges('|Z').fillet(5))
        if holes: s = s.cut(cq.Workplane('XY').pushPoints(mir([bolts(p)[2]])).circle(1.6).extrude(p['tp']))
        if p.get('skin'): s = s.union(cq.Workplane('XY').pushPoints(mir([bolts(p)[1]])).circle(3.05).extrude(p['tp']))
        s = s.cut(cq.Workplane('XY').pushPoints(mir([bolts(p)[0]])).circle(1.6).extrude(p['tp'])).cut(cq.Workplane('XY').pushPoints(mir([bolts(p)[1]])).circle(3. if n == 'low' and not p.get('skin') else 1.6).extrude(p['tp']))   # the ears cover the stock holes: re-cut
        for q in stock_holes(n):                                   # ears and waist cover original holes: cut them all again
            if not any(np.hypot(q[0]-x, q[1]-y) < 2 for x, y in mir(bolts(p)[:2])): s = s.cut(q[2](p['tp']))
    return s
def meshes(p, h):
    k = str(sorted(p.items())); sa = p['stockarm']
    A = cached('ra' if sa else 'na'+k, (lambda: plain(z0(RAW['arm'])[0])) if sa else (lambda: new_arm(p)), h)
    if sa: A = (A[0]*[1, 1, p['t']/7.], A[1])
    return A, cached('lo'+k, lambda: plain(eared('low', p)), h), cached('be'+k, lambda: plain(eared('belly', p)), h), cached('to'+k, lambda: plain(flat('top', p['tt'])), h), cached('so6', lambda: cq.Workplane('XY').circle(2.6).extrude(35.), 3.)
def flip(mesh, sx, sy):                                                    # mirrored mesh keeps positive volume by swapping two corners
    x, e = mesh; x = x*[sx, sy, 1]
    if sx*sy < 0: e = e[:, [0, 2, 1, 3, 6, 5, 4, 7, 8, 9]]; e = e.copy(); e[:, [8, 9]] = e[:, [9, 8]]
    return x, e
def build(p, h=6.5, joint=8., pay=PAY, batt=BATT):
    m = Model(); A, lo, be, to, S = meshes(p, h); t, tp = p['t'], p['tp']; M = np.array(MSTOCK if p['stockarm'] else p['M']); bl = bolts(p)[:2 if p['stockarm'] else 3]; ang = np.radians(axis(dict(p, M=tuple(M)))[0])
    sk = p.get('skin')
    if sk:
        k = str(sorted(p.items())); A = cached('sk'+k, lambda: new_arm(dict(p, t=sk)), h); Co = cached('co'+k, lambda: new_core(p), h)
    at = lambda z: (lambda x: abs(x[:, 2]-z) < 1e-4)
    m.add('low', lo, CF, RHO_CF); m.add('belly', be, CF, RHO_CF, xf=lambda x: x-[0, 0, t+tp]); m.add('top', to, CF, RHO_CF, xf=lambda x: x+[0, 0, tp+35])
    for i, (a, b) in enumerate(SO_):
        m.add(f's{i}', S, AL, 2.7e-9, xf=lambda x: x+[a, b, tp]); m.tie(m.nodes_in(f's{i}', at(tp)), 'low'); m.tie(m.nodes_in(f's{i}', at(tp+35)), 'top')
    mot = []
    for i, (sx, sy) in enumerate(SD):
        m.add(f'arm{i}', flip(A, sx, sy), CF, RHO_CF, ang*sx*sy, xf=lambda x: x-[0, 0, sk or t]); bt = f'arm{i}'
        if sk:
            bt = f'sk{i}'; m.add(bt, flip(A, sx, sy), CF, RHO_CF, ang*sx*sy, xf=lambda x: x-[0, 0, t]); m.add(f'co{i}', flip(Co, sx, sy), PETG*p.get('ks', 1.), RHO_PETG, ang*sx*sy, xf=lambda x: x-[0, 0, t-sk])
            m.tie(m.nodes_in(f'co{i}', at(-sk)), f'arm{i}'); m.tie(m.nodes_in(f'co{i}', at(-t+sk)), bt)
        sel = near([(sx*x, sy*y) for x, y in bl], joint) if joint else (lambda x: (abs(x[:, 0]) < 24)&(abs(x[:, 1]) < 42))
        m.tie(m.nodes_in(f'arm{i}', lambda x: at(0)(x)&sel(x)), 'low'); m.tie(m.nodes_in(bt, lambda x: at(-t)(x)&sel(x)), 'belly')
        o = M*[sx, sy]; mot.append((o, m.nodes_in(f'arm{i}', lambda x: at(0)(x)&(np.hypot(x[:, 0]-o[0], x[:, 1]-o[1]) < 12.5))))
    if p.get('hub'):
        m.add('hub', cached('hub'+str(sorted(p.items())), lambda: new_hub(p), h), quasi_iso(PETG)*p.get('ks', 1.), RHO_PETG, xf=lambda x: x-[0, 0, t]); m.tie(m.nodes_in('hub', at(0)), 'low'); m.tie(m.nodes_in('hub', at(-t)), 'belly')
    if p['brace']:
        B = cached('brace', lambda: plain(z0(RAW['brace'])[0]), h); bh = [(132.54, 80.13+Y0), (125.43, 75.26+Y0)]
        for j, sx in enumerate((1, -1)):
            m.add(f'br{j}', flip(B, sx, 1), CF, RHO_CF)
            for sy in (1, -1): P = [(sx*x, sy*y) for x, y in bh]; m.tie(m.nodes_in(f'br{j}', lambda x: at(0)(x)&near(P, 5)(x)), f'arm{SD.index((sx, sy))}')
    pb = mir([bl[2]] if len(bl) > 2 else [bl[1]])
    add_masses(m, mot, 0., (m.nodes_in('top', lambda x: at(tp+35+p['tt'])(x)&(abs(abs(x[:, 1])-36) < 9)), batt), (m.nodes_in('belly', lambda x: at(-t-tp)(x)&near(pb, 6)(x)), pay), m.nodes_in('low', lambda x: at(tp)(x)&near([(sx*15.25, sy*15.25) for sx in (1, -1) for sy in (1, -1)], 6.5)(x)), (-t-tp, tp+35+p['tt'], tp))
    m.info = dict(motors=[o for o, _ in mot], bolts=mir(bl)+SO_, zmot=0)
    m.frame_mass = sum(q['rho']*np.linalg.det(q['x'][q['e'][:, 1:4]-q['off']]-q['x'][q['e'][:, :1]-q['off']]).sum()/6 for q in m.parts.values())
    return m.build()
SAND = dict(NEW, t=20., skin=1.5, cw=1.8, hw=1.6, hub=True, w0=26., w1=22., tip=14.5, ear=24., wear=16., waist=60.)
STOCK = dict(t=8., tp=3., tt=3., M=tuple(MSTOCK), ear=0, brace=True, stockarm=True)
if __name__ == '__main__':
    base = dict(stock=STOCK, new=NEW, sand=SAND)[sys.argv[1]]; an.MODEL = lambda kw, ov: build(dict(base, **({**ov, 'M': tuple(MSTOCK)} if ov.get('M') == 'stock' else ov)), **kw); sys.argv = [sys.argv[0], 'real']+sys.argv[2:]; an.main()
