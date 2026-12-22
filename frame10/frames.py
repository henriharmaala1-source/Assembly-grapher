"""Geometry + FEM model builders for the printed frame (P10) and the Mark4 10in."""
import numpy as np, cadquery as cq
from functools import lru_cache
from fem import *

# ---- materials (MPa, t/mm3) ----
PP = dict(E1=10300., Et=1040., n12=.35, n23=.4, G=600., rho=1.07e-9)   # Kratir PP-CF, flexural data; G assumed
def pm45(C): return np.mean([turn(C, np.pi/4), turn(C, -np.pi/4)], axis=0)
def skin_zone(p, mesh, C):
    """elements in the top/bottom skins between the side walls: share p['s45'] of the layers at +-45, rest along the arm."""
    x, e = mesh; c = x[e[:, :4]].mean(1); r = np.clip((c[:, 0]-100)/(p['R']-100), 0, 1); hw = (p['w0']+(p['w1']-p['w0'])*r)/2-p['t']
    zt = np.interp(c[:, 0], [0, 102, p['R']-26, 999], [p['H'], p['H'], p['H1'], p['H1']])-p['ts']
    tip = np.hypot(c[:, 0]-p['R'], c[:, 1]) < 20-p['t']
    return ((c[:, 2] < p['ts'])|(c[:, 2] > zt))&((np.abs(c[:, 1]) < hw)|tip), p['s45']*pm45(C)+(1-p['s45'])*C
def pp_ud(p=PP): return ortho_C(p['E1'], p['Et'], p['Et'], p['n12'], p['n12'], p['n23'], p['G'], p['G'], p['Et']/2/(1+p['n23']))
CF = ortho_C(55e3, 55e3, 9e3, .06, .3, .3, 4500, 3000, 3000); RHO_CF = 1.55e-9      # 3K twill plate, typical
AL = iso_C(69e3, .33)

MOTOR = dict(m=.141e-3, z=20., I=[.07, .07, .035])   # 3115 + prop + screws; CG above mount face
BATT, PAY, STACK = 1.2e-3, 3.0e-3, .10e-3

P10 = dict(pads=True, s45=1., R=190.9, w0=38., w1=32., H=36., H1=26., t=1.8, ts=1.6, pad=3., tb=3.2, tt=3.2, r0=42., paybolts=True, web=1.8, fill=.06, boss=5.5, bolts=[(52, 10), (52, -10), (86, 10), (86, -10)])

def hull(pts): return cq.Workplane('XY').polyline(pts).close()
def loft_arm(p, o=0., solid=True):
    """arm envelope shrunk by wall t (sides) and ts (skins). Axis along +x, bottom face z=0."""
    t = p['t']*o; s = p['ts']*o; R, H, H1 = p['R'], p['H'], p['H1']; a, b = p['w0']/2-t, p['w1']/2-t
    plan = (hull([(p['r0']+t, -a), (100, -a), (R, -b), (R, b), (100, a), (p['r0']+t, a)]).extrude(H)
            .union(cq.Workplane('XY').center(R, 0).circle(20-t).extrude(H)))
    side = cq.Workplane('XZ').polyline([(0, s), (R+40, s), (R+40, H1-(p['pad'] if o else 0)), (R-19, H1-(p['pad'] if o else 0)), (R-26, H1-s), (102, H-s), (0, H-s)]).close().extrude(60, both=True)
    return plan.intersect(side)
def screws(p, d, z0, z1): return cq.Workplane('XY', origin=(p['R'], 0, z0)).polarArray(9.5, 45, 360, 4).circle(d/2).extrude(z1-z0)
def arm(p=P10, hollow=True):
    """hollow=True: load-carrying walls for FEM. hollow=False: solid envelope to slice (walls + sparse infill come from the slicer)."""
    a = loft_arm(p); B = cq.Workplane('XY').pushPoints(p['bolts'])
    if hollow: return a.cut(loft_arm(p, 1.).cut(B.circle(p['boss']).extrude(60)).cut(screws(p, 10., 0, 60)))
    return a.cut(B.circle(2.6).extrude(60)).cut(screws(p, 5.2, -1, 60)).cut(cq.Workplane('XY').center(p['R'], 0).circle(4).extrude(60))
PAYH = [(sx*48, sy*18) for sx in (1, -1) for sy in (1, -1)]; STK = [(sx*15.25, sy*15.25) for sx in (1, -1) for sy in (1, -1)]
def web_half(p, d): return d-p['w0']/np.sqrt(2)-p['web']/2-.8       # stops short of the arm side walls
def plate(p, t, holes=True, top=False):
    a = cq.Workplane('XY').rect(124, 124).extrude(t).edges('|Z').fillet(8)
    for q in (45, 135, 225, 315): a = a.union(cq.Workplane('XY').center(49, 0).rect(98, p['w0']+4).extrude(t).edges('|Z and >X').fillet(8).rotate((0, 0, 0), (0, 0, 1), q))
    if p['web'] and not top:                                   # shear webs joining neighbouring arm roots, printed on the bottom plate
        d, b = 55., p['web']
        for q in (0, 90, 180, 270): a = a.union(cq.Workplane('XY', origin=(0, 0, t)).center(d, 0).rect(b, 2*web_half(p, d)).extrude(p['H']).rotate((0, 0, 0), (0, 0, 1), q))
    if holes:
        for q in (45, 135, 225, 315): a = a.cut(cq.Workplane('XY').pushPoints(p['bolts']).circle(1.65).extrude(t).rotate((0, 0, 0), (0, 0, 1), q))
        if top: a = a.cut(cq.Workplane('XY').pushPoints([(0, 44), (0, -44)]).slot2D(24, 4).extrude(t)).cut(cq.Workplane('XY').pushPoints([(44, 0), (-44, 0)]).slot2D(24, 4, 90).extrude(t)).cut(cq.Workplane('XY').rect(30, 30).extrude(t).edges('|Z').fillet(5))
        else: a = a.cut(cq.Workplane('XY').pushPoints(STK).circle(1.65).extrude(t)).cut(cq.Workplane('XY').pushPoints(PAYH).circle(2.15).extrude(t))
    return a

def fill_factor(p, mat=PP):
    """shell density multiplier that carries the sparse infill mass (no stiffness credited)."""
    v = lambda s: sum(q.Volume() for q in s.solids().vals()); a, b = v(arm(p)), v(arm(p, hollow=False)); return 1+p['fill']*(b-a)/a
_mc = {}
def cached(key, f, h):
    k = (key, h)
    if k not in _mc: _mc[k] = mesh_shape(f(), h)
    return _mc[k]
def near(pts, r): return lambda x: (np.linalg.norm(x[:, None, :2]-np.array(pts)[None], axis=2) < r).any(1)
def rz(q, dz=0): c, s = np.cos(q), np.sin(q); return lambda x: x@np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])+[0, 0, dz]

def add_masses(m, motors, zmot, batt, pay, stk, zs):
    for k, ((mx, my), nn) in enumerate(motors): m.ref(f'M{k}', [mx, my, zmot+MOTOR['z']], MOTOR['m'], MOTOR['I'], nn, True)
    def box(M, a, b, c): return np.array([b*b+c*c, a*a+c*c, a*a+b*b])*M/12
    zp, zb, zf = zs
    if batt[1] > 0: m.ref('batt', [0, 0, zb+25], batt[1], box(batt[1], 160, 65, 50), batt[0], False)
    if pay[1] > 0: m.ref('pay', [0, 0, zp-40], pay[1], box(pay[1], 150, 80, 80), pay[0], False)
    m.ref('fc', [0, 0, zf+12], STACK, box(STACK, 45, 45, 25), stk, False)

def build_p10(p=P10, h=6., mat=PP, joint=9., pay=PAY, batt=BATT):
    key = str(sorted(p.items())); C = pp_ud(mat); Q = pm45(C); m = Model(); H, tb, tt = p['H'], p['tb'], p['tt']
    A = cached('arm'+key, lambda: arm(p), h); infill = fill_factor(p, mat)
    m.add('bot', cached('bot'+key, lambda: plate(p, tb, False), h), Q, mat['rho'], xf=lambda x: x-[0, 0, tb])
    m.add('top', cached('top'+key, lambda: plate(p, tt, False, True), h), Q, mat['rho'], xf=lambda x: x+[0, 0, H])
    if p['web']: m.tie(m.nodes_in('bot', lambda x: abs(x[:, 2]-H) < 1e-4), 'top')      # webs screwed / glued to the top plate
    mot = []
    for i, q in enumerate(np.deg2rad([45, 135, 225, 315])):
        m.add(f'arm{i}', A, C, mat['rho']*infill, q, xf=rz(q), zone=skin_zone(p, A, C)); c, s = np.cos(q), np.sin(q)
        bp = [(c*x-s*y, s*x+c*y) for x, y in p['bolts']]; sel = near(bp, joint) if joint else (lambda x: np.hypot(x[:, 0], x[:, 1]) < 98)
        m.tie(m.nodes_in(f'arm{i}', lambda x: (abs(x[:, 2]) < 1e-4)&sel(x)), 'bot'); m.tie(m.nodes_in(f'arm{i}', lambda x: (abs(x[:, 2]-H) < 1e-4)&sel(x)), 'top')
        o = np.array([c, s])*p['R']; mot.append((o, m.nodes_in(f'arm{i}', lambda x: (abs(x[:, 2]-p['H1']) < 1e-4)&(np.hypot(x[:, 0]-o[0], x[:, 1]-o[1]) < 14))))
    pp = [(np.cos(q)*x-np.sin(q)*y, np.sin(q)*x+np.cos(q)*y) for q in np.deg2rad([45, 135, 225, 315]) for x, y in p['bolts'] if x > 70] if p['paybolts'] else PAYH
    b = m.nodes_in('top', lambda x: (abs(x[:, 2]-H-tt) < 1e-4)&(abs(x[:, 0]) < 61)&(abs(x[:, 0]) > (46 if p['pads'] else 0))&(abs(x[:, 1]) < 32))
    add_masses(m, mot, p['H1'], (b, batt), (m.nodes_in('bot', lambda x: (x[:, 2] < -tb+1e-4)&near(pp, 8)(x)), pay), m.nodes_in('bot', lambda x: (abs(x[:, 2]) < 1e-4)&near(STK, 7)(x)), (-tb, H+tt, 0))
    m.info = dict(motors=[o for o, _ in mot], zmot=p['H1'], arms=[f'arm{i}' for i in range(4)], bolts=[(np.cos(q)*x-np.sin(q)*y, np.sin(q)*x+np.cos(q)*y) for q in np.deg2rad([45, 135, 225, 315]) for x, y in p['bolts']])
    m.frame_mass = sum(q['rho']*np.linalg.det(q['x'][q['e'][:, 1:4]-q['off']]-q['x'][q['e'][:, :1]-q['off']]).sum()/6 for q in m.parts.values())
    return m.build()

# ---------------- Mark4 10in: motor spacing 268.18 x 332.07 (published), arms 8, plates 3 mm (given); arm width, bolts, braces ASSUMED --------
MK4 = dict(X=134.09, Y=166.035, t=8., w0=26., w1=16., tb=3., tm=3., tt=3., zt=35., r0=18., rc=62., bolts=[(30, 0), (52, 0)], brace=True, rb=115., wb=10., tbr=3., body=(150., 56.))
PETG = ortho_C(4500, 2500, 1800, .35, .35, .35, 1000, 800, 800); RHO_PETG = 1.25e-9      # printed PETG-CF, assumed
AP = [(108, 0), (150, 0)]                                                              # anti-peel M3 through skins + core
def mk_core(p, inset=None):
    """hollow printed core: side walls, screw bosses, two cross ribs. Open top and bottom, the carbon skins close it."""
    T = p['t']-2*p['skin']; w = p['cw']; R = np.hypot(p['X'], p['Y']); o = mk_arm(dict(p, t=T)); c = cq.Workplane('XY').add(o.faces('<Z').wires().val()).toPending().offset2D(-w).extrude(T)
    c = c.cut(cq.Workplane('XY').pushPoints(p['bolts']).circle(6.2).extrude(T)).cut(cq.Workplane('XY').pushPoints(AP).circle(4).extrude(T)).cut(cq.Workplane('XY').center(R, 0).polarArray(9.5, 45, 360, 4).circle(6.).extrude(T))
    return o.cut(c.cut(cq.Workplane('XY').pushPoints([(28, 0), (108, 0), (150, 0), (R-6.72, 0)]).rect(1.6, 60).extrude(T)))
def mk_arm(p):
    R = np.hypot(p['X'], p['Y']); a, b = p['w0']/2, p['w1']/2
    s = hull([(p['r0'], -a*.6), (p['r0']+14, -a), (p['rc']+10, -a), (R*p.get('xt', .62), -b), (R, -b), (R, b), (R*p.get('xt', .62), b), (p['rc']+10, a), (p['r0']+14, a), (p['r0'], a*.6)]).extrude(p['t'])
    s = s.union(cq.Workplane('XY').center(R, 0).circle(p.get('tip', 16.5)).extrude(p['t'])); 
    if p.get('rib'):                                           # printed / bonded stiffening rib under the arm
        rw, rh = p['rib']; s = s
    return s
def mk_angles(p): q = np.arctan2(p['Y'], p['X']); return [q, np.pi-q, np.pi+q, -q]
def mk_plate(p, t, which='mid'):
    a = cq.Workplane('XY').rect(*(p.get('body_b', p['body']) if which == 'bot' else p['body'])).extrude(t).edges('|Z').fillet(8)
    for q in mk_angles(p): a = a.union(cq.Workplane('XY').center(p['rc']/2, 0).rect(p['rc'], p['w0']+2).extrude(t).edges('|Z and >X').fillet(5).rotate((0, 0, 0), (0, 0, 1), np.rad2deg(q)))
    if p.get('win') and which == 'mid': a = a.cut(cq.Workplane('XY').pushPoints([(45, 0), (-45, 0)]).rect(20, p.get('ywin', 28)).extrude(t).edges('|Z').fillet(5))
    return a
def mk_top(p):
    a = cq.Workplane('XY').rect(p['body'][0], p.get('ytop', 56)).extrude(p['tt']).edges('|Z').fillet(8)
    return a.cut(cq.Workplane('XY').rect(*p.get('wtop', (46, 28))).extrude(p['tt']).edges('|Z').fillet(6)) if p.get('win') else a
def mk_so(p): return [(sx*x, sy*p.get('yso', 22)) for x in p.get('xin', (25,))+(p.get('xso', 66),) for sx in (1, -1) for sy in (1, -1)]
HB = [(sx*66, sy*22) for sx in (1, -1) for sy in (1, -1)]
def mk_hub(p, _=True):
    a = cq.Workplane('XY').rect(p['body'][0]-1, p['body'][1]-1).extrude(p['t']).edges('|Z').fillet(8)
    for q in mk_angles(p):
        b = cq.Workplane('XY').polyline([(p['r0']-1, -p['w0']*.3-.6), (p['r0']+13.6, -p['w0']/2-.6), (130, -p['w0']/2-.6), (130, p['w0']/2+.6), (p['r0']+13.6, p['w0']/2+.6), (p['r0']-1, p['w0']*.3+.6)]).close().extrude(p['t'])
        a = a.cut(b.rotate((0, 0, 0), (0, 0, 1), np.rad2deg(q)))
    v = sorted(a.solids().vals(), key=lambda q: -q.Volume()); a = cq.Workplane(obj=v[0])
    c = cq.Workplane('XY').add(a.faces('<Z').wires().val()).toPending().offset2D(-p['hw']).extrude(p['t']).cut(cq.Workplane('XY').pushPoints(HB).circle(5).extrude(p['t']))
    return a.cut(c)
def build_mk4(p=MK4, h=5., joint=8., pay=PAY, batt=BATT):
    key = str(sorted(p.items())); m = Model(); T = p['t']; R = np.hypot(p['X'], p['Y'])
    m.add('bot', cached('mb'+key, lambda: mk_plate(p, p['tb'], 'bot'), h), CF, RHO_CF, np.deg2rad(p.get('pa', 0)), xf=lambda x: x-[0, 0, p['tb']])
    m.add('mid', cached('mm'+key, lambda: mk_plate(p, p['tm']), h), CF, RHO_CF, np.deg2rad(p.get('pa', 0)), xf=lambda x: x+[0, 0, T])
    so = mk_so(p); z0 = T+p['tm']; z1 = z0+p['zt']
    m.add('top', cached('mt'+key, lambda: mk_top(p), h), CF, RHO_CF, xf=lambda x: x+[0, 0, z1])
    S = cached('so', lambda: cq.Workplane('XY').circle(2.5).extrude(p['zt']), 3.)
    for i, (a, b) in enumerate(so):
        m.add(f's{i}', S, AL, 2.7e-9, xf=lambda x: x+[a, b, z0]); m.tie(m.nodes_in(f's{i}', lambda x: abs(x[:, 2]-z0) < 1e-4), 'mid'); m.tie(m.nodes_in(f's{i}', lambda x: abs(x[:, 2]-z1) < 1e-4), 'top')
    sk = p.get('skin'); A = cached('ma'+key, lambda: mk_arm(dict(p, t=sk) if sk else p), h); mot = []
    if sk: Co = cached('mc'+key, lambda: mk_core(p), h)
    for i, q in enumerate(mk_angles(p)):
        m.add(f'arm{i}', A, CF, RHO_CF, q, xf=rz(q)); c, s = np.cos(q), np.sin(q); up = f'arm{i}'
        if sk:
            up = f'sk{i}'; m.add(f'co{i}', Co, PETG, RHO_PETG, q, xf=rz(q, sk)); m.add(up, A, CF, RHO_CF, q, xf=rz(q, T-sk))
            m.tie(m.nodes_in(f'co{i}', lambda x: abs(x[:, 2]-sk) < 1e-4), f'arm{i}'); m.tie(m.nodes_in(f'co{i}', lambda x: abs(x[:, 2]-T+sk) < 1e-4), up)
        bp = [(c*x-s*y, s*x+c*y) for x, y in p['bolts']]
        sel = near(bp, joint) if joint else (lambda x: np.hypot(x[:, 0], x[:, 1]) < p['rc'])
        m.tie(m.nodes_in(f'arm{i}', lambda x: (abs(x[:, 2]) < 1e-4)&sel(x)), 'bot'); m.tie(m.nodes_in(up, lambda x: (abs(x[:, 2]-T) < 1e-4)&sel(x)), 'mid')
        o = np.array([c, s])*R; mot.append((o, m.nodes_in(up, lambda x: (abs(x[:, 2]-T) < 1e-4)&(np.hypot(x[:, 0]-o[0], x[:, 1]-o[1]) < 13))))
    if p.get('hub'):                                           # printed spacer between the plates, around the arm roots
        m.add('hub', cached('hub'+key, lambda: mk_hub(p, True), h), quasi_iso(PETG), RHO_PETG)
        for z, w in ((0, 'bot'), (T, 'mid')): m.tie(m.nodes_in('hub', lambda x: abs(x[:, 2]-z) < 1e-4), w)
    if p['brace']:
        q = mk_angles(p)[0]; bx, by = p['rb']*np.cos(q), p['rb']*np.sin(q)
        B = cached('mbr'+key, lambda: cq.Workplane('XY').slot2D(2*bx+p['wb'], p['wb']).extrude(p['tbr']), h)
        for i, sy in enumerate((1, -1)):
            m.add(f'br{i}', B, CF, RHO_CF, xf=lambda x: x+[0, sy*by, -p['tbr']])
            for (a, b), ar in zip([(bx, sy*by), (-bx, sy*by)], ([0, 1] if sy > 0 else [3, 2])): m.tie(m.nodes_in(f'br{i}', lambda x: (abs(x[:, 2]) < 1e-4)&near([(a, b)], 5)(x)), f'arm{ar}')
    pp = [(np.cos(q)*x-np.sin(q)*y, np.sin(q)*x+np.cos(q)*y) for q in mk_angles(p) for x, y in p['bolts'] if x > 40] if p.get('paybolts') else [(sx*45, sy*18) for sx in (1, -1) for sy in (1, -1)]
    add_masses(m, mot, T, (m.nodes_in('top', lambda x: (abs(x[:, 2]-z1-p['tt']) < 1e-4)&(abs(x[:, 0]) < p.get('xso', 66)+6)&(abs(x[:, 0]) > (p.get('xso', 66)-8 if p.get('pads') else 0))), batt), (m.nodes_in('bot', lambda x: (x[:, 2] < -p['tb']+1e-4)&near(pp, 7)(x)), pay), m.nodes_in('mid', lambda x: (abs(x[:, 2]-z0) < 1e-4)&near(STK, 6)(x)), (-p['tb'], z1+p['tt'], z0))
    m.info = dict(motors=[o for o, _ in mot], zmot=T, arms=[f'arm{i}' for i in range(4)], bolts=[(np.cos(q)*x-np.sin(q)*y, np.sin(q)*x+np.cos(q)*y) for q in mk_angles(p) for x, y in p['bolts']])
    m.frame_mass = sum(q['rho']*np.linalg.det(q['x'][q['e'][:, 1:4]-q['off']]-q['x'][q['e'][:, :1]-q['off']]).sum()/6 for q in m.parts.values())
    return m.build()

MK4S = dict(MK4, pads=True, pa=0., brace=False, t=20., skin=1.5, cw=1.8, hw=1.6, tb=3., tm=3., tt=1.5, w0=33., w1=30., bolts=[(28, 0), (68, 9), (68, -9)], rc=77., hub=True, paybolts=True, body=(144., 76.))
# solid one-sheet version: 8 mm arms, 3 mm plates, no braces, three-bolt root, payload on the arm bolts
MK4F = dict(MK4, pads=True, brace=False, w0=20., w1=13., xt=.8, tip=13.8, r0=24., rc=70., bolts=[(33, 0), (61, 5.5), (61, -5.5)], paybolts=True, body=(122., 51.), body_b=(44., 40.), ytop=51., xin=(30,), xso=55.5, yso=21., win=True, ywin=33, wtop=(46, 31))
# stock MK4 slimmed until the model weighs what the real frame does (270 g given); widths are inferred, not measured
MK4R = dict(MK4, w0=17., w1=12., tip=13.8, rc=57., body=(132., 42.), body_b=(90., 42.), win=True, ytop=42., xso=60., yso=17., ywin=22, wtop=(50, 20))
def describe(m, n=16):
    f, U = m.modes(n)
    Mx = [m.refdof(f'M{k}') for k in range(4)]; out = []
    for i in range(6, n):
        u = U[:, i]; g = u[m.refdof('fc')]; T = np.array([u[d] for d in Mx]); zz = T[:, 2]; hor = np.linalg.norm(T[:, :2], axis=1)
        out.append((f[i], np.abs(zz).max(), hor.max(), np.linalg.norm(g[:3]), np.linalg.norm(g[3:])*100)); 
        print(f"{f[i]:7.1f} Hz  motor z {np.array2string(zz/np.abs(T).max(), precision=2, floatmode='fixed', suppress_small=True)} hor/z {hor.max()/np.abs(zz).max():6.2f} fc-lin {np.linalg.norm(g[:3]):6.2f} fc-rot*100 {np.linalg.norm(g[3:])*100:6.2f}")
    return f, U
