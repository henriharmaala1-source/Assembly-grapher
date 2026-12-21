"""Write printable STEP/STL for both frames, DXF for the carbon parts, and check print fit + interference."""
import os; from frames import *
from cadquery import exporters as ex
os.makedirs('cad/p10_printed', exist_ok=True); os.makedirs('cad/mk4_modified', exist_ok=True)
def out(s, path, stl=True):
    assert s.solids().size() == 1, f'{path}: {s.solids().size()} loose pieces'
    ex.export(s, path+'.step'); 
    if stl: ex.export(s, path+'.stl', tolerance=.05, angularTolerance=.2)
    b = s.val().BoundingBox(); rot = min((max((q := s.rotate((0, 0, 0), (0, 0, 1), a).val().BoundingBox()).xlen, q.ylen), a) for a in (0, 30, 45))
    print(f"{path:38s} bbox {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f}  vol {sum(v.Volume() for v in s.solids().vals())/1000:.1f} cm3 solids {s.solids().size()}  fits 250 mm plate: {rot[0] < 250 and b.zlen < 250}")
# ---- printed frame
p = P10
A = arm(p, hollow=False); B = plate(p, p['tb']); Tt = plate(p, p['tt'], top=True)
W = [(55*np.cos(q), 55*np.sin(q)) for q in np.deg2rad([0, 90, 180, 270])]
v_ = lambda s: sum(v.Volume() for v in s.solids().vals())/1000
ears = cq.Workplane('XY', origin=(0, 0, p['tb'])).pushPoints(W).circle(5).extrude(p['H'])     # M3 insert posts tie the webs to the top plate
B = B.union(ears).cut(cq.Workplane('XY', origin=(0, 0, p['tb']+p['H']-8)).pushPoints(W).circle(2.0).extrude(9))
Tt = Tt.cut(cq.Workplane('XY').pushPoints(W).circle(1.65).extrude(p['tt']))
out(A, 'cad/p10_printed/arm_x4'); out(B, 'cad/p10_printed/bottom_plate'); out(Tt, 'cad/p10_printed/top_plate')
arms = [A.rotate((0, 0, 0), (0, 0, 1), q) for q in (45, 135, 225, 315)]; Bz = B.translate((0, 0, -p['tb'])); Tz = Tt.translate((0, 0, p['H']))
vol = lambda a, b: sum(v.Volume() for v in a.intersect(b).solids().vals())
print('interference mm3: arm-arm', vol(arms[0], arms[1]), 'arm-bottom', vol(arms[0], Bz), 'arm-top', vol(arms[0], Tz), 'bottom-top', vol(Bz, Tz))
asm = cq.Assembly(name='P10'); [asm.add(a, name=f'arm{i}', color=cq.Color(.16, .17, .19)) for i, a in enumerate(arms)]; asm.add(Bz, name='bottom', color=cq.Color(.25, .45, .6)); asm.add(Tz, name='top', color=cq.Color(.25, .45, .6)); asm.export('cad/p10_printed/assembly.step')
# ---- modified MK4
p = MK4S; T = p['t']; sk = p['skin']; R = np.hypot(p['X'], p['Y'])
def drill(s, t, sleeve):                       # sleeve=5.2 in the printed core (3.2 x 5 mm aluminium sleeves), 3.2 in the carbon
    s = s.cut(cq.Workplane('XY').pushPoints(p['bolts']).circle(sleeve/2).extrude(t)).cut(cq.Workplane('XY').pushPoints(AP).circle(1.6).extrude(t))
    s = s.cut(cq.Workplane('XY').center(R, 0).polarArray(9.5, 45, 360, 4).circle(sleeve/2).extrude(t))
    return s
sk_ = drill(mk_arm(dict(p, t=sk)), sk, 3.2).cut(cq.Workplane('XY').center(R, 0).circle(4).extrude(sk)); core = drill(mk_core(p), T-2*sk, 5.2)
def pl(t, mid):
    a = mk_plate(p, t)
    for q in mk_angles(p): a = a.cut(cq.Workplane('XY').pushPoints(p['bolts']).circle(1.6).extrude(t).rotate((0, 0, 0), (0, 0, 1), np.rad2deg(q)))
    if mid: a = a.cut(cq.Workplane('XY').pushPoints(STK).circle(1.65).extrude(t)).cut(cq.Workplane('XY').pushPoints(SO).circle(1.6).extrude(t))
    else: a = a.cut(cq.Workplane('XY').pushPoints(HB).circle(1.6).extrude(t))
    return a
SO = [(sx*x, sy*22) for x in (25, 66) for sx in (1, -1) for sy in (1, -1)]
bp, mp = pl(p['tb'], False), pl(p['tm'], True); hub = mk_hub(p).cut(cq.Workplane('XY').pushPoints(HB).circle(1.7).extrude(T))
for s, n in ((sk_, 'arm_skin_x8_1.5mm_carbon'), (bp, 'bottom_plate_3mm_carbon'), (mp, 'mid_plate_3mm_carbon')):
    out(s, 'cad/mk4_modified/'+n, stl=False); ex.export(s.faces('<Z'), f'cad/mk4_modified/{n}.dxf')
out(core, 'cad/mk4_modified/arm_core_x4_printed'); out(hub, 'cad/mk4_modified/hub_spacer_printed')
am = [core.rotate((0, 0, 0), (0, 0, 1), np.rad2deg(q)).translate((0, 0, sk)) for q in mk_angles(p)]
print('interference mm3: arm-arm', [round(vol(am[i], am[(i+1)%4]), 2) for i in range(4)], 'arm-hub', round(vol(am[0], hub), 2))
asm = cq.Assembly(name='MK4_mod')
for i, q in enumerate(mk_angles(p)):
    for s, z, c, n in ((sk_, 0, (.12, .12, .13), 'b'), (core, sk, (.85, .5, .2), 'c'), (sk_, T-sk, (.12, .12, .13), 't')): asm.add(s.rotate((0, 0, 0), (0, 0, 1), np.rad2deg(q)).translate((0, 0, z)), name=f'arm{i}{n}', color=cq.Color(*c))
asm.add(bp.translate((0, 0, -p['tb'])), name='bottom', color=cq.Color(.2, .2, .22)); asm.add(mp.translate((0, 0, T)), name='mid', color=cq.Color(.2, .2, .22)); asm.add(hub, name='hub', color=cq.Color(.85, .5, .2)); asm.export('cad/mk4_modified/assembly.step')
