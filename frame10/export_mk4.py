"""Cut files for the brace-free MK4 built on the real frame: 4 arms (8 mm), lower + belly + top plate (3 mm)."""
import os, sys; sys.argv = sys.argv[:1]; from mk4real import *
import ezdxf; from cadquery import exporters as ex; from shapely.geometry import Polygon, Point; from shapely import affinity as af
D = 'cad/mk4_light/'; os.makedirs(D, exist_ok=True); p = NEW; G = 3.; M_ = 5.
arm_ = new_arm(p, True); low, belly, top = eared('low', p, True), eared('belly', p, True), flat('top', p['tt'])
S = dict(arm_front_right_8mm=arm_, lower_plate_3mm=low, belly_plate_3mm=belly, top_plate_3mm=top)
for n, s in S.items():
    assert s.solids().size() == 1; ex.export(s, D+n+'.step'); ex.export(s.faces('<Z'), D+n+'.dxf'); b = s.val().BoundingBox(); print(f'{n:22s} {b.xlen:.1f} x {b.ylen:.1f}, {s.val().Volume()*1.55e-3:.1f} g')
A = [arm_, arm_.mirror('XZ'), arm_.mirror('XZ').mirror('YZ'), arm_.mirror('YZ')]; vol = lambda a, b: round(sum(v.Volume() for v in a.intersect(b).solids().vals()), 2)
print('arm overlap', [vol(A[i], A[j]) for i in range(4) for j in range(i)])
# every arm bolt must pass arm, lower and belly plate; every standoff hole must sit in lower and top
def clear(s, x, y, r=1.45): t = s.val().BoundingBox().zlen; return vol(s, cq.Workplane('XY').center(x, y).circle(r).extrude(t)) < .02
B = bolts(p); print('bolts pass', all(clear(arm_, *b) for b in B), 'lower', all(clear(low, *b) for b in mir(B)), 'belly', all(clear(belly, *b) for b in mir(B)), 'standoffs lower/top', all(clear(low, *b) and clear(top, *b) for b in SO_))
asm = cq.Assembly(name='MK4_light'); [asm.add(a.translate((0, 0, -8)), name=f'arm{i}') for i, a in enumerate(A)]; asm.add(low, name='lower'); asm.add(belly.translate((0, 0, -11)), name='belly'); asm.add(top.translate((0, 0, 38)), name='top')
[asm.add(cq.Workplane('XY').center(*q).circle(3).circle(1.5).extrude(35).translate((0, 0, 3)), name=f'so{i}') for i, q in enumerate(SO_)]; asm.export(D+'assembly.step')
def poly(f): w = f.outerWire(); return Polygon([(v.x, v.y) for v in (w.positionAt(t) for t in np.linspace(0, 1, 900, endpoint=False))])
def put(s, x, y, rot): f = s.faces('<Z').val().rotate(cq.Vector(), cq.Vector(0, 0, 1), rot); b = f.BoundingBox(); return f.translate(cq.Vector(x-b.xmin, y-b.ymin, -b.zmin))
def pack(items, along):
    out = [items[0]]
    for f in items[1:]:
        old = [poly(o).buffer(G) for o in out]; P0 = poly(f); d = 0.
        while any(o.intersects(af.translate(P0, d*along[0], d*along[1])) for o in old): d += .1
        out.append(f.translate(cq.Vector(d*along[0], d*along[1], 0)))
    return out
def sheet(name, W, H_, ps):
    X, Y = max(q.BoundingBox().xmax for q in ps)+M_, max(q.BoundingBox().ymax for q in ps)+M_; gap = min(a.distance(b) for i, a in enumerate(ps) for b in ps[i+1:]); print(f'{name}: needs {X:.0f} x {Y:.0f}, gap {gap:.2f}, utilisation {100*sum(q.Area() for q in ps)/W/H_:.0f} %'); assert X <= W+.1 and Y <= H_+.1 and gap > G-.15
    f = D+f'nest_{name}.dxf'; ex.export(cq.Workplane(obj=cq.Compound.makeCompound(ps)), f); d = ezdxf.readfile(f); d.layers.add('SHEET', color=8); d.modelspace().add_lwpolyline([(0, 0), (W, 0), (W, H_), (0, H_)], close=True, dxfattribs={'layer': 'SHEET'}); d.saveas(f); return ps, W, H_, name
a = axis(p)[0]; arms = pack([put(arm_, M_, M_, -a+(180 if i % 2 else 0)) for i in range(4)], (0, 1))      # arms are mirror-symmetric plates: flip for the other corners
plates = pack([put(low, M_, M_, 90), put(top, M_, M_, 90)], (0, 1)); be = put(belly, M_, M_, 0); plates = pack(plates+[be], (1, 0))
out = [sheet('8mm_300x150', 300, 150, arms), sheet('3mm_300x150', 300, 150, plates)]
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig, ax = plt.subplots(2, 1, figsize=(7.5, 8))
for q, (ps, W, H_, n), t in zip(ax, out, ('8 mm sheet, 300 × 150: 4 arms', '3 mm sheet, 300 × 150: lower, belly and top plate')):
    q.add_patch(plt.Rectangle((0, 0), W, H_, fc='#f3f1ec', ec='#888'))
    for f in ps:
        for k, w in enumerate([f.outerWire()]+f.innerWires()): v = [w.positionAt(s) for s in np.linspace(0, 1, 500 if k == 0 else 80)]; q.fill([c.x for c in v], [c.y for c in v], fc='#33404d' if k == 0 else '#f3f1ec')
    q.set_aspect('equal'); q.set_xlim(-4, 304); q.set_ylim(-4, H_+4); q.set_title(t, loc='left', fontsize=10); [q.spines[k].set_visible(False) for k in ('top', 'right')]
plt.tight_layout(); plt.savefig('fig/nesting_mk4_light.png', dpi=140)
