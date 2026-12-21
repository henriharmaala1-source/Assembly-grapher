"""Nest the carbon parts of the modified MK4 on stock sheets, check gaps, write DXF."""
import runpy, contextlib, io, ezdxf
with contextlib.redirect_stdout(io.StringIO()): g = runpy.run_path('export.py')
import cadquery as cq; from cadquery import exporters as ex; from frames import MK4S
flat = lambda s: s.faces('<Z').val()
def at(s, x0, y0, rot=0):
    f = flat(s).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), rot); b = f.BoundingBox(); return f.translate(cq.Vector(x0-b.xmin, y0-b.ymin, 0-b.zmin))
def nest(name, W, H, parts, m=5.):
    bb = [p.BoundingBox() for p in parts]
    assert all(b.xmin >= m-.01 and b.ymin >= m-.01 and b.xmax <= W-m+.01 and b.ymax <= H-m+.01 for b in bb), [(round(b.xmax, 1), round(b.ymax, 1)) for b in bb]
    gap = min((a.distance(b) for i, a in enumerate(parts) for b in parts[i+1:]), default=99); assert gap > 2.4, gap
    f = f'cad/mk4_modified/nest_{name}.dxf'; ex.export(cq.Workplane(obj=cq.Compound.makeCompound(parts)), f)
    d = ezdxf.readfile(f); d.layers.add('SHEET', color=8); d.modelspace().add_lwpolyline([(0, 0), (W, 0), (W, H), (0, H)], close=True, dxfattribs={'layer': 'SHEET'}); d.saveas(f)
    print(f'{name}: sheet {W}x{H}, {len(parts)} parts, min gap {gap:.1f} mm, utilisation {100*sum(p.Area() for p in parts)/W/H:.0f} %'); return parts
T = B = g['sk_']; w = 33.; pt = w+3
tp = cq.Workplane('XY').rect(MK4S['body'][0], 56).extrude(1.5).edges('|Z').fillet(8).cut(cq.Workplane('XY').pushPoints(g['SO']).circle(1.6).extrude(1.5)).cut(cq.Workplane('XY').pushPoints([(sx*45, sy*12) for sx in (1, -1) for sy in (1, -1)]).slot2D(24, 4).extrude(1.5))
ex.export(tp.faces('<Z'), 'cad/mk4_modified/top_plate_1.5mm_carbon.dxf'); ex.export(tp, 'cad/mk4_modified/top_plate_1.5mm_carbon.step')
row = [at(T if i < 4 else B, 5+i*pt, 5, 90) for i in range(8)]; L = row[0].BoundingBox().ymax+3
extra = [at(tp, 5, L), at(T, 5, L+59), at(B, 5, L+59+pt), at(T, 5, L+59+2*pt)]
A2 = nest('1.5mm_300x400', 300, 400, row+extra)
P = [at(g['bp'], 4.5, 5), at(g['mp'], 4.5+MK4S['body'][0]+3, 5)]
A3 = nest('3mm_300x200', 300, 200, P, m=4.5)
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig, ax = plt.subplots(1, 2, figsize=(11, 6.6), gridspec_kw=dict(width_ratios=[1, 1]))
for a, (ps, W, H, t) in zip(ax, ((A2, 300, 400, '1.5 mm sheet, 300 × 400: 8 arm skins, top plate, 3 spare skins'), (A3, 300, 200, '3 mm sheet, 300 × 200: bottom + mid plate'))):
    a.add_patch(plt.Rectangle((0, 0), W, H, fc='#f3f1ec', ec='#888'))
    for p in ps:
        for k, wr in enumerate([p.outerWire()]+p.innerWires()):
            q = [wr.positionAt(s) for s in __import__('numpy').linspace(0, 1, 160)]; a.fill([v.x for v in q], [v.y for v in q], fc='#33404d' if k == 0 else '#f3f1ec', ec='none')
    a.set_aspect('equal'); a.set_xlim(-8, 308); a.set_ylim(-8, 408); a.set_title(t, fontsize=9, loc='left'); a.set_xlabel('mm')
for a in ax: [a.spines[k].set_visible(False) for k in ('top', 'right')]
plt.tight_layout(); __import__('os').makedirs('fig', exist_ok=True); plt.savefig('fig/nesting.png', dpi=150)
