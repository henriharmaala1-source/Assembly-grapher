"""CAD + nested DXF for the one-sheet MK4: 4 arms from 8 mm, 3 plates from 3 mm carbon."""
import os, ezdxf; from frames import *
from cadquery import exporters as ex
from shapely.geometry import Polygon
from shapely import affinity as af
D = 'cad/mk4_solid8/'; os.makedirs(D, exist_ok=True); os.makedirs('fig', exist_ok=True); p = MK4F; T = p['t']; R = np.hypot(p['X'], p['Y']); H = 1.6
pts = lambda s, P, r, t: s.cut(cq.Workplane('XY').pushPoints(P).circle(r).extrude(t))
armx = pts(mk_arm(p), p['bolts'], H, T).cut(cq.Workplane('XY').center(R, 0).polarArray(9.5, 45, 360, 4).circle(H).extrude(T)).cut(cq.Workplane('XY').center(R, 0).circle(3.5).extrude(T))
def pl(w):
    a = mk_plate(p, 3., w)
    for q in mk_angles(p): a = a.cut(cq.Workplane('XY').pushPoints(p['bolts']).circle(H).extrude(3).rotate((0, 0, 0), (0, 0, 1), np.rad2deg(q)))
    return a if w == 'bot' else pts(pts(a, STK, H, 3), mk_so(p), H, 3)
bot, mid = pl('bot'), pl('mid'); top = pts(mk_top(p), mk_so(p), H, 3).cut(cq.Workplane('XY').pushPoints([(sx*40, sy*11) for sx in (1, -1) for sy in (1, -1)]).slot2D(22, 4).extrude(3))
S = dict(arm_x4_8mm=armx, bottom_plate_3mm=bot, mid_plate_3mm=mid, top_plate_3mm=top)
for n, s in S.items():
    assert s.solids().size() == 1; ex.export(s, D+n+'.step'); ex.export(s.faces('<Z'), D+n+'.dxf'); b = s.val().BoundingBox(); print(f'{n:18s} {b.xlen:.1f} x {b.ylen:.1f} mm, {s.val().Volume()*1.55e-3:.1f} g')
# hole-to-hole / head clearances on the mid plate (5.5 mm heads and nuts)
ab = [(np.cos(q)*x-np.sin(q)*y, np.sin(q)*x+np.cos(q)*y) for q in mk_angles(p) for x, y in p['bolts']]; P = np.array(ab+STK+mk_so(p)); d = np.hypot(*(P[:, None]-P[None]).transpose(2, 0, 1))+np.eye(len(P))*99; print('closest hole pair %.1f mm'%d.min()); assert d.min() > 5.7
A = [armx.rotate((0, 0, 0), (0, 0, 1), np.rad2deg(q)) for q in mk_angles(p)]; print('arm overlap mm3', [round(sum(v.Volume() for v in A[i].intersect(A[(i+1) % 4]).solids().vals()), 2) for i in range(4)])
asm = cq.Assembly(name='MK4_solid8'); [asm.add(a, name=f'arm{i}') for i, a in enumerate(A)]; asm.add(bot.translate((0, 0, -3)), name='bottom'); asm.add(mid.translate((0, 0, T)), name='mid'); asm.add(top.translate((0, 0, T+3+p['zt'])), name='top'); asm.export(D+'assembly.step')
# ---- nesting: all arms parallel to the weave
def poly(f): w = f.outerWire(); return Polygon([(v.x, v.y) for v in (w.positionAt(t) for t in np.linspace(0, 1, 400, endpoint=False))])
def put(s, x, y, rot): f = s.faces('<Z').val().rotate(cq.Vector(), cq.Vector(0, 0, 1), rot); b = f.BoundingBox(); return f.translate(cq.Vector(x-b.xmin, y-b.ymin, -b.zmin))
G = 3.; M = 5.
def pack(items, along):                                        # slide each next part up against the previous ones, keeping gap G
    out = [items[0]]
    for f in items[1:]:
        old = [poly(o).buffer(G) for o in out]; P0 = poly(f); lo, hi = 0., 400.
        while hi-lo > .02:
            m = (lo+hi)/2; Q = af.translate(P0, *(m*np.array(along)))
            lo, hi = (m, hi) if any(o.intersects(Q) for o in old) else (lo, m)
        out.append(f.translate(cq.Vector(hi*along[0], hi*along[1], 0)))
    return out
def sheet(name, W, H_, parts):
    bb = [q.BoundingBox() for q in parts]; X, Y = max(b.xmax for b in bb)+M, max(b.ymax for b in bb)+M; assert X <= W+.05 and Y <= H_+.05, (X, Y)
    gap = min(a.distance(b) for i, a in enumerate(parts) for b in parts[i+1:]); assert gap > G-.1, gap
    f = D+f'nest_{name}.dxf'; ex.export(cq.Workplane(obj=cq.Compound.makeCompound(parts)), f); d = ezdxf.readfile(f); d.layers.add('SHEET', color=8); d.modelspace().add_lwpolyline([(0, 0), (W, 0), (W, H_), (0, H_)], close=True, dxfattribs={'layer': 'SHEET'}); d.saveas(f)
    print(f'{name}: needs {X:.0f} x {Y:.0f} of {W} x {H_}, gap {gap:.2f}, utilisation {100*sum(q.Area() for q in parts)/W/H_:.0f} %')
if __name__ == '__main__':
    n = 4; arms = pack([put(armx, M, M, 0 if i % 2 == 0 else 180) for i in range(n)], (0, 1)); b = arms[-1].BoundingBox().ymax+M; print('4 arms need width', round(b))
    pp = pack([put(mid, M, M, 0), put(bot, M, M, 0)], (1, 0)); pp = pack(pp+[put(top, M, M, 90)], (1, 0))
    print('plates need', [round(max(getattr(q.BoundingBox(), k) for q in pp)+M) for k in ('xmax', 'ymax')])
    try: arms5 = pack([put(armx, M, M, 0 if i % 2 == 0 else 180) for i in range(6)], (0, 1)); print('arms on 200 mm:', sum(q.BoundingBox().ymax+M <= 200 for q in arms5))
    except Exception as e: print(e)
    sheet('8mm_300x150', 300, 150, arms); sheet('3mm_300x150', 300, 150, pp)
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 8))
    for a, ps, t in zip(ax, (arms, pp), ('8 mm sheet, 300 × 150: 4 arms', '3 mm sheet, 300 × 150: mid, bottom and top plate')):
        a.add_patch(plt.Rectangle((0, 0), 300, 150, fc='#f3f1ec', ec='#888'))
        for q in ps:
            for k, w in enumerate([q.outerWire()]+q.innerWires()): v = [w.positionAt(s) for s in np.linspace(0, 1, 200)]; a.fill([c.x for c in v], [c.y for c in v], fc='#33404d' if k == 0 else '#f3f1ec')
        a.set_aspect('equal'); a.set_xlim(-4, 304); a.set_ylim(-4, 154); a.set_title(t, loc='left', fontsize=10); [a.spines[k].set_visible(False) for k in ('top', 'right')]
    plt.tight_layout(); plt.savefig('fig/nesting_solid8.png', dpi=140)
