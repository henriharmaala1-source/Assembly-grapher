"""Cut and print files for the 100 Hz MK4: sandwich arms (8 skins 1.5 mm, 4 printed cores), 3 mm plates on MK4 holes, printed hub spacer."""
import os; import export_mk4 as E; from export_mk4 import *
E.D = D = 'cad/mk4_100hz/'; os.makedirs(D, exist_ok=True); p = SAND; T = p['t']; k = p['skin']
skin = new_arm(dict(p, t=k), True).cut(place(cq.Workplane('XY').pushPoints([(axis(p)[1]*f, 0) for f in (.42, .66)]).circle(1.6).extrude(k), p)); core, hub = new_core(p, True), new_hub(p); low, belly, top = eared('low', p, True), eared('belly', p, True), flat('top', 3.)
flat_core = core.rotate((0, 0, 0), (0, 0, 1), -axis(p)[0])
for n, s, st in (('arm_skin_x8_1.5mm', skin, 0), ('lower_plate_3mm', low, 0), ('belly_plate_3mm', belly, 0), ('top_plate_3mm', top, 0), ('arm_core_x4_print', flat_core, 1), ('hub_spacer_print', hub, 1)):
    assert s.solids().size() == 1, n; ex.export(s, D+n+'.step'); b = s.val().BoundingBox()
    if st: ex.export(s, D+n+'.stl', tolerance=.05, angularTolerance=.2)
    else: ex.export(s.faces('<Z'), D+n+'.dxf')
    print(f'{n:20s} {b.xlen:.1f} x {b.ylen:.1f} x {b.zlen:.1f}, {s.val().Volume()*(1.25e-3 if st else 1.55e-3):.1f} g')
A = [core, core.mirror('XZ'), core.mirror('XZ').mirror('YZ'), core.mirror('YZ')]; S_ = [new_arm(dict(p), False)]; S_ += [S_[0].mirror('XZ'), S_[0].mirror('XZ').mirror('YZ'), S_[0].mirror('YZ')]
print('arm-arm overlap', [vol(S_[i], S_[j]) for i in range(4) for j in range(i)], 'arm-hub', [vol(a, hub) for a in S_]); B = bolts(p)
print('bolts pass skin/core', all(clear(skin, *b) and clear(core, *b) for b in B), 'plates', all(clear(low, *b) and clear(belly, *b) for b in mir(B)), 'standoffs', all(clear(low, *b) and clear(top, *b) for b in SO_), 'FC screws clear of hub', all(clear(hub, x*15.25, y*15.25, 3.2) for x in (1, -1) for y in (1, -1)), 'and of arms', all(clear(a, x*15.25, y*15.25, 3.2) for a in S_ for x in (1, -1) for y in (1, -1)))
for n, s in (('low', low), ('belly', belly)):
    miss = [(round(q[0], 1), round(q[1], 1)) for q in stock_holes(n) if vol(s, q[2](3.)) > .5]; print(n, 'original holes', len(stock_holes(n)), 'changed or closed:', miss)
asm = cq.Assembly(name='MK4_100Hz')
for i, (sx, sy) in enumerate(SD):
    fl = lambda s: (s.mirror('YZ') if sx < 0 else s) if sy > 0 else (s.mirror('XZ').mirror('YZ') if sx < 0 else s.mirror('XZ'))
    for s, z, n, c in ((skin, -k, 'top', (.15, .15, .16)), (core, -T+k, 'core', (.8, .5, .2)), (skin, -T, 'bot', (.15, .15, .16))): asm.add(fl(s).translate((0, 0, z)), name=f'arm{i}_{n}', color=cq.Color(*c))
for s, z, n in ((low, 0, 'lower'), (belly, -T-3, 'belly'), (hub, -T, 'hub'), (top, 38, 'top')): asm.add(s.translate((0, 0, z)), name=n)
[asm.add(cq.Workplane('XY').center(*q).circle(3).circle(1.5).extrude(35).translate((0, 0, 3)), name=f'so{i}') for i, q in enumerate(SO_)]; asm.export(D+'assembly.step')
a = axis(p)[0]; up = [put(skin, M_, M_, 90-a+(180 if i % 2 else 0)) for i in range(8)]; skins = pack(up, (1, 0)); W = max(f.BoundingBox().xmax for f in skins)+M_; print('8 skins need width', round(W))
pl2 = pack([put(low, M_, M_, 90), put(top, M_, M_, 90)], (0, 1)); pl2 = min((pack(pl2+[put(belly, M_, M_+dy, 0)], (1, 0)) for dy in range(0, 31, 5)), key=lambda q: q[-1].BoundingBox().xmax); X = max(f.BoundingBox().xmax for f in pl2)+M_; Y = max(f.BoundingBox().ymax for f in pl2)+M_; print('plates need', round(X), round(Y))
import matplotlib.pyplot as plt
sh = [sheet('1.5mm_300x250', 300, 250, skins), sheet('3mm_300x150', 300, 150, pl2)]; fig, ax = plt.subplots(2, 1, figsize=(7.5, 10.2), gridspec_kw=dict(height_ratios=[250, 150]))
for q, (ps, W, H_, n), t in zip(ax, sh, ('1.5 mm sheet, 300 × 250: 8 arm skins', '3 mm sheet, 300 × 150: lower, belly and top plate')):
    q.add_patch(plt.Rectangle((0, 0), W, H_, fc='#f3f1ec', ec='#888'))
    for f in ps:
        for i, w in enumerate([f.outerWire()]+f.innerWires()): v = [w.positionAt(s) for s in np.linspace(0, 1, 500 if i == 0 else 80)]; q.fill([c.x for c in v], [c.y for c in v], fc='#33404d' if i == 0 else '#f3f1ec')
    q.set_aspect('equal'); q.set_xlim(-4, 304); q.set_ylim(-4, H_+4); q.set_title(t, loc='left', fontsize=10); [q.spines[z].set_visible(False) for z in ('top', 'right')]
plt.tight_layout(); plt.savefig('fig/nesting_mk4_100hz.png', dpi=130)
