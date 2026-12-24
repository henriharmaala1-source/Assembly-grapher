"""Mini UGV: 4 x NEMA 17 direct-drive skid steer, Pi 5, 4S LiPo, D435i. Parametric CAD in CadQuery.
x forward, y left, z up, ground at z = 0. Units mm.  python rover.py -> cad/ (STEP + STL), checks, mass and CG."""
import os, math, cadquery as cq
W = cq.Workplane
# ---------------- parameters
R, WB = 50., 150.                      # wheel radius, wheelbase
HX, HY = 115., 72.                     # body half length / half width (outside)
T, FL = 4., 3.5                        # wall, floor
MZ = R; NS = 42.3; ML = 40.; SH = 24.  # motor axis height, NEMA 17 square, body length, shaft length
Z0 = 25.; Z1 = 76.; DT = 4.            # tub underside / top, deck thickness
BAY = 50.; BAT = (145., 48., 38.)      # battery bay width; largest pack that fits (L, W, H) incl. wires at the rear
BATX = 24.5                            # battery centre: sits forward, leaves 60 mm behind it for leads
WW = 32.; GAP = 3.                     # wheel width, wheel-to-body gap
FLG = 13.                              # coupling flange inner face, from the body side
RIM = 42.                              # rim outer radius (tyre fills the rest)
INS3, INS25 = 4.1, 3.6                 # heat-set insert holes M3 / M2.5
CH = 50.; CX0, CX1 = -HX+2, 71.        # cover height and x range
CAMX, CAMZ, TILT = 104., 122., 12.      # camera centre and downward tilt (deg)
AX = [(sx*WB/2, sy) for sx in (1, -1) for sy in (1, -1)]
BOSS = [(sx*(HX-T-4.5), sy*(HY-T-4.5)) for sx in (1, -1) for sy in (1, -1)]+[(0, HY-T-4.5), (0, -HY+T+4.5)]
PI_C, SKR_C = (30., -16.), (-36., -16.)                  # board centres on the deck
BUCK_C = (-88., 30.)
COVB = [(-90., 60.5), (-90., -60.5), (63., 60.5), (63., -60.5)]
PV = CAMX-22.                          # camera tilt pivot x
def boxz(x, y, z0, z1, r=0): b = W('XY', origin=(0, 0, z0)).rect(x, y).extrude(z1-z0); return b.edges('|Z').fillet(r) if r else b
def ycyl(x, z, r, y0, y1): return W('XZ', origin=(x, y0, z)).circle(r).extrude(-(y1-y0))     # cylinder along +y from y0 to y1
def holes(s, pts, d, z0, z1): return s.cut(W('XY', origin=(0, 0, z0)).pushPoints(pts).circle(d/2).extrude(z1-z0))
def board(c, dx, dy): return [(c[0]+sx*dx/2, c[1]+sy*dy/2) for sx in (1, -1) for sy in (1, -1)]
PIH, SKH = board(PI_C, 49., 58.), board(SKR_C, 49., 58.)   # Pi hole pattern 58 x 49, long side across the rover
PIO = 10.                                                  # the Pi's holes sit 10 mm off centre along its length (3.5 mm from the SD edge)

# ---------------- printed parts
def tub():
    s = boxz(2*HX, 2*HY, Z0, Z1, 8).cut(boxz(2*(HX-T), 2*(HY-T), Z0+FL, Z1+1, 4)).edges('<Z').chamfer(2)
    for x, y in BOSS: s = s.union(W('XY', origin=(x, y, Z0+1)).rect(11, 11).extrude(Z1-Z0-1).intersect(boxz(2*HX-2, 2*HY-2, Z0, Z1, 7)))
    s = holes(s, BOSS, INS3, Z1-9, Z1+1)
    for x, sy in AX:                                        # motor face: pilot, 4 x M3 on 31 mm, teardrop tops print without support
        y0, y1 = (HY-T-1, HY+1) if sy > 0 else (-HY-1, -HY+T+1)
        s = s.cut(ycyl(x, MZ, 11.4, y0, y1))
        for dx in (15.5, -15.5):
            for dz in (15.5, -15.5): s = s.cut(ycyl(x+dx, MZ+dz, 1.7, y0, y1))
    for sy in (1, -1): s = s.union(boxz(100, 1.8, Z0+1, Z0+FL+10).translate((0, sy*(BAY/2+.9), 0)))      # battery rails, clear of the motors' way in
    s = s.union(boxz(4, BAY+3.6, Z0+1, Z0+FL+14).translate((BATX+BAT[0]/2+2.2, 0, 0)))                              # battery stop
    s = s.cut(W('YZ', origin=(-HX-1, 0, Z0+FL+(BAT[2]+3)/2)).rect(BAY, BAT[2]+3).extrude(T+2))               # rear battery door
    for y in (30.5, -30.5): s = s.union(W('YZ', origin=(-HX+1, y, MZ)).circle(5).extrude(8)).cut(W('YZ', origin=(-HX-1, y, MZ)).circle(INS3/2).extrude(9))
    for x in (45, -45): s = s.cut(W('XY', origin=(x, 0, Z0-1)).pushPoints([(0, 14), (0, -14)]).slot2D(24, 4).extrude(FL+2))   # battery strap
    for sy in (1, -1): s = s.cut(W('XZ', origin=(0, sy*HY+(1 if sy > 0 else 5), 64)).pushPoints([(-22, 0), (22, 0)]).slot2D(18, 4).extrude(6))   # vents
    return s
def hatch():
    z = Z0+FL+(BAT[2]+3)/2; s = W('YZ', origin=(-HX-3, 0, MZ)).rect(74, 42).extrude(3).edges('|X').fillet(6)
    s = s.union(W('YZ', origin=(-HX-.2, 0, z)).rect(BAY-.8, BAT[2]+2.2).extrude(2.4)).cut(W('YZ', origin=(-HX-4, 0, MZ)).pushPoints([(30.5, 0), (-30.5, 0)]).circle(1.7).extrude(8))
    return s.cut(W('YZ', origin=(-HX-4, 0, z+14)).slot2D(16, 9).extrude(8))                                  # battery lead exit
def deck():
    s = boxz(2*HX, 2*HY, Z1, Z1+DT, 8); s = holes(s, BOSS, 3.4, Z1-1, Z1+DT+1)
    s = s.cut(W('XY', origin=(0, 0, Z1+DT-1.8)).pushPoints(BOSS).circle(3.2).extrude(3))
    top = Z1+DT
    for P in (PIH, SKH): s = s.union(W('XY', origin=(0, 0, top-1)).pushPoints(P).circle(3.4).extrude(7))
    s = holes(s, PIH+SKH, INS25, top, top+7)
    s = s.union(W('XY', origin=(0, 0, top-1)).pushPoints(COVB).circle(5).extrude(9)); s = holes(s, COVB, INS3, top, top+9)
    s = s.cut(W('XY', origin=(0, 0, Z1-1)).pushPoints([(-3, 47), (-62, 47)]).slot2D(30, 11).extrude(DT+2))   # motor and power cables
    s = holes(s, board(BUCK_C, 20.3, 20.3), 2.4, Z1-1, Z1+DT+1)                                              # 5 V converter
    m = [(CAMX-6, y) for y in (28, -28)]; s = holes(s, [(CAMX+dx, y) for dx in (-14, 4) for y in (24, -24)], INS3, Z1-1, Z1+DT+1)
    return s
def cover():
    top = Z1+DT; L = CX1-CX0; c = (CX0+CX1)/2; s = boxz(L, 2*HY-6, top, top+CH, 7).translate((c, 0, 0)).edges('>Z').chamfer(3)
    s = s.cut(boxz(L-5, 2*HY-11, top-1, top+CH-2.5, 5).translate((c, 0, 0)))
    for x, y in COVB: s = s.union(W('XY', origin=(x, y, top+8.3)).rect(11, 13).extrude(CH-10).intersect(boxz(L-2, 2*HY-8, top, top+CH-1, 6).translate((c, 0, 0))))
    s = holes(s, COVB, 3.4, top, top+CH+1); s = holes(s, COVB, 6.6, top+13, top+CH+1)
    for sy in (1, -1): s = s.cut(W('XZ', origin=(0, sy*(HY-3)+(1 if sy > 0 else 5), top+30)).pushPoints([(PI_C[0]+dx, 0) for dx in (-90, -80, -70, -60, -10, 0, 10, 20)]).slot2D(20, 3.5, 90).extrude(6))
    s = holes(s, [(PI_C[0]+dx, PI_C[1]+dy) for dx in (-14, -7, 0, 7, 14) for dy in (-14, -7, 0, 7, 14)], 4, top+CH-4, top+CH+1)      # above the Pi fan
    s = s.cut(W('YZ', origin=(CX1-4, 34, top+6)).rect(26, 13).extrude(6))                                   # USB cable to the camera
    s = s.cut(W('YZ', origin=(CX0-1, -8, top+27)).circle(8.1).extrude(6))                                    # 16 mm power switch
    s = holes(s, [(-60+dx, dy) for dx in (-25, 25) for dy in (-25, 25)], INS3, top+CH-4, top+CH+1)           # accessory grid
    return s
def mast():
    top = Z1+DT; s = boxz(30, 80, top, top+4, 3).translate((CAMX-5, 0, 0)); s = holes(s, [(CAMX+dx, y) for dx in (-14, 4) for y in (24, -24)], 3.4, top-1, top+5)
    for y in (40., -35.):
        s = s.union(W('XZ', origin=(0, y, 0)).polyline([(CAMX-20, top), (CAMX+10, top), (CAMX+10, top+6), (CAMX-19, CAMZ-22), (CAMX-19, CAMZ-8), (CAMX-16, CAMZ+4), (CAMX-16, CAMZ+17), (CAMX-28, CAMZ+17), (CAMX-28, CAMZ-14)]).close().extrude(5))
    s = s.cut(ycyl(PV, CAMZ, 1.7, -45, 45))
    for a in range(-10, 26, 3): t = math.radians(a); s = s.cut(ycyl(PV+11*math.sin(t), CAMZ+11*math.cos(t), 1.7, -45, 45))          # tilt lock arc, 10 up to 25 down
    return s
def cradle(tilt=TILT):
    """holds the D435i by its two rear M3 threads; pivots in the mast"""
    s = W('XY', origin=(CAMX-16.5, 0, CAMZ)).box(4, 69.6, 24, centered=(False, True, True))
    for y in (34.8, -26.3):
        s = s.union(W('XZ', origin=(0, y, 0)).center((PV-4.5+CAMX-14)/2, CAMZ+5.5).rect(CAMX-14-PV+4.5, 20).extrude(8.5).edges('<X and |Y').fillet(4))
    for z in (0, 11): s = s.cut(ycyl(PV, CAMZ+z, INS3/2, -36, -26)).cut(ycyl(PV, CAMZ+z, INS3/2, 26, 36))
    s = s.cut(W('YZ', origin=(CAMX-30, 0, CAMZ)).pushPoints([(22.5, 0), (-22.5, 0)]).circle(1.7).extrude(20))
    s = s.cut(W('YZ', origin=(CAMX-30, 0, CAMZ-6)).pushPoints([(22.5, 0), (-22.5, 0)]).rect(7, 18.4).extrude(15.5))                      # M3 heads and driver, from behind and below
    return s.rotate((PV, 0, CAMZ), (PV, 1, CAMZ), tilt)
def rim():
    """local: axle along +y, y = 0 at the wheel's inner edge"""
    f = FLG+2-GAP                                          # web starts at the coupling's outer flange face
    s = ycyl(0, 0, RIM, 0, WW).cut(ycyl(0, 0, RIM-3.5, -1, WW+1)).union(ycyl(0, 0, RIM-1, f, f+5))
    for k in range(5): a = math.radians(72*k+36); s = s.cut(ycyl(26*math.cos(a), 26*math.sin(a), 8.5, f-1, f+6))
    s = s.cut(ycyl(0, 0, 2.8, f-1, f+6))
    for k in range(4): a = math.radians(90*k); s = s.cut(ycyl(8*math.cos(a), 8*math.sin(a), 1.7, f-1, f+6)).cut(ycyl(8*math.cos(a), 8*math.sin(a), 3.1, f+3, f+6))
    ring = ycyl(0, 0, RIM+1.5, WW/2-3, WW/2+3).cut(ycyl(0, 0, RIM-1, WW/2-4, WW/2+4)); return s.union(ring)      # locating ridge
def tyre():
    s = ycyl(0, 0, R-3, 0, WW).cut(ycyl(0, 0, RIM+.1, -1, WW+1)).cut(ycyl(0, 0, RIM+1.7, WW/2-3.2, WW/2+3.2))
    lug = W('XY').box(6.5, WW/2, 5.2, centered=(True, False, True)).translate((0, 0, R-2.7))
    for k in range(20): s = s.union(lug.translate((0, 0 if k % 2 else WW/2, 0)).rotate((0, 0, 0), (0, 1, 0), 18*k))
    return s.intersect(ycyl(0, 0, R, 0, WW))
# ---------------- bought parts (envelopes, for fit and mass)
def motor(side=1):                                               # local: face at y = 0, body towards -y, shaft towards +y
    s = W('XZ').rect(NS, NS).extrude(ML).edges('|Y').chamfer(3).union(ycyl(0, 0, 11, 0, 2)).union(ycyl(0, 0, 2.5, 0, SH))
    return s.union(W('XY').box(6, 7, 16).translate((side*(NS/2+3), -ML+4, 0)))                               # connector faces the middle of the rover
def coupling(): return ycyl(0, 0, 5, 2.5, FLG).union(ycyl(0, 0, 11, FLG, FLG+2)).cut(ycyl(0, 0, 2.5, 0, 20))      # local: y from the body side
def battery(): return boxz(*BAT[:2], Z0+FL, Z0+FL+BAT[2], 3).translate((BATX, 0, 0))
def pcb(c, off, parts):
    z = Z1+DT+6; s = boxz(56, 85, z, z+1.6, 3).translate((c[0], c[1]+off, 0)); s = holes(s, board(c, 49., 58.), 2.7, z-1, z+3)
    for x, y, a, b, h in parts: s = s.union(boxz(a, b, z+1.5, z+1.6+h).translate((c[0]+x, c[1]+off+y, 0)))
    return s
def pi(): return pcb(PI_C, PIO, [(-18.5, 35, 14, 18, 16), (.5, 35, 14, 18, 16), (19, 32, 16, 22, 13.5), (0, -6, 40, 44, 14)])      # USB, USB, Ethernet, active cooler
def skr(): return pcb(SKR_C, PIO, [(-10, 0, 12, 60, 18), (22, 0, 8, 70, 11)])
def buck(): return boxz(25.4, 25.4, Z1+DT+3, Z1+DT+10).translate((*BUCK_C, 0))
def camera(tilt=TILT): return W('XY').box(25, 90, 25).edges('|Y').fillet(8).translate((CAMX, 0, CAMZ)).rotate((PV, 0, CAMZ), (PV, 1, CAMZ), tilt)

def at_wheel(s, x, sy, y0):
    s = s.translate((x, y0, MZ)); return s if sy > 0 else s.rotate((x, 0, 0), (x, 0, 1), 180)
def build():
    P = {}                                                 # name: (solid, rgb, g/cm3 or grams if bought, bought?)
    pr = lambda n, s, c, rho=1.27: P.__setitem__(n, (s, c, rho, False)); by = lambda n, s, c, g: P.__setitem__(n, (s, c, g, True))
    body, dark, org = (.24, .30, .34), (.13, .13, .14), (.85, .42, .12)
    pr('tub', tub(), body); pr('hatch', hatch(), org); pr('deck', deck(), body); pr('cover', cover(), org); pr('mast', mast(), body); pr('cradle', cradle(), org)
    r, t, c = rim(), tyre(), coupling()
    for (x, sy), n in zip(AX, ('FL', 'FR', 'RL', 'RR')):
        by('motor_'+n, at_wheel(motor(-1 if x*sy > 0 else 1), x, sy, HY-T), (.55, .57, .6), 280); by('coupling_'+n, at_wheel(c, x, sy, HY), (.75, .7, .5), 15)
        pr('rim_'+n, at_wheel(r, x, sy, HY+GAP), org); pr('tyre_'+n, at_wheel(t, x, sy, HY+GAP), dark, 1.21)
    by('battery', battery(), (.2, .35, .7), 500); by('pi5', pi(), (.1, .45, .2), 90); by('skr_pico', skr(), (.1, .1, .35), 60); by('buck', buck(), (.4, .1, .4), 10); by('d435i', camera(), (.8, .82, .84), 72)
    return P
PRINT = dict(tub=(1, None), hatch=(1, ('Y', 90)), deck=(1, None), cover=(1, ('X', 180)), mast=(1, None), cradle=(1, ('Y', -90)), rim_FL=(4, ('X', 90)), tyre_FL=(4, ('X', 90)))
FILL = dict(tub=.8, hatch=.9, deck=.8, cover=.95, mast=.75, cradle=.9, rim=.75, tyre=.45)                    # share of solid volume after slicing (assumed)
def vol(s): return sum(v.Volume() for v in s.solids().vals())
if __name__ == '__main__':
    os.makedirs('cad/stl', exist_ok=True); P = build(); a = cq.Assembly(name='mini_ugv')
    for n, (s, c, _, b) in P.items(): a.add(s, name=n, color=cq.Color(*c))
    a.export('cad/mini_ugv_assembly.step'); print('parts', len(P), 'loose pieces:', [n for n, q in P.items() if q[0].solids().size() != 1])
    M = X = Y = Z = 0; pm = 0
    for n, (s, _, g, b) in P.items():
        k = n.split('_')[0]; q = g if b else vol(s)/1000*g*FILL[k]; o = s.val().Center() if s.solids().size() == 1 else s.solids().vals()[0].Center(); M += q; X += q*o.x; Y += q*o.y; Z += q*o.z; pm += 0 if b else q
    print(f'mass {M/1000:.2f} kg + ~0.2 kg screws and wiring, printed {pm:.0f} g, CG x {X/M:.1f} y {Y/M:.1f} z {Z/M:.1f}')
    N = list(P); bad = []
    for i, p in enumerate(N):
        A = P[p][0].val().BoundingBox()
        for q in N[i+1:]:
            B = P[q][0].val().BoundingBox()
            if A.xmin < B.xmax and B.xmin < A.xmax and A.ymin < B.ymax and B.ymin < A.ymax and A.zmin < B.zmax and B.zmin < A.zmax:
                v = vol(P[p][0].intersect(P[q][0])); 
                if v > .5: bad.append((p, q, round(v)))
    print('clashes (mm3):', bad)
    tb = P['tub'][0]; worst = 0                             # can it be built? motors go in from above with the shaft inside, then slide out through the wall
    for x, sy in AX:
        mo = at_wheel(motor(-1 if x*sy > 0 else 1), x, sy, HY-T); io = SH+.5
        path = [(sy*-io, dz) for dz in (60, 40, 20, 10, 0)]+[(sy*-d, 0) for d in (18, 12, 6, 3)]; worst = max(worst, max(vol(mo.translate((0, dy, dz)).intersect(tb)) for dy, dz in path))
    print('motor insertion path clash (mm3):', round(worst, 1)); bt = P['battery'][0]; rest = [P[k][0] for k in P if k.startswith('motor')]+[tb]
    print('battery slide-in path clash (mm3):', round(max(vol(bt.translate((-d, 0, 0)).intersect(o)) for d in (20, 60, 100, 140, 190) for o in rest), 1))
    for n, (k, rot) in PRINT.items():
        s = P[n][0]; 
        if rot: s = s.rotate((0, 0, 0), dict(X=(1, 0, 0), Y=(0, 1, 0))[rot[0]], rot[1])
        b = s.val().BoundingBox(); s = s.translate((-(b.xmin+b.xmax)/2, -(b.ymin+b.ymax)/2, -b.zmin)); f = n.split('_')[0]; cq.exporters.export(s, f'cad/stl/{f}_x{k}.stl', tolerance=.05, angularTolerance=.15); cq.exporters.export(s, f'cad/{f}.step')
        print(f'  {f:7s} x{k}  {b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f}', 'fits P2S' if max(b.xlen, b.ylen, b.zlen) < 250 else 'TOO BIG')
