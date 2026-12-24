"""Mini UGV: 4-wheel drive from 2 x NEMA 17, one per side, 2:1 GT2 belts, Pi 5, 4S LiPo, D435i. Parametric CAD in CadQuery.
x forward, y left, z up, ground at z = 0. Units mm.  python rover.py -> cad/ (STEP + STL), checks, mass and CG."""
import os, math, cadquery as cq
W = cq.Workplane
# ---------------- parameters
R, AXX = 50., 80.                      # wheel radius, axles at x = +-AXX, motors at x = 0
HX, HY = 110., 78.                     # body half length / half width (outside)
T, FL = 4., 3.5                        # wall, floor
MZ = R; NS = 42.3; ML = 48.; SH = 24.  # motor axis height, NEMA 17 square, body length, shaft length
Z0 = 25.; Z1 = 76.; DT = 4.            # tub underside / top, deck thickness
BAY = 50.; BAT = (145., 48., 38.)      # battery bay width; largest pack that fits (L, W, H) incl. wires at the rear
BATX = 8.                              # battery centre; leads face the rear, foam behind the front hatch
WW = 32.; GAP = 20.                     # wheel width, wheel-to-body gap
FLG = 13.                              # coupling flange inner face, from the body side
RIM = 42.                              # rim outer radius (tyre fills the rest)
INS3, INS25 = 4.1, 3.6                 # heat-set insert holes M3 / M2.5
CH = 50.; CX0, CX1 = -HX+2, 67.        # cover height and x range
CAMX, CAMZ, TILT = 100., 122., 12.      # camera centre and downward tilt (deg)
AX = [(sx*AXX, sy) for sx in (1, -1) for sy in (1, -1)]
PD, PM = 24.96, 12.22                  # GT2 pulley outer diameters: 40 teeth on the wheels, 20 on the motor
SLOT = 3.                              # belt tension travel, each way
BOSS = [(sx*(HX-T-4.5), sy*(HY-T-4.5)) for sx in (1, -1) for sy in (1, -1)]+[(sx*42, sy*(HY-T-4.5)) for sx in (1, -1) for sy in (1, -1)]
PI_C, DRV_C = (31., -20.), (-45., -20.)                  # board centres on the deck
BUCK_C = (-70., 47.)
COVB = [(-98., 66.5), (-98., -66.5), (59., 66.5), (59., -66.5)]
PV = CAMX-22.                          # camera tilt pivot x
def boxz(x, y, z0, z1, r=0): b = W('XY', origin=(0, 0, z0)).rect(x, y).extrude(z1-z0); return b.edges('|Z').fillet(r) if r else b
def ycyl(x, z, r, y0, y1): return W('XZ', origin=(x, y0, z)).circle(r).extrude(-(y1-y0))     # cylinder along +y from y0 to y1
def holes(s, pts, d, z0, z1): return s.cut(W('XY', origin=(0, 0, z0)).pushPoints(pts).circle(d/2).extrude(z1-z0))
def board(c, dx, dy): return [(c[0]+sx*dx/2, c[1]+sy*dy/2) for sx in (1, -1) for sy in (1, -1)]
PIH, DRH = board(PI_C, 49., 58.), board(DRV_C, 62., 82.)   # driver perfboard 70 x 90, drilled at 62 x 82. Pi hole pattern 58 x 49, long side across the rover
PIO = 10.                                                  # the Pi's holes sit 10 mm off centre along its length (3.5 mm from the SD edge)

# ---------------- printed parts
def tub():
    s = boxz(2*HX, 2*HY, Z0, Z1, 8).cut(boxz(2*(HX-T), 2*(HY-T), Z0+FL, Z1+1, 4)).edges('<Z').chamfer(2)
    for x, y in BOSS: s = s.union(W('XY', origin=(x, y, Z0+1)).rect(11, 11).extrude(Z1-Z0-1).intersect(boxz(2*HX-2, 2*HY-2, Z0, Z1, 7)))
    s = holes(s, BOSS, INS3, Z1-9, Z1+1)
    for x, sy in AX:                                        # axle pads: 12 mm thick, front ones slotted to tension the wheel belt
        s = s.union(W('XY').box(32, 8.5, 34).translate((x, sy*(HY-T-3.75), MZ))); y0, y1 = sorted((sy*(HY-13), sy*(HY+1)))
        c = ycyl(x, MZ, 4.15, y0, y1); s = s.cut(c)
        if x > 0: s = s.cut(c.translate((SLOT, 0, 0))).cut(c.translate((-SLOT, 0, 0))).cut(W('XY').box(2*SLOT, y1-y0, 8.3).translate((x, (y0+y1)/2, MZ)))
    for sy in (1, -1):                                      # motor face at x = 0: pilot and 4 x M3, slotted to tension the motor belt
        y0, y1 = sorted((sy*(HY-T-1), sy*(HY+1))); ym = (y0+y1)/2
        for x, z, r in [(0, MZ, 11.4)]+[(dx, MZ+dz, 1.7) for dx in (15.5, -15.5) for dz in (15.5, -15.5)]:
            for d in (-SLOT, SLOT): s = s.cut(ycyl(x+d, z, r, y0, y1))
            s = s.cut(W('XY').box(2*SLOT, y1-y0, 2*r).translate((x, ym, z)))
    for sy in (1, -1): s = s.union(boxz(40, 1.8, Z0+1, Z0+FL+10).translate((-48, sy*(BAY/2+.9), 0))).union(boxz(40, 1.8, Z0+1, Z0+FL+10).translate((52, sy*(BAY/2+.9), 0)))      # battery rails, clear of the motors' way in
    for sy in (1, -1): s = s.union(boxz(4, 12, Z0+1, Z0+FL+14).translate((BATX-BAT[0]/2-2.2, sy*20, 0)))         # battery stop, open in the middle for the leads
    s = s.cut(W('YZ', origin=(HX-T-1, 0, Z0+FL+(BAT[2]+3)/2)).rect(BAY, BAT[2]+3).extrude(T+2))                # front battery door
    for y in (30.5, -30.5): s = s.union(W('YZ', origin=(HX-9, y, MZ)).circle(5).extrude(8)).cut(W('YZ', origin=(HX-8, y, MZ)).circle(INS3/2).extrude(9))
    for x in (35, -45): s = s.cut(W('XY', origin=(x, 0, Z0-1)).pushPoints([(0, 14), (0, -14)]).slot2D(24, 4).extrude(FL+2))   # battery strap
    for sy in (1, -1): s = s.cut(W('XY', origin=(0, sy*50, Z0-1)).pushPoints([(-12, 0), (-4, 0), (4, 0), (12, 0)]).slot2D(30, 3.5, 90).extrude(FL+2))   # vents under the motors
    return s
def hatch():
    z = Z0+FL+(BAT[2]+3)/2; s = W('YZ', origin=(HX, 0, MZ)).rect(74, 42).extrude(3).edges('|X').fillet(6)
    s = s.union(W('YZ', origin=(HX-2.2, 0, z)).rect(BAY-.8, BAT[2]+2.2).extrude(2.4))
    return s.cut(W('YZ', origin=(HX-4, 0, MZ)).pushPoints([(30.5, 0), (-30.5, 0)]).circle(1.7).extrude(8))
def deck():
    s = boxz(2*HX, 2*HY, Z1, Z1+DT, 8); s = holes(s, BOSS, 3.4, Z1-1, Z1+DT+1)
    s = s.cut(W('XY', origin=(0, 0, Z1+DT-1.8)).pushPoints(BOSS).circle(3.2).extrude(3))
    top = Z1+DT
    for P in (PIH, DRH): s = s.union(W('XY', origin=(0, 0, top-1)).pushPoints(P).circle(3.4).extrude(7))
    s = holes(s, PIH+DRH, INS25, top, top+7)
    s = s.union(W('XY', origin=(0, 0, top-1)).pushPoints(COVB).circle(5).extrude(9)); s = holes(s, COVB, INS3, top, top+9)
    s = s.cut(W('XY', origin=(0, 0, Z1-1)).pushPoints([(-22, 44), (-22, 62)]).slot2D(30, 11).extrude(DT+2)).cut(W('XY', origin=(-93, 0, Z1-1)).slot2D(28, 11, 90).extrude(DT+2))   # motor cables, battery leads
    s = s.union(boxz(30, 30, top-1, top+4).translate((*BUCK_C, 0)).cut(boxz(26, 26, top-2, top+5).translate((*BUCK_C, 0))).cut(boxz(40, 14, top+1.2, top+5).translate((*BUCK_C, 0))))      # frame for the 5 V converter
    s = s.cut(W('XY', origin=(BUCK_C[0], BUCK_C[1], Z1-1)).pushPoints([(0, 18), (0, -18)]).slot2D(8, 3).extrude(DT+2))      # zip tie
    m = [(CAMX-6, y) for y in (28, -28)]; s = holes(s, [(CAMX+dx, y) for dx in (-14, 4) for y in (24, -24)], INS3, Z1-1, Z1+DT+1)
    return s
def cover():
    top = Z1+DT; L = CX1-CX0; c = (CX0+CX1)/2; s = boxz(L, 2*HY-6, top, top+CH, 7).translate((c, 0, 0)).edges('>Z').chamfer(3)
    s = s.cut(boxz(L-5, 2*HY-11, top-1, top+CH-2.5, 5).translate((c, 0, 0)))
    for x, y in COVB: s = s.union(W('XY', origin=(x, y, top+8.3)).rect(11, 13).extrude(CH-10).intersect(boxz(L-2, 2*HY-8, top, top+CH-1, 6).translate((c, 0, 0))))
    s = holes(s, COVB, 3.4, top, top+CH+1); s = holes(s, COVB, 6.6, top+13, top+CH+1)
    for sy in (1, -1): s = s.cut(W('XZ', origin=(0, sy*(HY-3)+(1 if sy > 0 else 5), top+30)).pushPoints([(PI_C[0]+dx, 0) for dx in (-85, -75, -65, -55, -15, -5, 5, 15)]).slot2D(20, 3.5, 90).extrude(6))
    s = holes(s, [(PI_C[0]+dx, PI_C[1]+dy) for dx in (-14, -7, 0, 7, 14) for dy in (-14, -7, 0, 7, 14)], 4, top+CH-4, top+CH+1)      # above the Pi fan
    s = s.cut(W('YZ', origin=(CX1-4, 40, top+6)).rect(26, 13).extrude(6))                                   # USB cable to the camera
    s = s.cut(W('YZ', origin=(CX0-1, 28, top+27)).circle(8.1).extrude(6))                                    # 16 mm main switch
    s = s.cut(W('XY', origin=(-52, 45, top+CH-4)).circle(8.1).extrude(6))                                     # 16 mm stop button on top
    s = holes(s, [(-52+dx, -20+dy) for dx in (-25, 25) for dy in (-25, 25)], INS3, top+CH-4, top+CH+1)           # accessory grid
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
def gt2(d, y0, y1, n):
    """toothed cylinder, near enough to the GT2 groove to print"""
    s = ycyl(0, 0, d/2, y0, y1)
    for k in range(n): a = 2*math.pi*k/n; s = s.cut(ycyl((d/2-.2)*math.cos(a), (d/2-.2)*math.sin(a), .58, y0-1, y1+1))
    return s
def rim():
    """local: axle along +y, y = 0 at the wheel's inner edge. Rim, hub for two 608 bearings and a two-track 40-tooth pulley in one print"""
    G = GAP; s = ycyl(0, 0, RIM, 0, WW).cut(ycyl(0, 0, RIM-3.5, -1, WW+1)).union(ycyl(0, 0, RIM-1, 12, 17)).union(ycyl(0, 0, 14.5, -.5, WW))
    for k in range(5): a = math.radians(72*k+36); s = s.cut(ycyl(26.5*math.cos(a), 26.5*math.sin(a), 8.5, 11, 18))
    s = s.union(gt2(PD, .8-G, 1-0, 40)).union(ycyl(0, 0, 14, .8-G, 1.6-G)).union(ycyl(0, 0, 13.7, 9.4-G, 10.1-G))
    s = s.union(W('XZ', origin=(0, 17.5-G, 0)).circle(13).workplane(offset=-2.5).circle(14.5).loft())
    s = s.cut(ycyl(0, 0, 6.6, -G, WW+1)).cut(ycyl(0, 0, 11.05, -1, 7)).cut(ycyl(0, 0, 11.05, WW-7, WW+1)).union(ycyl(0, 0, 14, -.9, 0).cut(ycyl(0, 0, 9.6, -2, 1)))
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
def mpulley(): return ycyl(0, 0, PM/2, 1.8, 9.2).union(ycyl(0, 0, 8, .8, 1.8)).union(ycyl(0, 0, 8, 9.2, 17)).cut(ycyl(0, 0, 2.5, 0, 18))      # 20T, 5 mm bore, hub outwards; local y from the body side
def belt(x0, r0, x1, r1, y0):
    from shapely.geometry import Point
    def band(e): g = Point(x0, MZ).buffer(r0+e, 48).union(Point(x1, MZ).buffer(r1+e, 48)).convex_hull; return W('XZ', origin=(0, y0, 0)).polyline(list(g.exterior.coords)[:-1]).close().extrude(-6)
    return band(1.1).cut(band(.03))
def axle():
    """M8 x 80 from inside: pad, sleeve, bearing, sleeve, bearing, lock nut. local y from the body side"""
    s = ycyl(0, 0, 4, -12.3, 67).union(W('XZ', origin=(0, -12.3, 0)).polygon(6, 14.4).extrude(5.3)).union(W('XZ', origin=(0, GAP+WW+.4, 0)).polygon(6, 14.4).extrude(-8))
    return s.union(ycyl(0, 0, 6, .05, GAP).cut(ycyl(0, 0, 3.9, -1, 40))).union(ycyl(0, 0, 6, GAP+7, GAP+WW-7).cut(ycyl(0, 0, 3.9, -1, 60)))
def b608(y): return ycyl(0, 0, 11, y, y+7).cut(ycyl(0, 0, 4, y-1, y+8))
def battery(): return boxz(*BAT[:2], Z0+FL, Z0+FL+BAT[2], 3).translate((BATX, 0, 0))
def pcb(c, off, parts):
    z = Z1+DT+6; s = boxz(56, 85, z, z+1.6, 3).translate((c[0], c[1]+off, 0)); s = holes(s, board(c, 49., 58.), 2.7, z-1, z+3)
    for x, y, a, b, h in parts: s = s.union(boxz(a, b, z+1.5, z+1.6+h).translate((c[0]+x, c[1]+off+y, 0)))
    return s
def pi(): return pcb(PI_C, PIO, [(-18.5, 35, 14, 18, 16), (.5, 35, 14, 18, 16), (19, 32, 16, 22, 13.5), (0, -6, 40, 44, 14)])      # USB, USB, Ethernet, active cooler
def driver():
    """70 x 90 perfboard: ESP32 DevKit, two TMC2209 modules with heatsinks, bulk capacitor, terminals"""
    z = Z1+DT+6; s = boxz(70, 90, z, z+1.6, 2).translate((*DRV_C, 0)); s = holes(s, DRH, 2.7, z-1, z+3)
    for x, y, a, b, h in ((-18, -10, 28.5, 55, 12), (10, 18, 15.5, 20.5, 26), (10, -12, 15.5, 20.5, 26), (22, -34, 10, 10, 20), (27, 8, 8, 40, 11)): s = s.union(boxz(a, b, z+1.5, z+1.6+h).translate((DRV_C[0]+x, DRV_C[1]+y, 0)))
    return s
def buck(): return boxz(25.4, 25.4, Z1+DT+3, Z1+DT+10).translate((*BUCK_C, 0))
def camera(tilt=TILT): return W('XY').box(25, 90, 25).edges('|Y').fillet(8).translate((CAMX, 0, CAMZ)).rotate((PV, 0, CAMZ), (PV, 1, CAMZ), tilt)

def wire(r, *pts):
    """round cable along a smooth curve through the points"""
    v = [cq.Vector(*q) for q in pts]; path = W(obj=cq.Wire.assembleEdges([cq.Edge.makeSpline(v)])); d = path.val().tangentAt(0)
    return W(cq.Plane(origin=pts[0], normal=d.toTuple())).circle(r).sweep(path)
def electrics():
    """switch, STOP button, fuse, battery plug and every cable: (name, solid, colour, grams)"""
    top = Z1+DT; red, blk, yel, grn, pur, gry = (.8, .1, .1), (.08, .08, .08), (.95, .65, .1), (.1, .55, .25), (.45, .25, .6), (.25, .25, .28); o = []
    sw = W('YZ', origin=(CX0-3, 28, top+27)).circle(10).extrude(3).union(W('YZ', origin=(CX0-.1, 28, top+27)).circle(7.9).extrude(24)); st = W('XY', origin=(-52, 45, top+CH-18)).circle(7.9).extrude(18.1).union(W('XY', origin=(-52, 45, top+CH)).circle(11).extrude(3)).union(W('XY', origin=(-52, 45, top+CH+3)).circle(13).extrude(8))
    o += [('mainswitch', sw, (.15, .15, .17), 12), ('stopbutton', st, (.85, .08, .08), 18), ('xt60', boxz(16, 16, 40, 48, 2).translate((-84, 0, 0)), (.95, .8, .1), 8), ('fuse', boxz(8, 26, top+1, top+9, 3).translate((-96, 36, 0)), (.75, .15, .1), 5)]
    b, dz = DRV_C, top+7.7                                  # driver board top
    o += [('wire_batt_pos', wire(1.4, (-64.7, 5, 58), (-71, 5, 53), (-76.2, 4, 44.2)), red, 6), ('wire_batt_neg', wire(1.4, (-64.7, -5, 58), (-71, -5, 53), (-76.2, -4, 44.2)), blk, 6),
          ('wire_fuse', wire(1.4, (-92.2, 4, 44.5), (-98, 5, 55), (-94, 5, 78), (-95, 13, 86), (-96, 22.8, 85)), red, 6),
          ('wire_gnd', wire(1.4, (-92.2, -4, 44.5), (-98, -5, 55), (-93, -7, 78), (-88, -20, 93), (-84, -34, 104), (-72, -52, 111), (-42, -62, 113), (-14, -60, 113), (-9, -42, 111), (-16.5, -27, 100.4)), blk, 8),
          ('wire_switch_in', wire(1.4, (-96, 49.2, 85), (-94, 56, 93), (-84, 52, 103), (-76, 38, 107), (-83.8, 32, 107)), red, 5),
          ('wire_switch_out', wire(1.4, (-83.8, 24, 107), (-76, 22, 110), (-60, 24, 113.5), (-44, 27, 113), (-26, 25, 109), (-18, 14, 100.6)), red, 6),
          ('wire_buck_in_pos', wire(1.1, (-18, 6, 100.6), (-13, 18, 108), (-26, 31, 106), (-46, 41, 100), (-60, 44, 90.5)), red, 4), ('wire_buck_in_neg', wire(1.1, (-18, 1, 100.6), (-8, 18, 106), (-22, 36, 102), (-45, 46, 96), (-60, 49, 90.5)), blk, 4)]
    for k, (c, y0, x1, y1) in enumerate(((yel, 52, 28, -46), (yel, 54.5, 25, -46), (blk, 57, 22, -46), (blk, 59.5, 19, -46))): o.append((f'wire_5v_{k}', wire(.9, (-62, y0-2, 90.6), (-50, 58+k*1.5, 95+k*.6), (-20, 60+k*1.8, 97), (6-k*2.2, 50, 112), (3-k*2, 10, 117+k*.4), (6-k*2, -36, 116), (x1-14-k*.5, -50, 104)), c, 3))
    for sy, n in ((1, 'L'), (-1, 'R')):                     # motor cables: four cores each, up through the deck slots
        for k, c in enumerate((blk, grn, (.15, .3, .8), red)):
            y = 28+k*1.9; o.append((f'wire_motor_{n}{k}', wire(.8, (-24.5, sy*y, 52+0), (-31, sy*y, 60), *(((-32, 50+k*1.6, 70), (-29, 59+k*1.6, 78), (-26, 57+k*1.4, 92), (-17, 42+k, 106), (-12.5, 22-k*3.6, 108), (-18+.2*k, 10.5-k*4.6, 100.4)) if sy > 0 else ((-36, -16-k*1.5, 72.2), (-35, 14+k*1.9, 72.3), (-31, 36+k*1.7, 73.2), (-27, 41.5+k*1.7, 80), (-22, 42+k*1.5, 95), (-12, 30+k, 110), (-9, 4-k*3.6, 110), (-18+.2*k, -8.2-k*4.2, 100.4)))), c, 3))
    o += [('usb_esp32', wire(1.9, (PI_C[0]-18.5, 52.6, 95), (13, 62, 98), (-8, 62, 112), (-40, 24, 121), (-60, 12, 113), (b[0]-18, -2.2, 98)), gry, 15),
          ('usb_camera', wire(2.2, (PI_C[0]+.5, 52.6, 97), (33, 63, 96), (50, 57, 88), (64, 41, 85.5), (74, 47, 88), (84, 58, 103), (94, 57, 120), (99, 47, 124)), gry, 25),
          ('wire_stop_a', wire(.7, (-55, 45, top+CH-18.2), (-58, 36, 106), (-62, 14, 105), (-66, 4, 98)), pur, 1), ('wire_stop_b', wire(.7, (-49, 45, top+CH-18.2), (-51, 34, 104), (-53, 12, 104), (-60, 4, 98)), pur, 1)]
    return o
def at_wheel(s, x, sy, y0):
    s = s.translate((x, y0, MZ)); return s if sy > 0 else s.rotate((x, 0, 0), (x, 0, 1), 180)
def build():
    P = {}                                                 # name: (solid, rgb, g/cm3 or grams if bought, bought?)
    pr = lambda n, s, c, rho=1.27: P.__setitem__(n, (s, c, rho, False)); by = lambda n, s, c, g: P.__setitem__(n, (s, c, g, True))
    body, dark, org = (.24, .30, .34), (.13, .13, .14), (.85, .42, .12)
    pr('tub', tub(), body); pr('hatch', hatch(), org); pr('deck', deck(), body); pr('cover', cover(), org); pr('mast', mast(), body); pr('cradle', cradle(), org)
    r, t, a = rim(), tyre(), axle(); steel, rub = (.7, .72, .75), (.07, .07, .07)
    for (x, sy), n in zip(AX, ('FL', 'FR', 'RL', 'RR')):
        pr('rim_'+n, at_wheel(r, x, sy, HY+GAP), org); pr('tyre_'+n, at_wheel(t, x, sy, HY+GAP), dark, 1.21); by('axle_'+n, at_wheel(a, x, sy, HY), steel, 52)
        for k, y in enumerate((0, WW-7)): by(f'b608_{n}{k}', at_wheel(b608(y), x, sy, HY+GAP), (.8, .8, .82), 12)
    for sy, n in ((1, 'L'), (-1, 'R')):
        by('motor_'+n, at_wheel(motor(-sy), 0, sy, HY-T), (.55, .57, .6), 390); by('mpulley_'+n, at_wheel(mpulley(), 0, sy, HY), (.8, .78, .6), 6)
        by('beltm_'+n, at_wheel(belt(-sy*AXX, PD/2, 0, PM/2, 0).translate((0, 2.5, -MZ)), 0, sy, HY), rub, 3); by('beltw_'+n, at_wheel(belt(-AXX, PD/2, AXX, PD/2, 0).translate((0, 10.7, -MZ)), 0, sy, HY), rub, 5)
    by('battery', battery(), (.2, .35, .7), 500); by('pi5', pi(), (.1, .45, .2), 90); by('driverboard', driver(), (.12, .3, .42), 55); by('buck', buck(), (.4, .1, .4), 10); by('d435i', camera(), (.8, .82, .84), 72)
    for n, q, c, g in electrics(): by(n, q, c, g)
    return P
PRINT = dict(tub=(1, None), hatch=(1, ('Y', -90)), deck=(1, None), cover=(1, ('X', 180)), mast=(1, None), cradle=(1, ('Y', -90)), rim_FL=(4, ('X', 90)), tyre_FL=(4, ('X', 90)))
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
    n_soft = lambda *a: any(n.startswith(('wire', 'usb')) for n in a)      # cables may touch the plug they end in (10 mm3)
    N = list(P); bad = []
    for i, p in enumerate(N):
        A = P[p][0].val().BoundingBox()
        for q in N[i+1:]:
            B = P[q][0].val().BoundingBox()
            if A.xmin < B.xmax and B.xmin < A.xmax and A.ymin < B.ymax and B.ymin < A.ymax and A.zmin < B.zmax and B.zmin < A.zmax:
                v = vol(P[p][0].intersect(P[q][0])); 
                if v > (.5 if not n_soft(p, q) else 10): bad.append((p, q, round(v)))
    soft = lambda n: n.startswith(('wire', 'usb')); print('clashes (mm3):', [q for q in bad if not (soft(q[0]) or soft(q[1]))]); print('cable clashes:', [q for q in bad if soft(q[0]) != soft(q[1])])
    tb = P['tub'][0]; worst = 0                             # can it be built? motors go in from above with the shaft inside, then slide out through the wall
    for x, sy in ((0, 1), (0, -1)):
        mo = at_wheel(motor(-sy), x, sy, HY-T); io = SH+.5
        path = [(sy*-io, dz) for dz in (60, 40, 20, 10, 0)]+[(sy*-d, 0) for d in (18, 12, 6, 3)]; worst = max(worst, max(vol(mo.translate((0, dy, dz)).intersect(tb)) for dy, dz in path))
    print('motor insertion path clash (mm3):', round(worst, 1)); bt = P['battery'][0]; rest = [P[k][0] for k in P if k.startswith('motor')]+[tb]
    print('battery slide-in path clash (mm3):', round(max(vol(bt.translate((d, 0, 0)).intersect(o)) for d in (20, 60, 100, 140, 190) for o in rest), 1))
    for n, (k, rot) in PRINT.items():
        s = P[n][0]; 
        if rot: s = s.rotate((0, 0, 0), dict(X=(1, 0, 0), Y=(0, 1, 0))[rot[0]], rot[1])
        b = s.val().BoundingBox(); s = s.translate((-(b.xmin+b.xmax)/2, -(b.ymin+b.ymax)/2, -b.zmin)); f = n.split('_')[0]; cq.exporters.export(s, f'cad/stl/{f}_x{k}.stl', tolerance=.05, angularTolerance=.15); cq.exporters.export(s, f'cad/{f}.step')
        print(f'  {f:7s} x{k}  {b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f}', 'fits P2S' if max(b.xlen, b.ylen, b.zlen) < 250 else 'TOO BIG')
