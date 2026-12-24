"""Mini UGV: two NEMA 17 drive the rear wheels directly, two free front wheels, Pi 5, 4S LiPo, D435i. Parametric CAD in CadQuery.
x forward, y left, z up, ground at z = 0. Units mm.  python rover.py -> cad/ (STEP + STL), checks, mass and CG."""
import os, math, multiprocessing as mp, cadquery as cq, parts as bp
W = cq.Workplane
# ---------------- parameters
R, AXX = 50., 65.                      # wheel radius, axles at x = +-AXX: motors at the rear, free wheels in front
HX, HY = 110., 78.                     # body half length / half width (outside)
T, FL = 4., 3.5                        # wall, floor
MZ = R; NS = 42.3; ML = 48.; SH = 24.  # motor axis height, NEMA 17 square, body length, shaft length
Z0 = 25.; Z1 = 76.; DT = 4.            # tub underside / top, deck thickness
BAY = 50.; BAT = (145., 48., 38.)      # battery bay width; largest pack that fits (L, W, H) incl. wires at the rear
BATX = 8.                              # battery centre; leads face the rear, foam behind the front hatch
WW = 32.; GAP = 3.                     # wheel width, wheel-to-body gap
FLG = 13.                              # coupling flange inner face, from the body side
RIM = 42.                              # rim outer radius (tyre fills the rest)
INS3, INS25 = 4.1, 3.6                 # heat-set insert holes M3 / M2.5
CH = 50.; CX0, CX1 = -HX+2, 67.        # cover height and x range
CAMX, CAMZ, TILT = 100., 122., 12.      # camera centre and downward tilt (deg)
AX = [(sx*AXX, sy) for sx in (1, -1) for sy in (1, -1)]
FREE, DRIVE = AX[:2], AX[2:]
BOSS = [(sx*(HX-T-4.5), sy*(HY-T-4.5)) for sx in (1, -1) for sy in (1, -1)]+[(sx*36, sy*(HY-T-4.5)) for sx in (1, -1) for sy in (1, -1)]
PI_C, DRV_C = (31., -20.), (-45., -20.)                  # board centres on the deck
BUCK_C = (-70., 47.)
TERM = [-18.]+[15.5-5*i for i in range(12)]          # terminal block: x, then y of each way (+in, +5V conv, -5V conv, -in, 4 x left motor, 4 x right motor)

COVB = [(-86., 66.5), (-86., -66.5), (59., 66.5), (59., -66.5)]
PV = CAMX-22.                          # camera tilt pivot x
def boxz(x, y, z0, z1, r=0): b = W('XY', origin=(0, 0, z0)).rect(x, y).extrude(z1-z0); return b.edges('|Z').fillet(r) if r else b
def ycyl(x, z, r, y0, y1): return W('XZ', origin=(x, y0, z)).circle(r).extrude(-(y1-y0))     # cylinder along +y from y0 to y1
def holes(s, pts, d, z0, z1): return s.cut(W('XY', origin=(0, 0, z0)).pushPoints(pts).circle(d/2).extrude(z1-z0))
def board(c, dx, dy): return [(c[0]+sx*dx/2, c[1]+sy*dy/2) for sx in (1, -1) for sy in (1, -1)]
PIH, DRH = board(PI_C, 49., 58.), board(DRV_C, 62., 82.)   # driver perfboard 70 x 90, drilled at 62 x 82. Pi hole pattern 58 x 49, long side across the rover
PIO = 10.                                                  # the Pi's holes sit 10 mm off centre along its length (3.5 mm from the SD edge)

# ---------------- printed parts
def tub():
    s = boxz(2*HX, 2*HY, Z0, Z1, 8).cut(boxz(2*(HX-T), 2*(HY-T), Z0+FL, Z1+1, 4)); s = s.edges('<Z').chamfer(3)
    for x, y in BOSS: s = s.union(W('XY', origin=(x, y, Z0+1)).rect(11, 11).extrude(Z1-Z0-1).intersect(boxz(2*HX-2, 2*HY-2, Z0, Z1, 7)))
    s = holes(s, BOSS, INS3, Z1-9, Z1+1)
    for x, sy in FREE:                                      # axle pads, 12 mm thick
        s = s.union(W('XY').box(32, 8.5, 34).translate((x, sy*(HY-T-3.75), MZ))).cut(ycyl(x, MZ, 4.15, *sorted((sy*(HY-13), sy*(HY+1)))))
    for x, sy in DRIVE:                                     # motor face: pilot and 4 x M3 on 31 mm
        y0, y1 = sorted((sy*(HY-T-1), sy*(HY+1))); s = s.cut(ycyl(x, MZ, 11.4, y0, y1))
        for dx in (15.5, -15.5):
            for dz in (15.5, -15.5): s = s.cut(ycyl(x+dx, MZ+dz, 1.7, y0, y1))
    for sy in (1, -1): s = s.union(boxz(85, 1.8, Z0+1, Z0+FL+10).translate((22, sy*(BAY/2+.9), 0)))      # battery rails, clear of the motors' way in
    for sy in (1, -1): s = s.union(boxz(4, 12, Z0+1, Z0+FL+14).translate((BATX+BAT[0]/2+2.2, sy*20, 0)))         # battery stop
    s = s.cut(W('YZ', origin=(-HX-1, 0, Z0+FL+(BAT[2]+3)/2)).rect(BAY, BAT[2]+3).extrude(T+2))                # rear battery door
    for y in (30.5, -30.5): s = s.union(W('YZ', origin=(-HX+1, y, MZ)).circle(5).extrude(8)).cut(W('YZ', origin=(-HX-1, y, MZ)).circle(INS3/2).extrude(9))
    for x in (30, -20): s = s.cut(W('XY', origin=(x, 0, Z0-1)).pushPoints([(0, 14), (0, -14)]).slot2D(24, 4).extrude(FL+2))   # battery strap
    for sy in (1, -1): s = s.cut(W('XY', origin=(0, sy*50, Z0-1)).pushPoints([(-AXX+d, 0) for d in (-12, -4, 4, 12)]).slot2D(30, 3.5, 90).extrude(FL+2))   # vents under the motors
    return s
def hatch():
    z = Z0+FL+(BAT[2]+3)/2; s = W('YZ', origin=(HX, 0, MZ)).rect(74, 42).extrude(3).edges('|X').fillet(6)
    s = s.union(W('YZ', origin=(HX-2.2, 0, z)).rect(BAY-.8, BAT[2]+2.2).extrude(2.4))
    s = s.cut(W('YZ', origin=(HX-4, 0, MZ)).pushPoints([(30.5, 0), (-30.5, 0)]).circle(1.7).extrude(8))
    return s.mirror('YZ')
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
def shell(o):
    """cover body, shrunk by o on every side but the bottom: sloped shoulders and a raked front and back"""
    top = Z1+DT; a, b, y, h = CX0+o, CX1-o, HY-3-o, top+CH-o
    s = W('XZ', origin=(0, y, 0)).polyline([(a, top-(1 if o else 0)), (b, top-(1 if o else 0)), (b, top+30), (b-12, h), (a+9, h), (a, top+36)]).close().extrude(2*y).edges('|Z').fillet(7-o)
    c = W('YZ', origin=(CX0-1, 0, 0)).polyline([(-y, top-2), (y, top-2), (y, h-13), (y-11, h), (-y+11, h), (-y, h-13)]).close().extrude(CX1-CX0+2); return s.intersect(c)
def cover():
    top = Z1+DT; s = shell(0).cut(shell(2.5))
    for x, y in COVB: s = s.union(W('XY', origin=(x, y, top+8.3)).rect(11, 13).extrude(CH-10).intersect(shell(.4)))
    s = holes(s, COVB, 3.4, top, top+CH+1); s = holes(s, COVB, 6.6, top+13, top+CH+1)
    for sy in (1, -1): s = s.cut(W('XZ', origin=(0, sy*(HY-3)+(1 if sy > 0 else 5), top+30)).pushPoints([(PI_C[0]+dx, 0) for dx in (-85, -75, -65, -55, -15, -5, 5, 15)]).slot2D(20, 3.5, 90).extrude(6))
    s = holes(s, [(PI_C[0]+dx, PI_C[1]+dy) for dx in (-14, -7, 0, 7, 14) for dy in (-14, -7, 0, 7, 14)], 4, top+CH-4, top+CH+1)      # above the Pi fan
    s = holes(s, [(ANT[0]+13, ANT[1])], 6, top+CH-4, top+CH+1)                                              # antenna coax
    s = s.cut(W('YZ', origin=(CX1-4, 44, top+6)).rect(26, 13).extrude(6))                                   # USB cable to the camera
    s = s.cut(W('YZ', origin=(CX0-1, 28, top+27)).circle(8.1).extrude(6))                                    # 16 mm main switch
    s = s.cut(W('XY', origin=(-52, 45, top+CH-4)).circle(8.1).extrude(6))                                     # 16 mm stop button on top
    s = holes(s, [(-52+dx, -20+dy) for dx in (-25, 25) for dy in (-25, 25)], INS3, top+CH-4, top+CH+1)           # accessory grid
    return s
ANT = (-77., -45.)                     # antenna mast on the cover, uses two accessory holes
def antenna():
    """holds the receiver's T antenna upright and clear of everything metal"""
    z = Z1+DT+CH; x, y = ANT; s = boxz(62, 11, z, z+4, 3).translate((x+25, y, 0)); s = holes(s, [(x, y), (x+50, y)], 3.4, z-1, z+5)
    s = s.union(boxz(11, 11, z, z+8, 2).translate((x+13, y, 0))).union(boxz(7, 7, z, z+62, 1.5).translate((x+13, y, 0)))
    s = s.cut(W('XY', origin=(x+13, y, z-1)).circle(1.5).extrude(33)).cut(boxz(2.4, 5, z+5, z+70).translate((x+13, y-2.6, 0)))       # coax up the middle, antenna pressed into the slot
    return s.cut(boxz(4.2, 6, z+55, z+70).translate((x+13, y-2.2, 0)))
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
def rim_base():
    s = ycyl(0, 0, RIM, 0, WW).cut(ycyl(0, 0, RIM-3.5, -1, WW+1)).union(ycyl(0, 0, RIM-1, 12, 17)).union(ycyl(0, 0, 14.5, 12, WW))
    for k in range(5): a = math.radians(72*k+36); s = s.cut(ycyl(27*math.cos(a), 27*math.sin(a), 9, 11, 18))
    return s.union(ycyl(0, 0, RIM+1.5, WW/2-3, WW/2+3).cut(ycyl(0, 0, RIM-1, WW/2-4, WW/2+4)))                # tyre locating ridge
def rim_drive():
    """local: axle along +y, y = 0 at the inner edge. Bolts to a 5 mm flange coupling"""
    s = rim_base().cut(ycyl(0, 0, 11.05, 17, WW+1)).cut(ycyl(0, 0, 2.8, 11, 18))
    for k in range(4): a = math.radians(90*k); s = s.cut(ycyl(8*math.cos(a), 8*math.sin(a), 1.7, 11, 18))
    return s
def rim_free():
    """spins on two 608 bearings on an M8 bolt"""
    return rim_base().union(ycyl(0, 0, 14.5, 0, 13)).cut(ycyl(0, 0, 9, -1, WW+1)).cut(ycyl(0, 0, 11.05, -1, 7)).cut(ycyl(0, 0, 11.05, 14, WW+1))
def slick():
    """hard, smooth, slightly crowned tread: lets the front wheels slide sideways in a turn"""
    s = W('XZ').circle(R-1.2).extrude(-.01).union(ycyl(0, 0, R, 6, WW-6)).union(W('XZ').circle(R-1.2).workplane(offset=-6).circle(R).loft()).union(W('XZ', origin=(0, WW-6, 0)).circle(R).workplane(offset=-6).circle(R-1.2).loft())
    for y in (9, 23): s = s.cut(ycyl(0, 0, R+1, y-.7, y+.7).cut(ycyl(0, 0, R-1, y-2, y+2)))
    return s.cut(ycyl(0, 0, RIM+.1, -1, WW+1)).cut(ycyl(0, 0, RIM+1.7, WW/2-3.2, WW/2+3.2))
def hubcap(): return ycyl(0, 0, 14.4, WW+.05, WW+2).edges('>Y').chamfer(1.2).union(ycyl(0, 0, 10.95, WW-5, WW+.1)).cut(ycyl(0, 0, 9, WW-6, WW+.6))      # presses into the hub
def tyre():
    s = ycyl(0, 0, R-3, 0, WW).cut(ycyl(0, 0, RIM+.1, -1, WW+1)).cut(ycyl(0, 0, RIM+1.7, WW/2-3.2, WW/2+3.2))
    for k in range(18):
        for sd in (1, -1):
            lug = W('XY').box(5, WW/2+3, 5.2).rotate((0, 0, 0), (0, 0, 1), sd*28).translate((0, WW/2+sd*WW/4.3, R-2.7)); s = s.union(lug.rotate((0, 0, 0), (0, 1, 0), 20*k))
    return s.intersect(ycyl(0, 0, R, 0, WW))
# ---------------- bought parts (envelopes, for fit and mass)
def motor(side=1):                                               # local: face at y = 0, body towards -y, shaft towards +y
    s = W('XZ').rect(NS, NS).extrude(ML).edges('|Y').chamfer(3).union(ycyl(0, 0, 11, 0, 2)).union(ycyl(0, 0, 2.5, 0, SH))
    return s.union(W('XY').box(6, 7, 16).translate((side*(NS/2+3), -ML+4, 0)))                               # connector faces the middle of the rover
def coupling(): return ycyl(0, 0, 5, 2.5, FLG).union(ycyl(0, 0, 11, FLG, FLG+2)).cut(ycyl(0, 0, 2.5, 0, 20))      # local: y from the body side
def axle():
    """M8 x 45 from inside: pad, spacer, bearing, spacer, bearing, lock nut. local y from the body side"""
    s = ycyl(0, 0, 4, -12.3, 32.7).union(W('XZ', origin=(0, -12.3, 0)).polygon(6, 14.4).extrude(5.3)).union(W('XZ', origin=(0, GAP+21.3, 0)).polygon(6, 14.4).extrude(-7.5))
    return s.union(ycyl(0, 0, 6, .05, GAP).cut(ycyl(0, 0, 3.9, -1, 40))).union(ycyl(0, 0, 6, GAP+7, GAP+14).cut(ycyl(0, 0, 3.9, -1, 60)))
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
    """switch, STOP button, fuse, plugs and every cable: (name, solid, colour, grams)"""
    top = Z1+DT; red, blk, yel, grn, blu, pur, gry, wht = (.8, .08, .08), (.06, .06, .07), (.95, .6, .05), (.1, .55, .25), (.12, .3, .8), (.45, .2, .6), (.16, .16, .18), (.92, .92, .9); o = []; add = lambda n, q, c, g=2: o.append((n, q, c, g)); B = bp.bx
    zc = top+27; add('switch_bezel', W('YZ', origin=(CX0-2.6, 28, zc)).circle(10).circle(7.4).extrude(2.5), (.75, .76, .78)); add('switch_body', W('YZ', origin=(CX0-1.8, 28, zc)).circle(7.3).extrude(26), blk, 12)
    add('stop_body', bp.cy(-52, 45, top+CH-18, 7.9, 18.1).union(bp.cy(-52, 45, top+CH, 11, 2.5)), blk, 10); add('stop_ring', bp.cy(-52, 45, top+CH+2.5, 13.5, .8), yel); add('stop_head', bp.cy(-52, 45, top+CH+3.3, 5.5, 4).union(bp.cy(-52, 45, top+CH+7, 12, 6).edges('>Z').fillet(2.5)), red, 8)
    add('xt60', B(-84, 0, 40, 16, 16, 8, 2), (.95, .8, .1), 8); add('fuse_holder', B(-96, 36, top+.6, 8, 26, 8, 3), blk, 4); add('fuse_blade', B(-96, 36, top+8.6, 4, 12, 5, .8), (.6, .35, .15), 1)
    # plugs
    for n, x in (('plug_usb_esp', 12), ('plug_usb_cam', 30)): add(n, B(x, 47.5, 89.6, 12, 25, 4.4).union(B(x, 52, 88.4, 15, 16, 7, 1.5)), blk, 5)
    add('plug_micro', B(-63, 7, 97.9, 6.6, 6, 2).union(B(-63, 14.4, 95.8, 10.5, 14, 6.2, 1.5)), blk, 4); add('plug_5v', B(6.5, -39.8, 90.4, 5.1, 10.2, 14), blk, 1)
    pose = lambda q: q.rotate((PV, 0, CAMZ), (PV, 1, CAMZ), TILT); add('plug_usbc', pose(W('XY').box(6.5, 15, 11).edges('|Y').fillet(2).translate((CAMX-2, 52.7, CAMZ))), blk, 4)
    for sy, n in ((1, 'L'), (-1, 'R')): add('plug_motor_'+n, W('XY').box(7, 6.4, 15).translate((-AXX+30.7, sy*30.6, MZ)), wht, 1)
    T = TERM[1:]; tx, tz = -13.6, top+11.2
    add('wire_batt_pos', wire(1.5, (-64.3, 5, 58), (-71, 5, 53), (-76.2, 4, 44.2)), red, 6); add('wire_batt_neg', wire(1.5, (-64.3, -5, 58), (-71, -5, 53), (-76.2, -4, 44.2)), blk, 6)
    add('wire_fuse', wire(1.5, (-92.2, 4, 44.2), (-98, 5, 55), (-94, 5, 78), (-95, 13, 85.6), (-96, 22.8, 84.6)), red, 6)
    add('wire_switch_in', wire(1.5, (-96, 49.2, 84.6), (-94, 57, 92), (-82, 54, 103), (-74, 38, 107), (-82, 31, zc)), red, 5)
    add('wire_switch_out', wire(1.5, (-82, 25, zc), (-74, 24, 109), (-58, 32, 111), (-34, 35, 107), (-13, 32, 99), (-7, 25, 93), (tx, T[0], tz)), red, 6)
    add('wire_ground', wire(1.5, (-92.2, -4, 44.2), (-98, -5, 55), (-93.5, -6, 78), (-91, -24, 92), (-86, -50, 102), (-70, -64, 107), (-36, -65, 108), (-10, -57, 104), (-4, -30, 97), (-5, -2, 95), (tx, T[3], tz)), blk, 9)
    add('wire_conv_in_pos', wire(1.1, (tx, T[1], tz), (-6, 19, 94), (-9, 31, 97), (-30, 38, 96), (-48, 42, 93), (-60, 43, 83)), red, 3); add('wire_conv_in_neg', wire(1.1, (tx, T[2], tz), (-4, 15, 95), (-7, 33, 100), (-30, 42, 98), (-48, 45, 94), (-60, 46, 83)), blk, 3)
    for k, (c, dx, dy) in enumerate(((yel, -1.27, -3.8), (yel, -1.27, -1.27), (blk, -1.27, 1.27), (blk, 1.27, 3.8))): add(f'wire_5v_{k}', wire(.95, (-60, 49+k*2.2, 83), (-48, 53+k*2, 91), (-18, 57+k*2, 96), (-3-k, 46+k*2, 106), (-.5-k*1.9, 20, 111+k*.5), (0-k*1.9, -20, 112+k*.4), (4+dx, -37+dy, 111), (6.5+dx, -39.8+dy, 104.3)), c, 3)
    for k, c in enumerate((blk, grn, blu, red)):
        d = k*2; z = MZ-4.5+k*3
        add(f'wire_motor_L{k}', wire(.85, (-30.7, 30.6, z), (-26, 34+d*.5, z+6), (-27, 50+d*.8, 70), (-28, 59+d*.6, 78), (-24, 57+d*.6, 92), (-10, 44+d*.5, 105), (-2-k*.8, 20, 103+k), (-5-k*.6, T[4+k]+2, 95), (tx, T[4+k], tz)), c, 3)
        add(f'wire_motor_R{k}', wire(.85, (-30.7, -30.6, z), (-22, -34+d*.5, 59+k*.4), (-19, -25+d*.6, 70), (-20, -4+d*.6, 72.8), (-22, 24+d*.6, 73), (-23, 41+d*.6, 78), (-20, 45+d*.5, 90), (-10, 38+d*.4, 104), (-1-k*.8, 14, 106+k*.6), (-3-k*.6, T[8+k]+6, 98), (tx, T[8+k], tz)), c, 3)
    add('usb_cable_esp', wire(1.8, (12, 60, 91.9), (11, 66, 95), (-6, 66, 106), (-32, 58, 116), (-52, 30.5, 117), (-63, 27, 106), (-63, 21.4, 98.9)), gry, 12)
    add('usb_cable_cam', wire(2.1, (30, 60, 91.9), (33, 66, 90.5), (46, 62, 86), (60, 47, 84.5), (72, 46, 85.5), (84, 60, 98), (94, 72, 114), (97, 68, 122.6), (97.6, 60.4, 121.8)), gry, 20)
    x, y = ANT[0]+13, ANT[1]; zt = top+CH                     # ELRS receiver on foam tape beside the ESP32, 4 wires and the antenna
    add('elrs_pcb', B(-97, -45, top+1.2, 11, 18, 1), (.05, .05, .06), 1); add('elrs_chip', B(-97, -43, top+2.2, 5, 5, 1).union(B(-97, -49.5, top+2.2, 4, 3, .9)), (.35, .36, .38), 0); add('elrs_ipex', bp.cy(-97, -52.3, top+2.2, 1.3, 1.2), (.85, .7, .3), 0); add('elrs_tape', B(-97, -45, top, 10, 16, 1.2), (.6, .6, .58), 0)
    for k, c in enumerate((red, blk, wht, yel)): add(f'wire_elrs{k}', wire(.6, (-99+k*1.5, -36.6, top+2.4), (-98+k*1.5, -31+k*.6, top+6), (-88+k*.8, -30+k*1.4, top+11), (-79.2, -31+k*2.5, top+8.3)), c, 1)
    add('coax', wire(.6, (-97, -52.3, top+3.5), (-98, -57, top+10), (-94, -59, top+26), (-80, -55, top+40), (x-2, y-2, zt-8), (x, y, zt+4), (x, y, zt+28)), (.08, .08, .09), 1)
    add('elrs_antenna', bp.cy(x, y-1.2, zt+33, 1.1, 54).union(bp.cy(x, y-1.2, zt+57, 1.9, 6)), (.08, .08, .09), 2)
    add('wire_stop_a', wire(.7, (-55, 45, top+CH-18.1), (-56, 36, 105), (-52, 24, 100), (-48, 14, 88.5)), pur, 1); add('wire_stop_b', wire(.7, (-49, 45, top+CH-18.1), (-48, 36, 104), (-47, 25, 99), (-46, 14, 88.5)), pur, 1)
    return o
def screws():
    o = []; top = Z1+DT; dn = lambda d, L, x, y, z: bp.shcs(d, L).translate((x, y, z)); side = lambda d, L, x, y, z, sy: bp.shcs(d, L).rotate((0, 0, 0), (1, 0, 0), -90*sy).translate((x, y, z))
    o += [(f'deck{i}', dn(3, 8, x, y, top+1.2)) for i, (x, y) in enumerate(BOSS)]+[(f'cover{i}', dn(3, 10, x, y, top+16)) for i, (x, y) in enumerate(COVB)]+[(f'antenna{i}', dn(3, 8, ANT[0]+50*i, ANT[1], top+CH+7)) for i in (0, 1)]
    o += [(f'pi{i}', dn(2.5, 6, x, y, top+10.1)) for i, (x, y) in enumerate(PIH)]+[(f'board{i}', dn(2.5, 6, x, y, top+10.1)) for i, (x, y) in enumerate(DRH)]
    o += [(f'mast{i}', dn(3, 6, CAMX+dx, y, top+7)) for i, (dx, y) in enumerate([(a, b) for a in (-14, 4) for b in (24, -24)])]
    for sy, n in ((1, 'L'), (-1, 'R')):
        o += [(f'motor{n}{i}', side(3, 8, a-AXX, sy*(HY+3), MZ+b, sy)) for i, (a, b) in enumerate([(a, b) for a in (15.5, -15.5) for b in (15.5, -15.5)])]
        o += [(f'tilt{n}{i}', side(3, 10, PV+(11*math.sin(math.radians(TILT)) if i else 0), sy*43.1, CAMZ+(11*math.cos(math.radians(TILT)) if i else 0), sy)) for i in (0, 1)]
    for (x, sy), n in zip(DRIVE, 'LR'): o += [(f'wheel{n}{k}', side(3, 8, x+8*math.cos(math.radians(90*k)), sy*(HY+GAP+20), MZ+8*math.sin(math.radians(90*k)), sy)) for k in range(4)]
    return o+[(f'hatch{i}', bp.shcs(3, 8).rotate((0, 0, 0), (0, 1, 0), -90).translate((-HX-6.1, y, MZ))) for i, y in enumerate((30.5, -30.5))]
def at_wheel(s, x, sy, y0):
    s = s.translate((x, y0, MZ)); return s if sy > 0 else s.rotate((x, 0, 0), (x, 0, 1), 180)
def build():
    P = {}                                                 # name: (solid, rgb, g/cm3 or grams if bought, bought?)
    pr = lambda n, s, c, rho=1.27: P.__setitem__(n, (s, c, rho, False)); by = lambda n, s, c, g: P.__setitem__(n, (s, c, g, True))
    body, dark, org, sand, rimc = (.17, .19, .21), (.1, .1, .11), (.88, .42, .1), (.72, .67, .55), (.27, .29, .32)
    pr('tub', tub(), body); pr('hatch', hatch(), sand); pr('deck', deck(), body); pr('cover', cover(), sand); pr('mast', mast(), body); pr('cradle', cradle(), org); pr('antenna', antenna(), org)
    steel = (.7, .72, .75); rd, rf, t, sl, a, c = rim_drive(), rim_free(), tyre(), slick(), axle(), coupling()
    for (x, sy), n in zip(AX, ('FL', 'FR', 'RL', 'RR')):
        d = n[0] == 'R'; pr(('rimdrive_' if d else 'rimfree_')+n, at_wheel(rd if d else rf, x, sy, HY+GAP), rimc); pr('hubcap_'+n, at_wheel(hubcap(), x, sy, HY+GAP), org)
        if d:
            pr('tyre_'+n, at_wheel(t, x, sy, HY+GAP), dark, 1.21); by('coupling_'+n, at_wheel(c, x, sy, HY), (.8, .72, .45), 15)
            for i, (k, q, col) in enumerate(bp.nema17(ML, 1 if sy > 0 else -1)): by(f'motor_{n}_{k}', at_wheel(q, x, sy, HY-T), col, 390 if i == 1 else 0)
        else:
            pr('slick_'+n, at_wheel(sl, x, sy, HY+GAP), (.2, .21, .22)); by('axle_'+n, at_wheel(a, x, sy, HY), steel, 45)
            for k, y in enumerate((0, 14)): by(f'b608_{n}{k}', at_wheel(b608(y), x, sy, HY+GAP), (.8, .8, .82), 12)
    z = Z1+DT+6; pose = lambda q: q.rotate((PV, 0, CAMZ), (PV, 1, CAMZ), TILT)
    for pre, g, L in (('battery', 500, bp.lipo(BATX, Z0+FL, *BAT)), ('pi5', 90, bp.pi5(PI_C, z)), ('board', 75, bp.driverboard(DRV_C, z, DRH, TERM)), ('buck', 10, bp.buck5v(BUCK_C, Z1+DT+.1)), ('d435i', 72, bp.d435i(CAMX, CAMZ, pose))):
        for i, (k, q, c) in enumerate(L): by(f'{pre}_{k}', q, c, g if i == 0 else 0)
    for n, q in screws(): by('scr_'+n, q, (.12, .12, .13), .8)
    for n, q, c, g in electrics(): by(n, q, c, g)
    return P
PRINT = dict(tub=(1, None), hatch=(1, ('Y', 90)), deck=(1, None), cover=(1, ('X', 180)), mast=(1, None), cradle=(1, ('Y', -90)), antenna=(1, ('X', 90)), rimdrive_RL=(2, ('X', -90)), rimfree_FL=(2, ('X', -90)), tyre_RL=(2, ('X', 90)), slick_FL=(2, ('X', 90)), hubcap_FL=(4, ('X', -90)))
FILL = dict(tub=.8, hatch=.9, deck=.8, cover=.95, mast=.75, cradle=.9, rimdrive=.75, rimfree=.75, tyre=.45, slick=.6, hubcap=1., antenna=1.)                    # share of solid volume after slicing (assumed)
_P = {}
def _load(): _P.update(build())                             # each worker builds its own copy: the CAD kernel cannot be forked
def pair_clash(k):
    A, B = (_P[n][0].val().BoundingBox() for n in k); lo = [max(getattr(A, a+'min'), getattr(B, a+'min'))-.1 for a in 'xyz']; hi = [min(getattr(A, a+'max'), getattr(B, a+'max'))+.1 for a in 'xyz']
    c = W('XY').box(*[h-l for l, h in zip(lo, hi)], centered=False).translate(tuple(lo)); return vol(_P[k[0]][0].intersect(c).intersect(_P[k[1]][0])) if max(len(_P[n][0].faces().vals()) for n in k) > 100 else vol(_P[k[0]][0].intersect(_P[k[1]][0]))
def vol(s): return sum(v.Volume() for v in s.solids().vals())
if __name__ == '__main__':
    os.makedirs('cad/stl', exist_ok=True); P = build(); a = cq.Assembly(name='mini_ugv')
    for n, (s, c, _, b) in P.items(): a.add(s, name=n, color=cq.Color(*c))
    a.export('cad/mini_ugv_assembly.step'); print('parts', len(P), 'loose pieces:', [n for n, q in P.items() if not q[3] and q[0].solids().size() != 1])
    M = X = Y = Z = 0; pm = 0
    for n, (s, _, g, b) in P.items():
        k = n.split('_')[0]; q = g if b else vol(s)/1000*g*FILL[k]; o = s.val().Center() if s.solids().size() == 1 else s.solids().vals()[0].Center(); M += q; X += q*o.x; Y += q*o.y; Z += q*o.z; pm += 0 if b else q
    print(f'mass {M/1000:.2f} kg + ~0.2 kg screws and wiring, printed {pm:.0f} g, CG x {X/M:.1f} y {Y/M:.1f} z {Z/M:.1f}')
    n_soft = lambda *a: any(n.startswith(('wire', 'usb', 'plug', 'coax')) for n in a)      # cables may touch the plug they end in (10 mm3); wheel screws thread into the couplings, the 5 V plug sits on its pins
    N = list(P); BB = {n: P[n][0].val().BoundingBox() for n in N}; one = lambda n: n.split('_')[0] if n.split('_')[0] in ('pi5', 'board', 'buck', 'd435i', 'battery', 'stop', 'switch', 'fuse', 'elrs') else 'motor'+n.split('_')[1] if n.startswith('motor_') else n
    near = [(p, q) for i, p in enumerate(N) for q in N[i+1:] if one(p) != one(q) and not (n_soft(p) and n_soft(q)) and all(getattr(BB[p], a+'min') < getattr(BB[q], a+'max') and getattr(BB[q], a+'min') < getattr(BB[p], a+'max') for a in 'xyz')]
    with mp.get_context('spawn').Pool(4, _load) as pool: vs = pool.map(pair_clash, near, chunksize=4)
    bad = [(p, q, round(v)) for (p, q), v in zip(near, vs) if v > (.5 if not n_soft(p, q) else 10) and not (p.startswith('coupling') and q.startswith('scr_wheel')) and q != 'plug_5v']; print('pairs checked:', len(near))
    soft = lambda n: n.startswith(('wire', 'usb', 'plug', 'coax')); print('clashes (mm3):', [q for q in bad if not (soft(q[0]) or soft(q[1]))]); print('cable clashes:', [q for q in bad if soft(q[0]) != soft(q[1])])
    tb = P['tub'][0]; worst = 0                             # can it be built? motors go in from above with the shaft inside, then slide out through the wall
    for x, sy in DRIVE:
        mo = at_wheel(motor(1 if sy > 0 else -1), x, sy, HY-T); io = SH+.5
        path = [(sy*-io, dz) for dz in (60, 40, 20, 10, 0)]+[(sy*-d, 0) for d in (18, 12, 6, 3)]; worst = max(worst, max(vol(mo.translate((0, dy, dz)).intersect(tb)) for dy, dz in path))
    print('motor insertion path clash (mm3):', round(worst, 1)); bt = battery(); rest = [P[k][0] for k in P if k.startswith('motor')]+[tb]
    print('battery slide-in path clash (mm3):', round(max(vol(bt.translate((-d, 0, 0)).intersect(o)) for d in (20, 60, 100, 140, 190) for o in rest), 1))
    for n, (k, rot) in PRINT.items():
        s = P[n][0]; 
        if rot: s = s.rotate((0, 0, 0), dict(X=(1, 0, 0), Y=(0, 1, 0))[rot[0]], rot[1])
        b = s.val().BoundingBox(); s = s.translate((-(b.xmin+b.xmax)/2, -(b.ymin+b.ymax)/2, -b.zmin)); f = n.split('_')[0]; cq.exporters.export(s, f'cad/stl/{f}_x{k}.stl', tolerance=.05, angularTolerance=.15); cq.exporters.export(s, f'cad/{f}.step')
        print(f'  {f:7s} x{k}  {b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f}', 'fits P2S' if max(b.xlen, b.ylen, b.zlen) < 250 else 'TOO BIG')
