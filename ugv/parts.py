"""Detailed bought parts for the rover assembly. Each function returns [(suffix, solid, rgb)]. Millimetres, positions from rover.py."""
import math, cadquery as cq
W = cq.Workplane
GRN, BLK, SIL, GLD, DK, WHT = (.05, .36, .18), (.07, .07, .08), (.76, .78, .8), (.83, .68, .3), (.2, .21, .23), (.92, .92, .9)
def bx(x, y, z, a, b, h, r=0):                               # box by centre x, y and bottom z
    s = W('XY', origin=(x, y, z)).rect(a, b).extrude(h); return s.edges('|Z').fillet(r) if r else s
def cy(x, y, z, r, h): return W('XY', origin=(x, y, z)).circle(r).extrude(h)
def yc(x, z, r, y0, y1): return W('XZ', origin=(x, y0, z)).circle(r).extrude(-(y1-y0))
def join(*s):
    o = s[0]
    for q in s[1:]: o = o.union(q)
    return o
def comp(*s): return W(obj=cq.Compound.makeCompound([v for q in s for v in q.solids().vals()]))
def pins(x, y0, n, z, rows=1, pitch=2.54, h=8.5): return bx(x, y0+(n-1)*pitch/2, z, 2.54*rows, 2.54*n, 2.5).union(comp(*[bx(x+(r-(rows-1)/2)*2.54, y0+i*pitch, z+2.4, .7, .7, h-2.5) for r in range(rows) for i in range(n)]))
def nema17(L, side):
    """local: face y = 0, shaft +y"""
    sq = lambda y, l, c: W('XZ', origin=(0, y, 0)).rect(42.3, 42.3).extrude(l).edges('|Y').chamfer(c)
    caps = join(sq(0, 9, 4), sq(-L+10, 10, 4), yc(0, 0, 11, 0, 2))
    for a in (15.5, -15.5):
        for b in (15.5, -15.5): caps = caps.cut(yc(a, b, 1.5, -4.5, 1))
    shaft = yc(0, 0, 2.5, 0, 24).cut(bx(0, 14, 2, 10, 21, 5))
    plug = W('XY').box(6, 7, 16).translate((side*24.1, -L+4.5, 0)); return [('caps', caps, SIL), ('stack', sq(-9, L-19, 4), DK), ('shaft', shaft, (.88, .88, .9)), ('socket', plug, WHT)]
def pi5(c, z):
    """long side along y, USB at +y, GPIO header on the rear (-x) edge"""
    x0, y0 = c[0]-28, c[1]+10-42.5; X = lambda v: x0+v; Y = lambda v: y0+v                    # v from the GPIO edge / from the SD end
    pcb = bx(c[0], c[1]+10, z, 56, 85, 1.6, 3)
    for a in (3.5, 52.5):
        for b in (3.5, 61.5): pcb = pcb.cut(cy(X(a), Y(b), z-1, 1.35, 4))
    t = z+1.6; usb = [bx(X(a), Y(79.3), t, 13.2, 17.5, 15.6).cut(comp(bx(X(a), Y(86), t+1.6, 11.6, 8, 5), bx(X(a), Y(86), t+9, 11.6, 8, 5))) for a in (9, 27)]
    eth = bx(X(45.8), Y(77.5), t, 15.9, 21, 13.5).cut(bx(X(45.8), Y(86), t+2, 12, 6, 8.5)); hd = [bx(X(52.6), Y(v), t, 8, 7, 3) for v in (25.8, 39.2)]; uc = bx(X(52.6), Y(11.2), t, 7.5, 9, 3.2)
    fins = [bx(X(26), Y(12.5+i*2.6), t+4.4, 38, 1, 8) for i in range(17)]; cool = join(bx(X(26), Y(33), t+1.4, 40, 46, 3), *fins).cut(cy(X(25), Y(40), t+4.4, 15.2, 10)); fan = cy(X(25), Y(40), t+4.4, 14.8, 7.4).cut(cy(X(25), Y(40), t+10.5, 13.2, 3)).union(cy(X(25), Y(40), t+10, 6, 1.6))
    for k in range(9): fan = fan.union(bx(0, 9.3, t+10.4, 1.1, 8, 1).rotate((0, 0, 0), (0, 0, 1), 40*k).translate((X(25), Y(40), 0)))
    return [('pcb', pcb, GRN), ('ports', comp(*usb, eth, *hd, uc), SIL), ('header', pins(X(3.5), Y(8.37), 20, t, 2), BLK), ('cooler', cool, (.62, .64, .67)), ('fan', fan, BLK)]
def driverboard(c, z, holes, term):
    t = z+1.6; pcb = bx(*c, z, 70, 90, 1.6, 2)
    for p in holes: pcb = pcb.cut(cy(*p, z-1, 1.35, 4))
    ex, ey = c[0]-18, c[1]-10; e = t+8.5
    esp = bx(ex, ey, e, 28.5, 55, 1.6, 1); can = bx(ex, ey-16.5, e+1.6, 18, 17.6, 3.2, .6); ant = bx(ex, ey-29.2, e+1.6, 18, 6.6, .8); mic = bx(ex, ey+25.4, e+1.6, 7.6, 5.6, 2.8); btn = [bx(ex+a, ey+23.5, e+1.6, 4, 4, 2) for a in (9.5, -9.5)]; soc = [bx(ex+a, ey-1, t, 2.5, 48.3, 8.5) for a in (12.7, -12.7)]
    tm, hs, sk = [], [], []
    for y in (c[1]+18, c[1]-12):
        x = c[0]+10; tm.append(bx(x, y, t+8.5, 15.3, 20.3, 1.6)); sk += [bx(x+a, y, t, 2.5, 20.3, 8.5) for a in (6.35, -6.35)]; hs.append(join(bx(x, y, t+10.1, 9, 12, 2), *[bx(x-4+i*2, y, t+12, .9, 12, 9) for i in range(5)]))
    cap = [cy(c[0]+22, c[1]-36, t, 5, 20).edges('>Z').fillet(1)]+[cy(c[0]+10, y, t, 3.2, 11).edges('>Z').fillet(.8) for y in (c[1]+34, c[1]-28)]
    tb = bx(term[0], (term[1]+term[-1])/2, t, 8.4, 5*len(term[1:]), 10); scr = [cy(term[0]-1, y, t+9, 1.9, 3) for y in term[1:]]
    for y in term[1:]: tb = tb.cut(bx(term[0]+3.5, y, t+2, 4, 3.6, 4)).cut(cy(term[0]-1, y, t+8, 1.9, 4))
    return [('pcb', pcb, (.16, .3, .16)), ('esp32', comp(esp, *btn), (.08, .09, .1)), ('esp32can', comp(can, mic), SIL), ('antenna', ant, GLD), ('sockets', comp(*soc, *sk), BLK), ('tmc2209', comp(*tm), (.1, .12, .3)), ('heatsinks', comp(*hs), (.35, .5, .75)), ('caps', comp(*cap), (.12, .14, .3)), ('terminals', tb, (.12, .5, .25)), ('termscrews', comp(*scr), SIL)]
def buck5v(c, z): return [('pcb', bx(*c, z, 25.4, 25.4, 1.6), (.05, .15, .35)), ('coil', bx(c[0]-3, c[1]+4, z+1.6, 11, 11, 5.5, 1), DK), ('chips', comp(bx(c[0]+6, c[1]-6, z+1.6, 5, 5, 1), bx(c[0]-7, c[1]-7, z+1.6, 5, 4, 2.5)), BLK)]
def d435i(x, z, pose):
    b = W('XY').box(24, 90, 25).edges('|Y').fillet(8).translate((x-.5, 0, z)); g = W('YZ', origin=(x+11.4, 0, z)).slot2D(80, 15).extrude(1.1); f = W('YZ', origin=(x+12.3, 0, z)); L = []
    for y, r in ((-17.5, 3.4), (32.5, 3.4), (-32, 2.6), (3, 3)): L.append(f.center(y, 0).circle(r).extrude(.7))
    return [('body', pose(b.cut(g)), (.8, .82, .84)), ('window', pose(g), (.05, .05, .07)), ('lenses', pose(comp(*L)), (.22, .1, .32))]
def lipo(cx, z, L, B, H):
    s = W('XY', origin=(cx, 0, z)).rect(L, B).extrude(H).edges('|X').fillet(4); return [('pack', s, (.1, .22, .5)), ('label', bx(cx, 0, z+H-.2, L*.62, B*.7, .5), (.95, .75, .15))]
def shcs(d, L):
    """socket cap screw, head top at z = 0, shank down"""
    h = d; r = {3: 2.75, 2.5: 2.25}[d]; return cy(0, 0, -h, r, h).union(cy(0, 0, -h-L, d/2-.05, L+.1)).cut(W('XY', origin=(0, 0, -h*.55)).polygon(6, d*.95).extrude(h))
