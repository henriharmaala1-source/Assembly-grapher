"""Wiring diagram -> fig/wiring.png"""
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; from matplotlib.patches import FancyBboxPatch as Box
RED, BLK, ORG, BLU, GRN, PUR = '#c0392b', '#222222', '#e08a1e', '#2166ac', '#2e8b57', '#7b4aa0'
fig, ax = plt.subplots(figsize=(17, 11)); ax.set_xlim(0, 170); ax.set_ylim(0, 110); ax.axis('off'); P = {}
def box(n, x, y, w, h, title, L=(), Rr=(), T=(), B=(), c='#eef2f5', sub=''):
    ax.add_patch(Box((x, y), w, h, boxstyle='round,pad=0,rounding_size=1.2', fc=c, ec='#44515c', lw=1.4)); ax.text(x+w/2, y+h/2+(1 if sub else 0), title, ha='center', va='center', fontsize=11, weight='bold'); ax.text(x+w/2, y+h/2-2.2, sub, ha='center', va='center', fontsize=8.5, color='#44515c')
    for side, pins in (('L', L), ('R', Rr), ('T', T), ('B', B)):
        for i, p in enumerate(pins):
            if not p: continue
            hid = p.startswith('_')
            f = (i+.5)/len(pins); q = dict(L=(x, y+h*(1-f)), R=(x+w, y+h*(1-f)), T=(x+w*f, y+h), B=(x+w*f, y))[side]; P[n, p] = q; ax.plot(*q, 'o', ms=4, color='#44515c')
            dx, dy, ha, va = dict(L=(1, 0, 'left', 'center'), R=(-1, 0, 'right', 'center'), T=(0, -1, 'center', 'top'), B=(0, 1, 'center', 'bottom'))[side]; hid or ax.text(q[0]+dx, q[1]+dy, p, ha=ha, va=va, fontsize=8)
def w(a, b, c, via=(), lw=1.8, lab=None, at=None):
    a = P.get(a, a); b = P.get(b, b); pts = [a]
    for v in list(via)+[b]:                                   # via: ('x', v) or ('y', v) turns
        if isinstance(v[0], str): pts.append((v[1], pts[-1][1]) if v[0] == 'x' else (pts[-1][0], v[1]))
        else:
            if abs(pts[-1][0]-v[0]) > .01 and abs(pts[-1][1]-v[1]) > .01: pts.append((v[0], pts[-1][1]) if len(via) == 0 or via[-1][0] == 'y' else (pts[-1][0], v[1]))
            pts.append(v)
    ax.plot(*zip(*pts), color=c, lw=lw, solid_joinstyle='round', zorder=1)
    if lab: ax.text(*at, lab, fontsize=8, color=c, ha='center', va='bottom', bbox=dict(fc='white', ec='none', pad=.6), zorder=3)
def dot(x, y, c): ax.plot(x, y, 'o', ms=6, color=c, zorder=4)
box('bat', 3, 88, 20, 14, '4S LiPo', Rr=('+', '-'), sub='14.8 V, 5 Ah, XT60', c='#dfe8f7'); box('fuse', 30, 94.5, 11, 8, 'Fuse', L=('_a',), Rr=('_b',), sub='7.5 A'); box('sw', 47, 94.5, 13, 8, 'Main switch', L=('_a',), Rr=('_b',), sub='≥ 5 A DC')
box('buck', 78, 87, 22, 15, '5 V converter', L=('VIN', 'GND'), Rr=('5 V', 'GND '), sub='D36V50F5')
box('pi', 122, 78, 30, 26, 'Raspberry Pi 5', L=('pins 2+4', 'pins 6+9'), B=('USB 2', '', 'USB 3'), sub='5 V in on the GPIO header', c='#e3f1e6'); box('cam', 144, 56, 18, 9, 'D435i', T=('USB-C',), c='#f3f3f3')
box('pico', 70, 18, 26, 48, 'ESP32\nDevKit', T=('USB',), L=('IO34', 'GND', '3V3', 'GND '), Rr=('IO25', 'IO26', 'IO17', 'IO16', 'IO33', 'IO35', 'IO27', 'IO13'), c='#e3f1e6')
box('tl', 122, 34, 17, 18, 'TMC2209\nleft', L=('', 'STEP', 'DIR', 'UART', 'EN'), Rr=('A1 A2', 'B1 B2'), T=('VM', 'GND'), c='#fbeee0'); box('tr', 122, 8, 17, 18, 'TMC2209\nright', L=('', 'UART', 'EN', 'STEP', 'DIR'), Rr=('A1 A2', 'B1 B2'), T=('VM', 'GND'), c='#fbeee0')
box('ml', 149, 36, 16, 14, 'NEMA 17', L=('coil A', 'coil B'), sub='left', c='#f3f3f3'); box('mr', 149, 10, 16, 14, 'NEMA 17', L=('coil A', 'coil B'), sub='right', c='#f3f3f3')
w(('bat', '+'), ('fuse', '_a'), RED, lw=3); w(('fuse', '_b'), ('sw', '_a'), RED, lw=3); w(('sw', '_b'), ('buck', 'VIN'), RED, lw=3); V = P['sw', '_b'][1]; g = P['bat', '-'][1]
w(('bat', '-'), ('buck', 'GND'), BLK, lw=3); w(('buck', '5 V'), ('pi', 'pins 2+4'), ORG, lw=2.6, lab='5 V, 20 AWG, 2 wires each', at=(111, 99.5)); w(('buck', 'GND '), ('pi', 'pins 6+9'), BLK, lw=2.6)
dot(67, V, RED); ax.plot([67, 67, 126.25, 126.25], [V, 75, 75, 52], color=RED, lw=3, zorder=1); ax.plot([113, 113, 126.25, 126.25], [75, 29.5, 29.5, 26], color=RED, lw=3, zorder=1); dot(113, 75, RED); ax.text(96, 76, 'motor supply = battery voltage', fontsize=8, color=RED, ha='center', bbox=dict(fc='white', ec='none', pad=.6))
gy = P['buck', 'GND'][1]; dot(63, gy, BLK); ax.plot([63, 63, 134.75, 134.75], [gy, 71, 71, 52], color=BLK, lw=3, zorder=1); ax.plot([116, 116, 134.75, 134.75], [71, 31.5, 31.5, 26], color=BLK, lw=3, zorder=1); dot(116, 71, BLK)
for x, y in ((109.5, 73),): ax.text(91, 72.1, '470 µF 35 V here, 100 µF 35 V at each driver', fontsize=8, ha='center', bbox=dict(fc='white', ec='none', pad=.4), zorder=3)
for a, b, d in (('ml', 'tl', 0), ('mr', 'tr', 0)): w((b, 'A1 A2'), (a, 'coil A'), BLU); w((b, 'B1 B2'), (a, 'coil B'), BLU)
u = P['pico', 'USB']; ax.plot([u[0], u[0], P['pi', 'USB 2'][0], P['pi', 'USB 2'][0]], [66, 68.4, 68.4, 78], color=GRN, lw=2.4, zorder=1); ax.text(99, 67.3, 'USB: commands and ESP32 power', fontsize=8, color=GRN, ha='center', va='bottom', bbox=dict(fc='white', ec='none', pad=.4), zorder=3); w(('cam', 'USB-C'), ('pi', 'USB 3'), GRN, lw=2.4, via=(('y', 71),))
Y = lambda n, p: P[n, p][1]
def sig(gp, t, pin, x, c): ax.plot([96, x, x, 122], [Y('pico', gp), Y('pico', gp), Y(t, pin), Y(t, pin)], color=c, lw=1.6, zorder=2)
sig('IO25', 'tl', 'STEP', 110, BLU); sig('IO26', 'tl', 'DIR', 108.5, BLU); sig('IO27', 'tr', 'STEP', 100, BLU); sig('IO13', 'tr', 'DIR', 98.5, BLU)
xu = 107; ax.plot([96, xu, xu], [Y('pico', 'IO16'), Y('pico', 'IO16'), Y('tr', 'UART')], color=PUR, lw=1.6, zorder=2); ax.plot([xu, 122], [Y('tr', 'UART')]*2, color=PUR, lw=1.6, zorder=2); ax.plot([xu, xu], [Y('pico', 'IO17'), Y('pico', 'IO16')], color=PUR, lw=1.6, zorder=2); ax.plot([xu, xu, 122], [Y('pico', 'IO16'), Y('tl', 'UART'), Y('tl', 'UART')], color=PUR, lw=1.6, zorder=2); ax.plot([96, xu], [Y('pico', 'IO17')]*2, color=PUR, lw=1.6, zorder=2); dot(xu, Y('pico', 'IO16'), PUR); dot(xu, Y('pico', 'IO17'), PUR)
def res(x, y, t, v=False): ax.add_patch(plt.Rectangle((x-(.8 if v else 2.2), y-(2.2 if v else .8)), 1.6 if v else 4.4, 4.4 if v else 1.6, fc='white', ec='#333', lw=1.3, zorder=5)); ax.text(x+(1.6 if v else 0), y+(0 if v else 1.3), t, fontsize=8, ha='left' if v else 'center', va='center' if v else 'bottom', zorder=6)
res(101.5, Y('pico', 'IO17'), '1 k')
ye, ys = Y('pico', 'IO33'), Y('pico', 'IO35'); ax.plot([96, 98.7], [ye, ye], color=GRN, lw=1.6); ax.add_patch(Box((98.7, ye-1.3), 5, 2.6, boxstyle='round,pad=0,rounding_size=.6', fc='#f6c9c4', ec=RED, zorder=5)); ax.text(101.2, ye, 'STOP', fontsize=7, ha='center', va='center', weight='bold', zorder=6); xe = 104.8; ax.plot([103.7, xe], [ye, ye], color=GRN, lw=1.6); ax.plot([96, xe], [ys, ys], color=GRN, lw=1.6); ax.plot([xe, xe], [max(ye, Y('tl', 'EN')), Y('tr', 'EN')], color=GRN, lw=1.6, zorder=2); [ax.plot([xe, 122], [Y(t, 'EN')]*2, color=GRN, lw=1.6, zorder=2) for t in ('tl', 'tr')]; dot(xe, ye, GRN); dot(xe, ys, GRN)
# battery sense and logic supply on the left
a, ag, v3 = Y('pico', 'IO34'), Y('pico', 'GND'), Y('pico', '3V3'); ax.plot([67, 54, 54, 70], [82, 82, a, a], color=PUR, lw=1.6, zorder=0); dot(67, 82, RED); res(54, 72, '100 k', True); ax.plot([54, 54], [a, ag], color=PUR, lw=1.6); res(54, (a+ag)/2, '15 k + 100 nF', True); ax.plot([54, 70], [ag, ag], color=BLK, lw=1.6); dot(54, a, PUR)
ax.text(20, 72, 'Battery sense: tap after the main switch.\n16.8 V reads as 2.2 V at IO34.', fontsize=8.5, va='center', color=PUR)
t = """Not drawn, wire these too
• ESP32 3V3 to VIO on both drivers
• ESP32 GND to both driver GND pins
• 10 k from EN to 3V3: drivers stay off
  until the ESP32 pulls the line low
• Left driver:   MS1 to GND, MS2 to GND  (address 0)
• Right driver: MS1 to VIO,   MS2 to GND  (address 1)
• CLK to GND on both drivers

• ELRS receiver: 5 V and GND from the ESP32,
  its TX to IO32, its RX to IO23

STOP is normally closed. Pressing it, or a broken
wire, switches both drivers off in hardware."""
ax.text(4, 63, t, fontsize=9.5, va='top', linespacing=1.55, bbox=dict(boxstyle='round,pad=.8', fc='#fbfaf6', ec='#b9b3a3'))
ax.text(3, 106.5, 'Mini UGV wiring', fontsize=15, weight='bold'); plt.savefig('fig/wiring.png', dpi=110, bbox_inches='tight')
