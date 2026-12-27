"""Shell profile family and the internal parts it has to clear. Lengths in m, x from the nose tip."""
import numpy as np
WALL, GAP = .0012, .001
BATL, ESCL, FCL = .262, .072, .045                               # two 6S packs in line; four ESCs in a ring behind them; flight controller, receiver and video sender in front
REQ = .028                                                       # equivalent radius of a 49 mm rounded square (mean of equal area and equal perimeter)
LO = np.array([.075, 1.5, 1.6, .10, 1.5, .75, .00]); HI = np.array([.20, 2.6, 3.2, .30, 3.2, 1.6, .06]); NAMES = 'nose_len nose_a nose_b tail_len tail_a tail_b esc_in_tail'.split()
def profile(p, Rm=REQ, n=900):
    Ln, a, b, Lt, at, bt, cut = p; Lc = BATL+ESCL-cut; t = .5*(1-np.cos(np.linspace(0, np.pi/2, n)*1)); t = 1-np.cos(np.linspace(0, np.pi/2, n)); u = np.linspace(0, 1, n)
    xn, rn = Ln*t, Rm*(1-(1-t)**a)**(1/b); v = np.sin(np.linspace(0, np.pi/2, n)); xt, rt = Ln+Lc+Lt*v, Rm*(1-v**at)**bt; xt, rt = Ln+Lc+Lt*u, Rm*(1-u**at)**bt
    x, r = np.r_[xn, np.linspace(Ln, Ln+Lc, n)[1:-1], xt], np.r_[rn, np.full(n-2, Rm), rt]; r[0] = r[-1] = 0; return x, r
def fits(p, Rm=REQ):
    x, r = profile(p, Rm); Ln, cut = p[0], p[6]; R = lambda q: np.interp(q, x, r)
    return R(Ln-FCL) >= 21/28*Rm and R(Ln-FCL-.022) >= .0135 and R(Ln+BATL+ESCL) >= .88*Rm       # 30 mm boards; 14 mm camera behind the nose cap; ESC tails
