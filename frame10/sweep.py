"""Single arm clamped at its bolt patches + motor mass: quick section sweep."""
import sys; from frames import *
def arm_modes(kind, p, h=6., mat=PP):
    m = Model(); sel = near(p['bolts'], 9 if kind == 'p' else 8)
    if kind == 'p':
        A = mesh_shape(arm(p), h); m.add('a', A, pp_ud(mat), mat['rho']*fill_factor(p, mat), zone=skin_zone(p, A, pp_ud(mat))); R = p['R']; H = p['H']; top = 'a'; zt = p['H1']
    else:
        R = np.hypot(p['X'], p['Y']); sk = p.get('skin'); H = zt = p['t']; top = 'a'
        A = mesh_shape(mk_arm(dict(p, t=sk or H)), h); m.add('a', A, CF, RHO_CF)
        if sk:
            m.add('c', mesh_shape(mk_core(p), h), PETG, RHO_PETG, xf=lambda x: x+[0, 0, sk]); m.add('b', A, CF, RHO_CF, xf=lambda x: x+[0, 0, H-sk]); top = 'b'
            m.tie(m.nodes_in('c', lambda x: abs(x[:, 2]-sk) < 1e-4), 'a'); m.tie(m.nodes_in('c', lambda x: abs(x[:, 2]-H+sk) < 1e-4), 'b')
    m.ref('M', [R, 0, zt+MOTOR['z']], MOTOR['m'], MOTOR['I'], m.nodes_in(top, lambda x: (abs(x[:, 2]-zt) < 1e-4)&(np.hypot(x[:, 0]-R, x[:, 1]) < 14)), True); m.build()
    fx = np.concatenate([m.nodes_in('a', lambda x: (abs(x[:, 2]) < 1e-4)&sel(x)), m.nodes_in(top, lambda x: (abs(x[:, 2]-H) < 1e-4)&sel(x))])
    f, U = m.modes(4, fixed=fx); s = ''
    for i in range(3):
        u = U[m.refdof('M'), i]; tot = u[0]**2+u[1]**2+u[2]**2; s += f" {f[i]:6.1f}{'V' if u[2]**2 > .5*tot else 'H'}(rot {abs(u[3])*20/np.sqrt(tot):.1f})"
    return (m.mass-MOTOR['m'])*1e6, s
if __name__ == '__main__':
    kind = sys.argv[1]; base = P10 if kind == 'p' else MK4 if kind == 'm' else MK4S
    for ov in eval(sys.argv[2]): g, s = arm_modes(kind, dict(base, **ov)); print(kind, f'{g:5.0f} g', s, ov, flush=True)
