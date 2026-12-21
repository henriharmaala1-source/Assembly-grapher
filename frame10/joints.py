"""Hand checks of what the glued-patch FEM cannot see: arm-root bolts, washers, sleeves, glue line, motor heat, creep."""
import numpy as np
F = 200.                                             # N, landing hit at the motor
for n, R, r1, r2, k, Y, what in (('printed frame', 190.9, 52, 86, 2, 17.4, 'PP-CF across layers'), ('modified MK4', 213.4, 28, 68, 2, 150., 'carbon plate bearing')):
    M = F*(R-r2); inner = M/(r2-r1); outer = inner+F          # arm levers over the outer bolt row
    for d in (7., 12.):
        A = np.pi/4*(d**2-3.3**2); nb = 2 if n[0] == 'p' else 1
        print(f'{n}: root moment {M/1000:.1f} N m, inner row {inner:.0f} N ({inner/nb:.0f}/bolt), outer row {outer:.0f} N ({outer/2:.0f}/bolt); worst pressure under a {d:.0f} mm washer {max(inner/nb, outer/2)/A:.1f} MPa vs {Y} ({what}) -> SF {Y*A/max(inner/nb, outer/2):.1f}')
print('M3 A2-70 proof ~2260 N')
V = F; d = 18.5; b = 2*1.8; print(f'MK4 arm glue line: shear flow {V/d:.1f} N/mm over {b} mm of wall = {V/d/b:.1f} MPa at {F:.0f} N, {50/d/b:.2f} MPa at full thrust (epoxy on sanded PETG-CF ~5-8 MPa)')
# thin-wall buckling of the printed arm's compression skin at the root (orthotropic plate, simply supported)
E1, E2, G, t, w = 3000., 3000., 2700., 1.6, 34.4; D11 = E1*t**3/12/.9; D66 = G*t**3/12; s = np.pi**2/w**2/t*(2*D11+2*(.3*D11+2*D66)); I = 2*38*1.6*17.2**2*.45+2*1.8*36**3/12; print(f'printed arm skin buckling ~{s:.0f} MPa; skin stress at {F:.0f} N ~{F*105*18/I*.45:.1f} MPa, wall stress ~{F*105*18/I:.1f} MPa')
