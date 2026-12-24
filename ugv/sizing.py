"""Rover sizing: 4WD skid steer, two NEMA 17, 2:1 belts. Torque, traction, power, battery, belts. Assumptions are marked."""
import numpy as np
g = 9.81; M = 3.23; r = .050; L, B, H, GEAR, EFF = .160, .228, .061, 2., .92         # kg, wheel radius, wheelbase, track, CG height (m, from CAD), belt efficiency (assumed)
crr = .05; W = M*g                                                                 # rolling resistance on grass (assumed)
def motor(name, hold, I, Rph):
    T = .45*hold*GEAR*EFF; print(f'{name}: ~{T:.2f} N m per side at the wheels (45 % of holding torque at 380 rpm, assumed)')
    for n, F in [('flat', crr*W)]+[(f'{a} deg slope', W*np.sin(np.radians(a))+crr*W*np.cos(np.radians(a))) for a in (15, 25, 30)]+[(f'turn on the spot, grip {mu}', 2*mu*W*L/(4*B)) for mu in (.6, .9)]:
        print(f'   {n:28s} {F*r/2:.3f} N m per side, margin x{T/(F*r/2):.1f}')
    P = 2*2*I**2*Rph; tot = P+14; print(f'   copper loss {P:.0f} W at {I} A rms; with Pi, camera and converter ~{tot:.0f} W = {tot/14.8:.1f} A; 4S 5 Ah lasts {14.8*5*.8/tot:.1f} h (80 % used)'); return T
motor('40 mm NEMA 17 (0.42 N m, 1.5 ohm)', .42, 1.1, 1.5); T = motor('48 mm NEMA 17 (0.59 N m, 1.4 ohm)', .59, 1.38, 1.4)
print(f'belt pull at full torque {T/.01273:.0f} N at the wheel pulley (6 mm GT2 works to roughly 100 N short-term)')
def loop(C, a, b): return 2*C+(a+b)+((a-b)*2/(2*np.pi))**2/C
print(f'belts: motor {loop(80, 40, 20):.1f} mm -> 220 mm loop; wheel to wheel {loop(160, 40, 40):.1f} mm -> 400 mm loop')
print(f'tips at {np.degrees(np.arctan(L/2/H)):.0f} deg nose up or down, {np.degrees(np.arctan(B/2/H)):.0f} deg sideways')
for v in (.5, 1.): print(f'{v} m/s = {v/(2*np.pi*r)*60*GEAR:.0f} motor rpm = {v/(2*np.pi*r)*3200*GEAR:.0f} microsteps/s')
print('battery sense, 100k over 15k:', ', '.join(f'{V} V -> {V*15/115:.2f} V' for V in (16.8, 14.8, 13.2)))
