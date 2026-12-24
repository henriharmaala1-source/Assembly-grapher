"""Rover sizing: rear-wheel drive by two NEMA 17, two free front wheels fixed straight. Assumptions are marked."""
import numpy as np
g = 9.81; M = 3.0; r = .050; L, B, CG, H = .130, .194, -.013, .061                  # kg, wheel radius, wheelbase, track, CG x and height (m), from CAD
crr = .04; W = M*g; front = (L/2+CG)/L                                              # rolling resistance (assumed); share of the weight on the free wheels
def turn(mu): return mu*front*W*L/B*r                                              # N m per motor to turn on the spot: front wheels slide sideways, rear wheels only roll
def motor(name, hold, I, Rph):
    T = .55*hold; print(f'{name}: usable torque ~{T:.2f} N m (55 % of holding, assumed)')
    for n, q in [('flat', crr*W*r/2)]+[(f'{a} deg slope', W*(np.sin(np.radians(a))+crr*np.cos(np.radians(a)))*r/2) for a in (10, 15, 20)]+[('turn on the spot, hard smooth front wheels (0.35)', turn(.35)), ('turn on the spot, rubber front wheels (0.8)', turn(.8))]:
        print(f'   {n:50s} {q:.3f} N m per motor, margin x{T/q:.1f}')
    P = 2*2*I**2*Rph; tot = P+14; print(f'   {tot:.0f} W total = {tot/14.8:.1f} A; 4S 5 Ah lasts {14.8*5*.8/tot:.1f} h (80 % used)')
motor('40 mm NEMA 17 (0.42 N m)', .42, 1.1, 1.5); motor('48 mm NEMA 17 (0.59 N m)', .59, 1.38, 1.4)
print(f'free front wheels carry {100*front:.0f} % on the flat; tips backwards at {np.degrees(np.arctan((L/2+CG)/H)):.0f} deg uphill, forwards at {np.degrees(np.arctan((L/2-CG)/H)):.0f} deg downhill, sideways at {np.degrees(np.arctan(B/2/H)):.0f} deg')
for v in (.5, 1.): print(f'{v} m/s = {v/(2*np.pi*r)*60:.0f} rpm = {v/(2*np.pi*r)*3200:.0f} microsteps/s')
print('battery sense, 100k over 15k:', ', '.join(f'{V} V -> {V*15/115:.2f} V' for V in (16.8, 14.8, 13.2)))
