"""Rover sizing: torque, speed, power, runtime, tipping. Every input that is an assumption says so."""
import numpy as np
g = 9.81
m = dict(motors=4*.28, battery=.50, pi=.09, board=.06, camera=.072, prints=.913, hardware=.26)   # kg; prints (tyres included) from CAD
M = sum(m.values()); r = .050; L = .150; B = .182                                                         # wheel radius, wheelbase, track (m)
mu, crr = .8, .04                                                                                         # tyre scrub friction, rolling resistance on grass (assumed)
T_low = .25                                                                                               # N m usable per motor below ~300 rpm at ~1.1 A rms, 4S (assumed: ~60 % of 0.42 holding)
W = M*g; Fmax = 4*T_low/r
def per_wheel(F): return F*r/4
print(f'mass {M:.2f} kg, weight {W:.0f} N, max drive force {Fmax:.0f} N')
rows = [('flat, rolling', crr*W), ('15 deg slope', W*np.sin(np.radians(15))+crr*W), ('25 deg slope', W*np.sin(np.radians(25))+crr*W), ('accelerate 1 m/s2 on flat', M+crr*W)]
for n, F in rows: print(f'  {n:28s} {per_wheel(F):.3f} N m per motor, margin x{T_low/per_wheel(F):.1f}')
Fs = mu*W*L/(4*B)                                             # per side, skid-steer turn on the spot, uniform load
print(f'  {"turn on the spot (mu 0.8)":28s} {Fs/2*r:.3f} N m per motor, margin x{T_low/(Fs/2*r):.1f}')
for v in (.5, 1., 1.5): print(f'  {v} m/s = {v/(2*np.pi*r)*60:.0f} rpm = {v/(2*np.pi*r)*200*16/1000:.1f} k microsteps/s at 1/16')
P = 4*2*1.1**2*1.5; print(f'motor copper loss at 1.1 A rms, 1.5 ohm: {P:.0f} W; plus Pi ~9 W, camera ~2 W, converters ~3 W'); E = 14.8*5*.8
print(f'4S 5 Ah, 80 % used: {E:.0f} Wh -> {E/(P+14):.1f} h driving, {E/(P*.25+14):.1f} h parked with holding current halved')
h = .059; print(f'tips sideways at {np.degrees(np.arctan(B/2/h)):.0f} deg, backwards at {np.degrees(np.arctan(L/2/h)):.0f} deg (CG height {h*1000:.0f} mm, from CAD)')
