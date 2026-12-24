"""Pi 5 side of the mini UGV: speed commands out, odometry in.   pip install pyserial
  python3 drive.py --port /dev/ttyUSB0            keyboard test: w/s faster/slower, a/d turn, space stop, q quit
  from drive import Rover; r = Rover('/dev/ttyUSB0'); r.drive(0.3, 0.0); r.pose, r.battery, r.flags"""
import math, threading, time
TRACK = .228          # m between wheel centres (CAD)
TRACK_EFF = .34       # m, what a skid-steer turns as if it had: wheels scrub sideways. Guess (1.5 x TRACK): calibrate with 10 full turns on each floor
MM_PER_STEP = math.pi*100/6400
FLAGS = {1: 'stop button', 2: 'driver fault', 4: 'battery low', 8: 'battery empty', 16: 'no commands'}
def wheels(v, w): return (v-w*TRACK_EFF/2)*1000, (v+w*TRACK_EFF/2)*1000                 # m/s, rad/s (left positive) -> mm/s
class Odometry:
    """Distance is good, heading is not: a skid-steer slips when it turns. Use the D435i's gyro for heading."""
    def __init__(self): self.x = self.y = self.th = 0.; self.last = None; self.ms = 0
    def update(self, ms, l, r):
        if ms < self.ms: self.last = None                    # the board restarted and counts from zero again
        self.ms = ms
        if self.last is not None:
            dl, dr = ((a-b)*MM_PER_STEP/1000 for a, b in zip((l, r), self.last)); d, t = (dl+dr)/2, (dr-dl)/TRACK_EFF
            s = d if abs(t) < 1e-9 else 2*d/t*math.sin(t/2); self.x += s*math.cos(self.th+t/2); self.y += s*math.sin(self.th+t/2); self.th += t
        self.last = (l, r); return self.x, self.y, self.th
def parse(line):
    p = line.split()
    if len(p) != 6 or p[0] != 'T': return None
    try: return tuple(int(q) for q in p[1:])
    except ValueError: return None
class Rover:
    """Repeats the last command 20x a second; it goes stale after `hold` seconds, so a hung program stops the rover."""
    def __init__(self, port='/dev/ttyUSB0', ser=None, hold=.5):
        if ser is None:                                      # DTR and RTS are wired to the ESP32's reset and boot pins: keep both released
            import serial; ser = serial.Serial(None, 115200, timeout=.1); ser.port = port; ser.dtr = ser.rts = False; ser.open()
        self.s, self.hold, self.odo = ser, hold, Odometry(); self.pose = (0., 0., 0.); self.battery = 0.; self.flags = []; self.cmd = (0., 0.); self.t = 0.; self.run = True
        for f in (self._tx, self._rx): threading.Thread(target=f, daemon=True).start()
    def drive(self, v, w): self.cmd = (v, w); self.t = time.monotonic()
    def stop(self): self.drive(0., 0.)
    def close(self): self.stop(); self.run = False; self.s.write(b'S\n')
    def _tx(self):
        while self.run:
            v, w = self.cmd if time.monotonic()-self.t < self.hold else (0., 0.); self.s.write('V {:.1f} {:.1f}\n'.format(*wheels(v, w)).encode()); time.sleep(.05)
    def _rx(self):
        while self.run:
            q = parse(self.s.readline().decode('ascii', 'ignore'))
            if q: self.pose = self.odo.update(q[0], q[1], q[2]); self.battery = q[3]/1000; self.flags = [n for b, n in FLAGS.items() if q[4] & b]
if __name__ == '__main__':
    import argparse, sys, termios, tty, select
    a = argparse.ArgumentParser(); a.add_argument('--port', default='/dev/ttyUSB0'); r = Rover(a.parse_args().port); old = termios.tcgetattr(sys.stdin); tty.setcbreak(sys.stdin); v = w = 0.
    try:
        while True:
            if select.select([sys.stdin], [], [], .1)[0]:
                k = sys.stdin.read(1)
                if k == 'q': break
                v, w = {'w': (min(v+.1, 1.), w), 's': (max(v-.1, -1.), w), 'a': (v, min(w+.3, 3.)), 'd': (v, max(w-.3, -3.)), ' ': (0., 0.)}.get(k, (v, w))
            r.drive(v, w); print(f'\rv {v:+.1f} m/s  w {w:+.1f} rad/s  x {r.pose[0]:+.2f} y {r.pose[1]:+.2f} heading {math.degrees(r.pose[2]):+.0f}  {r.battery:.1f} V  {", ".join(r.flags):40s}', end='', flush=True)
    finally: r.close(); termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old); print()
