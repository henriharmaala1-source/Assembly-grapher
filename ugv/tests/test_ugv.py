"""The ESP32's decision code, compiled and driven through real situations, plus the Pi driver.  python -m pytest tests  (needs g++)"""
import ctypes as C, math, os, re, subprocess, sys, time
import pytest
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE+'/../pi'); import drive
@pytest.fixture(scope='session')
def lib(tmp_path_factory):
    so = str(tmp_path_factory.mktemp('b')/'core.so'); subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC', HERE+'/shim.cpp', '-o', so], check=True); l = C.CDLL(so)
    l.core_new.restype = C.c_void_p; l.core_tick.argtypes = [C.c_void_p, C.c_uint32, C.c_float, C.c_float, C.c_int, C.c_int, C.c_void_p]; l.core_feed.argtypes = [C.c_void_p, C.c_char_p, C.c_uint32]; l.core_flags.argtypes = [C.c_void_p]; l.core_target.argtypes = [C.c_void_p, C.c_void_p]
    l.core_report.argtypes = [C.c_void_p, C.c_char_p, C.c_int, C.c_uint32, C.c_long, C.c_long]; l.steps_per_mm.restype = C.c_float; l.conf.restype = C.c_uint32; l.scale.argtypes = [C.c_float]; l.core_radio.argtypes = [C.c_void_p, C.c_char_p, C.c_int, C.c_uint32]; l.battery_frame.argtypes = [C.c_void_p, C.c_float]; return l
def channels(l, steer=0., thr=0., arm=False, auto=False):
    v = [992]*16; v[0] = round(992+820*steer); v[1] = round(992+820*thr); v[4] = 1811 if arm else 172; v[5] = 1811 if auto else 172; b = bytes([0x16])+sum(x << 11*i for i, x in enumerate(v)).to_bytes(22, 'little'); return bytes([0xC8, 24])+b+bytes([l.crc_d5(b, 23)])
def link(l, lq): b = bytes([0x14, 60, 60, lq, 5, 0, 2, 3, 60, 100, 5]); return bytes([0xC8, 12])+b+bytes([l.crc_d5(b, 11)])
class Sim:
    def __init__(self, l, t0=0): self.l, self.c, self.ms, self.v, self.dist, self.on, self.log = l, l.core_new(), t0, (0., 0.), 0., False, []
    def run(self, s, cmd=None, mv=15500, button=False, ok=True, rc=None, junk=b''):
        v = (C.c_float*2)()
        for _ in range(int(s*200)):
            if cmd and self.ms % 50 == 0: self.l.core_feed(self.c, (cmd+'\n').encode(), self.ms)
            if rc is not None and self.ms % 20 == 0: q = junk+channels(self.l, *rc); self.l.core_radio(self.c, q, len(q), self.ms)
            self.on = bool(self.l.core_tick(self.c, self.ms & 0xFFFFFFFF, .005, mv, int(button or not self.on), int(ok), v)); self.v = (v[0], v[1]); self.dist += v[0]*.005; self.ms += 5; self.log.append(self.v[0])
        return self
    flags = property(lambda s: s.l.core_flags(s.c))
def test_ramp_and_distance(lib):
    s = Sim(lib).run(3, 'V 500 500'); assert s.v == (500, 500) and s.flags == 0 and s.dist == pytest.approx(1500-500*.625/2, abs=10)
    assert max(b-a for a, b in zip(s.log, s.log[1:])) <= 800*.005+5      # never jumps
def test_reverse_goes_through_zero_and_back(lib):
    s = Sim(lib).run(3, 'V 300 300'); d = s.dist; s.run(3.375, 'V -300 -300'); assert s.v[0] == -300 and abs(s.dist-(d-300*(3.375-.75))) < 10
def test_silent_host(lib):
    s = Sim(lib).run(2, 'V 800 800').run(1.5); assert s.v == (0, 0) and s.flags == 16 and s.on
def test_no_motion_before_first_command(lib): s = Sim(lib).run(1); assert s.v == (0, 0) and s.flags == 16
def test_stop_button_cuts_and_recovers(lib):
    s = Sim(lib).run(2, 'V 500 500'); s.run(.01, 'V 500 500', button=True); assert s.v == (0, 0) and s.flags & 1
    s.run(1, 'V 500 500', button=True); assert s.v == (0, 0); n = len(s.log); s.run(1, 'V 500 500'); assert s.flags == 0 and s.v[0] == 500 and s.log[n+2] < 20      # ramps up again, no jump
def test_battery(lib):
    s = Sim(lib).run(2, 'V 300 300', mv=13800); assert s.flags == 4 and s.v[0] == 300
    s = Sim(lib).run(5, 'V 300 300', mv=13000); assert s.flags & 8 and not s.on and s.v == (0, 0); s.run(2, 'V 300 300', mv=15000); assert s.flags & 8      # latched: a resting pack recovers, it is still empty
    s = Sim(lib).run(2, 'V 300 300').run(1, 'V 300 300', mv=13000).run(3, 'V 300 300'); assert s.flags == 0      # a short sag under load is not empty
def test_usb_power_only(lib): s = Sim(lib).run(5, 'V 300 300', mv=0, ok=False); assert s.flags == 2 and not s.on and s.v == (0, 0)
def test_driver_fault_stops(lib): s = Sim(lib).run(2, 'V 300 300').run(.5, 'V 300 300', ok=False); assert s.v == (0, 0) and not s.on; s.run(2, 'V 300 300'); assert s.v[0] == 300 and s.flags == 0
def test_clock_wraps_after_49_days(lib): s = Sim(lib, 2**32-996).run(4, 'V 300 300'); assert s.v[0] == 300 and s.flags == 0
@pytest.mark.parametrize('line,want', [('V 2000 1000', (1000, 500)), ('V -100 50', (-100, 50)), ('V nan 0', None), ('V inf 1', None), ('V 1', None), ('V 1 2 3', None), ('', None), ('X 1 2', None), ('V 1 2'+' '*60, None), ('S', (0, 0))])
def test_commands(lib, line, want):
    c = lib.core_new(); v = (C.c_float*2)(); lib.core_feed(c, b'V 7 7\n', 0); lib.core_feed(c, (line+'\r\n').encode(), 0); lib.core_target(c, v); assert tuple(v) == (want or (7, 7))
def test_tmc_frames(lib):
    f = (C.c_uint8*8)(); lib.frame_read(f, 0, 0); assert list(f)[:4] == [5, 0, 0, 0x48]                      # reference request from the TMC2209 protocol
    regs = {}
    for i in range(4): r = C.c_int(); v = lib.conf(i, C.byref(r)); regs[r.value] = v
    run = float(re.search(r'IRUN_A = ([\d.]+)f', open(HERE+'/../firmware/include/rover_core.h').read())[1]); assert lib.scale(1.38) == 24 and regs[0x10] >> 8 & 31 == lib.scale(run) and regs[0x6C] >> 24 & 15 == 4; assert .325/.13*25/32/math.sqrt(2) == pytest.approx(1.38, abs=.05)
    body = bytes([5, 255, 0])+regs[0].to_bytes(4, 'big'); reply = bytes(f[:4])+body+bytes([lib.crc(body, 7)]); v = C.c_uint32(); assert lib.frame_parse(reply, 12, 0, C.byref(v)) and v.value == 0x1C4
    assert not lib.frame_parse(reply, 11, 0, C.byref(v)) and not lib.frame_parse(reply[:-1]+b'\0', 12, 0, C.byref(v)) and not lib.frame_parse(reply, 12, 2, C.byref(v))
def test_firmware_talks_to_the_pi(lib):
    s = Sim(lib).run(1, 'V {:.1f} {:.1f}'.format(*drive.wheels(.3, 0))); assert s.v == (300, 300); b = C.create_string_buffer(64); lib.core_report(s.c, b, 64, 1234, -5, 6); assert drive.parse(b.value.decode()) == (1234, -5, 6, 15499, 0) or drive.parse(b.value.decode())[:3] == (1234, -5, 6)
def test_constants_match_cad(lib):
    src = open(HERE+'/../rover.py').read(); assert 'R, AXX = 50., 65.' in src and 'HX, HY = 110., 78.' in src and 'WW = 32.; GAP = 3.' in src       # change all sides together
    assert drive.TRACK == pytest.approx(2*(78+3+16)/1000) and drive.MM_PER_STEP == pytest.approx(1/lib.steps_per_mm(), rel=1e-5)
def test_odometry():
    o = drive.Odometry(); n = 1000/drive.MM_PER_STEP; o.update(0, 0, 0); assert o.update(1, round(n), round(n))[0] == pytest.approx(1, abs=1e-3)
    q = math.pi/4*drive.TRACK*1000/drive.MM_PER_STEP; x, y, th = o.update(2, round(n-q), round(n+q)); assert th == pytest.approx(math.pi/2, abs=1e-3) and abs(y) < 1e-6
    assert o.update(0, 0, 0) == (x, y, th)                                                                   # board restarted: position is kept, no jump
def test_pi_driver_goes_stale():
    class Ser:
        out = []
        def write(s, b): s.out.append(b.decode())
        def readline(s): time.sleep(.01); return b'T 5 0 0 14800 1\n'
    assert drive.wheels(0, 1)[1] > 0 > drive.wheels(0, 1)[0] and drive.parse('T 1 2') is None and drive.parse('ets Jul 29 2019') is None
    r = drive.Rover(ser=Ser(), hold=.15); r.drive(.3, 0); time.sleep(.4); assert Ser.out[1] == 'V 300.0 300.0\n' and Ser.out[-1] == 'V 0.0 0.0\n' and r.flags == ['stop button']; r.close()
# ---- radio
OFF, FWD = (0, 0, False, False), (0, 1, True, False)
def test_crc_d5(lib): assert lib.crc_d5(b'123456789', 9) == 0xBC                                             # CRC-8/DVB-S2 check value
def test_radio_drives(lib):
    s = Sim(lib).run(.5, rc=OFF); assert s.v == (0, 0) and s.flags & 64; s.run(2, rc=FWD); assert s.v == (pytest.approx(800, abs=1), pytest.approx(800, abs=1)) and s.flags & 32 and not s.flags & 64
    s.run(2, rc=(1, 0, True, False)); assert s.v[0] == pytest.approx(350, abs=1) and s.v[1] == pytest.approx(-350, abs=1); s.run(1.5, rc=OFF); assert s.v == (0, 0)      # stick right turns right
def test_radio_loss_stops_and_needs_rearming(lib):
    s = Sim(lib).run(.5, rc=OFF).run(2, rc=FWD).run(2); assert s.v == (0, 0) and s.flags & 64; s.run(1, rc=FWD); assert s.v == (0, 0); s.run(.2, rc=OFF).run(2, rc=FWD); assert s.v[0] > 790
def test_armed_at_power_up_does_not_move(lib): assert Sim(lib).run(2, rc=FWD).v == (0, 0)
def test_radio_hands_over_to_the_pi_and_can_stop_it(lib):
    s = Sim(lib).run(.5, 'V 300 300', rc=OFF); assert s.v == (0, 0); s.run(1.5, 'V 300 300', rc=(0, 0, True, True)); assert s.v == (300, 300) and not s.flags & 32; s.run(1, 'V 300 300', rc=(0, 0, False, True)); assert s.v == (0, 0)
    s.run(1.5, 'V 300 300', rc=(0, 0, True, True)); assert s.v == (300, 300); s.run(1.5, 'V 300 300'); assert s.v == (0, 0)      # radio lost while the Pi drives
def test_radio_zero_link_quality(lib): s = Sim(lib).run(.5, rc=OFF).run(2, rc=FWD); q = link(lib, 0); lib.core_radio(s.c, q, len(q), s.ms); s.run(1.5, rc=FWD); assert s.v == (0, 0)
def test_radio_survives_noise(lib): s = Sim(lib).run(.5, rc=OFF, junk=b'\xc8\x18\x16garbage\xc8\xff').run(3, rc=FWD, junk=b'\x00\xc8\x01\x55'); assert s.v[0] > 790
def test_battery_telemetry(lib): f = (C.c_uint8*12)(); assert lib.battery_frame(f, 14800.) == 12 and f[3]*256+f[4] == 148 and f[11] == lib.crc_d5(bytes(f[2:11]), 9)
