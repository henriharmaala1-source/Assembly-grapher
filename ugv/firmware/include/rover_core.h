// Mini UGV motor controller: all decisions, no hardware. Compiles on a PC (tests/) and on the ESP32.
// Radio: ELRS receiver (CRSF). CH1 steer, CH2 throttle, CH5 arm, CH6 low = you drive, high = the Pi drives.
//   Losing the radio, or disarming, always stops the rover. With no receiver fitted the Pi drives alone.
//   Host -> board:  V <left mm/s> <right mm/s>  |  S (stop)
//   Board -> host:  T <ms> <left steps> <right steps> <battery mV> <flags>     20 times a second
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
namespace rover {
constexpr float MICRO = 16, GEAR = 1, WHEEL_MM = 100;                 // microsteps; the motors drive the wheels directly
constexpr float STEPS_PER_MM = 200*MICRO*GEAR/(3.14159265f*WHEEL_MM);
constexpr float VMAX = 1000, ACC = 800;                               // mm/s, mm/s^2
constexpr float VMIN = 5;                                             // below this the wheels stand still
constexpr uint32_t HOST_TIMEOUT = 300, EMPTY_DELAY = 3000;            // ms
constexpr float V_WARN = 14000, V_EMPTY = 13200, V_USB = 6000;        // mV for 4S: 3.5 and 3.3 V per cell; under 6 V there is only USB power
constexpr float IRUN_A = 0.8f, IHOLD_A = 0.4f, RSENSE = 0.11f;        // A rms, cautious start for an unknown motor: never above its rated current. See WIRING.md
enum Flag { STOP_BUTTON = 1, DRIVER_FAULT = 2, BATTERY_LOW = 4, BATTERY_EMPTY = 8, HOST_SILENT = 16, RC_MANUAL = 32, RC_STOP = 64 };
constexpr uint32_t RC_TIMEOUT = 500;                                  // ms without channels -> stop
constexpr float RC_SPEED = 800, RC_TURN = 350, RC_DEADBAND = 0.05f;   // mm/s at full stick

// ---- TMC2209 single-wire UART
inline uint8_t crc8(const uint8_t* b, int n) {
    uint8_t c = 0;
    for (int i = 0; i < n; i++) { uint8_t x = b[i]; for (int k = 0; k < 8; k++, x >>= 1) c = ((c >> 7) ^ (x & 1)) ? (c << 1) ^ 7 : c << 1; }
    return c;
}
inline void writeFrame(uint8_t* f, uint8_t addr, uint8_t reg, uint32_t v) {
    const uint8_t b[7] = {0x05, addr, uint8_t(reg | 0x80), uint8_t(v >> 24), uint8_t(v >> 16), uint8_t(v >> 8), uint8_t(v)};
    memcpy(f, b, 7); f[7] = crc8(b, 7);
}
inline void readFrame(uint8_t* f, uint8_t addr, uint8_t reg) { f[0] = 0x05; f[1] = addr; f[2] = reg; f[3] = crc8(f, 3); }
inline bool parseReply(const uint8_t* r, int n, uint8_t reg, uint32_t& v) {            // n bytes: our 4-byte echo, then the 8-byte reply
    if (n < 12) return false;
    r += 4; if (r[0] != 0x05 || r[1] != 0xFF || r[2] != reg || crc8(r, 7) != r[7]) return false;
    v = uint32_t(r[3]) << 24 | uint32_t(r[4]) << 16 | uint32_t(r[5]) << 8 | r[6]; return true;
}
inline uint32_t currentScale(float amps) { const long c = lroundf(32*1.41421356f*amps*(RSENSE+0.02f)/0.325f-1); return c < 0 ? 0 : c > 31 ? 31 : c; }
struct Reg { uint8_t reg; uint32_t val; };
constexpr uint32_t GCONF = 0x1C4;                                     // UART on, microsteps from register, SpreadCycle, filter
constexpr int NCONF = 4;
inline Reg config(int i) {
    const Reg r[NCONF] = {{0x00, GCONF}, {0x10, 6u << 16 | currentScale(IRUN_A) << 8 | currentScale(IHOLD_A)}, {0x11, 20}, {0x6C, 0x10000053u | 4u << 24}};      // 4 = 1/16 step
    return r[i];
}
// ---- CRSF, the ELRS receiver's protocol
inline uint8_t crcD5(const uint8_t* b, int n) { uint8_t c = 0; while (n--) { c ^= *b++; for (int k = 0; k < 8; k++) c = c & 0x80 ? (c << 1) ^ 0xD5 : c << 1; } return c; }
class Crsf {
public:
    void feed(uint8_t b, uint32_t ms) {                               // frame: address, length, type, payload, crc
        f[n++] = b;
        while (n >= 2) {                                              // a bad checksum drops one byte, not the good frame behind it
            const int len = f[1]; if ((f[0] != 0xC8 && f[0] != 0xEA && f[0] != 0xEE) || len < 2 || len > 62) { drop(1); continue; }
            if (n < len+2) return;
            if (crcD5(f+2, len-1) != f[len+1]) { drop(1); continue; }
            frame(len, ms); drop(len+2);
        }
    }
    float stick(int i) const { const float v = (int(ch[i-1])-992)/820.f; return v > 1 ? 1 : v < -1 ? -1 : fabsf(v) < RC_DEADBAND ? 0 : v; }
    bool high(int i) const { return ch[i-1] > 1200; }
    bool everSeen() const { return seen; } bool alive(uint32_t ms) const { return seen && ms-at < RC_TIMEOUT && quality > 0; }
private:
    void drop(int k) { memmove(f, f+k, n -= k); }
    void frame(int len, uint32_t ms) {
        if (f[2] == 0x16 && len == 24) { uint32_t bits = 0; int have = 0, k = 0; for (int i = 0; i < 22; i++) { bits |= uint32_t(f[3+i]) << have; have += 8; if (have >= 11) { ch[k++] = bits & 0x7FF; bits >>= 11; have -= 11; } } at = ms; seen = true; }
        if (f[2] == 0x14 && len == 12) quality = f[5];                // uplink link quality, %
    }
    uint8_t f[64]; int n = 0; uint16_t ch[16] = {}; uint32_t at = 0; bool seen = false; int quality = 100;
};
inline int batteryFrame(uint8_t* f, float mv) {                       // shows the pack voltage on the radio
    const uint16_t v = uint16_t(mv/100); const float p = (mv/4-3300)/9; const uint8_t pct = p < 0 ? 0 : p > 100 ? 100 : uint8_t(p); const uint8_t b[11] = {0xC8, 10, 0x08, uint8_t(v >> 8), uint8_t(v), 0, 0, 0, 0, 0, pct};
    memcpy(f, b, 11); f[11] = crcD5(f+2, 9); return 12;
}
// ---- control
struct Out { float left, right; bool enable; };                       // mm/s now, and whether the drivers may be on
class Core {
public:
    void feed(char c, uint32_t ms) {
        if (c == '\n' || c == '\r') { buf[n] = 0; if (n && !over) line(ms); n = 0; over = false; }
        else if (n < int(sizeof buf)-1) buf[n++] = c; else over = true;
    }
    void feedRadio(uint8_t b, uint32_t ms) { rc.feed(b, ms); }
    float battery() const { return vb; }
    // enableLineHigh: the EN net after the STOP button, read while we hold our side low. High means the button is open.
    Out tick(uint32_t ms, float dt, float battery_mv, bool enableLineHigh, bool driversOk) {
        if (!seen) { vb = battery_mv; seen = true; } vb += (battery_mv-vb)*0.02f; if (dt > 0.05f) dt = 0.05f;
        if (vb < V_EMPTY && vb > V_USB) { if (!low) { low = true; lowAt = ms; } if (ms-lowAt > EMPTY_DELAY) empty = true; } else low = false;
        silent = !everHost || ms-host > HOST_TIMEOUT; if (silent || empty) tl = tr = 0;
        const bool ok = rc.alive(ms) && rc.high(5); if (!ok) mayArm = mayArm || (rc.alive(ms) && !rc.high(5)); if (!rc.alive(ms)) mayArm = false;      // after a start or a dropout, arm has to be switched off and on again
        rcStop = rc.everSeen() && !(ok && mayArm); manual = rc.everSeen() && !rcStop && !rc.high(6); if (rcStop || empty) tl = tr = 0;
        else if (manual) { const float v = rc.stick(2)*RC_SPEED, t = rc.stick(1)*RC_TURN; tl = v+t; tr = v-t; }
        const bool allowed = driversOk && !empty; pressed = allowed && wasOn && enableLineHigh; fault = !driversOk;
        if (pressed || !allowed) { l = r = 0; tl = tr = 0; } else { l = ramp(l, tl, dt); r = ramp(r, tr, dt); }
        wasOn = allowed; return {fabsf(l) < VMIN ? 0 : l, fabsf(r) < VMIN ? 0 : r, allowed};
    }
    int flags() const { return pressed*STOP_BUTTON | fault*DRIVER_FAULT | (vb > V_USB && vb < V_WARN)*BATTERY_LOW | empty*BATTERY_EMPTY | silent*HOST_SILENT | manual*RC_MANUAL | rcStop*RC_STOP; }
    int report(char* s, size_t m, uint32_t ms, long sl, long sr) const { return snprintf(s, m, "T %lu %ld %ld %d %d\n", (unsigned long)ms, sl, sr, int(vb), flags()); }
    float targetLeft() const { return tl; } float targetRight() const { return tr; }
private:
    static float ramp(float v, float t, float dt) { const float s = ACC*dt; return fabsf(t-v) <= s ? t : v+(t > v ? s : -s); }
    void line(uint32_t ms) {
        if (!strcmp(buf, "S")) { tl = tr = 0; return; }
        if (buf[0] != 'V' || buf[1] != ' ') return;
        char *e, *f; const float a = strtof(buf+2, &e); if (e == buf+2) return; const float b = strtof(e, &f); if (f == e || *f || !std::isfinite(a) || !std::isfinite(b)) return;
        const float k = fmaxf(fabsf(a), fabsf(b))/VMAX, d = k > 1 ? k : 1; tl = a/d; tr = b/d; host = ms; everHost = true;      // too fast: scale both, keep the curve
    }
    char buf[40]; int n = 0; bool over = false, seen = false, low = false, empty = false, silent = true, everHost = false, pressed = false, fault = false, wasOn = false, manual = false, rcStop = false, mayArm = false; Crsf rc;
    float vb = 0, tl = 0, tr = 0, l = 0, r = 0; uint32_t host = 0, lowAt = 0;
};
}
