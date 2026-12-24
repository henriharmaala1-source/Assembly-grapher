// Mini UGV motor controller: all decisions, no hardware. Compiles on a PC (tests/) and on the ESP32.
//   Host -> board:  V <left mm/s> <right mm/s>  |  S (stop)
//   Board -> host:  T <ms> <left steps> <right steps> <battery mV> <flags>     20 times a second
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
namespace rover {
constexpr float MICRO = 16, GEAR = 2, WHEEL_MM = 100;                 // microsteps; 40-tooth wheel pulley on a 20-tooth motor pulley
constexpr float STEPS_PER_MM = 200*MICRO*GEAR/(3.14159265f*WHEEL_MM);
constexpr float VMAX = 1000, ACC = 800;                               // mm/s, mm/s^2
constexpr float VMIN = 5;                                             // below this the wheels stand still
constexpr uint32_t HOST_TIMEOUT = 300, EMPTY_DELAY = 3000;            // ms
constexpr float V_WARN = 14000, V_EMPTY = 13200, V_USB = 6000;        // mV for 4S: 3.5 and 3.3 V per cell; under 6 V there is only USB power
constexpr float IRUN_A = 1.38f, IHOLD_A = 0.6f, RSENSE = 0.11f;       // A rms; use 1.0 / 0.5 for 40 mm motors
enum Flag { STOP_BUTTON = 1, DRIVER_FAULT = 2, BATTERY_LOW = 4, BATTERY_EMPTY = 8, HOST_SILENT = 16 };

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
// ---- control
struct Out { float left, right; bool enable; };                       // mm/s now, and whether the drivers may be on
class Core {
public:
    void feed(char c, uint32_t ms) {
        if (c == '\n' || c == '\r') { buf[n] = 0; if (n && !over) line(ms); n = 0; over = false; }
        else if (n < int(sizeof buf)-1) buf[n++] = c; else over = true;
    }
    // enableLineHigh: the EN net after the STOP button, read while we hold our side low. High means the button is open.
    Out tick(uint32_t ms, float dt, float battery_mv, bool enableLineHigh, bool driversOk) {
        if (!seen) { vb = battery_mv; seen = true; } vb += (battery_mv-vb)*0.02f; if (dt > 0.05f) dt = 0.05f;
        if (vb < V_EMPTY && vb > V_USB) { if (!low) { low = true; lowAt = ms; } if (ms-lowAt > EMPTY_DELAY) empty = true; } else low = false;
        silent = !everHost || ms-host > HOST_TIMEOUT; if (silent || empty) tl = tr = 0;
        const bool allowed = driversOk && !empty; pressed = allowed && wasOn && enableLineHigh; fault = !driversOk;
        if (pressed || !allowed) { l = r = 0; tl = tr = 0; } else { l = ramp(l, tl, dt); r = ramp(r, tr, dt); }
        wasOn = allowed; return {fabsf(l) < VMIN ? 0 : l, fabsf(r) < VMIN ? 0 : r, allowed};
    }
    int flags() const { return pressed*STOP_BUTTON | fault*DRIVER_FAULT | (vb > V_USB && vb < V_WARN)*BATTERY_LOW | empty*BATTERY_EMPTY | silent*HOST_SILENT; }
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
    char buf[40]; int n = 0; bool over = false, seen = false, low = false, empty = false, silent = true, everHost = false, pressed = false, fault = false, wasOn = false;
    float vb = 0, tl = 0, tr = 0, l = 0, r = 0; uint32_t host = 0, lowAt = 0;
};
}
