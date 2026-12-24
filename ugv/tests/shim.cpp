#include "../firmware/include/rover_core.h"
using namespace rover;
extern "C" {
Core* core_new() { return new Core; } void core_del(Core* c) { delete c; }
void core_feed(Core* c, const char* s, uint32_t ms) { while (*s) c->feed(*s++, ms); }
int core_tick(Core* c, uint32_t ms, float dt, float mv, int high, int ok, float* v) { Out o = c->tick(ms, dt, mv, high, ok); v[0] = o.left; v[1] = o.right; return o.enable; }
int core_flags(Core* c) { return c->flags(); } void core_target(Core* c, float* v) { v[0] = c->targetLeft(); v[1] = c->targetRight(); }
int core_report(Core* c, char* s, int n, uint32_t ms, long a, long b) { return c->report(s, n, ms, a, b); }
void frame_write(uint8_t* f, int a, int r, uint32_t v) { writeFrame(f, a, r, v); } void frame_read(uint8_t* f, int a, int r) { readFrame(f, a, r); }
int frame_parse(const uint8_t* r, int n, int reg, uint32_t* v) { return parseReply(r, n, reg, *v); } int crc(const uint8_t* b, int n) { return crc8(b, n); }
uint32_t conf(int i, int* reg) { Reg r = config(i); *reg = r.reg; return r.val; } float steps_per_mm() { return STEPS_PER_MM; } int scale(float a) { return currentScale(a); }
void core_radio(Core* c, const uint8_t* b, int n, uint32_t ms) { while (n--) c->feedRadio(*b++, ms); } int crc_d5(const uint8_t* b, int n) { return crcD5(b, n); } int battery_frame(uint8_t* f, float mv) { return batteryFrame(f, mv); }
}
