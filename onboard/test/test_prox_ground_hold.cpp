// ProxGroundHold (prox_ground_hold.hpp): the obstacle ring is "no reading" on
// every bearing until the aircraft is armed AND releaseAltM up, then real and
// LATCHED until disarm -- never blanked again near the ground in flight -- and
// it never touches the ring at all when off.
#include "prox_ground_hold.hpp"

#include <cstdio>

static int fails = 0;
#define CHECK(c, what) do { if (!(c)) { std::printf("FAIL: %s\n", what); ++fails; } } while (0)

static void fill(float* d) { for (int i = 0; i < 72; ++i) d[i] = 0.45f + 0.01f * float(i); }
static bool blank(const float* d) { for (int i = 0; i < 72; ++i) if (d[i] > 0.f) return false; return true; }
static bool intact(const float* d) {
    for (int i = 0; i < 72; ++i) if (d[i] != 0.45f + 0.01f * float(i)) return false;
    return true;
}

int main() {
    float d[72];
    ProxGroundHold off;
    fill(d); CHECK(!off.apply(d, 72, false, 0.f) && intact(d), "off: the ring is untouched");

    ProxGroundHold h;
    h.configure(true, 1.0f);
    fill(d); CHECK(h.apply(d, 72, false, 0.f) && blank(d), "disarmed on the ground: held");
    fill(d); CHECK(h.apply(d, 72, true, 0.4f) && blank(d), "armed, climbing below 1 m: held");
    fill(d); CHECK(!h.apply(d, 72, true, 1.0f) && intact(d), "armed at 1 m: released");
    fill(d); CHECK(!h.apply(d, 72, true, 0.3f) && intact(d), "back below 1 m in flight: STILL released");
    fill(d); CHECK(h.apply(d, 72, false, 0.0f) && blank(d), "disarmed: held again");
    fill(d); CHECK(h.apply(d, 72, true, 0.2f) && blank(d), "re-armed low: held until it climbs");
    std::printf(fails ? "test_prox_ground_hold: %d FAILED\n" : "test_prox_ground_hold: ok\n", fails);
    return fails ? 1 : 0;
}
