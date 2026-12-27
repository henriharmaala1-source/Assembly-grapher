// THE LIVE D435i PATH, against a stand-in librealsense (fake_realsense.cpp)
// that delivers frames the way the real pipeline does. The path had never been
// run without a camera, and its IMU was read one sample per depth frame: at 15
// fps the attitude the map is built on stood still while the aircraft pitched.
//
//   attitude     a 12 deg braking pitch is followed, at 15 and at 30 fps
//   yaw          turning with the nose 10 deg down invents no roll
//   unplugged    the camera is restarted, strobe and all, and frames return
//   old SDK      (KESTREL_FAKE_OLD) no callback: the IMU is not used at all
//   leaks        every frame the SDK handed over is given back
#include <dlfcn.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "frame_source.hpp"
#include "realsense_dyn.hpp"

static int fails = 0;
static void check(const char* what, bool ok, const std::string& got = "") {
    std::printf("  %-66s %s  %s\n", what, ok ? "ok  " : "FAIL", got.c_str());
    if (!ok) ++fails;
}

int main() {
    std::string err;
    if (!rsdyn::load(&err)) { std::printf("the stand-in library did not load: %s\n", err.c_str()); return 1; }
    void* h = dlopen(rsdyn::libraryPath().c_str(), RTLD_NOW);
    auto set = reinterpret_cast<void (*)(double, double, double, double)>(dlsym(h, "fake_set"));
    auto unplug = reinterpret_cast<void (*)(int)>(dlsym(h, "fake_unplug"));
    auto starts = reinterpret_cast<int (*)()>(dlsym(h, "fake_starts"));
    auto live = reinterpret_cast<int (*)()>(dlsym(h, "fake_live"));
    auto strobe = reinterpret_cast<int (*)()>(dlsym(h, "fake_strobe"));
    auto pitch = reinterpret_cast<double (*)(double)>(dlsym(h, "fake_pitch"));
    if (!set || !unplug || !starts || !live || !strobe || !pitch) { std::printf("not the stand-in library\n"); return 1; }
    cv::Mat d;
    sim::PoseHint hint;

    if (std::getenv("KESTREL_FAKE_OLD")) {
        set(12, 0, 0, 15);
        auto s = sim::makeLiveSource(32, 24, 15, true, &err);
        int n = 0, att = 0;
        for (int i = 0; s && i < 40; ++i) if (s->next(d, hint)) { ++n; att += hint.valid; }
        check("an SDK without the callback: depth, and no pretended attitude", n == 40 && att == 0,
              std::to_string(n) + " frames, " + std::to_string(att) + " with an attitude");
        return fails ? 1 : 0;
    }

    for (double fps : {15.0, 30.0}) {
        set(12, 0, 0, fps);
        double sum = 0, worst = 0;
        int n = 0;
        {
            auto s = sim::makeLiveSource(32, 24, int(fps), true, &err);
            if (!s) { check("the live source starts", false, err); return 1; }
            for (int i = 0; i < int(14 * fps); ++i) {
                if (!s->next(d, hint) || !hint.valid) continue;
                const double e = std::fabs(double(hint.pose.pitchDeg) - pitch(s->depthTimeS() * 1e3));
                sum += e * e; worst = std::max(worst, e); ++n;
            }
        }
        char b[96];
        std::snprintf(b, sizeof b, "%.0f fps: rms %.2f, worst %.2f deg over %d frames", fps,
                      std::sqrt(sum / std::max(1, n)), worst, n);
        check("a 12 deg braking pitch is followed", n > int(12 * fps) && worst < 1.0, b);
    }
    {
        set(0, -10, 40, 30);                 // nose 10 deg down, SCAN at 40 deg/s
        double worst = 0, yaw0 = -1, turned = 0, last = 0, t0 = 0, t1 = 0;
        auto s = sim::makeLiveSource(32, 24, 30, true, &err);
        for (int i = 0; s && i < 30 * 18; ++i) {
            if (!s->next(d, hint) || !hint.valid) continue;
            worst = std::max(worst, std::fabs(double(hint.pose.rollDeg)));
            if (s->depthTimeS() < 2.5) continue;
            if (yaw0 < 0) { yaw0 = last = hint.pose.yawDeg; t0 = s->depthTimeS(); }
            double dy = hint.pose.yawDeg - last;
            while (dy < -180) dy += 360;
            turned += dy; last = hint.pose.yawDeg; t1 = s->depthTimeS();
        }
        char b[96];
        std::snprintf(b, sizeof b, "roll at most %.2f deg; %.0f deg turned of %.0f", worst, turned, 40 * (t1 - t0));
        check("turning with the nose down invents no roll, and loses no yaw",
              worst < 1.0 && std::fabs(turned - 40 * (t1 - t0)) < 0.02 * 40 * (t1 - t0) + 1.0, b);
    }
    {
        set(0, 0, 0, 30);
        auto s = sim::makeLiveSource(32, 24, 30, true, &err, /*strobe=*/true);
        for (int i = 0; s && i < 5; ++i) s->next(d, hint);
        const int s0 = starts();
        check("the emitter strobes when asked to", strobe() == 1);
        unplug(1);
        int lost = 0;
        for (int i = 0; i < 2; ++i) lost += !s->next(d, hint);
        unplug(0);
        bool back = false;
        for (int i = 0; i < 80 && !back; ++i) back = s->next(d, hint);
        check("unplugged and back: it is restarted and delivers again", lost == 2 && back && starts() > s0,
              std::to_string(starts() - s0) + " restart");
        check("with the strobe on again", strobe() == 1);
    }
    check("no frame is kept or lost", live() == 0, std::to_string(live()) + " outstanding");
    std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return fails ? 1 : 0;
}
