// THE FLY LOOP'S SEAMS, with the camera failing. What main.cpp does each pass
// is assembled here from the same pieces (FpvCamera, vehicleFromTelemetry,
// ModeManager, orderFc, FcLink), against a flight controller that records what
// it is told:
//
//   failsafe     a dead FPV camera does not cancel a return or a landing
//   pilot        in FLY nothing is sent, camera or no camera
//   camera       missing, lost and back again; next() never blocks past its time
//   height       a script's `climb` is above HOME, at a field 300 m up
//   sensor       a module with its own camera runs without the FPV one, and
//                an exception in it does not end the program
//   pool         OpenCV's workers do not take the fly loop's priority
#include <atomic>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <vector>

#include "cv_pool.hpp"
#include "fpv_camera.hpp"
#include "mission_compile.hpp"
#include "modes.hpp"
#include "realtime.hpp"
#include "sensor_thread.hpp"
#include "vehicle_state.hpp"

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

static int fails = 0;
static void check(const char* what, bool ok, const std::string& got = "") {
    std::printf("  %-66s %s  %s\n", what, ok ? "ok  " : "FAIL", got.c_str());
    if (!ok) ++fails;
}
static void ms(int n) { std::this_thread::sleep_for(std::chrono::milliseconds(n)); }

namespace {

struct RecordingFc : IFlightController {
    std::mutex m;
    FcTelemetry tel;
    std::vector<FcMode> modes;
    std::atomic<int> controls{0};
    const char* name() const override { return "recording"; }
    bool connect(const std::string&, int) override { return true; }
    void disconnect() override {}
    bool linkUp() const override { return true; }
    void tick() override {}
    bool poll(FcTelemetry& t) override { std::lock_guard<std::mutex> lk(m); t = tel; return true; }
    bool sendControl(const ControlCmd&) override { ++controls; return true; }
    bool setMode(FcMode x) override { std::lock_guard<std::mutex> lk(m); modes.push_back(x); return true; }
    std::vector<FcMode> asked() { std::lock_guard<std::mutex> lk(m); return modes; }
};

// A camera that can be unplugged.
struct FakeCapture : FpvCamera::Capture {
    std::atomic<bool>& plugged;
    explicit FakeCapture(std::atomic<bool>& p) : plugged(p) {}
    bool open() override { return plugged; }
    bool read(cv::Mat& out) override {
        ms(10);
        if (!plugged) return false;
        out.create(48, 64, CV_8UC3);
        return true;
    }
    void close() override {}
};

// main.cpp's loop, without the parts that need a camera's picture.
struct Rig {
    std::atomic<bool> plugged{true};
    FpvCamera cam{std::make_unique<FakeCapture>(plugged), 0.05};
    RecordingFc* fc = new RecordingFc;
    FcLink link{std::unique_ptr<IFlightController>(fc)};
    Controller ctl;
    ModeManager modes;
    WorldModel wm;
    long frames = 0, passes = 0;
    Rig() {
        fc->tel.linkUp = fc->tel.armed = true;
        fc->tel.battPct = 1.f;
        register_standard_modes(modes);
        cam.start();
        link.start();
    }
    void run(double s) {
        const double t0 = monoNowS();
        double tPrev = t0;
        cv::Mat frame;
        while (monoNowS() - t0 < s) {
            if (cam.next(frame, 0.03)) ++frames;
            ++passes;
            const double now = monoNowS();
            ControlCtx c; c.controller = &ctl; c.frameW = 640; c.frameH = 480; c.dt = float(now - tPrev);
            tPrev = now;
            const FcTelemetry t = link.telemetry();
            bool rth = false, land = false;
            ControlCmd cmd;
            wm.with([&](WorldState& w) {
                w.tickMonoS = now;
                vehicleFromTelemetry(t, now, w);
                cmd = modes.tick(w, c, rth);
                land = w.fcRequest == WorldState::FcRequest::LAND;
            });
            orderFc(link, cmd, rth, land, /*allowControl=*/true);
        }
    }
    void battery(float pct) { std::lock_guard<std::mutex> lk(fc->m); fc->tel.battPct = pct; }
};

}  // namespace

int main() {
    std::printf("the fly loop, with the camera failing\n");

    {   // A RETURN HOME OUTLIVES THE CAMERA
        Rig r;
        r.battery(0.05f);
        r.run(2.4);                                    // 2 s of low battery before it trips
        const std::vector<FcMode> before = r.fc->asked();
        r.plugged = false;
        r.run(0.6);
        const long passes0 = r.passes;
        r.run(0.4);
        const std::vector<FcMode> after = r.fc->asked();
        check("a low battery asks for the FC's return",
              before.size() == 1 && before[0] == FcMode::RTL);
        check("the FPV camera dying does not cancel it", after.size() == 1,
              std::to_string(after.size()) + " mode requests in all");
        check("and the loop keeps its pace with no camera", r.passes - passes0 >= 8,
              std::to_string(r.passes - passes0) + " passes in 0.4 s");
    }
    {   // THE PILOT KEEPS THE STICKS
        Rig r;
        r.wm.with([&](WorldState& s) { r.modes.select("FLY", s); });
        r.run(0.3);
        const int withCam = r.fc->controls;
        r.plugged = false;
        r.run(0.5);
        check("in FLY nothing is sent, with a camera or without one", withCam == 0 && r.fc->controls == 0,
              std::to_string(int(r.fc->controls)) + " control frames");
        r.wm.with([&](WorldState& s) { r.modes.select("HOLD", s); });
        r.run(0.3);
        check("and a mode change still takes effect with the camera gone", r.fc->controls > 5,
              std::to_string(int(r.fc->controls)) + " control frames in HOLD");
    }
    {   // THE CAMERA ITSELF
        std::atomic<bool> plugged{false};
        FpvCamera cam(std::make_unique<FakeCapture>(plugged), 0.05);
        cam.start();
        cv::Mat f;
        const double t0 = monoNowS();
        const bool none = !cam.next(f, 0.05);
        const double took = monoNowS() - t0;
        check("no camera at start: next() says so and comes back in time", none && took < 0.2,
              std::to_string(int(took * 1e3)) + " ms");
        plugged = true;
        bool got = false;
        for (int i = 0; i < 40 && !got; ++i) got = cam.next(f, 0.05);
        check("it is found when it is plugged in", got && f.cols == 64);
        plugged = false;
        for (int i = 0; i < 40 && cam.up(); ++i) ms(10);
        plugged = true;
        while (cam.next(f, 0.0)) {}
        got = false;
        for (int i = 0; i < 40 && !got; ++i) got = cam.next(f, 0.05);
        check("and again after it was pulled out", got);
        FpvCamera noCam(nullptr);
        noCam.start();
        check("an aircraft without one flies without one", !noCam.next(f, 0.01));
    }
    {   // HEIGHT ABOVE HOME, through the aircraft's own mapping
        kms::CompileResult r = kms::compile("climb 12 m\nland\n", "t.kms");
        ScriptMode m;
        std::string err;
        check("the climb script loads", r.ok && m.load(r.program, &err), err);
        WorldState s;
        m.onEnter(s); s.missionGo = true;
        FcTelemetry t;
        t.linkUp = t.armed = true;
        float h = 5.f, lowest = 5.f;                    // 5 m above a field 300 m above the sea
        for (int i = 0; i < 20 * 30 && !m.finished(); ++i) {
            const double now = 100.0 + i * 0.05;
            t.altM = 300.f + h; t.baroAltM = h; t.baroStampS = now;
            vehicleFromTelemetry(t, now, s);
            s.tickMonoS = now;
            ControlCtx c; c.dt = 0.05f; c.frameW = 640; c.frameH = 480;
            const ControlCmd cmd = m.update(s, c);
            h += cmd.throttle * 1.5f * 0.05f;
            lowest = std::min(lowest, h);
        }
        char b[64]; std::snprintf(b, sizeof b, "at %.1f m, never below %.1f", double(h), double(lowest));
        check("`climb 12 m` at a field 300 m up goes UP to 12 m", std::fabs(h - 12.f) < 0.5f && lowest > 4.9f, b);

        // ...and with no height heard for seconds it neither climbs nor sinks.
        ScriptMode m2; m2.load(r.program, &err);
        m2.onEnter(s); s.missionGo = true;
        t.baroStampS = 0.0;
        vehicleFromTelemetry(t, 200.0, s);
        ControlCtx c; c.dt = 0.05f; c.frameW = 640; c.frameH = 480;
        check("no fresh height: it holds", m2.update(s, c).throttle == 0.f && !m2.finished());
    }
    {   // A MODULE WITH ITS OWN SENSOR
        struct Mod : IPerceptionModule {
            std::atomic<long> n{0};
            const char* name() const override { return "mod"; }
            float costMs() const override { return 1.f; }
            void run(const cv::Mat&, WorldModel&) override { if (++n % 3 == 0) throw std::runtime_error("bad frame"); }
        } mod;
        WorldModel wm;
        SensorThread th;
        th.start(mod, wm);
        ms(300);
        const long n = mod.n;
        th.stop();
        check("its thread runs on its own, and survives an exception", n > 6 && n < 400,
              std::to_string(n) + " passes in 0.3 s");
    }
#if defined(__linux__)
    {   // OPENCV'S WORKERS AND THE REAL-TIME PRIORITY
        startCvPool();
        std::atomic<bool> permitted{false};
        std::thread fly([&] {
            permitted = rt::make_realtime("test", 10, -1);
            cv::parallel_for_(cv::Range(0, 64), [](const cv::Range&) { ms(1); }, 64);
        });
        fly.join();
        std::mutex m;
        std::set<int> policies;
        cv::parallel_for_(cv::Range(0, 64), [&](const cv::Range&) {
            ms(1);
            int p; sched_param sp;
            pthread_getschedparam(pthread_self(), &p, &sp);
            std::lock_guard<std::mutex> lk(m);
            policies.insert(p);
        }, 64);
        if (permitted)
            check("the worker pool stays at normal priority", policies == std::set<int>{SCHED_OTHER});
        else
            std::printf("  (no permission for SCHED_FIFO here: the pool's priority is not checked)\n");
    }
#endif
    std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return fails ? 1 : 0;
}
