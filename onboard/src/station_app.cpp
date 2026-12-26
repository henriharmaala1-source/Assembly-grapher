#include "station_app.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <opencv2/videoio.hpp>

#include "attitude_history.hpp"   // navcore
#include "frame_source.hpp"
#include "nav_pipeline.hpp"

#include "config.hpp"
#include "fpv_camera.hpp"
#include "mavlink_backend.hpp"
#include "station_feed.hpp"
#include "world_model.hpp"        // monoNowS

namespace station {
namespace {
constexpr double kDeg = 0.017453292519943295;

// THE DOWNWARD CAMERA. A path is the safe name with a D435i aboard, which has several
// /dev/video* of its own. A camera on the Pi's CSI port comes through GStreamer:
//   gst:libcamerasrc ! video/x-raw,format=GRAY8,width=1280,height=800,framerate=60/1 ! appsink drop=true max-buffers=1
struct DownCapture : FpvCamera::Capture {
    Settings s;
    cv::VideoCapture cap;
    explicit DownCapture(const Settings& q) : s(q) {}
    bool open() override {
        if (s.camera.rfind("gst:", 0) == 0) return cap.open(s.camera.substr(4), cv::CAP_GSTREAMER);
        const bool index = s.camera.find_first_not_of("0123456789") == std::string::npos;
        if (index) cap.open(std::atoi(s.camera.c_str()), cv::CAP_V4L2);
        else       cap.open(s.camera, cv::CAP_V4L2);
        if (!cap.isOpened()) return false;
        cap.set(cv::CAP_PROP_FRAME_WIDTH, s.lens.w);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, s.lens.h);
        cap.set(cv::CAP_PROP_FPS, s.camFps);
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
        return true;
    }
    bool read(cv::Mat& out) override { return cap.read(out); }
    void close() override { cap.release(); }
};

// WHAT IS AHEAD: the D435i's depth to a ring of distances, on its own thread (it blocks
// on the camera). A camera that is missing is looked for again; the trip goes on without.
class AheadEye {
public:
    ~AheadEye() { stop(); }
    void start(int w, int h, int fps) {
        if (run_.exchange(true)) return;
        thr_ = std::thread([this, w, h, fps] { loop_(w, h, fps); });
    }
    void stop() { run_.store(false); if (thr_.joinable()) thr_.join(); }
    // The newest ring not handed out before.
    bool take(std::vector<float>& ring) {
        std::lock_guard<std::mutex> lk(m_);
        if (!fresh_) return false;
        ring.swap(ring_);
        fresh_ = false;
        return true;
    }
    long frames() const { return frames_.load(); }

private:
    void loop_(int w, int h, int fps) {
        std::unique_ptr<sim::FrameSource> src;
        bool said = false;
        double lastT = -2;
        int bad = 0;
        while (run_.load()) {
            if (!src || !src->ok()) {
                std::string err;
                src = sim::makeLiveSource(w, h, fps, true, &err);
                if (!src || !src->ok()) {
                    if (!said) std::fprintf(stderr, "[station] no forward depth camera (%s): NOTHING LOOKS AHEAD; looking for it every 5 s\n", err.c_str());
                    said = true;
                    for (int i = 0; i < 50 && run_.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    continue;
                }
                std::printf("[station] forward depth camera: %s\n", src->name());
                said = false;
                bad = 0;
            }
            cv::Mat depth;
            sim::PoseHint hint;
            if (!src->next(depth, hint) || depth.empty()) {
                if (++bad > 30) { src.reset(); continue; }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            bad = 0;
            // The same frame again is a camera that has stopped, not a clear view (voxel_nav.cpp).
            const double t = src->depthTimeS();
            if (t >= 0 && t == lastT) continue;
            lastT = t;
            sim::CamPose att;
            if (hint.valid) { att.rollDeg = hint.pose.rollDeg; att.pitchDeg = hint.pose.pitchDeg; }
            std::vector<float> r = sim::obstacleDistanceFromFrame(depth, src->camera(), att, 72, 8.f, 12, 2, 20.f, 0.8f);
            std::lock_guard<std::mutex> lk(m_);
            ring_.swap(r);
            fresh_ = true;
            frames_.fetch_add(1);
        }
    }
    std::thread thr_;
    std::atomic<bool> run_{false};
    std::atomic<long> frames_{0};
    std::mutex m_;
    std::vector<float> ring_;
    bool fresh_ = false;
};

// THE FC'S CLOCK AND THIS ONE. Every message is late by a little and some by a lot, none
// is early: the smallest difference seen is the truest. It creeps up, for two clocks
// that do not run alike.
class FcClock {
public:
    void heard(double fcS, double hereS) {
        const double d = hereS - fcS;
        if (!have_ || fcS < lastFc_ - 1.0) { off_ = d; have_ = true; }           // first, or the FC restarted
        else off_ = std::min(off_ + 2e-4 * std::max(0.0, hereS - lastHere_), d);
        lastFc_ = fcS; lastHere_ = hereS;
    }
    bool known() const { return have_; }
    double fc(double hereS) const { return hereS - off_; }

private:
    bool have_ = false;
    double off_ = 0, lastFc_ = 0, lastHere_ = 0;
};

struct RealLink : StationTrip::Link {
    MavlinkBackend& fc;
    bool send;
    double lastSaid = -1e9;
    FcMode lastMode = FcMode::UNKNOWN;
    RealLink(MavlinkBackend& f, bool s) : fc(f), send(s) {}
    static const char* name(FcMode m) {
        switch (m) {
        case FcMode::OFFBOARD: return "GUIDED"; case FcMode::LAND: return "LAND"; case FcMode::MISSION: return "AUTO";
        case FcMode::BRAKE: return "BRAKE"; case FcMode::ALT_HOLD: return "ALT_HOLD"; default: return "?";
        }
    }
    bool vision(const VisionOdom& v) override { return send && fc.sendVisionOdometry(v); }
    bool mode(FcMode m) override {
        const double now = monoNowS();
        if (m != lastMode || now - lastSaid > 5) {
            std::printf("[station] %s %s\n", send ? "asking ArduPilot for" : "DRY RUN: would ask for", name(m));
            lastMode = m; lastSaid = now;
        }
        return send && fc.setMode(m);
    }
    bool goTo(float n, float e, float d, float yaw) override { return send && fc.sendPositionLocal(n, e, d, yaw); }
    bool lean(const ControlCmd& c) override { return send && fc.sendControl(c); }
    bool landingTarget(float x, float y, float dist) override { return send && fc.sendLandingTarget(x, y, dist); }
};
}  // namespace

Settings settings(Config& c) {
    Settings s;
    s.camera      = c.s("station.camera", s.camera);
    s.camFps      = c.i("station.cam_fps", s.camFps, 10, 240);
    s.camLatencyS = c.d("station.cam_latency_s", s.camLatencyS, 0, 0.3);
    s.lens.w      = c.i("station.cam_width", s.lens.w, 160, 4096);
    s.lens.h      = c.i("station.cam_height", s.lens.h, 120, 4096);
    s.lens.hfovDeg = c.d("station.cam_hfov_deg", s.lens.hfovDeg, 30, 170);
    s.lens.fx     = c.d("station.cam_fx", 0, 0, 1e5);
    s.lens.fy     = c.d("station.cam_fy", 0, 0, 1e5);
    s.lens.cx     = c.d("station.cam_cx", -1, -1, 4096);
    s.lens.cy     = c.d("station.cam_cy", -1, -1, 4096);
    s.lens.fisheye = c.b("station.cam_fisheye", false);
    s.lens.k[0]   = c.d("station.cam_k1", 0, -100, 100);
    s.lens.k[1]   = c.d("station.cam_k2", 0, -100, 100);
    if (s.lens.fisheye) {
        s.lens.k[2] = c.d("station.cam_k3", 0, -100, 100);
        s.lens.k[3] = c.d("station.cam_k4", 0, -100, 100);
    } else {
        s.lens.k[2] = c.d("station.cam_p1", 0, -100, 100);
        s.lens.k[3] = c.d("station.cam_p2", 0, -100, 100);
        s.lens.k[4] = c.d("station.cam_k3", 0, -100, 100);
    }
    s.lens.turnDeg = c.i("station.cam_turn_deg", 0, 0, 270);
    s.trip.lensUpM = c.d("station.lens_up_m", s.trip.lensUpM, 0, 1);
    s.rangeMinM   = c.d("station.range_offset_m", 0, -1, 1);
    s.ahead       = c.b("station.look_ahead", true);
    s.aheadW      = c.i("station.depth_width", s.aheadW, 160, 1280);
    s.aheadH      = c.i("station.depth_height", s.aheadH, 90, 800);
    s.aheadFps    = c.i("station.depth_fps", s.aheadFps, 5, 90);
    s.trip.homeSearch = c.b("station.home_search", true);
    s.trip.lookAhead = s.ahead;
    s.trip.home.homeCharge = c.d("station.home_charge", s.trip.home.homeCharge, 0.05, 0.9);
    s.trip.home.windUse = c.d("station.wind_use", s.trip.home.windUse, 0.2, 1.0);
    s.trip.home.feelS = c.d("station.feel_wind_s", s.trip.home.feelS, 0, 60);
    s.log         = c.s("station.log", "");
    return s;
}

int run(const Settings& s0, MavlinkBackend& fc, bool send, const volatile std::sig_atomic_t& quit) {
    Settings s = s0;
    if (s.lens.turnDeg % 90) {
        std::fprintf(stderr, "[station] station.cam_turn_deg is 0, 90, 180 or 270\n");
        return 1;
    }
    const std::string feedDir = s.camera.rfind("dir:", 0) == 0 ? s.camera.substr(4) : "";
    const bool feed = !feedDir.empty();
    if (s.camera == "none" || s.camera.empty()) {
        std::fprintf(stderr, "[station] no downward camera set (station.camera): it is what this aircraft flies on. Not starting.\n");
        return 1;
    }
    DownLens lens;
    if (feed) { s.lens = DownLens::Params(); s.lens.w = s.lens.outW; s.lens.h = s.lens.outH; }     // the ideal camera's own
    lens.init(s.lens);
    if (lens.hfovDeg() < 80)
        std::fprintf(stderr, "[station] WARNING: the downward lens gives %.0f deg across; the simulator's 100 found its box, this has not been flown\n",
                     lens.hfovDeg());
    std::printf("[station] downward camera %s, %dx%d -> %dx%d, %.0f deg across; %s\n", s.camera.c_str(), s.lens.w, s.lens.h,
                lens.cam().w, lens.cam().h, lens.hfovDeg(), send ? "LIVE: the FC is sent what it asks for" : "DRY RUN: nothing is sent (--allow-control)");

    StationTrip trip;
    s.trip.async = !feed;
    trip.init(lens.cam(), s.trip);
    trip.say = [&](const std::string& what) {
        std::printf("[station] t=%.1f s  %s\n", double(fc.fcTimeMs()) * 1e-3, what.c_str());
        std::fflush(stdout);
        // To the ground station too, but for the running commentary.
        if (send && what.find("looks matched") == std::string::npos && what.rfind("the camera says", 0) != 0) fc.sendStatusText(("KESTREL: " + what).substr(0, 50).c_str());
    };
    RealLink link(fc, send);
    fc.setExpectVision(true);
    fc.requestImu(100);
    fc.requestRange(20);

    std::unique_ptr<FpvCamera> cam;
    AheadEye ahead;
    if (!feed) {
        cam = std::make_unique<FpvCamera>(std::make_unique<DownCapture>(s), 2.0, "DOWNWARD camera");
        cam->start();
        if (s.ahead) ahead.start(s.aheadW, s.aheadH, s.aheadFps);
        else std::printf("[station] station.look_ahead off: nothing looks ahead on the way\n");
    }
    std::FILE* log = s.log.empty() ? nullptr : std::fopen(s.log.c_str(), "a");
    if (!s.log.empty() && !log) std::fprintf(stderr, "[station] cannot write %s\n", s.log.c_str());
    if (log) std::fprintf(log, "t_s,mode,armed,phase,east_m,north_m,up_m,valid,inliers,range_m,range_ok,fc_east,fc_north,wind_use,charge,flown_m,frame_ms\n");

    FcClock clock;
    sim::AttitudeHistory att(2000.0);
    std::vector<MavlinkBackend::ImuSample> imu;
    std::vector<float> ring;
    cv::Mat raw, grey, pending;
    double pendingAt = -1, lastPic = -1, nextFrame = -1, lastSay = monoNowS(), msSum = 0, msMax = 0;
    uint32_t lastFcMs = 0;
    long frames = 0, lastSent = 0, texts = 0, noRange = 0;
    std::string lastPhase;
    while (!quit) {
        fc.tick();
        const double here = monoNowS();
        FcTelemetry tel;
        fc.poll(tel);
        if (fc.fcTextCount() != texts) { texts = fc.fcTextCount(); std::printf("[station] FC: %s\n", fc.fcText().c_str()); }
        if (fc.fcTimeMs() && fc.fcTimeMs() != lastFcMs) {
            if (fc.fcTimeMs() + 1000 < lastFcMs) {      // the FC has restarted: so does everything timed by it
                std::printf("[station] ArduPilot has restarted: beginning again\n");
                att.clear();
                trip.init(lens.cam(), s.trip);
            }
            lastFcMs = fc.fcTimeMs();
            clock.heard(double(lastFcMs) * 1e-3, here);
            att.push(double(lastFcMs), tel.rollDeg, tel.pitchDeg, tel.yawDeg);
        }
        if (!clock.known()) { std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue; }
        // THE FC'S CLOCK is the trip's. (A simulated FC runs slower than the wall's.)
        const double now = feed ? double(lastFcMs) * 1e-3 : clock.fc(here);
        {
            StationTrip::Fc f;
            f.tel = tel;
            f.mode = fc.copterMode();
            float lim = 0.f;
            if (fc.param("ANGLE_MAX", lim)) f.maxLeanDeg = lim / 100.f;      // (4.7's ATC_ANGLE_MAX answers to it)
            if (trip.fc(now, f)) std::printf("[station] a flight begins\n");
        }
        fc.takeImu(imu);
        for (const auto& q : imu) {
            // Specific force, body FRD, by the attitude then -> acceleration over the ground, gravity gone.
            float r, p, y;
            if (att.at(q.tS * 1e3, r, p, y) == sim::AttitudeHistory::EMPTY) continue;
            const double cr = std::cos(r * kDeg), sr = std::sin(r * kDeg), cp = std::cos(p * kDeg), sp = std::sin(p * kDeg),
                         cy = std::cos(y * kDeg), sy = std::sin(y * kDeg);
            const double x = q.acc[0], v = q.acc[1], z = q.acc[2];
            const double aN = cp * cy * x + (sr * sp * cy - cr * sy) * v + (cr * sp * cy + sr * sy) * z;
            const double aE = cp * sy * x + (sr * sp * sy + cr * cy) * v + (cr * sp * sy - sr * cy) * z;
            trip.imuAccel(aE, aN, q.tS);
        }

        StationTrip::Frame f;
        double tPic = now;
        bool due = false;
        FeedFrame ff;
        if (feed) {
            if (!feedWaiting(feedDir)) { std::this_thread::sleep_for(std::chrono::milliseconds(1)); continue; }
            if (readFeed(feedDir, ff)) {
                due = true;
                tPic = ff.t;
                f.grey = ff.grey;
                f.sense.heightM = ff.heightM; f.sense.rangeOk = ff.rangeOk;
                if (!ff.ring.empty()) f.ring = &ff.ring;
            } else feedDone(feedDir);
        } else {
            double at = 0;
            if (cam->next(raw, 0.002, &at)) { cv::swap(raw, pending); pendingAt = at; }
            if (nextFrame < 0) { nextFrame = here; lastPic = here; }
            if (here >= nextFrame) {
                const bool have = pendingAt > lastPic;
                // TEN A SECOND, of the newest. None for a third of a second is a camera that is gone:
                // the trip is told so, at the same rate, or it would fly on on its last word.
                if (have) {
                    lens.rectify(pending, grey);
                    f.grey = grey;
                    lastPic = pendingAt;
                    tPic = clock.fc(pendingAt) - s.camLatencyS;
                    f.stampS = pendingAt - s.camLatencyS;
                    due = true;
                } else if (here - lastPic > 0.35) due = true;
                if (due) nextFrame = std::max(nextFrame + 0.1, here - 0.05);
                f.sense.rangeOk = tel.rangeOk && here - tel.rangeStampS < 0.3;
                if (due && ahead.take(ring)) f.ring = &ring;
            }
        }
        if (!due) continue;
        att.at(tPic * 1e3, f.sense.rollDeg, f.sense.pitchDeg, f.sense.yawDeg);
        if (!feed) f.sense.heightM = (double(tel.rangeM) + s.rangeMinM) * std::cos(f.sense.rollDeg * kDeg) * std::cos(f.sense.pitchDeg * kDeg);
        const double t0 = monoNowS();
        trip.frame(tPic, f, link);
        if (feed) feedDone(feedDir);
        const double ms = 1e3 * (monoNowS() - t0);
        msSum += ms; msMax = std::max(msMax, ms);
        ++frames;
        noRange += !f.sense.rangeOk;
        if (std::string(trip.phase()) != lastPhase) {
            lastPhase = trip.phase();
            std::printf("[station] t=%.1f s  %s\n", tPic, lastPhase.c_str());
        }
        const nav::DownOdometry& o = trip.odometry();
        if (log)
            std::fprintf(log, "%.2f,%u,%d,\"%s\",%.2f,%.2f,%.2f,%d,%d,%.2f,%d,%.2f,%.2f,%.2f,%.3f,%.1f,%.1f\n", tPic, fc.copterMode(), int(tel.armed),
                         trip.phase(), o.e(), o.n(), trip.up(), int(o.valid()), o.inliers(), f.sense.heightM, int(f.sense.rangeOk),
                         double(tel.localE), double(tel.localN), trip.windUse(), double(tel.battPct), trip.flownM(), ms);
        if (here - lastSay >= 10) {
            std::printf("[station] %s: %.1f E %.1f N, %.1f m up, flown %.0f m; %.1f pictures/s, %.0f ms each (%.0f at most), "
                        "%.0f %% without a height; %ld ODOMETRY sent, battery %.0f %%\n", trip.phase(), o.e(), o.n(), trip.up(), trip.flownM(),
                        double(frames - lastSent) / (here - lastSay), msSum / std::max(1L, frames - lastSent), msMax,
                        100.0 * double(noRange) / double(std::max(1L, frames - lastSent)), trip.odometrySent(), 100.0 * double(tel.battPct));
            std::fflush(stdout);
            if (log) std::fflush(log);
            lastSay = here; lastSent = frames; noRange = 0; msSum = msMax = 0;
        }
    }
    if (cam) cam->stop();
    ahead.stop();
    if (log) std::fclose(log);
    fc.disconnect();
    return 0;
}

}  // namespace station
