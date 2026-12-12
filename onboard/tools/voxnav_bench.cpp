// voxnav_bench -- where the aircraft's per-frame time goes, and a fingerprint
// of everything it decided, so an optimisation can be shown to change the
// time and nothing else.
//
//   voxnav_bench [town|woodland|gallery] [stops] [--no-vio] [--serial] [--level]
//                [--width W] [--cache FILE]   (rendered frames saved / replayed:
//                                              the world is still built)
//
// The REAL VoxelNavModule (onboard/src/voxel_nav.cpp) at the aircraft's
// settings -- 848x480 stereo depth, 87 deg, 5 cm baseline, VIO on the IR --
// fed a scripted flight through one of the simulated worlds: at each stop a
// SCAN of twelve headings, five frames on each (THINK: the map is built and
// the planner runs), then a 2.5 m leg in fifteen moving frames (only the
// obstacle ring and the VIO run). Every depth and IR frame is rendered BEFORE
// the clock starts and replayed, so only onboard work is timed.
//
// THE AIRCRAFT WOBBLES. A hovering multirotor holds attitude to a few tenths
// of a degree, never exactly, and the camera's IMU reports every bit of it --
// so the roll and pitch the module is handed differ on every frame. Anything
// cached on attitude (BearingField's pixel->bin table) is rebuilt per frame in
// the air and never with a perfectly level script, which is what this bench
// first ran and what hid that cost. Each frame is rendered, and reported, at
// a small deterministic roll and pitch (+-0.4 deg); --level for exactly zero.
//
// Prints each stage's mean / p95 / max ms (perf_stats.hpp, the same numbers
// `kestrel --perf` prints on the Pi) and the whole run() per frame, and a
// 64-bit FNV-1a hash over every published output on every frame: the
// planner's bearing, free length, leg, the 72 obstacle distances, the VIO
// pose. Same hash before and after a change = the same decisions, bit for bit.
#include "perf_stats.hpp"
#include "voxel_nav.hpp"
#include "world_model.hpp"

#include "depth_camera.hpp"
#include "frame_source.hpp"
#include "voxel_world.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

struct Frame { cv::Mat depth, ir; sim::CamPose pose; bool still; };

class ReplaySource : public sim::FrameSource {
public:
    ReplaySource(const sim::CamParams& p, const std::vector<Frame>& f) : cam_(p), f_(f) {}
    const char* name() const override { return "replay"; }
    bool ok() const override { return true; }
    const sim::CamParams& params() const override { return cam_.params(); }
    const sim::DepthCamera& camera() const override { return cam_; }
    bool next(cv::Mat& depth, sim::PoseHint& hint) override {
        if (i_ >= f_.size()) return false;
        const Frame& fr = f_[i_++];
        depth = fr.depth;
        hint.valid = true;
        hint.attitudeOnly = true;
        hint.pose = sim::CamPose{};
        hint.pose.rollDeg = fr.pose.rollDeg;
        hint.pose.pitchDeg = fr.pose.pitchDeg;
        hint.pose.yawDeg = fr.pose.yawDeg;
        cur_ = &fr;
        return true;
    }
    bool intensity(cv::Mat& out) const override {
        if (!cur_) return false;
        out = cur_->ir;
        return true;
    }
    double intensityTimeS() const override { return double(i_) / 30.0; }
private:
    sim::DepthCamera cam_;
    const std::vector<Frame>& f_;
    size_t i_ = 0;
    const Frame* cur_ = nullptr;
};

struct Fnv {
    uint64_t h = 1469598103934665603ull;
    void bytes(const void* p, size_t n) {
        const auto* b = static_cast<const unsigned char*>(p);
        for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= 1099511628211ull; }
    }
    void f(float v) { bytes(&v, sizeof v); }
    void i(int v) { bytes(&v, sizeof v); }
};

double nowMs() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

int main(int argc, char** argv) {
    std::string world = "town";
    int stops = 4, width = 848;
    bool vio = true, serial = false, level = false;
    float tableTol = 0.f;
    unsigned seedArg = 0;
    std::string traceFile;
    std::string cacheFile;
    for (int a = 1; a < argc; ++a) {
        if (!std::strcmp(argv[a], "--no-vio")) vio = false;
        else if (!std::strcmp(argv[a], "--serial")) serial = true;   // VIO on this thread
        else if (!std::strcmp(argv[a], "--level")) level = true;     // no attitude wobble
        else if (!std::strcmp(argv[a], "--table-tol") && a + 1 < argc) tableTol = float(std::atof(argv[++a]));
        else if (!std::strcmp(argv[a], "--seed") && a + 1 < argc) seedArg = unsigned(std::atoi(argv[++a]));
        else if (!std::strcmp(argv[a], "--trace") && a + 1 < argc) traceFile = argv[++a];
        else if (!std::strcmp(argv[a], "--cache") && a + 1 < argc) cacheFile = argv[++a];
        else if (!std::strcmp(argv[a], "--width") && a + 1 < argc) width = std::atoi(argv[++a]);
        else if (argv[a][0] >= '0' && argv[a][0] <= '9') stops = std::atoi(argv[a]);
        else world = argv[a];
    }
    const int height = width * 480 / 848;

    // The world and where to fly in it.
    sim::VoxelWorld w;
    float sx = 0, sy = 0, sz = 0, heading = 0;
    if (world == "town" || world == "woodland") {
        sim::WorldSpawn sp;
        if (world == "town") { sim::TownParams p; p.seed = seedArg ? seedArg : 3; sim::genTown(w, p, &sp); }
        else { sim::WoodlandParams p; p.seed = seedArg ? seedArg : 5; sim::genWoodland(w, p, &sp); }
        sx = sp.sx; sy = sp.sy; sz = sp.sGround + 1.6f;
        heading = std::atan2(sp.gx - sp.sx, sp.gy - sp.sy) * 180.f / 3.14159265f;
    } else {
        sim::GalleryParams g; g.cell = 0.25f; g.seed = 101; g.sizeM = 160.f; g.pitchM = 11.f;
        float gx, gy;
        sim::genGallery(w, g, &sx, &sy, &gx, &gy);
        sz = g.latticeM + 1.5f;
    }

    sim::CamParams cp;
    cp.width = width; cp.height = height; cp.hfovDeg = 87.f; cp.baselineM = 0.05f; cp.irBandLimit = true;
    const sim::DepthCamera cam(cp);

    // The script, rendered up front.
    std::vector<Frame> frames;
    const double r0 = nowMs();
    float x = sx, y = sy;
    auto wobble = [&](Frame& f) {
        if (level) return;
        const float i = float(frames.size());
        f.pose.rollDeg = 0.4f * std::sin(0.71f * i);
        f.pose.pitchDeg = 0.4f * std::sin(0.53f * i + 1.f);
    };
    for (int s = 0; s < stops; ++s) {
        for (int k = 0; k < 12; ++k)
            for (int h = 0; h < 5; ++h) {
                Frame f;
                f.pose.e = x; f.pose.n = y; f.pose.u = sz; f.pose.yawDeg = heading + 30.f * float(k);
                f.still = true;
                wobble(f);
                frames.push_back(f);
            }
        for (int m = 1; m <= 15; ++m) {
            Frame f;
            const float t = 2.5f * float(m) / 15.f;
            f.pose.e = x + t * std::sin(heading * 3.14159265f / 180.f);
            f.pose.n = y + t * std::cos(heading * 3.14159265f / 180.f);
            f.pose.u = sz; f.pose.yawDeg = heading;
            f.still = false;
            wobble(f);
            frames.push_back(f);
        }
        x += 2.5f * std::sin(heading * 3.14159265f / 180.f);
        y += 2.5f * std::cos(heading * 3.14159265f / 180.f);
    }
    const int tag = int(level) | (seedArg ? int((seedArg & 0xFFFF) << 8) | ((world == "woodland" ? 2 : 1) << 24) : 0);
    // A FRAME CACHE (--cache FILE): rendering is most of a run, and a
    // profiler should see the module, not the renderer.
    bool loaded = false;
    if (!cacheFile.empty()) {
        // Header: what was rendered. A cache from another script is re-rendered.
        // (With --seed the world and its seed are in it too; without, the
        // original layout, so caches made before still load.)
        std::ifstream in(cacheFile, std::ios::binary);
        size_t n = 0;
        int hdr[4] = {0, 0, 0, 0};
        if (in.read(reinterpret_cast<char*>(&n), sizeof n) && in.read(reinterpret_cast<char*>(hdr), sizeof hdr) &&
            n == frames.size() && hdr[0] == 0x56584231 && hdr[1] == width && hdr[2] == height && hdr[3] == tag) {
            for (Frame& f : frames) {
                f.depth.create(height, width, CV_32F);
                f.ir.create(height, width, CV_8U);
                in.read(reinterpret_cast<char*>(f.depth.data), std::streamsize(f.depth.total() * 4));
                in.read(reinterpret_cast<char*>(f.ir.data), std::streamsize(f.ir.total()));
            }
            loaded = bool(in);
        }
    }
    if (!loaded) {
        for (Frame& f : frames) {
            f.depth = cam.renderStereo(w, f.pose);
            f.ir = cam.renderIR(w, f.pose);
        }
        if (!cacheFile.empty()) {
            std::ofstream out(cacheFile, std::ios::binary);
            const size_t n = frames.size();
            const int hdr[4] = {0x56584231, width, height, tag};
            out.write(reinterpret_cast<const char*>(&n), sizeof n);
            out.write(reinterpret_cast<const char*>(hdr), sizeof hdr);
            for (const Frame& f : frames) {
                out.write(reinterpret_cast<const char*>(f.depth.data), std::streamsize(f.depth.total() * 4));
                out.write(reinterpret_cast<const char*>(f.ir.data), std::streamsize(f.ir.total()));
            }
        }
    }
    std::printf("voxnav_bench: %s, %dx%d, %zu frames (%d stops), %s, VIO %s; %s in %.1f s (not timed)\n",
                world.c_str(), width, height, frames.size(), stops, level ? "level" : "wobbling",
                !vio ? "off" : serial ? "on (serial)" : "on (own thread)",
                loaded ? "loaded from the cache" : "rendered", (nowMs() - r0) / 1e3);

    // The aircraft's module, as FlightShow configures it.
    VoxelNavModule::Params vp;
    vp.vio = vio;
    vp.parallelVio = !serial;
    vp.nav.bearingTableTolDeg = tableTol;
    vp.emitter = sim::EmitterMode::Off;
    auto* src = new ReplaySource(cp, frames);
    VoxelNavModule mod(std::unique_ptr<sim::FrameSource>(src), vp);
    WorldModel wm;

    perf().enable(true);
    perf().reset();
    Fnv fp;
    // --trace: what the aircraft DECIDED on each frame, for comparing two
    // configurations by their decisions rather than by a hash.
    std::FILE* tr = traceFile.empty() ? nullptr : std::fopen(traceFile.c_str(), "w");
    if (tr) std::fprintf(tr, "frame,valid,blocked,bearing,el,speed,free,leg_bearing,leg_free\n");
    std::vector<double> ms;
    ms.reserve(frames.size());
    const double t0 = nowMs();
    for (size_t i = 0; i < frames.size(); ++i) {
        const Frame& f = frames[i];
        wm.with([&](WorldState& s) {
            s.missionActive = true;
            s.missionPhase = f.still ? "THINK" : "MOVE";
            s.vehGroundspeed = f.still ? 0.f : 1.0f;
            s.vehYawDeg = f.pose.yawDeg;
            s.vehRollDeg = f.pose.rollDeg; s.vehPitchDeg = f.pose.pitchDeg;
        });
        const double a = nowMs();
        mod.run(cv::Mat(), wm);
        ms.push_back(nowMs() - a);
        const WorldState s = wm.snapshot();
        fp.i(s.voxValid); fp.i(s.voxBlocked);
        fp.f(s.voxBearingDeg); fp.f(s.voxElDeg); fp.f(s.voxSpeed); fp.f(s.voxFreeM); fp.f(s.voxOpenM);
        fp.f(s.voxLegFreeM); fp.f(s.voxLegBearingDeg); fp.f(s.voxLegFarM); fp.i(s.voxFrames);
        for (int b = 0; b < s.voxProxN; ++b) fp.f(s.voxProx[b]);
        fp.i(s.vioValid); fp.f(s.vioPe); fp.f(s.vioPn); fp.f(s.vioPu); fp.f(s.vioYawDeg); fp.i(s.vioTracked);
        if (tr)
            std::fprintf(tr, "%zu,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", i, int(s.voxValid), int(s.voxBlocked),
                         double(s.voxBearingDeg), double(s.voxElDeg), double(s.voxSpeed), double(s.voxFreeM),
                         double(s.voxLegBearingDeg), double(s.voxLegFreeM));
    }
    if (tr) std::fclose(tr);
    const double total = nowMs() - t0;

    std::vector<double> sorted = ms;
    std::sort(sorted.begin(), sorted.end());
    double sum = 0; for (double v : ms) sum += v;
    std::printf("\n%-14s %6s %9s %9s %9s\n", "stage", "n", "mean ms", "p95 ms", "max ms");
    for (const PerfStats::Row& r : perf().rows(total / 1e3))
        std::printf("%-14s %6ld %9.2f %9.2f %9.2f\n", r.name.c_str(), r.n, r.mean, r.p95, r.max);
    std::printf("%-14s %6zu %9.2f %9.2f %9.2f\n", "run() total", ms.size(), sum / double(ms.size()),
                sorted[size_t(0.95 * double(sorted.size() - 1))], sorted.back());
    std::printf("\nfingerprint %016llx  (every published output, every frame)\n", (unsigned long long)fp.h);
    std::printf("bearing table built %ld times (tolerance %.2f deg)\n", mod.pipeline().field().tableRebuilds(),
                double(tableTol));
    return 0;
}
