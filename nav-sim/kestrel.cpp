// kestrel -- one binary for the three things this project can actually do.
//
//   kestrel                       an interactive menu
//   kestrel track  <frames...>    object lock over video or an image sequence
//   kestrel bench  [--worlds ...] the non-RL path-planner baselines
//   kestrel sim    [args...]      the live voxel sim, in this process
//   kestrel demo   [args...]      the showcase: four panes, four threads
//   kestrel mission check|compile|sim|editor   behaviour scripts for the aircraft
//   kestrel train  [args...]      RL training         (runs python train.py)
//   kestrel gui                   the window (also what a double-click gets)
//   kestrel menu                  the text menu, for a headless box
//
// THIS IS THE ONLY EXECUTABLE THE DEFAULT BUILD PRODUCES. The tracker, the
// planner baselines and the live sim are all compiled in; `sim` calls
// voxelLiveMain() directly rather than starting a second program, so there is
// no second binary to ship, find, or keep in step with this one.
//
// TRAINING IS THE ONE EXCEPTION and it is not a packaging failure. The trainer
// is PyTorch and stable-baselines3 driving the C++ environment through the
// voxelenv extension module. Embedding libpython here would not remove that
// dependency -- it would pin the exe to one interpreter's ABI and turn a
// missing package into a link error instead of a message naming the pip
// command. cmdTrain checks the imports first and then runs python3.
//
// VIDEO IS OPTIONAL, exactly as highgui already is in this tree. A build without
// OpenCV's videoio can still run `track` over an IMAGE SEQUENCE, which is what a
// frame dump or a set of extracted stills gives you. That is not a lesser mode:
// a sequence is deterministic and diffable where a video decode is neither, so
// it is the better thing to regression-test against.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

// Where to send a probe's output so it does not clutter the console.
#ifdef _WIN32
#define NULLDEV "NUL"
#else
#define NULLDEV "/dev/null"
#endif

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#if KESTREL_HAVE_VIDEOIO
#include <opencv2/videoio.hpp>
#endif

#include "flight_show.hpp"
#include "place_world.hpp"
#include "vio_dataset.hpp"
#include "kestrel_demo.hpp"
#include "kestrel_gui.hpp"
#include "kestrel_mission.hpp"
#include "kestrel_sitl.hpp"
#include "kestrel_geoloc.hpp"
#include "kestrel_dock.hpp"
#include "kestrel_gcs.hpp"
#include "kestrel_report.hpp"
#include "kestrel_python.hpp"
#include "lock_tracker_fused.hpp"
#include "rl_env.hpp"

// The live sim is LINKED IN, not spawned: voxel_live.cpp is compiled into this
// binary with VOXEL_LIVE_NO_MAIN so its entry point is an ordinary function.
// That is the difference between one program and a launcher for three.
int voxelLiveMain(int argc, char** argv);

using namespace sim;

namespace {

// ---------------------------------------------------------------------- util
std::string join(const std::vector<std::string>& v, const char* sep) {
    std::string s;
    for (size_t i = 0; i < v.size(); ++i) { if (i) s += sep; s += v[i]; }
    return s;
}

// QUOTE THE ARGUMENTS, NOT JUST THE EXECUTABLE. This quoted the exe and left
// every argument bare, so the first path containing a space was cut in half by
// the shell: a package unzipped to "kestrel-voxel-sim-windows-x64 (1)" -- the
// name a browser gives a second download -- handed python
// "...windows-x64" as the script and it reported "can't find '__main__'
// module", which reads as a broken install rather than a quoting bug.
// Parentheses are separately special to cmd.exe, and "(1)" has those too.
bool needsQuoting(const std::string& a) {
    return a.empty() || a.find_first_of(" \t\"()&|<>^") != std::string::npos;
}

int spawn(const std::string& exe, const std::vector<std::string>& args) {
    std::string cmd = "\"" + exe + "\"";
    for (const std::string& a : args)
        cmd += needsQuoting(a) ? " \"" + a + "\"" : " " + a;
    std::printf("[kestrel] %s\n", cmd.c_str());
    std::fflush(stdout);              // ours first, then the child's, in order
#ifdef _WIN32
    // cmd.exe strips the first and last quote when the line begins with one.
    // Quoting a trailing argument made the line both start and end with a
    // quote, so the fix above would have broken the exe path instead. Wrapping
    // the whole line in one more pair is the documented way round it.
    const std::string line = "\"" + cmd + "\"";
#else
    const std::string& line = cmd;
#endif
    const int rc = std::system(line.c_str());
    // "Not found" is 9009 from cmd.exe and 127 from sh (32512 raw); anything
    // else is the program's own answer, already printed above.
    const bool notFound = rc == 9009 || rc == 127 || rc == 32512;
    if (rc != 0)
        std::fprintf(stderr, notFound ? "[kestrel] '%s' was not found (exit %d): build it first (cmake --build build) "
                                        "or pass its path explicitly.\n"
                                      : "[kestrel] '%s' exited %d: see what it printed above.\n",
                     exe.c_str(), rc);
    return rc;
}

// ------------------------------------------------------------------- tracking
// BGR/gray -> the tracker's plane layout. The tracker is deliberately
// OpenCV-free (it has to run on a Pi and later an MCU), so the conversion lives
// at the caller, which is here.
track::GrayFrame toGray(const cv::Mat& bgr, std::vector<float>& d,
                        std::vector<float>& u, std::vector<float>& v) {
    cv::Mat yuv;
    if (bgr.channels() == 3) cv::cvtColor(bgr, yuv, cv::COLOR_BGR2YUV);
    else                     cv::cvtColor(bgr, yuv, cv::COLOR_GRAY2BGR), 
                             cv::cvtColor(yuv, yuv, cv::COLOR_BGR2YUV);
    const int w = yuv.cols, h = yuv.rows;
    d.resize(size_t(w) * h); u.resize(size_t(w) * h); v.resize(size_t(w) * h);
    for (int y = 0; y < h; ++y) {
        const cv::Vec3b* row = yuv.ptr<cv::Vec3b>(y);
        for (int x = 0; x < w; ++x) {
            const size_t i = size_t(y) * w + x;
            d[i] = float(row[x][0]);
            u[i] = float(row[x][1]) - 128.f;
            v[i] = float(row[x][2]) - 128.f;
        }
    }
    track::GrayFrame f;
    f.w = w; f.h = h; f.d = d.data(); f.cu = u.data(); f.cv = v.data();
    return f;
}

struct Source {
    std::vector<std::string> files;      // image-sequence mode
#if KESTREL_HAVE_VIDEOIO
    cv::VideoCapture cap;
#endif
    bool isVideo = false;
    size_t idx = 0;

    bool next(cv::Mat& out) {
#if KESTREL_HAVE_VIDEOIO
        if (isVideo) return cap.read(out) && !out.empty();
#endif
        while (idx < files.size()) {
            out = cv::imread(files[idx++], cv::IMREAD_COLOR);
            if (!out.empty()) return true;
            std::fprintf(stderr, "[kestrel] skipping unreadable %s\n",
                         files[idx - 1].c_str());
        }
        return false;
    }
};

int cmdTrack(std::vector<std::string> args) {
    Source src;
    float bx = -1, by = -1, bsize = 64.f;
    int limit = 0;
    std::string csv;

    for (size_t i = 0; i < args.size(); ++i) {
        auto next = [&](const char* d) { return (i + 1 < args.size()) ? args[++i] : std::string(d); };
        if (args[i] == "--box") {
            bx = std::stof(next("0")); by = std::stof(next("0")); bsize = std::stof(next("64"));
        } else if (args[i] == "--frames") limit = std::stoi(next("0"));
        else if (args[i] == "--csv")      csv = next("");
        else src.files.push_back(args[i]);
    }
    if (src.files.empty()) {
        std::fprintf(stderr,
            "usage: kestrel track [--box X Y SIZE] [--frames N] [--csv OUT] <video|frame...>\n"
            "  --box designates the target on the FIRST frame. Without it the centre\n"
            "  of the frame is used, which is only right if that is where it is.\n");
        return 2;
    }
#if KESTREL_HAVE_VIDEOIO
    if (src.files.size() == 1 && src.files[0].find('.') != std::string::npos) {
        src.cap.open(src.files[0]);
        src.isVideo = src.cap.isOpened();
    }
#else
    if (src.files.size() == 1)
        std::fprintf(stderr, "[kestrel] built without videoio: treating '%s' as an "
                             "image, not a video. Pass a frame sequence instead.\n",
                     src.files[0].c_str());
#endif

    track::LockTracker trk;
    std::vector<float> d, u, v;
    cv::Mat frame;
    std::FILE* out = csv.empty() ? nullptr : std::fopen(csv.c_str(), "w");
    if (out) std::fprintf(out, "frame,state,x,y,w,h,conf\n");

    int n = 0, locked = 0, coasting = 0, searching = 0, lost = 0;
    // 30 fps. Only the two numbers derived from it -- how long the tracker
    // coasts before giving up, and how fast it believes the target is moving --
    // depend on this being right, and for an offline pass over a sequence
    // neither is a claim about the world.
    constexpr double TRACK_NOMINAL_DT = 1.0 / 30.0;
    while (src.next(frame)) {
        track::GrayFrame g = toGray(frame, d, u, v);
        if (n == 0) {
            if (bx < 0) { bx = frame.cols * 0.5f; by = frame.rows * 0.5f; }
            trk.designate(g, bx, by, bsize);
            std::printf("[track] designated (%.0f, %.0f) size %.0f in %dx%d\n",
                        bx, by, bsize, frame.cols, frame.rows);
        }
        // A SEQUENCE HAS NO CLOCK, and saying so is better than inventing a
        // convincing one. `track` reads a folder of stills or a video decoded
        // as fast as it will go; neither carries capture times, and the
        // tracker now needs them because its timeouts, velocity and adaptation
        // are per SECOND. So this states the assumption -- frames are one
        // nominal interval apart -- rather than hiding it inside a rate the
        // tracker would otherwise have assumed silently anyway.
        //
        // A live camera path must NOT do this. It has real capture times and
        // the whole point of the parameter is to carry them.
        const double captureSec = double(n) * TRACK_NOMINAL_DT;
        const track::LockTracker::Result r = trk.update(g, captureSec);
        switch (r.state) {
            case track::LockTracker::State::LOCKED:    ++locked; break;
            case track::LockTracker::State::COASTING:  ++coasting; break;
            case track::LockTracker::State::SEARCHING: ++searching; break;
            case track::LockTracker::State::LOST:      ++lost; break;
            default: break;
        }
        if (out)
            std::fprintf(out, "%d,%s,%d,%d,%d,%d,%.3f\n", n,
                         track::LockTracker::stateName(r.state),
                         r.x, r.y, r.w, r.h, r.conf);
        ++n;
        if (limit && n >= limit) break;
    }
    if (out) std::fclose(out);

    if (!n) { std::fprintf(stderr, "[kestrel] no frames read\n"); return 1; }
    // LOCK RATE IS THE HEADLINE and the other states are printed beside it,
    // because "not locked" splits into three situations that want different
    // fixes: coasting is a brief miss, searching is a re-acquire in progress,
    // and lost is a give-up.
    std::printf("[track] %d frames: LOCKED %d (%.0f%%)  COASTING %d  SEARCHING %d  LOST %d\n",
                n, locked, 100.0 * locked / n, coasting, searching, lost);
    if (!csv.empty()) std::printf("[track] per-frame states -> %s\n", csv.c_str());
    return 0;
}

// ------------------------------------------------------------------ baselines
// The ten classical planners live in rl_env.hpp (and ego_planner.hpp), so
// `bench` and the python evaluator score against the SAME implementation
// rather than two that are free to drift apart.
using Pol = BaselinePolicy;
inline const char* polName(Pol p) { return baselineName(p); }

int cmdBench(std::vector<std::string> args) {
    // All five styles, matching TRAIN_WORLDS -- a baseline measured on a
    // narrower set than the policy trains on is not a comparison.
    std::vector<std::string> worlds = {"forest", "maze", "corridor", "city", "road", "culdesac"};
    int s0 = 101, s1 = 104, maxSteps = 3000;   // the forest goal needs ~2500
    bool stereo = false, oracle = false, egoKnownOnly = false, brakeMask = false;
    float coreFrac = 0.f, backupCore = 0.f, backupNear = 0.f, backupClutter = 0.f;
    bool backupBall = false;
    // WHICH PLANNERS, because a sweep does not want all ten. The veto is
    // shared by every one of them, so a question about the veto is answered by
    // whichever two or three actually reach it -- and paying for the other six
    // at every point of a five-value sweep is most of a day.
    std::vector<std::string> only;
    for (size_t i = 0; i < args.size(); ++i) {
        auto next = [&](const char* d) { return (i + 1 < args.size()) ? args[++i] : std::string(d); };
        if (args[i] == "--worlds") {
            worlds.clear();
            while (i + 1 < args.size() && args[i + 1][0] != '-') worlds.push_back(args[++i]);
        } else if (args[i] == "--seeds") {
            // `--seeds 101 108` is the range; `--seeds 5` is that ONE seed.
            // It used to fall through to the default upper bound, so a single
            // number quietly asked for 1..104 -- four hundred forest runs that
            // print nothing for ten minutes and look like a hang.
            s0 = s1 = std::stoi(next("101"));
            if (i + 1 < args.size() && args[i + 1][0] != '-') s1 = std::stoi(args[++i]);
        }
        else if (args[i] == "--steps")   maxSteps = std::stoi(next("600"));
        else if (args[i] == "--stereo")  stereo = true;
        // THE VETO'S ATTITUDE TO UNKNOWN SPACE, swept rather than assumed. 0 --
        // the default everywhere -- lets a primitive sweep through air nothing
        // has measured; 1 demands the body's whole volume be confirmed free.
        else if (args[i] == "--corefrac") coreFrac = float(std::atof(next("0.3").c_str()));
        // THE CEILING: the planner's fine map is the TRUTH within 8 m. What
        // perfect map knowledge could be worth, measured before anyone builds a
        // learned perception layer to approximate it.
        else if (args[i] == "--oracle") oracle = true;
        // ego with UNKNOWN as an obstacle instead of EGO-Planner's free.
        else if (args[i] == "--ego-known-only") egoKnownOnly = true;
        // Admit a primitive only if it can STOP inside its confirmed-free
        // length at its own speed (EnvConfig::brakeMask).
        else if (args[i] == "--brake-mask") brakeMask = true;
        // A stopping path in confirmed-free air from the next replan point,
        // its body's core this fraction of the radius (EnvConfig::backupCore).
        else if (args[i] == "--backup") backupCore = float(std::atof(next("0.5").c_str()));
        else if (args[i] == "--backup-ball") backupBall = true;
        else if (args[i] == "--backup-near") backupNear = float(std::atof(next("1.5").c_str()));
        else if (args[i] == "--backup-clutter") backupClutter = float(std::atof(next("0.15").c_str()));
        else if (args[i] == "--policies") {
            while (i + 1 < args.size() && args[i + 1][0] != '-') only.push_back(args[++i]);
        }
    }
    // Every core: episodes are independent (see below). OpenCV's own
    // threading inside an episode is turned off while several run, or the two
    // would fight over the same cores.
    const unsigned benchThreads = std::max(1u, std::thread::hardware_concurrency());
    // ...and put back afterwards: the window calls this function in its own
    // process, and a bench must not leave the sim and the demo it runs next
    // rendering on one thread.
    struct CvThreads {
        int was = cv::getNumThreads();
        ~CvThreads() { cv::setNumThreads(was); }
    } cvThreads;
    if (benchThreads > 1) cv::setNumThreads(1);
    std::printf("baselines through VoxelEnv -- the same harness a learned policy uses\n");
    std::printf("%u episodes at a time (one per hardware thread)\n", benchThreads);
    std::printf("corefrac %.2f   %s depth   %d steps%s%s\n", coreFrac,
                stereo ? "simulated stereo" : "truth", maxSteps,
                oracle ? "   ORACLE MAP (truth within 8 m) -- a ceiling, not a planner" : "",
                egoKnownOnly ? "   ego: UNKNOWN IS AN OBSTACLE" : "");
    if (brakeMask) std::printf("brake mask: a primitive must be able to stop inside what it has seen\n");
    if (backupCore > 0.f)
        std::printf("backup %.2f: from the next replan point, a stop in air whose core (%.2f of the body, as a %s) "
                    "is confirmed FREE%s\n", backupCore, backupCore, backupBall ? "ball" : "disc at its height",
                    backupNear > 0.f ? (", where anything occupied is within " + std::to_string(backupNear).substr(0, 4) + " m").c_str() : "");
    // THE COLUMNS ARE THE OBJECTIVE. travel/end-dist/closest/@step were what
    // this printed when reaching a goal was the score; three of them measure
    // the goal and none of them measures ground covered. What is wanted here
    // is distance flown safely, so: travel, how far from the spawn it ended,
    // how much distinct ground it saw, and how many times it went round --
    // travel/net is the looping factor freeM scores 29.5 on.
    std::printf("%-8s %-8s %-5s %-30s %9s %8s %6s %7s %9s\n",
                "policy", "world", "seed", "outcome", "travel", "net",
                "cells", "loops", "minClr");
    for (Pol pol : {Pol::Random, Pol::FreeM, Pol::Goal, Pol::Score,
                    Pol::FreeG, Pol::NovelG, Pol::Cover, Pol::FrontRaw,
                    Pol::Circler, Pol::Ego, Pol::FreeMF, Pol::EgoF, Pol::EgoM, Pol::FreeMC}) {
        if (!only.empty() &&
            std::find(only.begin(), only.end(), polName(pol)) == only.end())
            continue;
        double sum = 0, sumNet = 0; long long sumCells = 0;
        int runs = 0, coll = 0, collUnknown = 0, collBelow = 0;
        // EPISODES IN PARALLEL. Each (world, seed) is an independent
        // VoxelEnv with its own seeded randomness, so running them side by
        // side changes nothing but the wall clock: the same numbers, printed
        // in the same order as they complete in sequence. On one thread a
        // full 10-planner bench was hours; it is now divided by the cores.
        struct Job { std::string w; int s; };
        std::vector<Job> jobs;
        for (const std::string& w : worlds)
            for (int s = s0; s <= s1; ++s) jobs.push_back({w, s});
        std::vector<EnvStep> res(jobs.size());
        std::vector<char> done(jobs.size(), 0);
        std::mutex mx;
        std::condition_variable cvDone;
        std::atomic<size_t> next{0};
        auto worker = [&]() {
            for (size_t j; (j = next++) < jobs.size();) {
                EnvConfig c;
                // RANGE, NOT GOAL, and this is not cosmetic. Under GOAL the
                // episode ENDS the moment the aircraft is within goalTolM --
                // so a planner that happens to pass the goal early has its
                // travel truncated there, and the travel column, which is the
                // headline number, would be measuring how quickly each planner
                // stumbled into a point nothing is scored on. The goal is
                // scaffolding; see CLAUDE.md.
                c.objective = EnvConfig::RANGE;
                c.coreFrac = coreFrac;
                c.world = jobs[j].w; c.seed = unsigned(jobs[j].s); c.maxSteps = maxSteps;
                c.truthDepth = !stereo;
                c.oracleMap = oracle;
                c.egoKnownOnly = egoKnownOnly;
                c.brakeMask = brakeMask;
                c.backupCore = backupCore;
                c.backupBall = backupBall;
                c.backupNearM = backupNear;
                c.backupClutter = backupClutter;
                c.horizonS = (jobs[j].w == "maze") ? 0.6f : 2.0f;
                VoxelEnv env(c);
                unsigned rng = unsigned(jobs[j].s) * 7919u + unsigned(pol) * 104729u;
                EnvStep st;
                for (int t = 0; t < maxSteps; ++t) {
                    st = env.step(chooseIn(pol, env, rng));
                    if (st.done || st.truncated) break;
                }
                std::lock_guard<std::mutex> lk(mx);
                res[j] = st; done[j] = 1;
                cvDone.notify_all();
            }
        };
        const unsigned nThreads = std::max(1u, std::min(unsigned(jobs.size()), benchThreads));
        std::vector<std::thread> pool;
        for (unsigned k = 0; k < nThreads; ++k) pool.emplace_back(worker);
        for (size_t j = 0; j < jobs.size(); ++j) {
            EnvStep st;
            {
                std::unique_lock<std::mutex> lk(mx);
                cvDone.wait(lk, [&] { return done[j] != 0; });
                st = res[j];
            }
            const std::string& w = jobs[j].w;
            const int s = jobs[j].s;
            // A collision is the failure here; arriving at the goal is
            // not a success, it is just something that happened on the way.
            // reachedGoal is always false under RANGE -- the goal does
            // not end an episode there -- so there are exactly two ways
            // out: something stopped it, or the budget did.
            // WHERE IT HIT, against the map the planner had built: UNKNOWN
            // (nothing had looked there -- the veto was blind) or MAPPED
            // (the cell was already OCCUPIED -- with the veto on, a bug).
            std::string oc = !st.collisions ? "flew the whole budget"
                           : st.hitUnknown  ? "COLLIDED(unknown)"
                                            : "COLLIDED(mapped)";
            // In a world with materials, what it hit as well.
            if (st.collisions && st.hitMaterial >= 0)
                oc = oc.substr(0, oc.size() - 1) + ":" + sim::materialName(uint8_t(st.hitMaterial)) + ")";
            // THE GROUND is a failure of its own: a camera that looks ahead
            // never sees it, and no planner here is told its height.
            if (st.collisions && st.hitBelow) oc += " below";
            const float loops = st.travelM / std::max(0.1f, st.netDispM);
            std::printf("%-8s %-8s %-5d %-30s %9.1f %8.1f %6d %6.1fx %9.2f\n",
                        polName(pol), w.c_str(), s, oc.c_str(), st.travelM,
                        st.netDispM, st.cellsVisited, loops, st.minClearM);
            std::fflush(stdout);
            sum += st.travelM; sumNet += st.netDispM; sumCells += st.cellsVisited;
            ++runs;
            coll += st.collisions ? 1 : 0;
            collUnknown += (st.collisions && st.hitUnknown) ? 1 : 0;
            collBelow += (st.collisions && st.hitBelow) ? 1 : 0;
        }
        for (std::thread& th : pool) th.join();
        const double r = std::max(1, runs);
        std::printf("  -> %-8s runs %d  collisions %d (%d into unknown, %d the ground)  mean travel %.1f m  "
                    "net %.1f m  cells %.0f  loops %.1fx\n\n",
                    polName(pol), runs, coll, collUnknown, collBelow, sum / r, sumNet / r,
                    double(sumCells) / r, sum / std::max(0.1, sumNet));
    }
    // WHAT IT WAS FLOWN THROUGH (VoxelEnv::difficulty): the same worlds and
    // seeds as above, measured from the truth -- so a row of this table can be
    // read against how open or tight its world was, and against other
    // benchmarks that report the same kind of numbers.
    std::printf("world difficulty (true world at spawn altitude; AvoidBench-style):\n");
    std::printf("%-8s %-5s %12s %12s %12s\n", "world", "seed", "free run m", "gap p10 xR", "gap med xR");
    for (const std::string& w : worlds)
        for (int s = s0; s <= s1; ++s) {
            EnvConfig c;
            c.world = w; c.seed = unsigned(s); c.truthDepth = true;
            const VoxelEnv env(c);
            const VoxelEnv::Difficulty d = env.difficulty();
            std::printf("%-8s %-5d %12.1f %12.2f %12.2f\n", w.c_str(), s, d.freeRunM, d.gapP10, d.gapMed);
        }
    return 0;
}

// -------------------------------------------------------------------- training
// PREFLIGHT BEFORE SPAWNING. Training is the one command whose dependencies
// live outside this binary, and a missing one otherwise surfaces as a Python
// traceback several screens long -- which for a double-click workflow reads as
// "it is broken" rather than "run one pip command". Check first, and say the
// command rather than the symptom.
//
// WHICH PYTHON is the hard part, not whether one exists; see kestrel_python.hpp.
// Everything here names an interpreter by ABSOLUTE PATH, because on a machine
// with several, "python" is exactly the ambiguity that made pip install into
// one interpreter and the import fail in another.

// Where the python half might be, most specific first. Returns "" if nowhere.
//
// dir + "/../python" holds in the build tree (build/ -> nav-sim/python) and
// nowhere else. From a top-level exe it escapes the package entirely, which is
// how the error came to name a requirements.txt one level ABOVE the folder
// that had been unzipped -- a path that could not exist.
std::string findPy(const std::string& dir, const char* name) {
    const std::string cands[] = {
        dir + "/python/" + name,        // release zip: python/ beside the exe
        dir + "/../python/" + name,     // build tree: build/ -> nav-sim/python
        std::string("python/") + name,  // run from nav-sim/
        std::string("../python/") + name,
    };
    std::error_code ec;
    for (const std::string& c : cands)
        if (std::filesystem::exists(c, ec)) return c;
    return "";
}

int cmdTrain(const std::string& dir, const std::vector<std::string>& rest) {
    std::vector<std::string> args;
    bool doInstall = false;
    for (const std::string& r : rest) {
        if (r == "--install") doInstall = true;
        else args.push_back(r);
    }

    // --script lets `watch` reuse this whole preflight; see cmdWatch.
    std::string which = "train.py";
    for (size_t i = 0; i + 1 < args.size(); ++i)
        if (args[i] == "--script") { which = args[i + 1]; args.erase(args.begin() + i, args.begin() + i + 2); break; }
    const std::string script = findPy(dir, which.c_str());
    const std::string reqs   = findPy(dir, "requirements.txt");
    std::vector<kpy::Py> pys = kpy::discover(dir);
    const kpy::Py* py = kpy::best(pys);

    if (script.empty()) {
        std::fprintf(stderr,
            "[kestrel] %s is not in this download.\n"
            "          Looked beside the exe (%s), one level up, and in the\n"
            "          working directory. The other three commands are\n"
            "          self-contained and work from here; training also needs\n"
            "          the python half of the tree:\n"
            "            git clone https://github.com/henriharmaala1-source/Assembly-grapher\n",
            which.c_str(), dir.c_str());
        return 3;
    }

    // No interpreter can load voxelenv. Say which of the two reasons it is --
    // they need completely different fixes and look identical from Python.
    if (!py) {
        kpy::report(pys, dir);
        return 3;
    }

    if (doInstall) {
        std::printf("[kestrel] installing into the interpreter that can load voxelenv:\n"
                    "          %s  (CPython %d.%d)\n",
                    py->exe.c_str(), py->major, py->minor);
        const int rc = kpy::install(*py, reqs);
        if (rc != 0) { std::fprintf(stderr, "[kestrel] pip exited %d\n", rc); return rc; }
        // Re-probe rather than assume: pip can report success and still leave
        // an import broken, and that is worth catching here rather than three
        // screens into a traceback.
        //
        // The re-probe REPLACES pys rather than filling a second vector. It
        // used to land in a local that died at the end of this block, with py
        // left pointing into it -- and then a `static` to paper over that,
        // which is worse: a static local initialises once, so a second install
        // in the same process (the window can do exactly that) would have gone
        // on using the first probe's answer.
        pys = kpy::discover(dir);
        py = kpy::best(pys);
        if (!py || !py->rl) {
            std::fprintf(stderr, "[kestrel] pip succeeded but the imports still fail.\n");
            kpy::report(pys, dir);
            return 3;
        }
        // INSTALL AND STOP. This used to fall through into training, so the
        // window's "Install the RL stack" button silently launched a ten
        // million step run -- seven hours of it -- with default settings the
        // caller never chose. A button does what its label says or it is a
        // trap.
        std::printf("[kestrel] the RL stack is installed into\n"
                    "          %s\n"
                    "          Nothing is training yet. Run `kestrel train` (or "
                    "press RUN on the train panel)\n          when you have the "
                    "settings you want.\n", py->exe.c_str());
        return 0;
    }

    if (!py->rl) {
        std::fprintf(stderr,
            "[kestrel] the RL stack is not installed for the interpreter that can\n"
            "          load voxelenv:\n"
            "            %s  (CPython %d.%d)\n\n"
            "          Install into THAT one -- not whatever `python` means on\n"
            "          your PATH, which on this machine may be a different\n"
            "          interpreter entirely:\n\n"
            "            kestrel train --install\n\n"
            "          or by hand:\n"
            "%s\n"
            "          `kestrel python` lists every interpreter found here.\n",
            py->exe.c_str(), py->major, py->minor,
            kpy::pasteLine(py->exe, std::string("-m pip install ") +
                                        (reqs.empty() ? "gymnasium stable-baselines3 sb3-contrib numpy tensorboard"
                                                      : "-r \"" + reqs + "\""),
                           "            ").c_str());
        return 3;
    }

    // TELL train.py WHERE THE MODULE IS rather than letting it guess. It used
    // to look in "../build" relative to itself, which is true in the build tree
    // and false in the release package -- so this preflight could pass (it
    // probes the exe's own directory, which is right) while the run that
    // followed failed on "No module named voxelenv". A probe that can disagree
    // with the thing it is probing is worse than no probe.
#ifdef _WIN32
    _putenv_s("KESTREL_MODULE_DIR", dir.c_str());
#else
    setenv("KESTREL_MODULE_DIR", dir.c_str(), 1);
#endif
    std::vector<std::string> a{script};
    for (const std::string& r : args) a.push_back(r);
    return spawn(py->exe, a);
}

// ----------------------------------------------------------------------- watch
// Watching reuses cmdTrain's preflight wholesale: it is the same interpreter,
// the same voxelenv module and the same "which python" problem, and having two
// copies of that reasoning would let them drift. Only the script differs.
int cmdWatch(const std::string& dir, const std::vector<std::string>& rest) {
    std::vector<std::string> a{"--script", "watch.py"};
    for (const std::string& r : rest) a.push_back(r);
    return cmdTrain(dir, a);
}

// Scoring a trained policy. Same preflight again, same reasoning as watch.
int cmdEval(const std::string& dir, const std::vector<std::string>& rest) {
    std::vector<std::string> a{"--script", "evaluate.py"};
    for (const std::string& r : rest) a.push_back(r);
    return cmdTrain(dir, a);
}

// THE FAILURE REPORT. Three of its four modes never leave the process and
// never touch python: --plot redraws from a report.csv that is already on disk,
// --shot draws every panel from synthetic records, and --check asserts the
// layout. Only a real run needs python, because only python can load a
// MaskablePPO .zip -- and flying the episodes is the expensive half, which is
// exactly why the CSV exists: changing a plot must never mean re-flying.
int cmdReport(const std::string& dir, const std::vector<std::string>& rest) {
    if (!rest.empty() && rest[0] == "--check") return krep::check() ? 1 : 0;
    if (rest.size() >= 2 && rest[0] == "--shot") return krep::shot(rest[1]);
    if (rest.size() >= 2 && rest[0] == "--plot") {
        std::vector<krep::Episode> eps;
        std::string err;
        if (!krep::readCsv(rest[1], eps, err)) {
            std::fprintf(stderr, "[report] %s\n", err.c_str());
            std::fprintf(stderr,
                "          --plot wants the directory a `kestrel report` run "
                "wrote, the one\n          holding report.csv.\n");
            return 2;
        }
        const int n = krep::writeAll(eps, rest[1] + "/report");
        std::printf("[report] %zu episodes -> %d panel(s) in %s\n", eps.size(),
                    n, rest[1].c_str());
        return n ? 0 : 1;
    }
    std::vector<std::string> a{"--script", "report.py"};
    for (const std::string& r : rest) a.push_back(r);
    return cmdTrain(dir, a);
}

// ------------------------------------------------------------------ live sim
// ONE PATH INTO THE SIM, used by the CLI, the window and the text menu alike.
// voxelLiveMain wants a mutable argv, so the strings are rebuilt here rather
// than in each of the three callers.
// THE DEMO, and it is the one command whose job is to be WATCHED rather than
// measured. Four panes at once -- the policy flying, what the sensor returns,
// what the map makes of it, and who is standing in front of the camera --
// because the interesting claim in this project is that those are one stack
// and a table of numbers cannot show that.
//
// --shot and --check come first so a machine with no camera and no display can
// still verify the layout, exactly as `gui` and `report` do.
int cmdDemo(std::vector<std::string> args) {
    for (size_t i = 0; i < args.size(); ++i) {
        if (args[i] == "--check") return kdemo::check();
        if (args[i] == "--shot") {
            if (i + 1 >= args.size()) {
                std::fprintf(stderr, "[demo] --shot needs a filename prefix\n");
                return 2;
            }
            const std::string prefix = args[i + 1];
            args.erase(args.begin() + i, args.begin() + i + 2);
            kdemo::Options o; std::string err;
            if (!kdemo::parse(args, o, err)) {
                std::fprintf(stderr, "[demo] %s\n", err.c_str());
                return 2;
            }
            return kdemo::shot(o, prefix) > 0 ? 0 : 1;
        }
    }
    kdemo::Options o;
    std::string err;
    if (!kdemo::parse(args, o, err)) {
        std::fprintf(stderr, "[demo] %s\n", err.c_str());
        return 2;
    }
    const int rc = kdemo::run(o);
    if (rc < 0) return 1;
    return rc;
}

int cmdSim(std::vector<std::string> args) {
    std::vector<char*> a;
    std::string self = "kestrel-sim";
    a.push_back(self.data());
    for (std::string& r : args) a.push_back(r.data());
    return voxelLiveMain(int(a.size()), a.data());
}

// ------------------------------------------------------------------ text menu
std::string exeDir(const char* argv0) {
    std::string p(argv0 ? argv0 : "");
    const size_t c = p.find_last_of("/\\");
    return (c == std::string::npos) ? std::string(".") : p.substr(0, c);
}

int menu(const std::string& dir) {
    for (;;) {
        std::printf(
            "\n  KESTREL\n"
            "  1  object lock over recorded frames   (track)\n"
            "  2  path-planner baselines            (bench)\n"
            "  3  live voxel sim                    (in this process)\n"
            "  5  the demo: the aircraft, flying      (demo)\n"
            "  4  RL training                       (runs python train.py)\n"
            "  7  how it fails, as pictures           (report)\n"
            "  q  quit\n"
            "  > ");
        std::fflush(stdout);
        char line[64] = {0};
        if (!std::fgets(line, sizeof line, stdin)) return 0;
        switch (line[0]) {
            case '1': {
                std::printf("  frames (space-separated) or a video path: ");
                std::fflush(stdout);
                char buf[1024] = {0};
                if (!std::fgets(buf, sizeof buf, stdin)) break;
                std::vector<std::string> a;
                for (char* t = std::strtok(buf, " \t\r\n"); t; t = std::strtok(nullptr, " \t\r\n"))
                    a.push_back(t);
                if (a.empty()) { std::printf("  nothing given\n"); break; }
                cmdTrack(a);
                break;
            }
            case '2': cmdBench({}); break;
            case '3': cmdSim({}); break;
            case '4': cmdTrain(dir, {"--workers", "8"}); break;
            case '5': cmdDemo({}); break;
            // 7 WAS LISTED AND NOT HANDLED, so picking it printed "?". The menu
            // is the headless box's only front end; an entry that does nothing
            // is worse there than a missing one.
            case '7': cmdReport(dir, {}); break;
            case 'q': case 'Q': return 0;
            default:  std::printf("  ?\n");
        }
    }
}

// ------------------------------------------------------------ python tools
// A python TOOL (not training): any interpreter that runs and can import the
// tool's modules will do, so this asks each one directly rather than trusting
// PATH -- the same reason training does. Quiet: the probe's own error output
// is not the user's business; the verdict and the pip line are.
bool importsOk(const std::string& exe, const char* imports) {
#ifdef _WIN32
    const char* devnull = "NUL";
#else
    const char* devnull = "/dev/null";
#endif
    std::string cmd = "\"" + exe + "\" -c \"import " + imports + "\" > " + devnull + " 2>&1";
#ifdef _WIN32
    cmd = "\"" + cmd + "\"";      // cmd.exe: the whole line in one more pair (see spawn)
#endif
    return std::system(cmd.c_str()) == 0;
}

int runPythonTool(const std::string& dir, const std::string& name, const std::vector<std::string>& args,
                  const char* imports, const char* pipNames) {
    const std::string script = findPy(dir, name.c_str());
    if (script.empty()) {
        std::fprintf(stderr, "[kestrel] python/%s is not in this download (looked beside the exe and in the "
                             "working directory)\n", name.c_str());
        return 3;
    }
    const std::vector<kpy::Py> pys = kpy::discover(dir);
    const kpy::Py* use = nullptr;
    const kpy::Py* first = nullptr;
    for (const kpy::Py& p : pys) {
        if (!p.runs) continue;
        if (!first) first = &p;
        if (importsOk(p.exe, imports)) { use = &p; break; }
    }
    if (!use) {
        if (!first) { kpy::report(pys, dir); return 3; }
        std::fprintf(stderr,
                     "[kestrel] %s needs %s, and no python here has them. Install into ONE\n"
                     "          interpreter, named by its absolute path:\n\n"
                     "%s\n"
                     "          `kestrel python` lists every interpreter found here.\n",
                     name.c_str(), pipNames,
                     kpy::pasteLine(first->exe, std::string("-m pip install ") + pipNames, "            ").c_str());
        return 3;
    }
    std::vector<std::string> a{script};
    for (const std::string& r : args) a.push_back(r);
    return spawn(use->exe, a);
}

bool launchSelf(const std::vector<std::string>& args, std::string& line);

// `kestrel sitl`: the flight (ksitl::run), or --get-ardupilot -- ArduPilot's
// own Windows SITL fetched by python/get_ardupilot.py (standard library only).
int cmdSitl(const std::string& dir, const std::vector<std::string>& args) {
    for (const std::string& a : args)
        if (a == "--get-ardupilot")
            return runPythonTool(dir, "get_ardupilot.py", {"--out", dir + "/ardupilot"}, "urllib.request", "");
    return ksitl::run(args, dir);
}

kgcs::Host gcsHost(const std::string& dir) {
    kgcs::Host h;
    h.launch = launchSelf;
    h.python = [dir](const std::string& script, const std::vector<std::string>& args) {
        return runPythonTool(dir, script, args, "rasterio, numpy, PIL.Image", "rasterio numpy pillow");
    };
    return h;
}

// The GCS TAB: kgcs::Station -- the object `kestrel gcs` runs in its own
// window -- behind the window's Tab interface.
struct GcsTab : kgui::Tab {
    kgcs::Station st;
    const cv::Mat& frame() override { return st.frame(); }
    void mouse(int e, int x, int y, int f) override { st.mouse(e, x, y, f); }
    bool key(int code) override { return st.key(code); }
    std::string status() const override { return st.status(); }
    void setStartSitl(std::function<std::string()> f) override { st.setStartSitl(std::move(f)); }
};

// The window drives the SAME four functions the command line does -- it builds
// argument vectors and hands them over, so it cannot grow behaviour the CLI
// does not have. Returns -1 when this build has no highgui.
// This exe, as it was started: what `launch` runs again.
std::string g_self = "kestrel";

// A line that starts CMD in a console of its own and returns at once.
std::string detachedLine(const std::string& cmd) {
#ifdef _WIN32
    return "start \"kestrel\" cmd /k \"" + cmd + "\"";      // /k: the window stays to be read
#else
    return cmd + " &";
#endif
}

bool launchSelf(const std::vector<std::string>& args, std::string& line) {
    std::string cmd = "\"" + g_self + "\"";
    for (const std::string& a : args) cmd += needsQuoting(a) ? " \"" + a + "\"" : " " + a;
    line = cmd;
    std::printf("[kestrel] in a window of its own: %s\n", cmd.c_str());
    std::fflush(stdout);
    return std::system(detachedLine(cmd).c_str()) == 0;
}

kgui::Actions guiActions(const std::string& dir) {
    kgui::Actions a;
    a.track = [](std::vector<std::string> v) { return cmdTrack(std::move(v)); };
    a.bench = [](std::vector<std::string> v) { return cmdBench(std::move(v)); };
    a.sim   = [](std::vector<std::string> v) { return cmdSim(std::move(v)); };
    a.demo  = [](std::vector<std::string> v) { return cmdDemo(std::move(v)); };
    a.train = [dir](std::vector<std::string> v) { return cmdTrain(dir, v); };
    a.watch = [dir](std::vector<std::string> v) { return cmdWatch(dir, v); };
    a.report = [dir](std::vector<std::string> v) { return cmdReport(dir, v); };
    a.mission = [dir](std::vector<std::string> v) { return kmission::run(v, dir); };
    a.sitl  = [dir](std::vector<std::string> v) { return cmdSitl(dir, v); };
    a.geoloc = [](std::vector<std::string> v) { return kgeoloc::run(v); };
    a.dock  = [](std::vector<std::string> v) { return kdock::run(v); };
    a.vio   = [](std::vector<std::string> v) { return kvd::run(v); };
    a.gcs   = [dir](std::vector<std::string> v) { return kgcs::run(v, gcsHost(dir)); };
    a.eval  = [dir](std::vector<std::string> v) { return cmdEval(dir, v); };
    a.pythons = [dir]() { kpy::report(kpy::discover(dir), dir); return 0; };
    a.launch = launchSelf;
    a.gcsTab = [](const std::vector<std::string>& args, std::string& why) -> std::unique_ptr<kgui::Tab> {
        std::unique_ptr<GcsTab> t(new GcsTab);
        if (!args.empty() && !t->st.start(args, why)) return nullptr;
        return std::unique_ptr<kgui::Tab>(t.release());
    };
    return a;
}

int gui(const std::string& dir) { return kgui::run(guiActions(dir), dir); }

}  // namespace

// The worlds built from a map folder (kestrel sitl/mission --place DIR).
std::shared_ptr<sim::VoxelWorld> buildPlace(const std::string& d, sim::WorldSpawn* sp, std::string& why) {
    return kplace::placeShared(d, sp, nullptr, why);
}

int main(int argc, char** argv) {
    kshow::setPlaceBuilder(&buildPlace);
    const std::string dir = exeDir(argc ? argv[0] : "");
    if (argc && argv[0] && *argv[0]) g_self = argv[0];
    // A DOUBLE-CLICK GETS THE WINDOW. It falls back to the text menu rather
    // than failing, because a build without highgui is a supported build and
    // the two commands that matter in CI do not need a window at all.
    if (argc < 2) { const int rc = gui(dir); return rc < 0 ? menu(dir) : rc; }

    std::vector<std::string> rest;
    for (int i = 2; i < argc; ++i) rest.push_back(argv[i]);
    const std::string cmd = argv[1];

    if (cmd == "track") return cmdTrack(rest);
    if (cmd == "bench") return cmdBench(rest);
    if (cmd == "sim")  return cmdSim(rest);
    if (cmd == "demo") return cmdDemo(rest);
    if (cmd == "train") return cmdTrain(dir, rest);
    if (cmd == "watch") return cmdWatch(dir, rest);
    if (cmd == "evaluate" || cmd == "eval") return cmdEval(dir, rest);
    if (cmd == "report") return cmdReport(dir, rest);
    if (cmd == "mission") return kmission::run(rest, dir);
    if (cmd == "sitl") return cmdSitl(dir, rest);
    if (cmd == "geoloc") return kgeoloc::run(rest);
    if (cmd == "dock") return kdock::run(rest);
    if (cmd == "gcs") return kgcs::run(rest, gcsHost(dir));
    if (cmd == "vio") return kvd::run(rest);
    if (cmd == "gui") {
        // --shot renders the panels to PNG with no display attached. The
        // window is the only thing in this binary that cannot be checked over
        // ssh, so it gets a headless render like the sim's layout already has.
        if (rest.size() >= 1 && rest[0] == "--check") return kgui::check() ? 1 : 0;
        if (rest.size() >= 1 && rest[0] == "--shot") {
            const std::string pre = rest.size() > 1 ? rest[1] : std::string("kestrel_gui");
            const kgui::Actions acts = guiActions(dir);
            return kgui::shot(dir, pre, &acts) ? 0 : 1;
        }
        const int rc = gui(dir);
        return rc < 0 ? menu(dir) : rc;
    }
    if (cmd == "menu")  return menu(dir);
    if (cmd == "python") { kpy::report(kpy::discover(dir), dir); return 0; }
    if (cmd == "--help" || cmd == "-h" || cmd == "help") {
        std::printf(
            "kestrel [track|bench|sim|demo|mission|sitl|dock|geoloc|gcs|train|watch|evaluate|report|gui|menu|python]\n"
            "  no arguments opens the window; `menu` is the text one, for a\n"
            "  headless box or over ssh. Every button in the window prints the\n"
            "  command it runs, so anything you can click you can also type.\n"
            "\n"
            "  demo              the showcase: the AIRCRAFT'S OWN autonomy (onboard's\n"
            "                    voxel module and mission, compiled in) flying a\n"
            "                    simulated world, the map it knows, and the camera\n"
            "                    row -- live depth, its voxel map, and people with a\n"
            "                    range each -- from --live, --replay, or the\n"
            "                    simulated D435i. --model: the research window.\n"
            "                    --live takes a RealSense; --cuda puts the policy\n"
            "                    and the detector on the GPU (CUDA, else OpenCL).\n"
            "                    With no camera\n"
            "                    every pane still runs off the sim. --shot PREFIX\n"
            "                    and --check need no camera and no display.\n"
            "                    Runs until closed: the default --world tour flies\n"
            "                    gallery and hall in turn, moving to the next map on\n"
            "                    a collision, after 3 minutes, or on [r].\n"
            "  mission           BEHAVIOUR SCRIPTS for the aircraft, written here and\n"
            "                    compiled here -- the Pi only gets the compiled file:\n"
            "                      mission check FILE.kms     errors, then the listing\n"
            "                      mission compile FILE.kms   -> FILE.kmb (--script on the Pi)\n"
            "                      mission sim FILE.kms       fly it on the aircraft's own\n"
            "                        SCRIPT mode in gallery/hall (--world --seed\n"
            "                        --seconds --lowres --shot PREFIX)\n"
            "                      mission editor             the visual state-machine editor\n"
            "                      mission playground         3D: fly at a crosshair with a\n"
            "                        throttle, record the moves, export them\n"
            "                    States, triggers (`when seen door -> approach`), the\n"
            "                    tracker hand-off, moves: onboard/docs/mission-scripts.md\n"
            "  sitl              the same autonomy flying ArduPilot SITL: commands over\n"
            "                    onboard's MAVLink backend, the simulated D435i rendered\n"
            "                    from ArduPilot's true pose. `kestrel sitl --help`.\n"
            "  dock              DRONE IN A BOX on ArduPilot SITL, one downward camera: take\n"
            "                    off from the dock, fly out, come home on drifted GNSS, land\n"
            "                    back in the box with ArduPilot's precision landing steered by\n"
            "                    the camera's fix on the pad's marker; the box, its rim and\n"
            "                    its pushers judged on SITL's truth. `kestrel dock --help`.\n"
            "  geoloc            GNSS-DENIED FLIGHT HOME on what the ground looks like:\n"
            "                    a belly camera matched against satellite imagery and\n"
            "                    against places LEARNED on earlier flights (home, at every\n"
            "                    height). Teach flight, then a test flight that loses GNSS\n"
            "                    and steers home on VIO + map fixes, against VIO alone.\n"
            "                    Seasons, sun, years: `kestrel geoloc --help`.\n"
            "  gcs               a MAVLink ground station for ArduPilot: a primary flight\n"
            "                    display, ranked alerts, systems, messages, the companion's\n"
            "                    K line; .tlog record and replay. --allow-commands for the\n"
            "                    command bar (arm, take off, modes: results in words);\n"
            "                    --do \"STEPS\" scripts it, for CI or a pre-flight check.\n"
            "                    Parameters: the whole list at every link-up, sets that\n"
            "                    count only on the autopilot's echo, .parm load / save\n"
            "                    (--params-load / --params-save), and --check-gnss-denied:\n"
            "                    the companion's own setup rules, in its own words.\n"
            "                    A GPS map from many sources (fresh Sentinel-2 for the\n"
            "                    overview, sharp older imagery close up, outlines where\n"
            "                    they disagree) and a 3D view on the terrain:\n"
            "                    --fetch-map DIR first, then --tiles DIR --map gps|3d.\n"
            "                    `kestrel gcs --help`.\n"
            "  vio               THE OTHER VIO SYSTEMS: `vio export` flies the downward\n"
            "                    camera over a world (or --place: your own) and writes a\n"
            "                    EuRoC dataset with the truth, a 200 Hz IMU and configs for\n"
            "                    ORB-SLAM3, OpenVINS, VINS-Fusion and Basalt; `vio eval`\n"
            "                    scores any of their trajectories, and ours, against it.\n"
            "                    `kestrel vio --help`.\n"
            "  train --install   pip the RL stack into the interpreter that can\n"
            "                    load voxelenv, named by absolute path\n"
            "  python            list every python found here and say which one\n"
            "                    training will use, and why\n"
            "  watch             a grid of live panes: the policy flying while it\n"
            "                    trains, reloaded from the newest checkpoint\n"
            "  evaluate          score a trained policy on held-out seeds, in the\n"
            "                    same columns `bench` reports the classical ones\n"
            "  report            HOW it fails, as pictures: one bar per world over\n"
            "                    ten outcome classes, the distance-to-goal curve of\n"
            "                    every episode, where the reward went, and the trails\n"
            "                    laid over the world they were flown in.\n"
            "                    --plot DIR redraws from a finished run's report.csv\n"
            "                    without flying anything; --shot PREFIX and --check\n"
            "                    need no python at all.\n");
        return 0;
    }
    std::fprintf(stderr, "unknown command '%s' -- try --help\n", cmd.c_str());
    return 2;
}
