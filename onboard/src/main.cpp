// kestrel — modular drone-vision + control runtime for the Raspberry Pi 5.
//
// Capture → perception scheduler → world model → behaviour FSM → controller
// → flight-controller backend (MSP / iNAV). All CPU, no GPU, no ROS.
//
// SAFETY: control output is DRY-RUN by default — the command is computed and
// displayed but NOT sent to the FC. Pass --allow-control (and toggle with the
// space bar) to actually send. Arm on the radio, props off, bench first.
//
// Target designation: click the view (with --display), or flip an RC switch
// (--lock-aux=<chan>) to lock onto the CENTRE of the view in flight — the
// on-aircraft equivalent of a click. The lock is a sensing output (a box in the
// world model for a gimbal/operator); TRACK observes from hover.
//
// Keys (with --display):
//   click = lock target      1/2/3/4 = track backend (CSRT/KCF/FLOW/MOSSE)
//   modes: f=FLY s=ASSIST k=LOCK_ON o=FOLLOW_ROAD w=WAYPOINT a=AUTONOMY
//          y=SHADOW (operator flies; autonomy intent drawn only) h=HOLD
//   AUTONOMY/SHADOW: ← → (or , .) steer the goal direction, g = GO / STOP (hover)
//                    N/E/S/W = set an absolute heading (0/90/180/270°) in one press
//   x = abort -> iNAV RTH     space = arm/disarm control     r = reset  q/ESC = quit
//
// Bench-test (--bench-test): no camera; connects to the FC and prints a live
// telemetry table + DRY-RUN RC channel map every 500 ms. Ctrl+C to exit.
// Use --fc=sim to run it (and the whole OS) with a SIMULATED FC — no hardware:
// the sim responds to control, so GPS/attitude/battery evolve like a real link.

#include <opencv2/core/utils/logger.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include "realsense_dyn.hpp"   // navcore: the loaded SDK's version
#include "perf_stats.hpp"
#include "black_box.hpp"
#include "config.hpp"
#include "cv_pool.hpp"
#include "fpv_camera.hpp"
#include "controller.hpp"
#include "deliberator.hpp"
#include "fc_link.hpp"
#include "fc_odometry.hpp"
#include "rc_command.hpp"
#include "realtime.hpp"
#include "flight_controller.hpp"
#include "frame_bus.hpp"
#include "mavlink_backend.hpp"
#include "modes.hpp"
#include "msp_backend.hpp"
#include "sim_fc_backend.hpp"
#include "perception.hpp"
#include "road_follow.hpp"
#include "scheduler.hpp"
#include "sensor_thread.hpp"
#include "vehicle_state.hpp"
#include "state_estimator.hpp"
#include "station_app.hpp"
#include "voxel_nav.hpp"
#include "world_model.hpp"

namespace {

constexpr float kDeg2Rad = 3.14159265358979323846f / 180.f;

// Asked to stop: `systemctl stop`, Ctrl+C. The loop ends, and the black box is
// closed and any stick override handed back, instead of dying where it stood.
// A second signal kills it the ordinary way.
volatile std::sig_atomic_t g_quit = 0;
void quit_sig(int sig) { g_quit = 1; std::signal(sig, SIG_DFL); }

// The FPV camera: a V4L2 index, or a device path. A PATH IS THE SAFE ONE with
// a D435i aboard, which has several /dev/video* nodes of its own: use
// /dev/v4l/by-id/... for the capture dongle.
struct V4l2Capture : FpvCamera::Capture {
    std::string dev; int w, h;
    cv::VideoCapture cap;
    V4l2Capture(std::string d, int w_, int h_) : dev(std::move(d)), w(w_), h(h_) {}
    bool open() override {
        const bool index = !dev.empty() && dev.find_first_not_of("0123456789") == std::string::npos;
        if (index) cap.open(std::atoi(dev.c_str()), cv::CAP_V4L2);
        else       cap.open(dev, cv::CAP_V4L2);
        cap.set(cv::CAP_PROP_FRAME_WIDTH, w);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, h);
        return cap.isOpened();
    }
    bool read(cv::Mat& out) override { return cap.read(out); }
    void close() override { cap.release(); }
};

// ---- bench-test ----
volatile std::sig_atomic_t g_benchQuit = 0;
void bench_sig(int) { g_benchQuit = 1; }

// Axis helper (mirrors MspBackend internals for display).
static uint16_t axUs(float v) {
    v = std::max(-1.f, std::min(1.f, v));
    int us = 1500 + (int)(v * 500.f);
    return (uint16_t)std::max(1000, std::min(2000, us));
}
// Throttle [0,1] → [1500,2000] µs (0 = mid/hold, 1 = full climb).
// Matches MspBackend::thrToUs() exactly.
static uint16_t thrUs(float v) {
    v = std::max(0.f, std::min(1.f, v));
    int us = 1500 + (int)(v * 500.f);
    return (uint16_t)std::max(1000, std::min(2000, us));
}

static void printBenchRow(const char* label, float roll, float pitch,
                          float thr, float yaw) {
    std::printf("  %-12s  A=%-4u  E=%-4u  T=%-4u  R=%-4u µs\n",
                label, axUs(roll), axUs(pitch), thrUs(thr), axUs(yaw));
}

static void runBenchTest(IFlightController& fc) {
    using clock = std::chrono::steady_clock;
    std::signal(SIGINT,  bench_sig);
    std::signal(SIGTERM, bench_sig);

    std::printf("\n");
    std::printf("╔══════════════════════════════════════════════════════════════╗\n");
    std::printf("║        kestrel  MSP BENCH-TEST  (all control DRY-RUN)       ║\n");
    std::printf("║   Ctrl+C to exit. Arm on the radio — NOT via this tool.     ║\n");
    std::printf("╚══════════════════════════════════════════════════════════════╝\n\n");

    auto tPrint = clock::now() - std::chrono::seconds(2);   // force immediate first print
    int  ticks  = 0;
    // On MAVLink, the bench is also where ArduPilot's parameters get checked
    // against what this program's sticks mean (the report prints once).
    auto* mav = dynamic_cast<MavlinkBackend*>(&fc);
    bool  reported = false;

    while (!g_benchQuit) {
        fc.tick();
        ++ticks;

        const auto now   = clock::now();
        const double age = std::chrono::duration<double>(now - tPrint).count();
        if (age < 0.5) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        tPrint = now;

        FcTelemetry t{};
        fc.poll(t);

        // ---- header
        std::printf("─────────────────────────────────── [tick %-5d] ─────\n", ticks);

        // ---- link / armed
        std::printf("link    : %-6s          armed   : %s\n",
                    t.linkUp ? "UP" : "DOWN",
                    t.armed  ? "ARMED (!!)" : "disarmed");

        if (mav) {
            std::printf("mavlink : FC mode %u -> control path: %s\n",
                        unsigned(mav->copterMode()), mav->controlPath());
            if (mav->paramsResolved() && !reported) {
                std::printf("%s", mav->paramReport().c_str());
                reported = true;
            }
        }

        // ---- attitude
        std::printf("roll    : %+7.1f °       pitch   : %+7.1f °       yaw : %+7.1f °\n",
                    t.rollDeg, t.pitchDeg, t.yawDeg);

        // ---- battery
        const int cellCount = (t.battV > 16.f) ? 4 : (t.battV > 12.f) ? 3 : 0;
        if (cellCount) {
            std::printf("battery : %5.2f V  [%d%%]   (%dS pack assumed)\n",
                        t.battV, (int)(t.battPct * 100.f), cellCount);
        } else {
            std::printf("battery : %5.2f V  [reading — verify cell count]\n", t.battV);
        }

        // ---- live RC, as the FC reports it: the mode wheel and GO switch
        // (rc.mode_aux / rc.go_aux, 0-based) should move here.
        if (t.rcCount > 0) {
            std::printf("rc in   :");
            for (int i = 0; i < t.rcCount && i < 12; ++i)
                std::printf(" %d:%u", i + 1, unsigned(t.rc[i]));
            std::printf("   (CHn:us)\n");
        }

        // ---- GPS
        const char* fixNames[] = {"NO FIX","NO FIX","2D","3D","DGPS","RTK"};
        const char* fixStr = (t.fixType < 6) ? fixNames[t.fixType] : "?";
        std::printf("GPS     : %-6s  sats=%-2d  lat=%+.6f  lon=%+.6f\n",
                    fixStr, t.sats, t.lat, t.lon);
        std::printf("          alt=%.0f m   spd=%.1f m/s\n", t.altM, t.groundspeedMs);

        // ---- DRY-RUN RC channel map
        std::printf("\n── DRY-RUN RC (AETR — throttle=Ch2, yaw=Ch3) ─────────────\n");
        std::printf("  %-12s  A=Roll  E=Pitch  T=Throttle  R=Yaw  (µs)\n", "maneuver");
        std::printf("  ────────────────────────────────────────────────────────\n");
        printBenchRow("neutral",     0.f,  0.f,  0.f,  0.f);
        printBenchRow("fwd cruise",  0.f,  0.25f, 0.f, 0.f);
        printBenchRow("climb +25%",  0.f,  0.f,  0.5f, 0.f);
        printBenchRow("yaw left",    0.f,  0.f,  0.f, -0.15f);
        printBenchRow("yaw right",   0.f,  0.f,  0.f, +0.15f);
        printBenchRow("roll right",  0.35f, 0.f, 0.f,  0.f);
        std::printf("  AUX Ch4–7 = 1000 µs (arm on the radio)\n\n");

        if (!t.linkUp) {
            std::printf("  [!] FC not responding — check baud rate and cable\n\n");
        }

        std::fflush(stdout);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    std::printf("\n[bench] exited cleanly.\n");
}

// ---- main loop display helpers ----
struct ClickState {
    cv::Point pt{-1, -1};
    bool      pending = false;
};

void on_mouse(int event, int x, int y, int, void* userdata) {
    auto* cs = static_cast<ClickState*>(userdata);
    if (event == cv::EVENT_LBUTTONDOWN) { cs->pt = {x, y}; cs->pending = true; }
}

}  // namespace

int main(int argc, char** argv) {
    const std::string keys =
        "{help h         |       | show this message }"
        "{camera c       | 0     | FPV camera: V4L2 index, a device path (/dev/v4l/by-id/...), or none. Missing is not fatal: it flies without and keeps looking }"
        "{width          | 640   | capture width }"
        "{height         | 480   | capture height }"
        "{backend b      | mosse | track backend: csrt|kcf|flow|mosse }"
        "{size s         | 80    | lock box size px }"
        "{lock-aux       | -1    | RC channel idx (0-based) that locks onto frame centre on a high switch; -1 = off }"
        "{lock-aux-us    | 1700  | µs threshold above which the lock switch reads high }"
        "{depth-model    |       | ONNX depth model (enables navigate) }"
        "{voxel          | false | D435i stereo -> voxel map -> swept-volume plan; the mission flies it (nav.use_voxel) }"
        "{voxel-width    | 848   | D435i depth width }"
        "{voxel-height   | 480   | D435i depth height }"
        "{voxel-fps      | 15    | D435i depth rate (30 with --voxel-vio: VIO gets every other frame) }"
        "{voxel-vio      | false | visual odometry on the D435i IR (emitter strobes); the displacement source when there is no other (nav.vox_vio) }"
        "{voxel-vio-fc   | false | also feed that VIO to the FC's EKF3 as ExternalNav, so it can hold position on it (nav.vox_vio_to_fc) }"
        "{prx-ground-hold| false | send the obstacle ring as 'no reading' until armed and nav.prx_hold_alt_m (1 m) up, so ArduPilot's proximity pre-arm check does not refuse on rough ground; costs that check (nav.prx_ground_hold, prox_ground_hold.hpp) }"
        "{voxel-slam     | false | ORB-SLAM3 via the kestrel-orbslam bridge instead of the built-in VIO; start the bridge first (nav.vox_slam, orbslam/README.md) }"
        "{depth-backend  | midas | midas|dav2 }"
        "{detect-model   |       | ONNX YOLOv8 model (enables detect) }"
        "{detect-labels  | drone,bird | comma-separated class labels }"
        "{road           | true  | enable appearance road-follow module }"
        "{fc             | none  | flight controller: none|msp|mavlink|sim }"
        "{fc-port        | /dev/ttyAMA0 | FC link: serial device, or tcp:HOST:PORT / udpout:HOST:PORT / udp:PORT (ArduPilot SITL: tcp:127.0.0.1:5760) }"
        "{fc-baud        | 115200 | FC serial baud }"
        "{fc-uplink      |       | MAVLink: auto|rc|attitude|velocity -- auto picks by the FC's mode (fc.uplink) }"
        "{auto           | false | autonomous move-stop-sense cycle (hover→think→plan→move) }"
        "{script         |       | a COMPILED mission (.kmb from `kestrel mission compile`) for SCRIPT mode; starts in SCRIPT, waiting for GO (script.file) }"
        "{station        | false | THE BOX: no GPS, ArduPilot flies the ground station's mission on this program's downward camera, and it brings it home into the box (station.*; station_app.hpp). Replaces the fly loop and its modes }"
        "{allow-control  | false | actually SEND control to the FC (else dry-run) }"
        "{assist         | false | flight-assist: trim from the operator's current sticks (else total autonomy from neutral) }"
        "{bench-test     | false | connect FC, print live telemetry table, then exit (no camera) }"
        "{feed-gps       | false | inject the fused estimate into iNAV as MSP2_SENSOR_GPS }"
        "{feed-gps-hz    | 10    | rate to inject synthetic GPS (Hz) }"
        "{budget         | 60    | per-tick CPU budget ms }"
        "{perf           | 0     | print each stage's measured ms/frame every N seconds (0 = off) }"
        "{config         |       | key=value tuning file (gains/mission/safety) }"
        "{blackbox       |       | crash-survivable flight-data black box file (append-only) }"
        "{dump-config    | false | print effective config (defaults+overrides) and exit }"
        "{display        | false | show the video window (desk testing) }";

    cv::utils::logging::setLogLevel(cv::utils::logging::LOG_LEVEL_ERROR);   // not a warning per camera retry
    startCvPool();             // before anything raises its priority (cv_pool.hpp)

    cv::CommandLineParser parser(argc, argv, keys);
    if (parser.has("help")) { parser.printMessage(); return 0; }

    // ---- runtime config: load (if given), resolve all tunables. --dump-config
    // prints the effective values and exits — the canonical knob reference.
    Config   cfg;
    if (!parser.get<std::string>("config").empty())
        cfg.load(parser.get<std::string>("config"));
    Tunables tune = load_tunables(cfg);
    const station::Settings stationSet = station::settings(cfg);
    cfg.warnUnused();
    if (parser.get<bool>("dump-config")) { cfg.dump(); return cfg.ok() ? 0 : 1; }
    // A VALUE THAT DOES NOT PARSE IS NOT A DEFAULT. `rtl_batt_pct = 0,20` read
    // as 0 switched the low-battery failsafe off; now the flight does not start.
    if (!cfg.ok()) {
        std::fprintf(stderr, "[config] %d bad value(s): not starting. Fix the file, or see --dump-config\n", cfg.errors());
        return 1;
    }

    Backend backend = Backend::MOSSE;
    const std::string be = parser.get<std::string>("backend");
    if (be == "csrt") backend = Backend::CSRT;
    if (be == "kcf")  backend = Backend::KCF;
    if (be == "flow") backend = Backend::FLOW;

    DepthBackend db = parser.get<std::string>("depth-backend") == "dav2"
                          ? DepthBackend::DEPTH_ANYTHING_V2
                          : DepthBackend::MIDAS_SMALL;

    std::vector<std::string> labels;
    {
        std::string raw = parser.get<std::string>("detect-labels"), cur;
        for (char ch : raw) {
            if (ch == ',') { if (!cur.empty()) labels.push_back(cur); cur.clear(); }
            else cur += ch;
        }
        if (!cur.empty()) labels.push_back(cur);
    }

    const bool display      = parser.get<bool>("display");
    const float perfEveryS   = std::max(0.f, parser.get<float>("perf"));
    perf().enable(perfEveryS > 0.f);
    auto tPerf = std::chrono::steady_clock::now();
    const bool roadOn        = parser.get<bool>("road");
    bool       allowControl = parser.get<bool>("allow-control");
    const bool feedGps       = parser.get<bool>("feed-gps");
    const double feedPeriod  = 1.0 / std::max(1.0, (double)parser.get<float>("feed-gps-hz"));
    const bool assistMode    = parser.get<bool>("assist");
    const int  lockAux       = parser.get<int>("lock-aux");
    const int  lockAuxUs     = parser.get<int>("lock-aux-us");

    // ---- perception modules
    TrackModule    track(backend, parser.get<int>("size"));
    NavigateModule navigate(parser.get<std::string>("depth-model"), db);
    navigate.setCameraGeom(tune.cameraMountTiltDeg, tune.scanCamUpMaxDeg,
                           tune.scanCamDownMaxDeg);   // FPV up-tilt handling
    DetectModule   detect(parser.get<std::string>("detect-model"), labels);
    RoadFollowModule road;

    // Separate thinking from flying: the cheap, control-relevant modules (track,
    // road-follow) run in the fast fly loop; the heavy ones (depth/navigate,
    // detect — and later SLAM/planner) run on the Deliberator's own thread so a
    // slow update can never stall control. Both share the thread-safe WorldModel.
    FrameBus    frameBus;
    Deliberator deliberator;
    deliberator.scheduler().setBudgetMs(parser.get<float>("budget"));
    deliberator.scheduler().add({&navigate, false, 12, 3, Behavior::NAVIGATE});
    deliberator.scheduler().add({&detect,   false, 10, 4, Behavior::SEARCH});

    // D435i -> voxel. Its own sensor, so it ignores the colour frame and
    // blocks on the next depth frame -- on its own thread (sensor_thread.hpp),
    // so neither the FPV camera nor a slow network can hold it up. --voxel both starts it and tells the mission to
    // fly its plan; a voxel layer nobody acts on would be a display.
    std::unique_ptr<VoxelNavModule> voxnav;
    bool vioToFc = false;
    if (parser.get<bool>("voxel")) {
        VoxelNavModule::Params vp;
        vp.stillSpeedMs = tune.mission.settleSpeedMs;
        vp.mountTiltDeg = tune.cameraMountTiltDeg;
        vp.legMaxM      = std::max(tune.mission.stepM + tune.mission.voxStopMarginM, 1.f);
        vp.nav.subpixelPx = tune.mission.voxSubpixelPx;   // measured, not assumed
        vp.persistMap      = tune.mission.voxPersistMap;
        vp.integrateMoving = tune.mission.voxIntegrateMoving;
        vp.slam            = tune.mission.voxSlam || parser.get<bool>("voxel-slam");
        vp.slamSocket      = tune.mission.voxSlamSocket;
        vp.slamInertial    = tune.mission.voxSlamInertial;
        vp.vio             = !vp.slam && (tune.mission.voxVio || parser.get<bool>("voxel-vio") ||
                                          parser.get<bool>("voxel-vio-fc"));
        vioToFc            = (vp.vio || vp.slam) &&
                             (tune.mission.voxVioToFc || parser.get<bool>("voxel-vio-fc"));
        // A VISUAL TRACKER LOSES ITSELF IN FAST TURNS: every ORB-SLAM3 loss in
        // the closed loop began in a turn in place, and capping that turn at
        // 0.4 stick halved the frames lost and left 6 of 8 runs with none
        // (onboard/docs/orbslam_sweep_2026-09-24.txt). So it is the default
        // whenever one is on; a config that sets its own cap (< 1) keeps it.
        if ((vp.vio || vp.slam) && tune.mission.maxYawStick >= 0.999f) {
            tune.mission.maxYawStick = 0.4f;
            std::printf("[voxel] visual tracker on: turn-onto-leg yaw capped at 0.4 stick "
                        "(mission.max_yaw_stick)\n");
        }
        const std::string em = tune.mission.voxEmitter;
        vp.emitter = em == "off" ? VoxelNavModule::Params::Emitter::Off
                   : em == "on"  ? VoxelNavModule::Params::Emitter::On
                                 : VoxelNavModule::Params::Emitter::Strobe;
        std::string err;
        voxnav = VoxelNavModule::live(vp, parser.get<int>("voxel-width"),
                                      parser.get<int>("voxel-height"),
                                      parser.get<int>("voxel-fps"), &err);
        if (voxnav->isReady()) {
            tune.mission.useVoxel = true;
            std::printf("[voxel] D435i -> voxel -> plan ON (%s); the mission flies its plan\n",
                        voxnav->source()->name());
            // THE PIN (nav.realsense_pin): the SDK is not tested on the Pi, so
            // the version that passed this aircraft's bring-up is the known one.
            const std::string rsHave = rsdyn::versionString();
            if (!rsHave.empty()) {
                if (tune.mission.realsensePin.empty())
                    std::printf("[voxel] librealsense %s, no version pinned: once the bring-up checklist "
                                "passes on it, set nav.realsense_pin = %s\n", rsHave.c_str(), rsHave.c_str());
                else if (rsHave != tune.mission.realsensePin)
                    std::fprintf(stderr, "[voxel] WARNING: librealsense %s loaded, but this aircraft was "
                                         "brought up on %s (nav.realsense_pin). The SDK is not tested on the "
                                         "Pi: re-run the D435i bring-up checks before flying on it.\n",
                                 rsHave.c_str(), tune.mission.realsensePin.c_str());
            }
            if (vp.vio || vp.slam)
                std::printf("[voxel] %s ON (emitter %s): displacement source when the Pi "
                            "estimate and FC flow are both absent%s\n",
                            vp.slam ? ("ORB-SLAM3 via " + vp.slamSocket).c_str() : "VIO",
                            em.c_str(), vioToFc ? "; FED to the FC as ExternalNav" : "");
        } else {
            // Not silently: a flag that was asked for and did nothing reads,
            // in the air, exactly like a planner that saw nothing.
            std::fprintf(stderr, "[voxel] --voxel asked for, no D435i: %s\n"
                                 "        the mission stays on the corridor planner\n",
                         err.c_str());
        }
    }
    // nav.use_voxel in a config file with no voxel layer running would park
    // the mission in THINK for ever, waiting on a module that does not exist.
    // Hovering for ever is safe and looks exactly like a planner that sees
    // nothing, so say so and fall back.
    if (tune.mission.useVoxel && !(voxnav && voxnav->isReady())) {
        std::fprintf(stderr, "[voxel] nav.use_voxel is set but no voxel layer is "
                             "running (pass --voxel with a D435i); using the corridor\n");
        tune.mission.useVoxel = false;
    }

    // ---- flight controller backend
    std::unique_ptr<IFlightController> fc;
    const std::string fcSel = parser.get<std::string>("fc");
    if (fcSel == "msp")     fc = std::make_unique<MspBackend>();
    if (fcSel == "mavlink") {
        auto mb = std::make_unique<MavlinkBackend>();
        std::string up = parser.get<std::string>("fc-uplink");
        if (up.empty()) up = tune.fcUplink;
        MavlinkBackend::Uplink u;
        if (!MavlinkBackend::parseUplink(up, u)) {
            std::fprintf(stderr, "[fc] unknown uplink '%s' (auto|rc|attitude|velocity)\n",
                         up.c_str());
            return 1;
        }
        mb->setUplink(u);
        mb->setStickScale({tune.stickMps, tune.stickClimbMps, tune.stickYawDps});
        mb->setExpectVision(vioToFc);
        if (std::isfinite(tune.originLat) && std::isfinite(tune.originLon))
            mb->setEkfOrigin(tune.originLat, tune.originLon, tune.originAltM);
        std::printf("[mavlink] uplink %s; full stick = %.1f m/s, %.1f m/s climb, %.0f deg/s\n",
                    MavlinkBackend::uplinkName(u), double(tune.stickMps),
                    double(tune.stickClimbMps), double(tune.stickYawDps));
        fc = std::move(mb);
    }
    if (fcSel == "sim")     fc = std::make_unique<SimFcBackend>();
    if (fc && !fc->connect(parser.get<std::string>("fc-port"),
                           parser.get<int>("fc-baud"))) {
        // A serial port that is not there YET (a USB flight controller still
        // booting) is opened when it appears: the MAVLink backend keeps trying.
        const std::string fp = parser.get<std::string>("fc-port");
        const bool keep = fcSel == "mavlink" && !fp.empty() && fp[0] == '/' && !parser.get<bool>("bench-test");
        std::fprintf(stderr, "[fc] %s connect failed — %s\n", fcSel.c_str(),
                     keep ? "looking for it again every 2 s" : "running FC-less");
        if (!keep) fc.reset();
    }
    if (allowControl && !fc) {
        std::fprintf(stderr, "[fc] --allow-control set but no FC link; staying dry-run\n");
        allowControl = false;
    }
    // ---- bench-test mode: live telemetry table, no camera, no vision pipeline
    // (uses the raw FC directly, before it's handed to the I/O thread).
    if (parser.get<bool>("bench-test")) {
        if (!fc) {
            std::fprintf(stderr,
                "[bench] --bench-test requires --fc=msp (or mavlink). "
                "Pass --fc=msp --fc-port=/dev/ttyAMA0 --fc-baud=115200\n");
            return 1;
        }
        runBenchTest(*fc);
        fc->disconnect();
        return 0;
    }

    // THE BOX: ArduPilot flies, this program is its eyes. Its own loop, and nothing beside it.
    if (parser.get<bool>("station")) {
        auto* mb = dynamic_cast<MavlinkBackend*>(fc.get());
        if (!mb) {
            std::fprintf(stderr, "[station] needs ArduPilot: --fc=mavlink, and its port\n");
            return 1;
        }
        std::signal(SIGINT, quit_sig);
        std::signal(SIGTERM, quit_sig);
        return station::run(stationSet, *mb, allowControl, g_quit);
    }

    // Hand the FC to its own I/O thread so a slow/hung camera can't stall RC
    // (iNAV failsafes below ~5 Hz). From here the fly loop talks only to fcLink.
    FcLink fcLink(std::move(fc));
    fcLink.configure(assistMode, tune.rthAuxIdx, tune.rthAuxUs, tune.battCells);
    if (tune.rt.enable) fcLink.setRealtime(tune.rt.fcLinkPrio, tune.rt.controlCpu);  // F9
    {
        const bool hold = tune.mission.prxGroundHold || parser.get<bool>("prx-ground-hold");
        fcLink.proximityGroundHold(hold, tune.mission.prxHoldAltM);
        if (hold)
            std::printf("[prx] ground hold: the obstacle ring is sent as 'no reading' until armed and "
                        "%.1f m up -- ArduPilot's proximity pre-arm check is not a check while it holds\n",
                        double(tune.mission.prxHoldAltM));
    }
    fcLink.start();

    Controller       controller(tune.gains);
    StateEstimator   est;
    LocalSource      localSrc = LocalSource::NONE;   // the mission's frame when est is not running
    ModeManager      modes(tune.mode);
    RcCommandSource  rc(tune.rc);   // radio as a command source (mode/GO/steer)
    if (rc.enabled()) std::printf("[rc] command source active (mode/go/steer via AUX)\n");
    ScriptMode::Params scriptP;
    scriptP.detHfovDeg = tune.scriptDetHfovDeg;
    scriptP.detTiltDeg = tune.scriptDetTiltDeg;
    // One meaning of a full stick for the script's arithmetic and the uplink.
    scriptP.mpsPerStick     = tune.stickMps;
    scriptP.vertMpsPerStick = tune.stickClimbMps;
    register_standard_modes(modes, tune.mission, scriptP);   // FLY ASSIST ... AUTONOMY ... SCRIPT
    // A NAME THE RADIO CANNOT SELECT is a switch position that silently leaves
    // the last mode flying: refused here, on the ground.
    if (tune.rc.modeAux >= 0)
        for (const std::string& m : tune.rc.modeMap)
            if (!modes.find(m)) {
                std::fprintf(stderr, "[rc] rc.mode_map names '%s', which is not a mode\n", m.c_str());
                return 1;
            }
    // THE MISSION, compiled on the ground. Only the binary form is read here:
    // no text, no parser on the aircraft. A file that fails its checks stops
    // the program now, not at the line that would have broken in the air.
    std::string scriptPath = parser.get<std::string>("script");
    if (scriptPath.empty()) scriptPath = tune.scriptPath;
    if (!scriptPath.empty()) {
        auto* sm = static_cast<ScriptMode*>(modes.find("SCRIPT"));
        std::string serr;
        if (!sm || !sm->loadFile(scriptPath, &serr)) {
            std::fprintf(stderr, "[script] %s: %s\n", scriptPath.c_str(), serr.c_str());
            return 1;
        }
        std::printf("[script] loaded \"%s\" (%zu instructions) -- select SCRIPT, then GO\n",
                    sm->program().name.c_str(), sm->program().code.size());
    }
    const bool     autoStart = parser.get<bool>("auto");
    auto           tFeed = std::chrono::steady_clock::now();

    // ---- FPV camera (fpv_camera.hpp): its own thread, and never required
    const std::string camDev = parser.get<std::string>("camera");
    const int camW = parser.get<int>("width"), camH = parser.get<int>("height");
    std::unique_ptr<FpvCamera::Capture> capture;
    if (camDev != "none" && camDev != "-1" && !camDev.empty())
        capture = std::make_unique<V4l2Capture>(camDev, camW, camH);
    FpvCamera cam(std::move(capture));

    WorldModel wm;

    // Crash-survivable black box (opt-in via --blackbox=path). Logged once per
    // fly-loop tick from the snapshot; append-only + periodic fsync, so a
    // brownout/crash keeps everything written up to the last fsync.
    BlackBox blackBox;
    if (!parser.get<std::string>("blackbox").empty()) {
        if (blackBox.open(parser.get<std::string>("blackbox")))
            std::printf("[blackbox] logging to %s\n",
                        parser.get<std::string>("blackbox").c_str());
        else
            std::fprintf(stderr, "[blackbox] could not open %s — continuing without it\n",
                         parser.get<std::string>("blackbox").c_str());
    }

    ClickState click;
    const std::string win = "kestrel";
    if (display) {
        cv::namedWindow(win);
        cv::setMouseCallback(win, on_mouse, &click);
    }

    long   frameId    = 0;
    double fps        = 30.0;
    bool   wasAllow   = false;  // engage edge for the assist-baseline latch
    bool   auxWasHigh = false;  // edge for the AUX lock switch
    auto   tPrev   = std::chrono::steady_clock::now();
    auto   tLog    = tPrev;

    wm.with([&](WorldState& s){
        modes.select(!scriptPath.empty() ? "SCRIPT" : autoStart ? "AUTONOMY" : "FLY", s);
    });
    // Heavy perception, each on its own thread (SCHED_OTHER). The think tier
    // only if it has something to run: it costs two frame copies a frame.
    const bool thinks = navigate.isReady() || detect.isReady();
    if (thinks) deliberator.start(frameBus, wm);
    SensorThread voxThread;
    if (voxnav && voxnav->isReady()) voxThread.start(*voxnav, wm);
    cam.start();
    std::signal(SIGTERM, quit_sig);
    std::signal(SIGINT, quit_sig);

    // F9: put the fly loop on SCHED_FIFO so the Deliberator's inference can never
    // preempt control. Do it AFTER starting the Deliberator (which stays normal
    // priority and yields to us). Non-fatal if unprivileged.
    if (tune.rt.enable) rt::make_realtime("fly", tune.rt.flyPrio, tune.rt.controlCpu);

    // THE LOOP HAS ITS OWN CLOCK. It takes a frame when there is one and goes
    // on without it when there is not: telemetry, the failsafes, the radio,
    // the mission and the order to the FC run every pass, camera or no camera.
    // What a frame feeds goes stale instead, and its readers judge it by age.
    cv::Mat frame;
    while (!g_quit) {
        const bool haveFrame = cam.next(frame, cam.up() ? 0.05 : 0.033);
        if (haveFrame) ++frameId;
        const int fw = frame.empty() ? camW : frame.cols, fh = frame.empty() ? camH : frame.rows;

        // Stamp "now" for this tick — the timebase the perception staleness
        // checks (corridorFresh() etc.) compare their write-stamps against.
        wm.with([&](WorldState& s) { s.tickMonoS = monoNowS(); });

        // ---- flight-controller telemetry (snapshot from the I/O thread)
        FcTelemetry t;
        bool        haveTel = false;
        if (fcLink.haveFc()) {
            t = fcLink.telemetry();
            haveTel = t.linkUp;
            wm.with([&](WorldState& s) {
                vehicleFromTelemetry(t, monoNowS(), s);
            });
        }

        // ---- proximity to the FC's own avoidance (OBSTACLE_DISTANCE): a second,
        // independent path that ArduPilot runs whatever our planner decides. The
        // FcLink thread sends it only while fresh.
        if (fcLink.haveFc()) {
            const WorldState ps = wm.snapshot();
            if (ps.voxProxN > 0)
                fcLink.proximity(ps.voxProx, ps.voxProxN, ps.voxProxStampS);
            // VIO into EKF3, VALID frames only (fc_odometry.hpp).
            VisionOdom v;
            if (vioToFc && visionOdomFromWorld(ps, v)) fcLink.vision(v, ps.vioStampS);
        }

        // ---- target designation: mouse click (display) or AUX switch (in-flight).
        // The AUX switch locks onto whatever is at the centre of the view — the
        // in-flight equivalent of a click, for designating a subject to the
        // tracker (a sensing output; TRACK observes from hover, see controller).
        if (click.pending) { click.pending = false; track.requestLock(click.pt); }
        if (lockAux >= 0 && haveTel && lockAux < t.rcCount) {
            const bool hi = t.rc[lockAux] >= lockAuxUs;
            if (hi && !auxWasHigh)
                track.requestLock({fw / 2, fh / 2});   // lock frame centre
            else if (!hi && auxWasHigh)
                track.reset();                                         // release on switch low
            auxWasHigh = hi;
        }

        // ---- perception. FLY here (cheap, control-relevant): the tracker and
        // road-follow run every fast tick. THINK on the Deliberator's thread:
        // hand it the newest frame; it runs depth/detect/SLAM/planning at its own
        // pace and publishes into the world model without stalling this loop.
        if (haveFrame) {
            if (thinks) frameBus.publish(frame);
            PerfStats::Scope tt(perf(), "fly.track");
            track.run(frame, wm);
        }
        // The road, only for the mode that follows it (or the desk display):
        // it was 2-6 ms of every frame of every flight.
        if (haveFrame && roadOn && (display || wm.snapshot().behavior == Behavior::ROAD_FOLLOW)) {
            PerfStats::Scope tr(perf(), "fly.road");
            road.run(frame, wm);
        }

        // ---- behaviour + control
        const auto   tNow = std::chrono::steady_clock::now();
        const double dt   = std::chrono::duration<double>(tNow - tPrev).count();
        tPrev = tNow;
        fps   = 0.9 * fps + 0.1 / std::max(dt, 1e-6);
        // ---- --perf: where the frame time goes, measured on this board
        // (perf_stats.hpp). The fly loop's own period is recorded too.
        if (perfEveryS > 0.f) {
            perf().add("fly.period", dt * 1000.0);
            const double since = std::chrono::duration<double>(tNow - tPerf).count();
            if (since >= perfEveryS) {
                std::printf("%s\n", perf().line(since).c_str());
                std::fflush(stdout);
                perf().reset();
                tPerf = tNow;
            }
        }

        // ---- RC command source: the radio drives mode / GO / goal-steer (the
        // same world-model surfaces as the keyboard), so the drone is flyable
        // with no laptop. Runs before the arbiter so inputs take effect this tick.
        if (rc.enabled() && haveTel)
            wm.with([&](WorldState& s) { rc.update(t, modes, s, (float)dt); });

        // ---- state estimator (Pi-side EKF): predict, then fuse FC data.
        // Vision-odometry / SLAM fixes plug in here via est.updateVisionVelocity()
        // / est.updateVisionPose() once the P5 front-end exists.
        bool feeding = false;
        if (haveTel) {
            est.setHeading(t.yawDeg);
            est.predict((float)dt);
            fuseFcGps(est, t);          // only if the FC flies on GPS; a logged one is not fused
            est.updateBaro(t.baroAltM);

            // Inject the fused estimate back as synthetic GPS, rate-limited.
            if (feedGps && fcLink.haveFc() && est.hasOrigin() &&
                std::chrono::duration<double>(tNow - tFeed).count() >= feedPeriod) {
                ExtGps g;
                if (est.makeExtGps(g)) { fcLink.feedGps(g); feeding = true; }
                tFeed = tNow;
            }
        }
        const StateEstimator::State es = est.state();
        wm.with([&](WorldState& s) { estimateToWorld(es, feeding, s); });

        // UNLESS THE FC FLIES ON GPS THE PI-SIDE ESTIMATOR NEVER STARTS (it
        // initialises from a GPS fix only, and a logged GPS is not fused), so without this the mission hovers in SETTLE(no-est)
        // for ever. The FC's own flow-aided position is the displacement, when
        // EKF3 vouches for it -- see fc_odometry.hpp.
        // And with neither, VIO from the voxel layer (fc_odometry.hpp).
        if (!es.valid)
            wm.with([&](WorldState& s) { localEstimate(t, haveTel, monoNowS(), s, localSrc); });

        // Single control arbiter: safety layers (failsafe → iNAV RTH; obstacle →
        // HOLD) then the active mode module. Writes opMode/behavior/modeReason
        // into the world model itself.
        bool       rthTrigger = false;
        ControlCmd cmd;
        ControlCtx cctx;
        cctx.controller = &controller;
        cctx.frameW = fw; cctx.frameH = fh; cctx.dt = (float)dt;
        wm.with([&](WorldState& s) { cmd = modes.tick(s, cctx, rthTrigger); });

        // A SCRIPT HANDING A DETECTION TO THE TRACKER (`track door`): the
        // detector's box becomes the lock -- its centre, its size.
        {
            static int lastReq = 0, lastRel = 0;
            const WorldState ts = wm.snapshot();
            if (ts.trackRequestSeq != lastReq) {
                lastReq = ts.trackRequestSeq;
                const cv::Rect& b = ts.trackRequestBox;
                track.requestLock({b.x + b.width / 2, b.y + b.height / 2},
                                  std::max(b.width, b.height));
            }
            if (ts.trackReleaseSeq != lastRel) { lastRel = ts.trackReleaseSeq; track.reset(); }
        }

        // On the dry→live engage edge, latch the operator's current channels. In
        // assist this makes the stick takeover bumpless; in TOTAL autonomy it is
        // the AUX (arm/mode switch) fallback if live MSP_RC ever drops out — so
        // it must NOT be gated on assist, or total autonomy has no AUX source at
        // all and the backend has to refuse to send.
        if (allowControl && !wasAllow && fcLink.haveFc()) fcLink.latchBaseline();
        wasAllow = allowControl;

        // Hand intent to the I/O thread. Failsafe → RTH; a released command
        // (valid=false, e.g. FLY/SHADOW) is passed as not-live so the thread
        // sends nothing (operator/iNAV flies); an active command sends live.
        const bool landReq = wm.snapshot().fcRequest == WorldState::FcRequest::LAND;
        const bool sent = orderFc(fcLink, cmd, rthTrigger, landReq, allowControl);

        // THE PILOT'S OSD LINE (kestrel_osd.lua): our mode, whether commands
        // are really sent (LIVE) or only computed (DRY), the uplink in force,
        // the GO latch and a script's state -- "SCRIPT LIVE VEL GO DOOR".
        if (fcLink.haveFc()) {
            const WorldState os = wm.snapshot();
            char head[32], tail[40];
            std::snprintf(head, sizeof(head), "%s %s",
                          rthTrigger ? "RTH" : landReq ? "LAND"
                          : modes.active() ? modes.active()->name() : "-",
                          allowControl ? "LIVE" : "DRY");
            std::snprintf(tail, sizeof(tail), "%s%s%s", os.missionGo ? " GO" : "",
                          os.scriptActive && !os.scriptState.empty() ? " " : "",
                          os.scriptActive ? os.scriptState.c_str() : "");
            fcLink.status(head, tail);
        }

        wm.with([&](WorldState& s) {
            s.fps = fps; s.frameId = frameId;
            s.control = cmd;  s.controlActive = sent;
        });
        const WorldState snap = wm.snapshot();   // post-arbiter, for display/telemetry

        // Black box: one fixed record per tick, post-arbiter (captures the
        // command actually issued + whether it was sent live).
        if (blackBox.isOpen()) blackBox.log(snap);

        // ---- telemetry line ~2x/sec (LLM scene-state input)
        if (std::chrono::duration<double>(tNow - tLog).count() >= 0.5) {
            tLog = tNow;
            std::printf("%s\n", wm.snapshot().brief().c_str());
            // Think-tier watchdog: the deliberator stamps every loop pass, so a
            // large age means a module has it wedged — its outputs are going
            // stale (the freshness gates are already ignoring them).
            if (deliberator.running() && deliberator.lastTickAgeS() > 2.0)
                std::fprintf(stderr, "[think] WARNING: deliberator stalled %.1fs — "
                             "perception outputs stale\n", deliberator.lastTickAgeS());
            if (voxThread.running() && voxThread.lastTickAgeS() > 2.0)
                std::fprintf(stderr, "[voxel] WARNING: no pass for %.1fs -- the D435i is not answering; "
                             "map, obstacle ring and VIO are stale\n", voxThread.lastTickAgeS());
            std::fflush(stdout);
        }

        // ---- display. Reads ONLY the thread-safe world-model snapshot — never
        // the think-tier modules' internals (which another thread is writing).
        if (display && haveFrame) {
            // Overlays only draw FRESH data — a stale arrow looks live and
            // invites trusting a corridor nobody is computing anymore.
            if (snap.corridorFresh(0.7f)) {   // corridor steer target (think tier)
                const cv::Point ctr(frame.cols / 2, frame.rows / 2);
                const cv::Point tgt((int)snap.corridorHeading.x, (int)snap.corridorHeading.y);
                const cv::Scalar col = snap.corridorDecisive ? cv::Scalar(0, 255, 128)
                                                             : cv::Scalar(0, 200, 255);
                cv::arrowedLine(frame, ctr, tgt, col, 2, cv::LINE_AA, 0, 0.25);
                cv::circle(frame, tgt, 6, col, snap.corridorDecisive ? 2 : 1, cv::LINE_AA);
            }
            if (snap.targetValid) {
                const cv::Scalar col = snap.targetLocked
                    ? (snap.targetCoast ? cv::Scalar(60, 180, 255) : cv::Scalar(80, 220, 80))
                    : cv::Scalar(60, 60, 230);
                cv::rectangle(frame, snap.targetBox, col, 2);
            }
            for (const auto& d : snap.detections) {
                cv::rectangle(frame, d.box, {0, 200, 255}, 2);
                cv::putText(frame, d.label, d.box.tl() + cv::Point(0, -4),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 200, 255}, 1);
            }
            if (snap.roadFresh(1.0f)) {   // road centreline arrow, bottom centre
                const int bx = frame.cols / 2;
                const cv::Point tip(bx + (int)(snap.roadOffset * frame.cols / 2),
                                    frame.rows / 3);
                cv::arrowedLine(frame, {bx, frame.rows - 4}, tip,
                                {80, 255, 80}, 2, cv::LINE_AA, 0, 0.25);
            }
            char autohud[48] = "";
            if (snap.missionActive)
                std::snprintf(autohud, sizeof(autohud), "  %s:%s",
                              snap.shadowActive ? "SHADOW" : "AUTO", snap.missionPhase.c_str());
            const char* ctlStr = (allowControl && sent)
                ? (assistMode ? "LIVE/assist" : "LIVE/total") : "dry";
            char hud[160];
            std::snprintf(hud, sizeof(hud), "%s  %s  ctl:%s  %.0ffps",
                          snap.opMode.c_str(), snap.modeReason.c_str(), ctlStr, fps);
            if (autohud[0]) std::strncat(hud, autohud, sizeof(hud)-std::strlen(hud)-1);
            cv::putText(frame, hud, {8, 22}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                        {255, 255, 255}, 2);

            if (lockAux >= 0) {   // centre designation reticle for the AUX lock
                cv::drawMarker(frame, {frame.cols / 2, frame.rows / 2},
                               {200, 200, 200}, cv::MARKER_CROSS, 18, 1, cv::LINE_AA);
            }

            if (snap.missionActive) {   // AUTONOMY goal-direction arrow (rel. to nose)
                float gr = snap.missionGoalBearing - snap.vehYawDeg;
                while (gr > 180.f) gr -= 360.f; while (gr <= -180.f) gr += 360.f;
                const float a = gr * kDeg2Rad;
                const cv::Point c0(frame.cols / 2, frame.rows / 2);
                const cv::Point tip(c0.x + (int)(70 * std::sin(a)),
                                    c0.y - (int)(70 * std::cos(a)));
                const cv::Scalar gcol = snap.missionGo ? cv::Scalar(80, 255, 80)
                                                       : cv::Scalar(60, 180, 255);
                cv::arrowedLine(frame, c0, tip, gcol, 3, cv::LINE_AA, 0, 0.3);
                cv::putText(frame, snap.missionGo ? "GO" : "ARMED (g=go , .=steer NESW=set)",
                            {c0.x + 10, c0.y}, cv::FONT_HERSHEY_SIMPLEX, 0.45, gcol, 1);
            }

            // SHADOW: draw the intended (dry-run) command the autonomy WOULD send
            // — forward = pitch, lateral = yaw — in magenta so it can't be
            // mistaken for live control. The operator is flying; this is advisory.
            if (snap.shadowActive && snap.shadowCmd.valid) {
                const cv::Point c0(frame.cols / 2, frame.rows * 2 / 3);
                const cv::Point tip(c0.x + (int)(snap.shadowCmd.yaw   *  60.f),
                                    c0.y - (int)(snap.shadowCmd.pitch * 120.f));
                const cv::Scalar mag(230, 60, 230);
                cv::arrowedLine(frame, c0, tip, mag, 2, cv::LINE_AA, 0, 0.3);
                cv::putText(frame, "intent", {c0.x + 8, c0.y + 4},
                            cv::FONT_HERSHEY_SIMPLEX, 0.4, mag, 1);
            }

            cv::imshow(win, frame);
        }
        if (display) {
            const int kx = cv::waitKeyEx(1);          // full code (keeps arrows)
            const int k  = kx & 0xFF;                 // letter keys

            // AUTONOMY steering: pick a direction (arrows or , . ), press GO (g).
            // Any command source could set these — here it's the keyboard.
            const int kLeft = 65361, kUp = 65362, kRight = 65363;  // GTK arrow codes
            if (kx == kLeft  || k == ',') wm.with([&](WorldState& s){ s.missionGoalBearing -= 15.f; });
            if (kx == kRight || k == '.') wm.with([&](WorldState& s){ s.missionGoalBearing += 15.f; });
            if (kx == kUp)                wm.with([&](WorldState& s){ s.missionGoalBearing = s.vehYawDeg; });
            // Absolute-heading quick-set ("advance in direction X" in one press),
            // distinct from the relative ±15° nudge above. Uppercase so it can't
            // collide with the lowercase mode-select keys (s=ASSIST, w=WAYPOINT).
            if (k == 'N') wm.with([&](WorldState& s){ s.missionGoalBearing = 0.f;   });
            if (k == 'E') wm.with([&](WorldState& s){ s.missionGoalBearing = 90.f;  });
            if (k == 'S') wm.with([&](WorldState& s){ s.missionGoalBearing = 180.f; });
            if (k == 'W') wm.with([&](WorldState& s){ s.missionGoalBearing = 270.f; });
            if (k == 'g') { wm.with([&](WorldState& s){ s.missionGo = !s.missionGo; });
                            std::printf("[auto] %s\n",
                                        wm.snapshot().missionGo ? "GO" : "STOP (hover)"); }

            if (k == 27 || k == 'q') break;
            if (k == 'r') track.reset();
            if (k == '1') track.setBackend(Backend::CSRT);
            if (k == '2') track.setBackend(Backend::KCF);
            if (k == '3') track.setBackend(Backend::FLOW);
            if (k == '4') track.setBackend(Backend::MOSSE);
            // Mode selection by name (registry). x = abort → iNAV RTH.
            auto setm = [&](const char* n){
                wm.with([&](WorldState& s){ modes.select(n, s); });
                std::printf("[mode] %s\n", n); };
            if (k == 'f') setm("FLY");
            if (k == 's') setm("ASSIST");
            if (k == 'k') setm("LOCK_ON");
            if (k == 'o') setm("FOLLOW_ROAD");
            if (k == 'w') setm("WAYPOINT");
            if (k == 'a') setm("AUTONOMY");
            if (k == 'y') setm("SHADOW");
            if (k == 'h') setm("HOLD");
            if (k == 'x') { modes.requestAbort(); std::printf("[mode] ABORT -> RTH\n"); }
            if (k == ' ') {
                allowControl = !allowControl && fcLink.haveFc();
                std::printf("[ctl] %s\n", allowControl ? "LIVE — sending control"
                                                       : "dry-run");
            }
        }
    }

    fcLink.stop();               // first: joins, hands back any stick override, disconnects
    blackBox.close();            // final flush + fsync
    voxThread.stop();            // these wait for their camera to answer or time out
    cam.stop();
    deliberator.stop();
    return 0;
}
