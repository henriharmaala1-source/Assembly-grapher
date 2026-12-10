// ---------------------------------------------------------------------------
// kestrel dock -- DRONE IN A BOX, against ArduPilot SITL, with ONE downward
// camera.
//
// The sortie a dock flies every time:
//   1. LID OPENS; take off from the pad, straight up out of the box
//   2. LID CLOSES behind it; fly out (--out m, on a bearing from the seed)
//   3. come home on GNSS -- which has DRIFTED by --gps-error m since takeoff
//      (SITL's GPS glitch, ramped in slowly as real drift is), in --wind
//   4. hold over home at --approach m; LID OPENS
//   5. LAND: ArduPilot's own precision landing (PLND_TYPE 1) steering onto the
//      pad from LANDING_TARGET messages -- the angles to the pad's centre
//      that the downward camera finds (navcore/fiducial.hpp)
//   6. touchdown: PUSHERS centre the aircraft on the charging contacts and
//      square it to the box; LID CLOSES
//
// SITL knows nothing of the box: it is ground to SITL. So the box is judged
// here, against SITL's TRUE position, at every SIM_STATE:
//   - the rotors (a --radius disc at the airframe) inside the walls' footprint
//     below their top is CONTACT WITH THE RIM: motors cut, as in a crash
//   - touching down outside the box is a MISS
//   - inside: the pushers can square an X quad to the nearest 90 deg if it is
//     within 30 deg of it; further than that they jam
// DOCKED means inside, no contact, squared.
//
// --no-camera flies the same sortie with no LANDING_TARGET: GNSS alone, the
// baseline. Everything else -- the drift, the wind, the seed -- is the same.
//
// The camera is rendered from SITL's true pose (nav-sim/dock_world.hpp): the
// walls' shadows across the marker, the aircraft's own shadow on the pad,
// auto-exposure, noise. Start SITL with nav-sim/sitl/kestrel_dock.parm.
// ---------------------------------------------------------------------------
#include "kestrel_dock.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "dock_world.hpp"
#include "fiducial.hpp"
#include "geo_memory.hpp"
#include "mavlink_v2.hpp"
#include "sitl_plant.hpp"

namespace kdock {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMPerDegLat = 111319.49;

struct Opt {
    std::string connect = "tcp:127.0.0.1:5760";
    unsigned seed = 1;
    float out = 120.f, alt = 20.f, approach = 8.f;
    float gpsError = 2.5f, wind = 3.f;
    bool camera = true;
    float sunEl = -1.f, sunAz = 0.f;   // < 0: from the seed
    float boxYaw = -1.f;               // < 0: from the seed
    float radius = 0.33f;              // the rotors' reach from the airframe's centre
    float fps = 20.f;
    float timeout = 300.f;             // s of SITL time after takeoff
    std::string csv, shot;
};

void usage() {
    std::printf(
        "kestrel dock [--connect tcp:HOST:PORT] [--seed N] [--out M] [--alt M] [--approach M]\n"
        "             [--gps-error M] [--wind M/S] [--no-camera] [--sun ELEV,AZ] [--box-yaw DEG]\n"
        "             [--radius M] [--fps HZ] [--timeout S] [--csv FILE] [--shot PREFIX]\n"
        "  DRONE IN A BOX on ArduPilot SITL with one downward camera: take off from the dock,\n"
        "  fly out, come home on drifted GNSS, and land back in the box with ArduPilot's\n"
        "  precision landing steered by the camera's fix on the pad's marker (LANDING_TARGET).\n"
        "  Start SITL with nav-sim/sitl/kestrel_dock.parm (RUN_ME_windows.txt, DOCK).\n"
        "  --out       how far it flies out (default 120 m), at --alt (default 20 m)\n"
        "  --approach  the height it holds over home before landing (default 8 m)\n"
        "  --gps-error how far GNSS has drifted by the return (default 2.5 m; 0 = none)\n"
        "  --wind      steady wind with turbulence (default 3 m/s)\n"
        "  --no-camera the baseline: the same sortie, landing on GNSS alone\n"
        "  --sun, --box-yaw   the light and the box's rotation (default: from the seed)\n"
        "  --radius    the rotors' reach (default 0.33 m: a 7-inch quad)\n"
        "  --csv FILE  append a row; --shot PREFIX: _cam8m/_cam3m/_cam1m.png (what the camera\n"
        "              saw, with its fix) and _top.png (the box, the track, the touchdown)\n"
        "  exit: 0 docked, 8 not docked (rim / miss / not squared), 2 usage, 3 SITL failure\n");
}

bool parse(const std::vector<std::string>& a, Opt& o, std::string& why) {
    for (size_t i = 0; i < a.size(); ++i) {
        const std::string& k = a[i];
        const bool more = i + 1 < a.size();
        auto num = [&](float& v) {
            if (!more) { why = k + " needs a value"; return false; }
            v = float(std::atof(a[++i].c_str()));
            return true;
        };
        if (k == "--connect" && more) o.connect = a[++i];
        else if (k == "--seed" && more) o.seed = unsigned(std::atoi(a[++i].c_str()));
        else if (k == "--out") { if (!num(o.out)) return false; }
        else if (k == "--alt") { if (!num(o.alt)) return false; }
        else if (k == "--approach") { if (!num(o.approach)) return false; }
        else if (k == "--gps-error") { if (!num(o.gpsError)) return false; }
        else if (k == "--wind") { if (!num(o.wind)) return false; }
        else if (k == "--no-camera") o.camera = false;
        else if (k == "--sun" && more) {
            if (std::sscanf(a[++i].c_str(), "%f,%f", &o.sunEl, &o.sunAz) != 2) { why = "--sun ELEV,AZ"; return false; }
        } else if (k == "--box-yaw") { if (!num(o.boxYaw)) return false; }
        else if (k == "--radius") { if (!num(o.radius)) return false; }
        else if (k == "--fps") { if (!num(o.fps)) return false; }
        else if (k == "--timeout") { if (!num(o.timeout)) return false; }
        else if (k == "--csv" && more) o.csv = a[++i];
        else if (k == "--shot" && more) o.shot = a[++i];
        else { why = "unknown argument " + k; return false; }
    }
    if (o.alt < 5 || o.alt > 100) { why = "--alt 5..100 m"; return false; }
    if (o.approach < 3 || o.approach > o.alt) { why = "--approach 3 m .. --alt"; return false; }
    if (o.fps < 2 || o.fps > 60) { why = "--fps 2..60"; return false; }
    if (o.gpsError < 0 || o.gpsError > 20) { why = "--gps-error 0..20 m"; return false; }
    return true;
}

// The shortest distance from (x, y) to an axis-aligned rectangle.
double rectDist(double x, double y, double x0, double x1, double y0, double y1) {
    const double dx = std::max({x0 - x, 0.0, x - x1}), dy = std::max({y0 - y, 0.0, y - y1});
    return std::hypot(dx, dy);
}

}  // namespace

int run(const std::vector<std::string>& args) {
    for (const auto& a : args)
        if (a == "--help" || a == "-h") { usage(); return 0; }
    Opt o;
    std::string why;
    if (!parse(args, o, why)) {
        std::fprintf(stderr, "[dock] %s\n", why.c_str());
        usage();
        return 2;
    }
    std::mt19937 rng(o.seed * 2654435761u + 11u);
    std::uniform_real_distribution<double> U(0, 1);
    DockScene scene;
    scene.groundSeed = o.seed;
    scene.geom.yawDeg = o.boxYaw >= 0 ? o.boxYaw : float(U(rng) * 90);
    scene.sunElevDeg = o.sunEl >= 0 ? o.sunEl : float(25 + U(rng) * 45);
    scene.sunAzDeg = o.sunEl >= 0 ? o.sunAz : float(U(rng) * 360);
    scene.droneRadiusM = 0.25f;
    const double outBrg = U(rng) * 2 * kPi;
    const double driftBrg = U(rng) * 2 * kPi;
    const double windDir = U(rng) * 360;
    const geo::Pinhole cam = geo::Pinhole::fromHfov(640, 480, 100.f);
    const DockGeom& G = scene.geom;
    std::printf("[dock] seed %u: box turned %.0f deg, sun %.0f/%.0f, out %.0f m on %.0f deg at %.0f m, GNSS drift "
                "%.1f m, wind %.1f m/s from %.0f; %s\n",
                o.seed, G.yawDeg, scene.sunElevDeg, scene.sunAzDeg, o.out, outBrg * 180 / kPi, o.alt, o.gpsError,
                o.wind, windDir, o.camera ? "CAMERA -> precision landing" : "NO camera: GNSS landing (baseline)");

    ksitl::SitlParams sp;
    sp.connect = o.connect;
    sp.takeoffM = o.alt;
    sp.startTimeoutS = 180.0;
    ksitl::SitlPlant plant(sp);
    if (!plant.connect()) { std::fprintf(stderr, "[dock] %s\n", plant.failure().c_str()); return 3; }
    plant.start(sim::CamPose{}, 0.f);
    MavlinkBackend& fc = plant.fc();

    std::printf("[dock] LID OPENS\n");
    sim::CamPose truth;
    while (!plant.ready(truth)) {
        if (plant.stage() == ksitl::SitlPlant::Stage::FAILED) {
            std::fprintf(stderr, "[dock] %s\n", plant.failure().c_str());
            return 3;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    // Where home is in the FC's local frame: where it stood, per its EKF.
    FcTelemetry tel;
    fc.poll(tel);
    const double t0 = plant.timeS();
    std::printf("[dock] t=%.0f s  airborne at %.0f m; LID CLOSES\n", 0.0, double(truth.u));
    fc.setParam("SIM_WIND_DIR", float(windDir));
    fc.setParam("SIM_WIND_SPD", o.wind);
    fc.setParam("SIM_WIND_TURB", o.wind > 0 ? 0.5f * o.wind : 0.f);

    // The run.
    enum Phase { OUT, HOME, HOLD, LAND, DONE } phase = OUT;
    const char* phaseName[] = {"OUT", "HOME", "HOLD", "LAND", "DONE"};
    double homeN = 0, homeE = 0, homeD = 0;
    bool homeSet = false;
    double tPhase = 0, lastCam = -1e9, lastGlitch = -1e9, lastTarget = -1e9, holdSince = -1, lastPos = -1e9;
    float lastNorth = 0.f, squareErr = 0.f;
    double lastNorthT = -1e9;
    int frames = 0, fixes = 0, sent = 0, bigFix = 0, smallFix = 0;
    float firstFixH = -1, lowestFixH = 1e9f;
    bool contact = false, touchdown = false;
    double contactH = 0, tdX = 0, tdY = 0, tdYaw = 0;
    std::vector<cv::Point2d> track;
    std::vector<std::pair<float, cv::Mat>> shots;       // (height, annotated frame)
    float nextShotH[3] = {8.f, 3.f, 1.f};
    const double lat0 = fc.simTruth().latDeg;
    double minRimClear = 1e9;
    for (;;) {
        plant.ready(truth);
        const double t = plant.timeS() - t0;
        fc.poll(tel);
        if (!homeSet && tel.localValid) {
            homeN = tel.localN; homeE = tel.localE; homeD = tel.localD + truth.u;   // the ground under it
            homeSet = true;
        }
        const MavlinkBackend::SimTruth& st = fc.simTruth();
        const double h = truth.u - 0.15;                 // skids above the ground (SitlPlant: +0.15 camera)
        double bx, by;
        scene.toBox(truth.e, truth.n, bx, by);
        if (track.empty() || std::hypot(truth.e - track.back().x, truth.n - track.back().y) > 0.05)
            track.push_back({truth.e, truth.n});

        // ---- GNSS drift: ramped in over the first 60 s, then held ----
        if (t - lastGlitch >= 1.0 && o.gpsError > 0) {
            lastGlitch = t;
            const double k = std::min(1.0, t / 60.0);
            const double dN = k * o.gpsError * std::cos(driftBrg), dE = k * o.gpsError * std::sin(driftBrg);
            fc.setParam("SIM_GPS1_GLTCH_X", float(dN / kMPerDegLat));
            fc.setParam("SIM_GPS1_GLTCH_Y", float(dE / (kMPerDegLat * std::cos(lat0 * kPi / 180))));
        }

        // ---- the box, judged on the truth ----
        const double a = G.openHalf, w = G.wallT;
        const double rotorH = h + 0.08;
        if (rotorH < G.wallH && !contact && phase != DONE) {
            const double dmin = std::min({rectDist(bx, by, -(a + w), a + w, a, a + w),
                                          rectDist(bx, by, -(a + w), a + w, -(a + w), -a),
                                          rectDist(bx, by, a, a + w, -a, a), rectDist(bx, by, -(a + w), -a, -a, a)});
            if (phase == LAND) minRimClear = std::min(minRimClear, dmin - o.radius);
            if (dmin < o.radius) {
                contact = true;
                contactH = h;
                std::printf("[dock] t=%.1f s  CONTACT WITH THE RIM at %.2f m up, %.2f m from the pad's centre: motors cut\n",
                            t, h, std::hypot(bx, by));
                plant.crash();
            }
        }

        // ---- the camera ----
        if (t - lastCam >= 1.0 / o.fps) {
            lastCam = t;
            const geo::CamPose cp =
                geo::CamPose::fromAttitude(truth.e, truth.n, float(std::max(0.05, h + 0.05)), truth.rollDeg,
                                           truth.pitchDeg, truth.yawDeg);
            const cv::Mat frame = scene.render(cam, cp, unsigned(o.seed * 100003u + unsigned(frames)));
            ++frames;
            const auto dets = fid::detect(frame, scene.pad);
            const fid::PadFix fx = fid::padFix(dets, scene.pad, cam.fx);
            if (fx.ok) {
                ++fixes;
                (fx.id == 0 ? bigFix : smallFix)++;
                if (firstFixH < 0) {
                    firstFixH = float(h);
                    std::printf("[dock] t=%.1f s  PAD IN SIGHT at %.1f m up (%s marker)\n", t, h,
                                fx.id == 0 ? "big" : "small");
                }
                lowestFixH = std::min(lowestFixH, float(h));
                lastNorth = fx.padNorthDeg;
                lastNorthT = t;
                if (o.camera && phase >= HOLD && phase != DONE) {
                    const float ax = float(std::atan((fx.centre.x - cam.cx) / cam.fx));
                    const float ay = float(std::atan((fx.centre.y - cam.cy) / cam.fy));
                    if (fc.sendLandingTarget(ax, ay, fx.distM)) { ++sent; lastTarget = t; }
                }
            }
            if (!o.shot.empty() && phase >= HOLD)
                for (float& nh : nextShotH)
                    if (nh > 0 && h <= nh + 0.2) {
                        cv::Mat c;
                        cv::cvtColor(frame, c, cv::COLOR_GRAY2BGR);
                        for (const auto& d : dets)
                            for (int i = 0; i < 4; ++i)
                                cv::line(c, d.corners[i], d.corners[(i + 1) % 4], d.id == 0 ? cv::Scalar(0, 220, 0)
                                                                                         : cv::Scalar(0, 200, 255), 2);
                        if (fx.ok) cv::drawMarker(c, fx.centre, cv::Scalar(255, 0, 255), cv::MARKER_CROSS, 24, 2);
                        char txt[96];
                        std::snprintf(txt, sizeof txt, "%.1f m up  %s", h, fx.ok ? (fx.id == 0 ? "big marker" : "small marker") : "no fix");
                        cv::putText(c, txt, {10, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
                        shots.push_back({nh, c});
                        nh = -1;
                    }
        }

        // ---- the sortie ----
        // Position targets at 5 Hz: GUIDED holds the last one.
        const bool sendPos = t - lastPos >= 0.2;
        if (sendPos) lastPos = t;
        switch (phase) {
        case OUT: {
            const double n = homeN + o.out * std::cos(outBrg), e = homeE + o.out * std::sin(outBrg);
            if (sendPos) fc.sendPositionLocal(float(n), float(e), float(homeD - o.alt));
            if (tel.localValid && std::hypot(tel.localN - n, tel.localE - e) < 3.0) {
                phase = HOME;
                tPhase = t;
                std::printf("[dock] t=%.0f s  out at %.0f m; heading home\n", t, o.out);
            }
            break;
        }
        case HOME:
            if (sendPos) fc.sendPositionLocal(float(homeN), float(homeE), float(homeD - o.approach));
            if (tel.localValid && std::hypot(tel.localN - homeN, tel.localE - homeE) < 1.0 &&
                std::fabs(tel.localD - (homeD - o.approach)) < 1.0 && std::hypot(st.vN, st.vE) < 0.4) {
                if (holdSince < 0) holdSince = t;
                if (t - holdSince > 3.0) {
                    phase = HOLD;
                    tPhase = t;
                    std::printf("[dock] t=%.0f s  over home (its GNSS says) at %.0f m -- truly %.1f m from the pad; "
                                "LID OPENS\n", t, o.approach, std::hypot(truth.e, truth.n));
                }
            } else {
                holdSince = -1;
            }
            break;
        case HOLD: {
            // SQUARE TO THE BOX while the lid opens: the pushers can square an
            // X quad only within 30 deg, and nothing else turns it (found in
            // 8 m/s wind: on the pad, 30+ deg off, pushers jammed). The camera
            // says how the pad's north lies in the image; the nose is its
            // negative; turn it onto the nearest quarter.
            double yawErr = 1e9;
            float yawCmd = std::numeric_limits<float>::quiet_NaN();
            if (o.camera && t - lastNorthT < 0.5) {
                yawErr = std::remainder(-double(lastNorth), 90.0);
            } else if (!o.camera) {
                // The baseline squares too, as any dock would: on the box's
                // configured heading and the compass. The comparison is about
                // POSITION; both arms get the same chance at the yaw.
                yawErr = std::remainder(double(tel.yawDeg) - double(G.yawDeg), 90.0);
            }
            if (yawErr < 1e8) {
                yawCmd = float((tel.yawDeg - yawErr) * kPi / 180.0);
                squareErr = float(yawErr);
            }
            if (sendPos) fc.sendPositionLocal(float(homeN), float(homeE), float(homeD - o.approach), yawCmd);
            const bool squared = std::fabs(yawErr) < 3.0;
            if (t - tPhase > 6.0 && (squared || t - tPhase > 20.0)) {     // the lid takes 6 s
                fc.setMode(FcMode::LAND);
                phase = LAND;
                tPhase = t;
                std::printf("[dock] t=%.0f s  LAND%s%s\n", t, o.camera ? " (precision: the camera's fix -> PLND)" : "",
                            squared ? "; squared to the box" : "; NOT squared (no marker to square on)");
                std::printf("[dock]           heading %.1f deg off the box's square\n", double(squareErr));
            }
            break;
        }
        case LAND:
            if (fc.copterMode() != mav::COPTER_LAND && t - tPhase > 3.0 && !contact) {
                fc.setMode(FcMode::LAND);
                tPhase = t;
            }
            if (!fc.armedByFc() && h < 0.3) {
                touchdown = true;
                tdX = bx;
                tdY = by;
                tdYaw = truth.yawDeg - G.yawDeg;
                phase = DONE;
            }
            if (contact && !fc.armedByFc()) phase = DONE;
            break;
        case DONE:
            break;
        }
        (void)phaseName;
        if (phase == DONE) break;
        if (t > o.timeout) {
            std::printf("[dock] TIMEOUT after %.0f s (in %s)\n", t, phaseName[phase]);
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }
    (void)lastTarget;

    // ---- the verdict ----
    const double a = G.openHalf;
    const double off = std::hypot(tdX, tdY);
    const double sq = std::fabs(std::remainder(tdYaw, 90.0));
    std::string verdict;
    int rc = 8;
    if (contact) verdict = "HIT THE RIM";
    else if (!touchdown) verdict = "NEVER TOUCHED DOWN";
    else if (std::fabs(tdX) > a || std::fabs(tdY) > a) verdict = "MISSED THE BOX";
    else if (sq > 30.0) verdict = "ON THE PAD, NOT SQUARED (pushers jam)";
    else { verdict = "DOCKED: pushers centred it, contacts made, LID CLOSES"; rc = 0; }
    std::printf("[dock] camera: %d frames, pad fixed in %d (big %d, small %d), first at %.1f m, lowest %.1f m; "
                "%d LANDING_TARGET sent\n",
                frames, fixes, bigFix, smallFix, firstFixH, lowestFixH < 1e8f ? lowestFixH : -1.f, sent);
    if (touchdown)
        std::printf("[dock] touchdown %.2f m from the pad's centre (box x %+.2f, y %+.2f), %.0f deg off square; "
                    "closest the rotors came to a wall: %.2f m\n",
                    off, tdX, tdY, sq, minRimClear < 1e8 ? minRimClear : -1.0);
    std::printf("[dock] RESULT %s\n", verdict.c_str());

    if (!o.csv.empty()) {
        const bool fresh = !std::ifstream(o.csv).good();
        std::ofstream f(o.csv, std::ios::app);
        if (fresh)
            f << "seed,camera,gps_error_m,wind_ms,box_yaw,sun_el,sun_az,verdict,docked,contact,touchdown_m,x,y,"
                 "yaw_off_deg,rim_clear_m,frames,fixes,first_fix_m,lowest_fix_m,targets_sent\n";
        char row[512];
        std::snprintf(row, sizeof row, "%u,%d,%.1f,%.1f,%.0f,%.0f,%.0f,\"%s\",%d,%d,%.3f,%.3f,%.3f,%.1f,%.3f,%d,%d,%.1f,%.1f,%d\n",
                      o.seed, o.camera ? 1 : 0, o.gpsError, o.wind, G.yawDeg, scene.sunElevDeg, scene.sunAzDeg,
                      verdict.c_str(), rc == 0 ? 1 : 0, contact ? 1 : 0, touchdown ? off : -1.0, tdX, tdY, sq,
                      minRimClear < 1e8 ? minRimClear : -1.0, frames, fixes, firstFixH,
                      lowestFixH < 1e8f ? lowestFixH : -1.f, sent);
        f << row;
    }
    if (!o.shot.empty()) {
        const char* names[] = {"_cam8m.png", "_cam3m.png", "_cam1m.png"};
        for (const auto& s : shots) {
            const int i = s.first > 5 ? 0 : s.first > 2 ? 1 : 2;
            cv::imwrite(o.shot + names[i], s.second);
        }
        // Top-down: the box, the last 6 m of track, the touchdown footprint.
        const int S = 600;
        const double scale = S / 6.0;     // 6 m across
        cv::Mat top(S, S, CV_8UC3, cv::Scalar(70, 90, 70));
        auto P = [&](double x, double y) { return cv::Point(int(S / 2 + x * scale), int(S / 2 - y * scale)); };
        const double w = G.wallT;
        cv::rectangle(top, P(-(a + w), a + w), P(a + w, -(a + w)), cv::Scalar(90, 90, 90), cv::FILLED);
        cv::rectangle(top, P(-a, a), P(a, -a), cv::Scalar(60, 60, 60), cv::FILLED);
        const float hp = 0.5f * scene.pad.padM;
        cv::rectangle(top, P(-hp, hp), P(hp, -hp), cv::Scalar(215, 215, 215), cv::FILLED);
        for (size_t i = 1; i < track.size(); ++i) {
            double x0, y0, x1, y1;
            scene.toBox(track[i - 1].x, track[i - 1].y, x0, y0);
            scene.toBox(track[i].x, track[i].y, x1, y1);
            if (std::hypot(x1, y1) < 3.0) cv::line(top, P(x0, y0), P(x1, y1), cv::Scalar(0, 220, 255), 1, cv::LINE_AA);
        }
        if (touchdown)
            cv::circle(top, P(tdX, tdY), int(o.radius * scale), rc == 0 ? cv::Scalar(0, 220, 0) : cv::Scalar(0, 0, 255), 2,
                       cv::LINE_AA);
        cv::putText(top, verdict.substr(0, verdict.find(':')), {10, 26}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
        cv::putText(top, "box frame, 6 m across; yellow: the last 3 m of track; circle: the rotors at touchdown",
                    {10, S - 12}, cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(255, 255, 255), 1);
        cv::imwrite(o.shot + "_top.png", top);
        std::printf("[dock] pictures: %s_top.png and the camera at 8, 3 and 1 m\n", o.shot.c_str());
    }
    plant.land(5.0);
    return rc;
}

}  // namespace kdock
