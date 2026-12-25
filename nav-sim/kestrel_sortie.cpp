#include <fstream>
#include "home_search.hpp"
#include "wind_hold.hpp"
// kestrel_sortie.cpp -- sorties ArduPilot flies, kestrel aboard as the
// companion. See kestrel_sortie.hpp.
#include "kestrel_sortie.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "atr.hpp"
#include "dock_video.hpp"
#include "flight_view.hpp"
#include "footage.hpp"
#include "geo_memory.hpp"
#include "point_map.hpp"
#include "kestrel_gcs.hpp"
#include "mavlink_msgs.hpp"

namespace ksitl {
namespace {
// What the airframe touched, where, for a verdict.
std::string hitWords(const kshow::FlightShow& f) {
    const kshow::FlightStats& st = f.stats();
    char b[160];
    std::snprintf(b, sizeof b, "%d contact(s), closest %.2f m to %s at %.0f,%.0f, %.0f m up", st.collisions,
                  double(st.minClearM), st.minClearMaterial >= 0 ? sim::materialName(uint8_t(st.minClearMaterial)) : "it",
                  double(st.minClearE), double(st.minClearN), double(st.minClearUp));
    return b;
}

constexpr double kPi = 3.14159265358979323846;
constexpr float kTouchR = 0.30f;      // the airframe: FlightShow's own contact radius (kBodyR)

double wallS() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void caption(cv::Mat& im, const std::string& t, int x, int y, double k = 0.5, cv::Scalar c = {240, 240, 240}) {
    cv::putText(im, t, {x, y}, cv::FONT_HERSHEY_SIMPLEX, k, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(im, t, {x, y}, cv::FONT_HERSHEY_SIMPLEX, k, c, 1, cv::LINE_AA);
}

// THE GIMBAL CAMERA: 640 x 360, 69 deg across (the ATR's), held level in
// roll and at a fixed pitch below the horizon, turning with the airframe.
constexpr int kGW = 640, kGH = 360;
constexpr float kGHfov = 69.f;

// A pixel's ray, in the yaw-aligned frame (forward, right, up), for a camera
// pitched `pitchDeg` (negative = down) -- and where it meets flat ground
// `heightM` below: metres forward and right. False if it does not.
bool groundOffset(float u, float v, float pitchDeg, float heightM, double& fwd, double& right) {
    const double f = (kGW * 0.5) / std::tan(kGHfov * 0.5 * kPi / 180.0);
    const double x = (u - kGW * 0.5) / f, y = (v - kGH * 0.5) / f;
    const double a = -pitchDeg * kPi / 180.0;            // depression
    const double down = std::sin(a) + y * std::cos(a);   // the ray's fall per unit
    if (down <= 1e-3 || heightM <= 0.5f) return false;
    const double t = heightM / down;
    fwd = t * (std::cos(a) - y * std::sin(a));
    right = t * x;
    return true;
}

// A vehicle the companion is following on the ground (its own estimate).
struct Track {
    double e = 0, n = 0;          // metres from the EKF origin: the mean of the hits
    int hits = 0;
    // Every sighting's ground point, and where the aircraft was for it: a car
    // on the ground lands on the same spot from every viewpoint; a roof edge,
    // a wall or a wire projected onto the ground moves as the aircraft does.
    std::vector<cv::Point2d> pts, from;
    double firstT = 0, lastT = 0;
    bool photographed = false;
    float bestScore = -1e9f;
    cv::Rect bestBox;
    cv::Mat bestFrame;
    sim::CamPose bestTruth;       // the camera's TRUE pose then (for the check only)
};

struct Photo {
    int index = 0;
    double t = 0;
    std::string file;
    cv::Mat image;                // the saved frame, for the film
    double estE = 0, estN = 0;    // the geotag, metres from the origin
    // THE CHECK, on the truth: what the camera's ray at the box's centre hit,
    // and the nearest vehicle to it.
    bool vehicle = false;
    double vehicleDistM = -1, tagErrM = -1;
};

// --wind and --sensors, the same for both sorties: SITL's wind, the downward
// camera's realism (its motion fed from SITL's truth each frame).
void setupWorldRealism(const SortieArgs& a, SitlPlant& plant, kvid::DownCam& down) {
    if (a.windMps > 0.f) {
        plant.setWind(a.windMps, 240.f, 1.f, a.windSeed);
        std::printf("[sitl] WIND %.0f m/s at 10 m from 240 deg, gusting (SITL's SIM_WIND_*)\n", double(a.windMps));
    }
    kvid::DownCam::Realism r;
    r.on = a.realSensors;
    r.windMps = std::max(1.f, a.windMps);
    down.setRealism(r);
    std::printf("[sitl] downward camera and sensors: %s\n",
                a.realSensors ? "REAL (rolling shutter, blur, swaying canopy; the rangefinder's cone and dropouts; "
                                "IMU and compass biases, latency)"
                              : "ideal");
}
void feedMotion(SitlPlant& plant, kvid::DownCam& down, double t) {
    const MavlinkBackend::SimTruth& tr = plant.fc().simTruth();
    const float k = float(180.0 / kPi);
    down.setMotion(tr.vE, tr.vN, -tr.vD, tr.gyroRadS[0] * k, tr.gyroRadS[1] * k, tr.gyroRadS[2] * k, t);
}

}  // namespace

int runGcsMission(const SortieArgs& a, SitlPlant& plant, kshow::FlightShow& f, const kshow::FlightParams& fp) {
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    namespace fs = std::filesystem;
    std::error_code ec;
    if (a.photoDir != "off") fs::create_directories(a.photoDir, ec);      // off: no gimbal camera, no ATR
    const std::string photoAbs = fs::absolute(a.photoDir, ec).string();

    // THE GROUND STATION, worked by the operator, on ArduPilot's GCS port.
    kgcs::Station station;
    {
        std::vector<std::string> sa{"--connect", "tcp:127.0.0.1:" + std::to_string(a.gcsPort), "--map", "gps", "--operator", a.operatorSteps};
        if (!a.gcsMap.empty()) { sa.push_back("--tiles"); sa.push_back(a.gcsMap); }
        std::string why;
        station.setVehicleClock(true);         // SITL runs at the renderer's pace: its clock, not the wall's
        if (!station.start(sa, why)) {
            std::fprintf(stderr, "[sitl] --gcs-mission: the ground station would not start: %s\n", why.c_str());
            return 2;
        }
    }
    std::printf("[sitl] GCS MISSION: the ground station on tcp:127.0.0.1:%d, its operator: %s\n",
                a.gcsPort, a.operatorSteps.c_str());
    std::printf("[sitl] kestrel is a PASSENGER: ArduPilot flies; kestrel films, photographs and guides the landing\n");

    // THE COMPANION'S SENSORS AND WHAT RUNS ON THEM.
    katr::VehicleAtr atr;
    {
        std::string note;
        if (!atr.loadBuiltinAerial(note)) std::fprintf(stderr, "[sitl] ATR: %s\n", note.c_str());
        else std::printf("[sitl] %s\n", note.c_str());
    }
    kvid::DownCam down;
    setupWorldRealism(a, plant, down);
    // NO GPS (SortieArgs::noGps): the VIO as --revisit sets it up.
    kvid::DownVio dvio;
    if (a.noGps) {
        dvio.init(down);
        kvid::DownVio::Sensors sn;
        sn.on = a.realSensors;
        dvio.setSensors(sn);
        dvio.setSurfaceAware(true);
        dvio.setLean(a.leanSpeed);
        dvio.setCompassHeading(a.vioCompass);
        kvid::DownVio::CoastParams cp;
        cp.mode = 3;
        dvio.setCoast(cp);
        kvid::DownVio::ScaleParams sp;
        sp.on = a.vioScale;
        dvio.setScale(sp);
        std::printf("[sitl] NO GPS: ArduPilot flies this mission on the downward camera's VIO\n");
    }
    // COMING HOME TO THE BOX (navcore/home_search.hpp): what the camera learned
    // of the ground on the way up, and who steers over the last of the trip.
    nav::HomeSearch homing;
    nav::WindHold windHold;            // the lean that stands still, for when the camera is blind
    double windUse = -1;               // ...of the lean the FC may take
    double climbT = -1, climbH = 0;
    bool climbing = false;
    const bool search = a.noGps && a.homeSearch;
    geo::Memory mem;
    geo::LocaliseParams lpFind;
    lpFind.flatLevelsUp = 2;
    double lastLearnT = -1e9, lastFindT = -1e9, lastSendT = -1e9, fixLogT = -1e9, shiftE = 0, shiftN = 0, shiftT = -1;
    double lastOffE = 0, lastOffN = 0, padYaw = 0;
    int finds = 0, findOk = 0, learned = 0;
    bool learnTrip = true;
    double hoverT = 0, notFoundM = -1;
    bool haveFixNew = false, landingAsked = false, sendingTarget = false;
    double fixE = 0, fixN = 0;
    nav::HomeSearch::Out hsOut;
    std::vector<float> aheadRing;
    bool broken = false;     // --fault, now
    double lowVh = 0, lowVd = 0;                // the last speeds before the ground: how it came down
    if (a.batteryMah > 0.f) {
        plant.fc().setParam("SIM_BATT_CAP_AH", a.batteryMah / 1000.f);
        plant.fc().setParam("BATT_CAPACITY", a.batteryMah);
        plant.fc().setParam("BATT_CRT_MAH", 0.05f * a.batteryMah);      // the FC's own last word (kestrel_dock.parm)
        std::printf("[sitl] BATTERY: %.0f mAh\n", double(a.batteryMah));
    }
    long odomSent = 0, imuCount = -1;
    double imuT = -1, imuVE = 0, imuVN = 0, ekfD0 = 0, vioErr = 0, vioErrMax = 0;
    bool ekfD0Set = false, markerOdo = false, markerSeen = false;
    double mkOffE = 0, mkOffN = 0, lastOdoE = 0, lastOdoN = 0, dvAtE = 0, dvAtN = 0;
    // WHERE IT TOUCHED SOMETHING. SITL has no walls: the aircraft flies on
    // through, so one mission finds every spot on its way. `believed`: the
    // room there would have been where the FC thought it was -- under the body's
    // radius the PLANNED LINE goes through the thing, else the drift took it there.
    struct Spot { double t, e, n, up, agl, clear, believed, off; std::string what; };
    std::vector<Spot> spots;
    bool touching = false, nearBy = false;
    float lastAt[3] = {0, 0, 0};
    bool haveLastAt = false;
    double minClear = 1e9;
    katr::VehicleIndex vindex;         // the TRUE vehicles: only to check the photos
    vindex.build(f.world());
    std::printf("[sitl] %d vehicles in this world (the truth the photos are checked against)\n", vindex.count());
    kvid::Video vid;
    if (!a.video.empty() && !vid.open(a.video, 10.0, {1920, 1080})) {
        std::fprintf(stderr, "[sitl] cannot write %s\n", a.video.c_str());
        return 2;
    }
    kshow::FlightView vview;
    vview.setChaseScale(0.55f);
    vview.setLook(a.blocks ? kshow::FlightView::Look::FAST : kshow::FlightView::Look::FILM);
    vview.setPaneScale(0.75f);
    vview.setDock(f.spawnE(), f.spawnN(), 0.f);
    kshow::ShowSnap vsnap;
    bool haveSnap = false;

    const double period = kshow::FlightShow::kDt;
    double speed = a.speedup, costSum = 0, nextSim = -1;
    int costN = 0;
    if (!a.realtime) plant.fc().setParam("SIM_SPEEDUP", float(speed));

    double simStart = -1, nextVideoT = -1e9, nextDownT = -1e9, nextGimbalT = -1e9, liftT = -1, tdT = -1, lastPrint = -1e9;
    bool armedSeen = false, liftedOff = false, landing = false, touchedDown = false, rimContact = false, filmDrone = false;
    double tdE = 0, tdN = 0, tdYaw = 0, minRimClear = 1e9, flownM = 0;
    long targetsSent = 0, gimbalFrames = 0;
    cv::Point2f lastTrue(0, 0);
    bool haveLastTrue = false;
    const float rotorR = 0.33f;
    std::vector<Track> tracks;
    std::vector<Photo> photos;
    cv::Mat gimbal, gimbalShown;
    std::vector<katr::Detection> dets;
    std::deque<cv::Mat> preFrames;      // the station waiting for the autopilot: only the last 2 s are kept
    std::string phase = "ON THE PAD";
    uint32_t lastMode = 0xFFFFFFFF;
    kvid::Series spH{{}, {}, cv::Scalar(120, 255, 140), "height m", 2}, spV{{}, {}, cv::Scalar(255, 220, 60), "speed m/s"};
    double msDown = 0, msGimbal = 0, msAtr = 0, msFrame = 0, msStation = 0, msTick = 0;
    long nDown = 0, nGimbal = 0, nFrame = 0, nTick = 0;
    int rc = 0;

    auto modeName = [](uint32_t m) -> std::string {
        switch (m) {
        case mav::COPTER_AUTO: return "AUTO";
        case mav::COPTER_GUIDED: return "GUIDED";
        case mav::COPTER_RTL: return "RTL";
        case mav::COPTER_LAND: return "LAND";
        case mav::COPTER_LOITER: return "LOITER";
        case mav::COPTER_STABILIZE: return "STABILIZE";
        default: return "mode " + std::to_string(m);
        }
    };

    // THE FILM'S TWO PARTS.
    auto stationFrame = [&](const cv::Mat& st) {
        // The ground station, full screen: 1280 x 760 scaled to the height.
        cv::Mat fr(1080, 1920, CV_8UC3, cv::Scalar(18, 20, 22));
        cv::Mat big;
        cv::resize(st, big, {int(st.cols * 1080.0 / st.rows), 1080}, 0, 0, cv::INTER_AREA);
        big.copyTo(fr(cv::Rect((1920 - big.cols) / 2, 0, big.cols, big.rows)));
        return fr;
    };
    auto droneFrame = [&](const cv::Mat& st, double simT) {
        cv::Mat fr(1080, 1920, CV_8UC3, cv::Scalar(18, 20, 22));
        auto put = [&](const cv::Mat& m, int x, int y) {
            if (!m.empty()) m.copyTo(fr(cv::Rect(x, y, m.cols, m.rows)));
        };
        vsnap = kshow::ShowSnap::of(f, haveSnap ? &vsnap : nullptr);
        haveSnap = true;
        {   // FlightShow's own flight is idle here: the chase view's speed and clock are SITL's.
            const MavlinkBackend::SimTruth& tr = plant.fc().simTruth();
            vsnap.speed = std::hypot(tr.vN, tr.vE);
            vsnap.stats.timeS = float(simT - simStart);
        }
        vview.update(vsnap);
        vsnap.phase = phase;
        put(vview.chase(vsnap, 1280, 720), 0, 0);
        const sim::CamPose& tp = f.truth();
        const float h = tp.u - f.floorZ() - 0.15f;
        FcTelemetry tel;
        plant.fc().poll(tel);
        // THE STATUS.
        {
            cv::Mat hud(160, 640, CV_8UC3, cv::Scalar(26, 30, 34));
            auto line = [&](const std::string& t, int y, double k, cv::Scalar c, int th = 1) {
                cv::putText(hud, t, {14, y}, cv::FONT_HERSHEY_SIMPLEX, k, c, th, cv::LINE_AA);
            };
            line(phase, 36, 0.9, cv::Scalar(120, 255, 140), 2);
            char b[200];
            std::snprintf(b, sizeof b, "t %5.1f s   height %5.1f m   flown %5.0f m   FC %s", simT - simStart, double(h),
                          flownM, modeName(plant.fc().copterMode()).c_str());
            line(b, 68, 0.52, cv::Scalar(230, 230, 230));
            int conf = 0;
            for (const Photo& p : photos) conf += p.vehicle;
            std::snprintf(b, sizeof b, "ATR boxes now %zu   photos %zu (%d of a vehicle, on the truth)", dets.size(),
                          photos.size(), conf);
            line(b, 94, 0.52, cv::Scalar(255, 220, 60));
            if (landing || touchedDown)
                std::snprintf(b, sizeof b, "LANDING_TARGET sent %ld (downward camera -> PrecLand)", targetsSent);
            else
                std::snprintf(b, sizeof b, "the mission: from the ground station, flown by ArduPilot in AUTO");
            line(b, 120, 0.52, cv::Scalar(255, 120, 255));
            line("ArduPilot SITL | kestrel companion (passenger) | " + fp.world + " seed " + std::to_string(fp.seed),
                 150, 0.4, cv::Scalar(140, 140, 140));
            put(hud, 1280, 0);
        }
        // HEIGHT AND SPEED, as the earlier dock films had: SITL's truth.
        {
            const double t1 = std::max(60.0, simT - simStart), t0 = std::max(0.0, t1 - 90.0);
            double top = 10.0;
            for (float x : spH.v) top = std::max(top, double(x) * 1.15);
            for (float x : spV.v) top = std::max(top, double(x) * 1.15);
            put(kvid::plotPanel(640, 380, "HEIGHT and SPEED (truth)", {spH, spV}, t0, t1, 0.0, std::ceil(top), "m, m/s"),
                1280, 160);
        }
        // THE PHOTOS, newest three.
        {
            cv::Mat strip(180, 640, CV_8UC3, cv::Scalar(26, 30, 34));
            const int n = std::min<int>(3, int(photos.size()));
            for (int k = 0; k < n; ++k) {
                const Photo& p = photos[photos.size() - size_t(n - k)];
                cv::Mat t;
                cv::resize(p.image, t, {204, 115}, 0, 0, cv::INTER_AREA);
                t.copyTo(strip(cv::Rect(6 + k * 212, 28, 204, 115)));
                char b[96];
                std::snprintf(b, sizeof b, "#%d %s", p.index, p.vehicle ? "vehicle" : "NO vehicle");
                cv::putText(strip, b, {8 + k * 212, 162}, cv::FONT_HERSHEY_SIMPLEX, 0.42,
                            p.vehicle ? cv::Scalar(120, 255, 140) : cv::Scalar(80, 80, 255), 1, cv::LINE_AA);
                if (p.tagErrM >= 0) {
                    std::snprintf(b, sizeof b, "tag off %.1f m", p.tagErrM);
                    cv::putText(strip, b, {8 + k * 212, 176}, cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(200, 200, 200), 1,
                                cv::LINE_AA);
                }
            }
            cv::putText(strip, "PHOTOS (saved, and sent to the ground station)", {8, 18}, cv::FONT_HERSHEY_SIMPLEX, 0.45,
                        cv::Scalar(255, 120, 255), 1, cv::LINE_AA);
            put(strip, 1280, 540);
        }
        // THE BOTTOM ROW: gimbal + ATR, downward camera, the newest photo, the dock.
        if (!gimbalShown.empty()) {
            put(gimbalShown, 0, 720);
            caption(fr, "GIMBAL CAMERA 45 deg down  yellow: aerial ATR  magenta: photographed", 8, 740);
        }
        {
            cv::Mat d;
            cv::resize(down.annotated(), d, {480, 360}, 0, 0, cv::INTER_AREA);
            put(d, 640, 720);
            caption(fr, "DOWNWARD CAMERA  magenta: the pad's marker", 648, 740);
        }
        if (!photos.empty()) {
            cv::Mat p;
            cv::resize(photos.back().image, p, {480, 270}, 0, 0, cv::INTER_AREA);
            put(p, 1120, 765);
            caption(fr, "PHOTO #" + std::to_string(photos.back().index) + "  " +
                            fs::path(photos.back().file).filename().string(), 1128, 740);
        }
        {
            kvid::DockMarks dm;
            dm.trueE = tp.e - f.spawnE();
            dm.trueN = tp.n - f.spawnN();
            dm.height = h;
            dm.rotorR = rotorR;
            dm.halfM = fp.dockHalfM;
            double ce, cn;
            if (down.aircraftFromPad(tp, std::max(0.1f, dm.height + 0.07f), ce, cn)) { dm.camOk = true; dm.camE = ce; dm.camN = cn; }
            if (tel.localValid) { dm.gnssOk = true; dm.gnssE = tel.localE; dm.gnssN = tel.localN; }
            dm.status = landing ? "precision landing: camera -> PLND" : "";
            put(kvid::dockPanel(320, dm), 1600, 740);
        }
        return fr;
    };

    while (true) {
        const double t0 = wallS();
        f.tick();                                  // the passenger plant: SITL's truth, no autonomy
        msTick += 1e3 * (wallS() - t0); ++nTick;
        if (plant.stage() == SitlPlant::Stage::FAILED) {
            std::fprintf(stderr, "[sitl] %s\n", plant.failure().c_str());
            rc = 3;
            break;
        }
        const double simT = plant.timeS();
        if (simT >= 0 && plant.stage() == SitlPlant::Stage::PASSENGER) {
            if (simStart < 0) simStart = simT;
            const sim::CamPose& tp = f.truth();
            const float h = tp.u - f.floorZ() - 0.15f;
            FcTelemetry tel;
            plant.fc().poll(tel);
            const uint32_t mode = plant.fc().copterMode();
            if (mode != lastMode) {
                std::printf("[sitl] t=%.1f s  FC mode %s%s\n", simT - simStart, modeName(mode).c_str(),
                            tel.armed ? " (armed)" : "");
                lastMode = mode;
            }
            if (tel.armed && !armedSeen) { armedSeen = true; std::printf("[sitl] t=%.1f s  ARMED by the ground station's START\n", simT - simStart); }
            if (armedSeen && h > 2.0f && !liftedOff) {
                liftedOff = true; liftT = simT;
                std::printf("[sitl] t=%.1f s  LIFTED OFF out of the dock\n", simT - simStart);
            }
            const bool wasBroken = broken;
            broken = !a.fault.empty() && liftedOff && !touchedDown && simT - liftT >= a.faultAt &&
                     (a.faultFor <= 0.f || simT - liftT < a.faultAt + a.faultFor);
            if (broken != wasBroken && !touchedDown) {
                std::printf("[sitl] t=%.1f s  FAULT %s: %s, %.0f m from the box, %.1f m up, battery %.0f %%\n", simT - simStart,
                            a.fault.c_str(), broken ? "NOW" : "over", std::hypot(tp.e - f.spawnE(), tp.n - f.spawnN()),
                            double(h), 100.0 * double(tel.battPct));
                std::fflush(stdout);
            }
            const bool piDead = broken && a.fault == "companion-crash", eyeDead = broken && a.fault == "belly-stop";
            if (liftedOff && !touchedDown && h > 0.4f) {
                const MavlinkBackend::SimTruth& tr = plant.fc().simTruth();
                lowVh = std::hypot(double(tr.vN), double(tr.vE)); lowVd = double(tr.vD);
            }
            if (liftedOff && haveLastTrue) flownM += std::hypot(tp.e - lastTrue.x, tp.n - lastTrue.y);
            lastTrue = {tp.e, tp.n};
            haveLastTrue = true;
            if (liftedOff && simT - liftT > 1.5) filmDrone = true;
            if (armedSeen && (spH.t.empty() || simT - simStart - spH.t.back() >= 0.2)) {
                const MavlinkBackend::SimTruth& tr = plant.fc().simTruth();
                spH.t.push_back(float(simT - simStart)); spH.v.push_back(std::max(0.f, h));
                spV.t.push_back(float(simT - simStart)); spV.v.push_back(float(std::hypot(tr.vN, tr.vE)));
            }
            const double ekfH = tel.localValid && ekfD0Set ? -(tel.localD - ekfD0) : 0.0;
            if (tel.armed && !ekfD0Set) { padYaw = tel.yawDeg * kPi / 180.0; ekfD0 = tel.localValid ? tel.localD : 0.0; ekfD0Set = true; }
            if (a.noGps) {
                const MavlinkBackend::SimTruth& st = plant.fc().simTruth();
                if (st.valid && long(st.count) != imuCount) {          // the companion's IMU (runRevisit's)
                    imuCount = long(st.count);
                    if (imuT >= 0 && simT - imuT > 1e-3) {
                        // --sensors real: an offset fixed to the airframe (0.08 m/s^2), as runRevisit's.
                        const double hy = double(st.yawRad), b = a.realSensors ? 0.08 : 0.0;
                        dvio.imuAccel((double(st.vE) - imuVE) / (simT - imuT) + b * std::sin(hy),
                                      (double(st.vN) - imuVN) / (simT - imuT) + b * std::cos(hy), simT);
                    }
                    if (imuT < 0 || simT - imuT > 1e-3) { imuT = simT; imuVE = st.vE; imuVN = st.vN; }
                }
            }
            if (liftedOff && !touchedDown) {
                const float at[3] = {tp.e, tp.n, tp.u};
                const bool overDock = std::hypot(tp.e - f.spawnE(), tp.n - f.spawnN()) < 2.5;     // the box: scored below
                if (haveLastAt && !overDock) {
                    sim::VoxelWorld::Nearest nr;
                    const float cl = f.world().clearanceAlong(lastAt, at, 2.f, &nr);
                    minClear = std::min(minClear, double(cl));
                    const float body = kTouchR;
                    if (cl < body && !touching) {
                        Spot q;
                        q.t = simT - simStart; q.e = tp.e - f.spawnE(); q.n = tp.n - f.spawnN(); q.up = h; q.clear = cl;
                        q.agl = f.world().raycast(tp.e, tp.n, tp.u, 0.f, 0.f, -1.f, 300.f);
                        q.believed = f.world().clearance(f.spawnE() + tel.localE, f.spawnN() + tel.localN,
                                                         tp.u, 5.f);
                        q.off = std::hypot(tel.localE - q.e, tel.localN - q.n);
                        q.what = nr.any && f.world().hasMaterials() ? sim::materialName(nr.mat) : "something";
                        std::printf("[sitl] t=%.1f s  TOUCHED %s at %.0f E %.0f N of the dock, %.1f m up; the FC was %.1f m "
                                    "from where it thought: %s\n", q.t, q.what.c_str(), q.e, q.n, q.up, q.off,
                                    q.believed < body ? "the planned line goes through it" : "drift took it there");
                        spots.push_back(q);
                    }
                    else if (cl < 0.6f && !touching && !nearBy) {
                        std::printf("[sitl] t=%.1f s  near miss: %.2f m from %s at %.0f E %.0f N, %.1f m up, %.1f m/s, nose %.0f deg, "
                                    "it is %.0f deg from north, %+.1f m up of it; %s\n", simT - simStart, double(cl),
                                    nr.any && f.world().hasMaterials() ? sim::materialName(nr.mat) : "something", tp.e - f.spawnE(),
                                    tp.n - f.spawnN(), double(h), lowVh, double(tp.yawDeg),
                                    std::atan2(double(nr.x - tp.e), double(nr.y - tp.n)) * 180.0 / kPi, double(nr.z - tp.u), phase.c_str());
                        nearBy = true;
                    }
                    if (cl > 1.f) nearBy = false;
                    // Out of it again when a metre clear of everything: one tree is one spot.
                    if (cl < body) touching = true;
                    else if (cl > 1.f) touching = false;
                }
                std::copy(at, at + 3, lastAt);
                haveLastAt = true;
            }
            // ArduPilot's own descent home: RTL's final phase, or LAND.
            const double dHome = std::hypot(tp.e - f.spawnE(), tp.n - f.spawnN());
            const bool wasLanding = landing;
            // ArduPilot's own descent home: LAND, RTL's, or the mission's NAV_LAND
            // (AUTO) -- low over the dock on the way back, whatever the mode.
            landing = liftedOff && tel.armed && flownM > 20.0 &&
                      (mode == mav::COPTER_LAND || (dHome < 4.0 && h < 12.f));
            if (landing && !wasLanding)
                std::printf("[sitl] t=%.1f s  DESCENDING over the dock, %.2f m from the pad's centre: precision landing\n",
                            simT - simStart, dHome);
            if (touchedDown) phase = rimContact ? "HIT THE RIM" : "DOCKED";
            else if (homing.steering()) phase = nav::HomeSearch::name(homing.phase());
            else if (landing) phase = "PRECISION LANDING into the dock";
            else if (liftedOff && mode == mav::COPTER_RTL) phase = "RETURN TO LAUNCH";
            else if (liftedOff && mode == mav::COPTER_AUTO && flownM > 20.0 && dHome < 30.0) phase = "MISSION: home to the dock";
            else if (liftedOff && mode == mav::COPTER_AUTO) phase = "MISSION from the ground station";
            else if (liftedOff) phase = "FC " + modeName(mode);
            else phase = armedSeen ? "LIFTING out of the dock" : "ON THE PAD: waiting for the ground station";

            // THE DOWNWARD CAMERA, 10 Hz: the pad's marker -> LANDING_TARGET.
            if (simT >= nextDownT && !piDead) {
                const double td = wallS();
                nextDownT = simT + 0.1;
                feedMotion(plant, down, simT);
                down.render(f.world(), tp, f.floorZ(), f.spawnE(), f.spawnN(), unsigned(simT * 10.0));
                if (eyeDead) down.blackout();
                if (a.noGps) down.track();
                down.findPad();
                if (a.noGps) {
                    // Anchored on the marker on the way up, odometry from there; and
                    // on the way back, once it is in view, the marker IS the
                    // odometry, offset to where the VIO left off (runRevisit).
                    bool anchored = false;
                    double ce, cn;
                    if (liftedOff && flownM < 15.0 && down.haveFix() &&
                        down.aircraftFromPad(tp, std::max(0.1f, h + 0.07f), ce, cn)) {
                        sim::CamPose an = tp;
                        an.e = float(f.spawnE() + ce); an.n = float(f.spawnN() + cn);
                        dvio.reset(an, ekfH, f.world());
                        anchored = true;
                    }
                    if (liftedOff && !dvio.started()) {
                        sim::CamPose an = tp;
                        an.e = float(f.spawnE()); an.n = float(f.spawnN());
                        dvio.reset(an, ekfH, f.world());
                    }
                    if (dvio.started() && !anchored && !touchedDown) dvio.step(down, tp, ekfH, f.world(), simT);
                    double mkE = 0, mkN = 0;
                    const bool marker = liftedOff && (flownM > 20.0 || homing.steering()) && down.haveFix() && dvio.started() &&
                                        down.aircraftFromPad(tp, float(std::max(0.3, dvio.rangefinder())), mkE, mkN);
                    if (marker && !markerSeen) {
                        markerSeen = true;
                        std::printf("[sitl] t=%.1f s  THE DOCK'S MARKER IN VIEW: the estimate was %.2f m off home\n", simT - simStart,
                                    std::hypot(dvio.e() - tp.e, dvio.n() - tp.n));
                    }
                    if (marker && !markerOdo) {
                        markerOdo = true;
                        mkOffE = dvio.e() - (f.spawnE() + mkE); mkOffN = dvio.n() - (f.spawnN() + mkN);
                    }
                    VisionOdom vo;
                    vo.rollDeg = tel.rollDeg; vo.pitchDeg = tel.pitchDeg; vo.yawDeg = tel.yawDeg;
                    vo.quality = 80;
                    bool send = !touchedDown;
                    if (markerOdo) {
                        if (marker) {
                            lastOdoE = mkE + mkOffE; lastOdoN = mkN + mkOffN;
                            dvAtE = dvio.e(); dvAtN = dvio.n();
                        }
                        vo.e = float(lastOdoE + (dvio.e() - dvAtE)); vo.n = float(lastOdoN + (dvio.n() - dvAtN));
                        vo.u = float(ekfH);
                    } else if (dvio.started()) {
                        if (!dvio.valid() && !anchored) send = false;
                        vo.e = float(dvio.e() - f.spawnE()); vo.n = float(dvio.n() - f.spawnN()); vo.u = float(ekfH);
                        vo.ve = float(dvio.ve()); vo.vn = float(dvio.vn());
                    }
                    if (send) { plant.vision(vo); ++odomSent; }
                    const auto pose = [&]() {
                        return geo::CamPose::fromAttitude(dvio.e() + homing.offE(), dvio.n() + homing.offN(),
                                                          float(std::max(1.0, dvio.rangefinder())), dvio.imuRoll(),
                                                          dvio.imuPitch(), dvio.imuYaw());
                    };
                    // As far as it may lean (ATC_ANGLE_MAX 25). It was 12, and 12 m/s of wind takes
                    // more than that to stand in: 12 looks in two minutes of circling, past the
                    // box at 10 m with its eyes shut (region 1). The projection knows the lean.
                    const bool level = std::hypot(dvio.imuRoll(), dvio.imuPitch()) < 33.0;
                    // LEARNED ON THE WAY UP AND OVER THE BOX, where the marker has
                    // just said where it is; not on the trip, whose drift it would learn.
                    if (search && dvio.started() && dvio.valid() && level && h > 3.f && flownM < 8.0 && simT - lastLearnT >= 0.7) {
                        lastLearnT = simT;
                        const geo::CamPose ps = pose();
                        const int l0 = geo::levelFor(float(ps.agl) / down.cam().fx);
                        for (int L = l0; L >= 0 && L <= l0 + 2 && L < geo::kLevels; ++L)
                            mem.learn(geo::orthorectify(down.grey(), down.cam(), ps, L), 1, float(simT - simStart));
                        ++learned;
                    }
                    // On the way too, where the odometry may be wrong enough to be near home: once a second.
                    const bool passing = homing.phase() == nav::HomeSearch::Phase::IDLE && flownM > 60.0 &&
                                         std::hypot(dvio.e() - f.spawnE(), dvio.n() - f.spawnN()) < 40.0 + 0.25 * flownM;
                    // AND THE FIRST OF THE TRIP, the drift still small: only what lies outside the
                    // box's own ground, which is better known. A trip came back 34 m off beside
                    // trees and never had known ground in view (region 4, 12 m/s). The camera
                    // blind once, the position is a guess: no more.
                    if (flownM >= 8.0 && !dvio.valid()) learnTrip = false;
                    if (search && learnTrip && homing.phase() == nav::HomeSearch::Phase::IDLE && dvio.started() && dvio.valid() && level &&
                        h > 8.f && flownM >= 8.0 && flownM < 70.0 && simT - lastLearnT >= 1.0) {
                        lastLearnT = simT;
                        const geo::CamPose ps = pose();
                        const int l0 = geo::levelFor(float(ps.agl) / down.cam().fx);
                        for (int L = l0; L >= 0 && L <= l0 + 2 && L < geo::kLevels; ++L) {
                            geo::GroundPatch g = geo::orthorectify(down.grey(), down.cam(), ps, L);
                            if (!g.ok()) continue;
                            const cv::Point2f c(float((f.spawnE() - g.e0) / g.gsd), float((g.n0 - f.spawnN()) / g.gsd));
                            cv::circle(g.valid, cv::Point(cvRound(c.x), cvRound(c.y)), int(1.1 * h / g.gsd), cv::Scalar(0), cv::FILLED);
                            mem.learn(g, 1, float(simT - simStart));
                        }
                        ++learned;
                    }
                    if (search && (homing.steering() || passing) && !landingAsked && dvio.valid() && level &&
                        simT - lastFindT >= (passing ? 1.0 : 0.5)) {
                        lastFindT = simT;
                        ++finds;
                        const geo::Fix fx = geo::localise(down.grey(), down.cam(), pose(), 120.0, mem, lpFind);
                        if (fx.ok) {
                            ++findOk;
                            haveFixNew = true; fixE = fx.e - f.spawnE(); fixN = fx.n - f.spawnN();
                            // FROM THIS HEIGHT TOO: a trip at 10 m learned the ground from
                            // 10 m, and matched 3 looks of 103 from 25. A strong match says
                            // where this frame was taken: learned, the next ones find it.
                            if (fx.inliers >= 40 && homing.phase() == nav::HomeSearch::Phase::GOTO) {
                                geo::CamPose ps = pose();
                                ps = geo::CamPose::fromAttitude(fx.e, fx.n, float(std::max(1.0, dvio.rangefinder())), dvio.imuRoll(),
                                                                dvio.imuPitch(), dvio.imuYaw());
                                const int l0 = geo::levelFor(float(ps.agl) / down.cam().fx);
                                for (int L = l0; L >= 0 && L <= l0 + 1 && L < geo::kLevels; ++L)
                                    mem.learn(geo::orthorectify(down.grey(), down.cam(), ps, L), 2, float(simT - simStart));
                            }
                        }
                        if (simT - fixLogT >= 4.0) {
                            fixLogT = simT;
                            if (fx.ok)
                                std::printf("[sitl] t=%.1f s  HOME SEARCH: the camera says %.1f E %.1f N of the box (%d inliers); "
                                            "truly %.1f E %.1f N\n", simT - simStart, fixE, fixN, fx.inliers,
                                            tp.e - f.spawnE(), tp.n - f.spawnN());
                            else
                                std::printf("[sitl] t=%.1f s  HOME SEARCH: %d of %d looks matched; %s; truly %.1f E %.1f N of it\n",
                                            simT - simStart, findOk, finds, fx.why.c_str(), tp.e - f.spawnE(), tp.n - f.spawnN());
                        }
                    }
                    if (search && dvio.started() && !touchedDown) {
                        nav::HomeSearch::In hi;
                        hi.t = simT;
                        using FM = nav::HomeSearch::FcMode;
                        hi.fc = mode == mav::COPTER_AUTO || mode == mav::COPTER_RTL ? FM::MISSION
                              : mode == mav::COPTER_GUIDED ? FM::GUIDED : mode == mav::COPTER_ALT_HOLD ? FM::ALT_HOLD
                              : mode == mav::COPTER_LAND ? FM::LAND : mode == mav::COPTER_BRAKE ? FM::BRAKE : FM::OTHER;
                        hi.airborne = liftedOff;
                        hi.e = dvio.e() - f.spawnE(); hi.n = dvio.n() - f.spawnN(); hi.up = ekfH;
                        hi.speed = std::hypot(double(tel.localVn), double(tel.localVe));
                        hi.valid = dvio.valid() || anchored || (simT - liftT < 8 && flownM < 5);      // (on the way up, over the marker, the camera's speed takes a while)
                        hi.fcHomeM = tel.localValid ? std::hypot(double(tel.localE), double(tel.localN)) : 1e9;
                        hi.marker = marker; hi.markerE = mkE; hi.markerN = mkN;
                        hi.fix = haveFixNew; hi.fixE = fixE; hi.fixN = fixN;
                        haveFixNew = false;
                        hi.vE = double(tel.localVe); hi.vN = double(tel.localVn); hi.heading = double(tel.yawDeg);
                        if (a.lookAhead && h > 3.f && !landing && f.aheadRing(aheadRing)) hi.ring = &aheadRing;
                        hi.homeward = mode == mav::COPTER_RTL || (tel.missionTotal > 2 && tel.missionSeq >= tel.missionTotal - 2);
                        hi.charge = tel.battV > 0.f ? double(tel.battPct) : -1.0;
                        hi.agl = dvio.rangefinderOk() ? dvio.rangefinder() : -1.0;
                        double pE, pN;
                        nav::WindHold::push(double(tel.rollDeg), double(tel.pitchDeg), double(tel.yawDeg), pE, pN);
                        // (Climbing out it still stands over the box: the FC's own speed does until the camera's is there.)
                        windHold.step(simT, (hi.valid || simT - liftT < 12) && tel.localValid && liftedOff, pE, pN, double(tel.localVe), double(tel.localVn),
                                      hi.agl > 0 ? hi.agl : hi.up);
                        if (simT - climbT > 0.8) { climbing = climbT > 0 && ekfH - climbH > 0.4 * (simT - climbT); climbT = simT; climbH = ekfH; }
                        float lim = 0.f;                    // (4.7's ATC_ANGLE_MAX answers to it)
                        if (plant.fc().param("ANGLE_MAX", lim)) lim /= 100.f;
                        if (lim > 1.f) { windHold.maxLean(double(lim)); hi.windUse = windHold.use(double(lim), climbing); }
                        windUse = hi.windUse;
                        hsOut = homing.step(hi);
                        if (!hsOut.say.empty()) {
                            std::printf("[sitl] t=%.1f s  HOME SEARCH: %s (truly %.1f E %.1f N of the box, %.1f m up)\n",
                                        simT - simStart, hsOut.say.c_str(), tp.e - f.spawnE(), tp.n - f.spawnN(), double(h));
                            std::fflush(stdout);
                        }
                        if (hsOut.mode != nav::HomeSearch::Mode::NONE && simT - lastSendT >= 0.3) {
                            lastSendT = simT;
                            plant.fc().setMode(hsOut.mode == nav::HomeSearch::Mode::GUIDED ? FcMode::OFFBOARD
                                             : hsOut.mode == nav::HomeSearch::Mode::LAND ? FcMode::LAND
                                             : hsOut.mode == nav::HomeSearch::Mode::MISSION ? FcMode::MISSION
                                             : hsOut.mode == nav::HomeSearch::Mode::BRAKE ? FcMode::BRAKE : FcMode::ALT_HOLD);
                        }
                        landingAsked = homing.phase() == nav::HomeSearch::Phase::LAND;
                        if (homing.phase() == nav::HomeSearch::Phase::BLIND || hsOut.sink) {
                            ControlCmd c;                       // at this height: it cannot see up
                            c.valid = true;
                            // STANDING STILL, NOT LEVEL: against the wind as the trip has shown it.
                            double roll, down_;
                            windHold.lean(double(tel.yawDeg), roll, down_);
                            if (lim > 1.f) { c.roll = float(roll) / lim; c.pitch = float(down_) / lim; }
                            if (hsOut.sink) c.throttle = -0.9f;      // some 0.75 m/s (-0.5 was 0.41 in SITL: the pack ended first)
                            plant.fc().sendControl(c);
                        }
                        // TWO FRAMES, as runRevisit: the FC's drifts, the target is the box's.
                        const double wE = homing.e(hi), wN = homing.n(hi);
                        const bool jump = std::hypot(homing.offE() - lastOffE, homing.offN() - lastOffN) > 1.0;
                        lastOffE = homing.offE(); lastOffN = homing.offN();
                        const double k = shiftT < 0 || jump ? 1.0 : std::min(1.0, simT - shiftT);
                        shiftE += k * ((tel.localE - wE) - shiftE); shiftN += k * ((tel.localN - wN) - shiftN);
                        shiftT = simT;
                        sendingTarget = hsOut.target && hi.fc == FM::GUIDED;
                        if (sendingTarget && simT - lastSendT >= 0.4) {
                            lastSendT = simT;
                            plant.fc().sendPositionLocal(float(hsOut.n + shiftN), float(hsOut.e + shiftE),
                                                         float(ekfD0 - hsOut.up), float(hsOut.turn ? hsOut.yaw * kPi / 180.0 : padYaw));
                        }
                    }
                    if (dvio.started() && liftedOff && !markerOdo) {
                        vioErr = std::hypot(dvio.e() - tp.e, dvio.n() - tp.n);
                        vioErrMax = std::max(vioErrMax, vioErr);
                    }
                }
                if (((landing && down.haveFix()) || (a.noGps && markerSeen && down.haveFix() && h < 12.f)) &&
                    plant.fc().sendLandingTarget(down.angleX(), down.angleY(), down.fix().distM))
                    ++targetsSent;
                msDown += 1e3 * (wallS() - td); ++nDown;
            }
            // THE GIMBAL CAMERA AND THE ATR, 5 Hz, once well up.
            if (a.photoDir != "off" && !piDead && simT >= nextGimbalT && liftedOff && h > 8.f && !landing && tel.localValid) {
                nextGimbalT = simT + 0.2;
                sim::CamPose cam = tp;                         // where the camera truly is
                cam.pitchDeg = a.gimbalPitchDeg;
                cam.rollDeg = 0.f;
                const double tg = wallS();
                gimbal = sim::renderFootage(f.world(), cam, kGW, kGH, kGHfov, 160.f, f.floorZ() + 0.3f,
                                            sim::materialStyle());
                msGimbal += 1e3 * (wallS() - tg); ++nGimbal;
                ++gimbalFrames;
                const double ta = wallS();
                dets = atr.ready() ? atr.detect(gimbal, 0.8f) : std::vector<katr::Detection>{};
                msAtr += 1e3 * (wallS() - ta);
                gimbalShown = gimbal.clone();
                // Each box onto the ground, by what the COMPANION knows: the FC's
                // position and heading, its height over the take-off point, flat ground.
                const double hEst = -tel.localD;
                const double yaw = tel.yawDeg * kPi / 180.0;
                for (const katr::Detection& d : dets) {
                    double fw, rt;
                    const float u = d.box.x + d.box.width * 0.5f, v = d.box.y + d.box.height * 0.5f;
                    if (!groundOffset(u, v, a.gimbalPitchDeg, float(hEst), fw, rt)) continue;
                    const double gN = tel.localN + fw * std::cos(yaw) - rt * std::sin(yaw);
                    const double gE = tel.localE + fw * std::sin(yaw) + rt * std::cos(yaw);
                    Track* best = nullptr;
                    double bd = 4.0;
                    for (Track& t : tracks) {
                        const double dd = std::hypot(t.e - gE, t.n - gN);
                        if (dd < bd && simT - t.lastT < 4.0) { bd = dd; best = &t; }
                    }
                    if (!best) { tracks.push_back(Track{}); best = &tracks.back(); best->firstT = simT; best->e = gE; best->n = gN; }
                    best->pts.push_back({gE, gN});
                    best->from.push_back({double(tel.localE), double(tel.localN)});
                    best->e = best->n = 0;
                    for (const cv::Point2d& q : best->pts) { best->e += q.x; best->n += q.y; }
                    best->e /= double(best->pts.size()); best->n /= double(best->pts.size());
                    best->hits++;
                    best->lastT = simT;
                    if (d.score > best->bestScore) {
                        best->bestScore = d.score; best->bestBox = d.box; best->bestFrame = gimbal.clone();
                        best->bestTruth = cam;
                    }
                    cv::rectangle(gimbalShown, d.box, best->photographed ? cv::Scalar(255, 120, 255) : cv::Scalar(0, 230, 255),
                                  2, cv::LINE_AA);
                }
                // A PHOTO: seen on 5 frames, over 20 m of the aircraft's travel, at
                // one spot on the ground (every sighting within 2.0 m of the mean),
                // at least once at 1.0 -- and not near one already taken.
                // WHY: what fooled the first film was a house's WINDOW (a bright
                // pane in a dark frame, car-shaped from 45 deg up). Seen from H up,
                // a thing z up lands z / (H - z) of the camera's distance beyond
                // itself on the flat ground -- 18 % for a window 3 m up from 20 m:
                // over 10 m of travel it moved 1.8 m, over 20 m 3.5 m. A car stays
                // put but for the box's jitter and the town's ground not being
                // exactly the take-off height: at 1.0 m (the second film) every
                // car was refused too. Each candidate is printed with the truth
                // beside it, so the rule can be measured, not guessed.
                for (Track& t : tracks) {
                    if (t.photographed || t.hits < 5 || t.bestScore < 1.0f) continue;
                    double base = 0, spread = 0;
                    for (const cv::Point2d& q : t.from) base = std::max(base, std::hypot(q.x - t.from[0].x, q.y - t.from[0].y));
                    for (const cv::Point2d& q : t.pts) spread = std::max(spread, std::hypot(q.x - t.e, q.y - t.n));
                    if (base < 20.0 && spread <= 2.0) continue;               // not yet seen from far enough apart
                    {
                        double vd = 1e9;                                       // the truth, for the record only
                        for (const cv::Point3f& vc : vindex.centres())
                            vd = std::min(vd, std::hypot(vc.x - (f.spawnE() + t.e), vc.y - (f.spawnN() + t.n)));
                        std::printf("[sitl]   candidate at %.1f E %.1f N: %d sightings over %.1f m, spread %.2f m, best %.2f "
                                    "-> %s (truth: nearest vehicle %.1f m)\n", t.e, t.n, t.hits, base, spread,
                                    double(t.bestScore), spread > 2.0 ? "moves with the viewpoint" : "PHOTO", vd);
                    }
                    if (spread > 2.0) { t.photographed = true; continue; }    // it moves with the viewpoint: not on the ground
                    bool near = false;
                    for (const Photo& p : photos) near = near || std::hypot(p.estE - t.e, p.estN - t.n) < 8.0;
                    t.photographed = true;
                    if (near) continue;
                    Photo p;
                    p.index = int(photos.size()) + 1;
                    p.t = simT;
                    p.estE = t.e; p.estN = t.n;
                    p.image = t.bestFrame.clone();
                    cv::rectangle(p.image, t.bestBox, cv::Scalar(255, 120, 255), 2, cv::LINE_AA);
                    char name[64];
                    std::snprintf(name, sizeof name, "IMG_%04d.jpg", p.index);
                    p.file = (fs::path(photoAbs) / name).string();
                    cv::imwrite(p.file, p.image);
                    // THE CHECK, on the truth: the ray through the box's centre
                    // from where the camera really was, and the nearest vehicle.
                    {
                        const sim::CamPose& c = t.bestTruth;
                        const float u = t.bestBox.x + t.bestBox.width * 0.5f, v = t.bestBox.y + t.bestBox.height * 0.5f;
                        const float fpx = (kGW * 0.5f) / std::tan(kGHfov * 0.5f * float(kPi) / 180.f);
                        float dx, dy, dz;
                        sim::CamRot(c).apply((u - kGW * 0.5f) / fpx, (v - kGH * 0.5f) / fpx, 1.f, dx, dy, dz);
                        const float nrm = std::sqrt(dx * dx + dy * dy + dz * dz);
                        dx /= nrm; dy /= nrm; dz /= nrm;
                        const float r = f.world().raycast(c.e, c.n, c.u, dx, dy, dz, 300.f);
                        if (r < 299.f) {
                            const cv::Point3f hit(c.e + r * dx, c.n + r * dy, c.u + r * dz);
                            double bestD = 1e9;
                            for (const cv::Point3f& vc : vindex.centres())
                                bestD = std::min(bestD, double(std::hypot(vc.x - hit.x, vc.y - hit.y)));
                            p.vehicleDistM = bestD;
                            p.vehicle = bestD < 3.0;
                            p.tagErrM = std::hypot((hit.x - f.spawnE()) - p.estE, (hit.y - f.spawnN()) - p.estN);
                        }
                    }
                    // CAMERA_IMAGE_CAPTURED: where the car is, by the companion's own reckoning.
                    mav::CameraImageCaptured c;
                    c.timeBootMs = plant.fc().fcTimeMs();
                    const double mlat = 111320.0, mlon = 111320.0 * std::cos(tel.lat * kPi / 180.0);
                    c.latE7 = int32_t(std::lround((tel.lat + (t.n - tel.localN) / mlat) * 1e7));
                    c.lonE7 = int32_t(std::lround((tel.lon + (t.e - tel.localE) / mlon) * 1e7));
                    c.altMm = int32_t(std::lround((tel.altM - hEst) * 1000.0));
                    c.relAltMm = 0;
                    c.imageIndex = p.index;
                    c.cameraId = 1;
                    c.captureResult = 1;
                    c.fileUrl = "file://" + p.file;
                    plant.fc().sendCameraImageCaptured(c);
                    char truth[96];
                    if (p.vehicleDistM >= 0)
                        std::snprintf(truth, sizeof truth, "nearest vehicle %.1f m from where it looked, the tag %.1f m off",
                                      p.vehicleDistM, p.tagErrM);
                    else
                        std::snprintf(truth, sizeof truth, "the ray hit nothing");
                    std::printf("[sitl] t=%.1f s  PHOTO #%d %s: %s, tagged %.1f E %.1f N of the dock (truth: %s)\n",
                                simT - simStart, p.index, name, p.vehicle ? "a vehicle" : "NOT a vehicle", p.estE, p.estN,
                                truth);
                    photos.push_back(p);
                }
            }
            // THE BOX, judged on the truth.
            if (!touchedDown && liftedOff) {
                const double dx = tp.e - f.spawnE(), dy = tp.n - f.spawnN();
                const double A = fp.dockHalfM, w = std::max(0.125, double(f.world().cell()));
                auto rect = [](double x, double y, double x0, double x1, double y0, double y1) {
                    return std::hypot(std::max({x0 - x, 0.0, x - x1}), std::max({y0 - y, 0.0, y - y1}));
                };
                const double dmin = std::min({rect(dx, dy, -(A + w), A + w, A, A + w), rect(dx, dy, -(A + w), A + w, -(A + w), -A),
                                              rect(dx, dy, A, A + w, -A, A), rect(dx, dy, -(A + w), -A, -A, A)});
                if (h + 0.08f < fp.dockWallM) {
                    if (landing) minRimClear = std::min(minRimClear, dmin - rotorR);
                    if (dmin < rotorR && !rimContact) {
                        rimContact = true;
                        std::printf("[sitl] t=%.1f s  CONTACT WITH THE DOCK'S RIM at %.2f m up\n", simT - simStart, double(h));
                    }
                }
                if (armedSeen && !tel.armed) {
                    touchedDown = true; tdT = simT;
                    tdE = dx; tdN = dy; tdYaw = tp.yawDeg;
                    std::printf("[sitl] t=%.1f s  TOUCHDOWN: %.2f m from the pad's centre, disarmed; it came down at %.1f m/s, "
                                "%.1f m/s sideways, battery %.0f %%\n", simT - simStart, std::hypot(dx, dy), lowVd, lowVh,
                                100.0 * double(tel.battPct));
                }
            }
            if (simT - lastPrint >= 10.0) {
                lastPrint = simT;
                std::printf("[sitl] t=%5.1f s  %-34s up %5.1f m  flown %5.0f m  photos %zu  GCS: %s\n", simT - simStart,
                            phase.c_str(), double(h), flownM, photos.size(), station.operatorStep().c_str());
                if (a.noGps)
                    std::printf("[sitl]          VIO off %.1f m (at most %.1f), %ld ODOMETRY; %zu spot(s) touched; %.0f m from "
                                "the box, %.1f m/s, battery %.0f %% (%.1f V)\n", vioErr, vioErrMax, odomSent, spots.size(), dHome,
                                std::hypot(double(plant.fc().simTruth().vN), double(plant.fc().simTruth().vE)),
                                100.0 * double(tel.battPct), double(tel.battV));
                if (a.noGps && windUse >= 0)
                    std::printf("[sitl]          WIND by the lean: %.1f m/s towards %.0f deg, standing still takes %.0f %% of it; leaning %.0f deg\n",
                                std::hypot(windHold.windE(), windHold.windN()), std::fmod(360.0 + std::atan2(windHold.windE(), windHold.windN()) * 180.0 / kPi, 360.0),
                                100.0 * windUse, std::hypot(double(tel.rollDeg), double(tel.pitchDeg)));
                std::printf("[sitl]          ms: tick %.0f  down %.0f  gimbal %.0f  ATR %.0f  station %.0f  film %.0f  "
                            "(SIM_SPEEDUP %.2f)\n", msTick / std::max(1L, nTick), msDown / std::max(1L, nDown),
                            msGimbal / std::max(1L, nGimbal), msAtr / std::max(1L, nGimbal),
                            msStation / std::max(1L, nFrame), msFrame / std::max(1L, nFrame), speed);
            }
            // THE FILM, 10 frames a second of SITL's time.
            if (simT >= nextVideoT) {
                nextVideoT = simT + 0.1;
                const double ts = wallS();
                const cv::Mat& st = station.frame();
                msStation += 1e3 * (wallS() - ts);
                const double tf = wallS();
                ++nFrame;
                if (vid.isOpen()) {
                    if (!filmDrone) {
                        cv::Mat fr = stationFrame(st);
                        // Until the operator has something to do, keep only the last 2 s.
                        const std::string step = station.operatorStep();
                        if (step.rfind("wait-link", 0) == 0 || step.rfind("wait-home", 0) == 0) {
                            preFrames.push_back(fr);
                            if (preFrames.size() > 20) preFrames.pop_front();
                        } else {
                            for (const cv::Mat& m : preFrames) vid.add(m);
                            preFrames.clear();
                            vid.add(fr);
                        }
                    } else {
                        vid.add(droneFrame(st, simT));
                    }
                }
                msFrame += 1e3 * (wallS() - tf);
            }
            if (!station.operatorFailure().empty() && !armedSeen) {
                std::fprintf(stderr, "[sitl] the operator stopped: %s\n", station.operatorFailure().c_str());
                rc = 2;
                break;
            }
            if (homing.phase() != nav::HomeSearch::Phase::HOVER) hoverT = simT;
            if (search && simT - hoverT > 15.0 && a.batteryMah <= 0.f) {      // with a battery: until it ends
                std::printf("[sitl] t=%.1f s  hovering, box not found: %.0f m from it\n", simT - simStart,
                            std::hypot(tp.e - f.spawnE(), tp.n - f.spawnN()));
                notFoundM = std::hypot(tp.e - f.spawnE(), tp.n - f.spawnN());
                break;
            }
            if (touchedDown && simT - tdT > 4.0) break;
            if (simT - simStart > a.seconds) {
                std::printf("[sitl] %.0f s of SITL time: stopping\n", double(a.seconds));
                break;
            }
        } else if (simT >= 0 && vid.isOpen() && simT >= nextVideoT) {
            nextVideoT = simT + 0.1;
            station.frame();                         // the station hears the link come up meanwhile
        }
        // SOFT LOCKSTEP, as kestrel sitl's: SITL is slowed to what this loop renders.
        if (simT >= 0) { costSum += wallS() - t0; ++costN; }
        if (!a.realtime && simT >= 0) {
            if (nextSim < 0) nextSim = simT;
            nextSim = std::max(nextSim + period, simT - period);
            if (costN >= 10) {
                const double cost = costSum / costN;
                const double want = std::max(0.03, std::min(a.speedup, 0.6 * period / cost));
                if (want < 0.9 * speed || want > 1.25 * speed) {
                    speed = want;
                    plant.fc().setParam("SIM_SPEEDUP", float(speed));
                }
                costSum = 0; costN = 0;
            }
            const double w0 = wallS();
            while (plant.timeS() < nextSim && wallS() - w0 < 3.0) {
                plant.fc().tick();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    // THE FAILURE SPOTS.
    for (size_t i = 0; i < spots.size(); ++i) {
        const Spot& q = spots[i];
        std::printf("[sitl] SPOT %zu: %s at %.1f E %.1f N of the dock, %.1f m up (%.1f m over the ground), t=%.0f s; "
                    "the FC %.1f m off; %s\n", i + 1, q.what.c_str(), q.e, q.n, q.up, q.agl, q.t, q.off,
                    q.believed < kTouchR ? "PLANNED LINE" : "DRIFT");
    }
    char nearest[24] = "never near anything,";
    if (minClear < 1e6) std::snprintf(nearest, sizeof nearest, "%.2f m", double(minClear));
    std::printf("[sitl] TOUCHED %zu thing(s) in %.0f m flown; closest %s away from the dock%s\n", spots.size(), flownM,
                nearest, a.noGps ? (", VIO at most " + std::to_string(int(std::lround(vioErrMax))) + " m off").c_str() : "");
    if (!a.spotsCsv.empty()) {
        std::ofstream os(a.spotsCsv);
        os << "t_s,east_m,north_m,up_m,agl_m,what,fc_off_m,cause\n";
        for (const Spot& q : spots)
            os << q.t << ',' << q.e << ',' << q.n << ',' << q.up << ',' << q.agl << ',' << q.what << ',' << q.off << ','
               << (q.believed < kTouchR ? "planned line" : "drift") << '\n';
        if (!os) { std::fprintf(stderr, "[sitl] cannot write %s\n", a.spotsCsv.c_str()); }
    }

    // THE VERDICT, on the truth.
    int conf = 0;
    double tagSum = 0;
    int tagN = 0;
    for (const Photo& p : photos) {
        conf += p.vehicle;
        if (p.vehicle && p.tagErrM >= 0) { tagSum += p.tagErrM; ++tagN; }
    }
    std::printf("[sitl] PHOTOS: %zu taken, %d of a vehicle on the truth, %zu not; geotags off by %.1f m on average "
                "(flat ground at the take-off height assumed); %ld gimbal frames\n",
                photos.size(), conf, photos.size() - size_t(conf), tagN ? tagSum / tagN : -1.0, gimbalFrames);
    std::string v;
    if (rc == 0) {
        const double A = fp.dockHalfM, off = std::hypot(tdE, tdN);
        const double sq = std::fabs(std::remainder(tdYaw, 90.0));
        // Coming down on the grass beside the box is not a contact on the way.
        while (touchedDown && !spots.empty() && spots.back().up < 1.0 && simStart + spots.back().t > tdT - 8.0) spots.pop_back();
        if (!liftedOff) v = "NEVER FLEW";
        else if (!spots.empty())
            v = "HIT THE WORLD on the way: " + std::to_string(spots.size()) + " spot(s), then " +
                (notFoundM >= 0 ? "BOX NOT FOUND, hovering " + std::to_string(int(std::lround(notFoundM))) + " m from it"
                 : !touchedDown ? "never touched down" : std::fabs(tdE) > A || std::fabs(tdN) > A
                     ? "down " + std::to_string(int(std::lround(off))) + " m from the box" : "docked");
        else if (notFoundM >= 0) v = "BOX NOT FOUND, hovering " + std::to_string(int(std::lround(notFoundM))) + " m from it (not landed)";
        else if (rimContact) v = "HIT THE RIM";
        else if (!touchedDown) v = "NEVER TOUCHED DOWN in the dock";
        else if (std::fabs(tdE) > A || std::fabs(tdN) > A) v = "MISSED THE BOX";
        else if (sq > 30.0) v = "ON THE PAD, NOT SQUARED (pushers jam)";
        else v = "DOCKED: pushers centred it, contacts made, lid closes";
        std::printf("[sitl] DOCK: %ld LANDING_TARGET sent; touchdown %.2f m from the pad's centre, %.0f deg off square; "
                    "rotors' closest to a wall while landing %.2f m\n",
                    targetsSent, off, sq, minRimClear < 1e8 ? minRimClear : -1.0);
        std::printf("[sitl] DOCK RESULT %s\n", v.c_str());
        rc = v.rfind("DOCKED", 0) == 0 ? 0 : 8;
    }
    if (vid.isOpen()) {
        // The last frame held 3 s, the verdict on it.
        const cv::Mat& st = station.frame();
        cv::Mat last = filmDrone ? droneFrame(st, plant.timeS()) : stationFrame(st);
        if (!v.empty()) {
            cv::rectangle(last, {360, 470, 1200, 140}, cv::Scalar(20, 20, 20), cv::FILLED);
            cv::putText(last, v.substr(0, v.find(':')), {390, 535}, cv::FONT_HERSHEY_SIMPLEX, 1.4,
                        rc == 0 ? cv::Scalar(120, 255, 140) : cv::Scalar(80, 80, 255), 3, cv::LINE_AA);
            char b[160];
            std::snprintf(b, sizeof b, "%zu photos, %d of a vehicle (checked on the truth)   %.0f m flown", photos.size(),
                          conf, flownM);
            cv::putText(last, b, {390, 585}, cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
        }
        for (int k = 0; k < 30; ++k) vid.add(last);
        const long n = vid.frames();
        std::printf("[sitl] video: %s (%ld frames)\n", vid.finish().c_str(), n);
    }
    station.stop();
    return rc;
}


// ===========================================================================
// --revisit
// ===========================================================================
int runRevisit(const SortieArgs& a, SitlPlant& plant, kshow::FlightShow& f, const kshow::FlightParams& fp) {
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    // The trip: N,E metres from the spot.
    std::vector<cv::Point2d> legs;
    {
        std::stringstream ss(a.trip);
        std::string part;
        while (std::getline(ss, part, ';')) {
            double nn = 0, ee = 0;
            if (std::sscanf(part.c_str(), "%lf,%lf", &nn, &ee) == 2) legs.push_back({nn, ee});
        }
        if (legs.empty()) { std::fprintf(stderr, "[sitl] --trip: no N,E points in '%s'\n", a.trip.c_str()); return 2; }
    }
    std::printf("[sitl] REVISIT: GNSS-denied (no GPS at all); ArduPilot's position is the downward camera's VIO.\n"
                "[sitl]   up to %.0f m over the dock, learn the ground there, a trip of %zu legs, back, find the spot by "
                "camera, land in the box\n", double(a.altM), legs.size());
    kvid::DownCam down;
    setupWorldRealism(a, plant, down);
    kvid::DownVio dvio;
    dvio.init(down);
    {
        kvid::DownVio::Sensors sn;
        sn.on = a.realSensors;
        dvio.setSensors(sn);
    }
    dvio.setSurfaceAware(true);          // 25 m over a forest: the canopy is what it sees
    // THE HEADING FROM THE COMPASS (test/downvio_bench, 4 seeds, real sensors
    // and wind: back at the spot 11.25 -> 4.35 m, -6.90 +/- 0.71, every seed).
    // ArduPilot yaw-aligns ODOMETRY once; the VIO's drift after that was ours.
    dvio.setCompassHeading(a.vioCompass);
    // A LOST FRAME HOLDS THE LAST SPEED, AND THE IMU CHANGES IT (not the VIO's
    // own coast, which decays as if stopping). test/downvio_bench --blackout,
    // 4 seeds, real sensors and wind: the error an 8 s blackout adds 19.97 ->
    // 5.29 m, a 3 s one 8.05 -> 2.23 m; holding the speed WITHOUT the IMU
    // barely helped over 8 s (18.97 m) -- the stops and turns are the IMU's.
    // In summer, with few frames lost: mean -0.21 +/- 0.04 m, every seed.
    // AND THE IMU'S OFFSET IS MEASURED WHILE THE CAMERA WORKS, kept in the
    // airframe's frame, with a deadband (mode 3). --blackout --fly-through
    // --imu-real, 4 seeds, the error a 30 s blind stretch with banked turns
    // adds: raw IMU 29.3 m -> 19.0 m (-10.3 +/- 4.5, every seed); the offset
    // kept in north/east instead: 33.8 m (a turn points it the wrong way).
    {
        kvid::DownVio::CoastParams cp;
        cp.mode = 3;
        dvio.setCoast(cp);
    }
    // THE CAMERA'S SCALE, MEASURED AGAINST THE IMU (DownVio::ScaleParams):
    // over the dock's clearing the plane model read every metre as 1.2-1.6,
    // and the hover over the spot rang at 10 deg of tilt for minutes -- it
    // never settled to look (docs/place_and_vio.md, "the hover").
    {
        kvid::DownVio::ScaleParams sp;
        sp.on = a.vioScale;
        dvio.setScale(sp);
    }
    std::printf("[sitl] downward VIO scale: %s\n", a.vioScale ? "measured against the IMU (the clearing's canopy)"
                                                               : "the rangefinder's plane as it is");
    std::printf("[sitl] downward VIO heading: %s\n", a.vioCompass ? "the compass's (10 s low-pass)" : "its own");
    {
        // --vio-depth fused: the surface filter and the beam's remembered track.
        // test/downvio_bench, 4 seeds, paired against plane: with IDEAL sensors
        // the trip's mean error 5.90 -> 2.28 m (-3.63 +/- 0.65); with REAL ones
        // and 5 m/s of wind the mean is no better (-0.96 +/- 0.67) and the end
        // worse (+3.87 +/- 1.74) -- so plane is the default. The IMU gate and
        // coasting on an unconfirmed step stay off: both measured worse.
        kvid::DownVio::FusedParams fp;
        fp.on = a.vioDepth == "fused";
        fp.imuGate = false;
        fp.coastOnStep = false;
        dvio.setFused(fp);
        std::printf("[sitl] downward VIO depth: %s\n", fp.on ? "fused (surface filter + the beam's track)"
                                                          : "plane (the rangefinder's height, gated)");
    }
    geo::Memory mem;
    geo::LocaliseParams lp;
    // FINDING THE SPOT: from 15 m over the dock's clearing the finest level
    // was too flat 271 times in 275 and nothing coarser was tried
    // (LocaliseParams::flatLevelsUp).
    geo::LocaliseParams lpFind = lp;
    lpFind.flatLevelsUp = 2;
    double findLogT = -1e9, fixLogT = -1e9;
    // What the last looks said: the position in the learned frame, and what it
    // makes of the VIO's (fix minus VIO), which is what drifts slowly.
    struct FindFix { double t, dE, dN, e, n; bool fine; };
    static constexpr size_t kFixes = 7;
    std::deque<FindFix> fixes;
    auto fixMedian = [&](double& oe, double& on) {
        std::vector<double> es, ns;
        for (const FindFix& q : fixes) if (q.fine) { es.push_back(q.dE); ns.push_back(q.dN); }
        if (es.size() < 3) {                       // too few fine ones: all of them
            es.clear(); ns.clear();
            for (const FindFix& q : fixes) { es.push_back(q.dE); ns.push_back(q.dN); }
        }
        std::sort(es.begin(), es.end());
        std::sort(ns.begin(), ns.end());
        oe = es[es.size() / 2]; on = ns[ns.size() / 2];
    };
    // MID-TRIP PLACE FIXES (docs/place_and_vio.md, section 7): on the trip and
    // the way back, once a second, the camera localised against the spot and
    // the views this flight learned on the way (learned while trusted, used
    // once 30 s old), held against the VIO by GeoFusion. The correction goes
    // into ODOMETRY slewed at 1 m/s, so the EKF sees a drift, not a jump.
    // test/downvio_bench -fix, 4 seeds: back at the spot 6.26 -> 2.03 m, and
    // 19.09 -> 1.87 m after a 30 s blackout.
    geo::GeoFusion pf;
    bool pfInit = false;
    double pfLastT = 0, pfTryT = -1e9, pfOffE = 0, pfOffN = 0;
    std::deque<std::pair<double, geo::GroundPatch>> pfPending;
    int pfTried = 0, pfFound = 0, pfAcc = 0, pfLearned = 0;
    kvid::Video vid;
    if (!a.video.empty() && !vid.open(a.video, 10.0, {1920, 1080})) {
        std::fprintf(stderr, "[sitl] cannot write %s\n", a.video.c_str());
        return 2;
    }
    kshow::FlightView vview;
    vview.setChaseScale(0.55f);
    vview.setLook(a.blocks ? kshow::FlightView::Look::FAST : kshow::FlightView::Look::FILM);
    vview.setPaneScale(0.75f);
    vview.setDock(f.spawnE(), f.spawnN(), 0.f);
    kshow::ShowSnap vsnap;
    bool haveSnap = false;
    // ArduPilot's own speed for position targets: 5 m/s, gentle on a 10 Hz VIO
    // (whose jump gate is 1 m a frame: at ArduPilot's default 10 m/s it lost
    // track). WP_SPD, m/s, from 4.7; WPNAV_SPEED, cm/s, before it.
    plant.fc().setParam("WP_SPD", 5.f);
    plant.fc().setParam("WPNAV_SPEED", 500.f);

    const double period = kshow::FlightShow::kDt;
    double speed = a.speedup, costSum = 0, nextSim = -1;
    int costN = 0;
    if (!a.realtime) plant.fc().setParam("SIM_SPEEDUP", float(speed));

    enum Ph { PAD, CLIMB, LEARN, TRIP, RETURN, FIND, DESCEND, LAND, DOWN };
    const char* kPh[] = {"ON THE PAD", "CLIMB OUT OF THE DOCK", "LEARNING THE SPOT", "THE TRIP", "BACK ON THE VIO ALONE",
                         "FINDING THE SPOT BY CAMERA", "DOWN TOWARDS THE DOCK", "PRECISION LANDING", "DOCKED"};
    Ph ph = PAD;
    double simStart = -1, phT = 0, nextDownT = -1e9, nextVideoT = -1e9, lastSendT = -1e9, lastPrint = -1e9, lastLearnT = -1e9;
    double lastFindT = -1e9, slowSince = -1, tdT = -1;
    bool armedSeen = false, liftedOff = false, touchedDown = false, rimContact = false, landAsked = false;
    double ekfD0 = 0, holdD = 0;
    bool ekfD0Set = false;
    bool markerOdo = false;               // the marker is the odometry (the landing)
    double padYawRad = 0;                 // the heading it stood at in the dock, held throughout
    bool holdingAtt = false;              // VIO lost: ALT_HOLD until it tracks again
    double vioBadSince = -1, vioGoodSince = -1;
    int vioLosses = 0;
    double attMax[4] = {0, 0, 0, 0};      // largest |roll|, |pitch|: truth, then the FC's ATTITUDE
    double attSum = 0; long attN = 0, attOver10 = 0;
    double mkOffE = 0, mkOffN = 0;        // ... offset to where the VIO left off
    double lastOdoE = 0, lastOdoN = 0, dvAtE = 0, dvAtN = 0;   // the last marker-based position, the VIO then
    double spotE = 0, spotN = 0, spotTrueE = 0, spotTrueN = 0;   // the spot: in the VIO's frame, and (score) truly
    int learnN = 0;
    size_t leg = 0;
    double tgtN = 0, tgtE = 0, tgtD = 0;                          // the goal, metres from the take-off point
    double meN = 0, meE = 0;                                      // where the companion says it is, likewise
    double shiftN = 0, shiftE = 0, shiftT = -1;                   // the FC's frame against that one
    bool haveTgt = false;
    double errReturn = -1, errFound = -1, vioErrReturn = -1;
    int finds = 0, findOk = 0;
    std::string findWhy;
    double lastCorr = -1;
    bool findLow = false;                 // the second look, from 15 m
    double errHigh = -1;                  // truly off the spot when found from high up
    cv::Mat learnImg;
    geo::Fix lastFix;
    double tdE = 0, tdN = 0, tdYaw = 0, flownM = 0, minRimClear = 1e9;
    long targetsSent = 0, odomSent = 0;
    const float rotorR = 0.33f;
    cv::Point2f lastTrue(0, 0);
    bool haveLastTrue = false;
    std::vector<cv::Point2f> pathTrue, pathEst;
    // THE AIRCRAFT'S OWN MAP (point_map.hpp), for the film: motion stereo on
    // the downward camera at the ESTIMATED poses, and the paths in 3D -- the
    // estimate, the truth, the route ahead -- drawn from behind and above and
    // from where the VIO thinks the camera is (docs/place_and_vio.md s. 9).
    kpm::PointMap pmap;
    kpm::View camEst;                       // the downward camera, as estimated, last frame
    bool haveCamEst = false;
    std::vector<cv::Point3f> est3, true3;   // world ENU
    double ovYaw = 0;                       // the overview's heading, smoothed
    bool ovInit = false;
    kvid::Series sErr{{}, {}, cv::Scalar(255, 255, 255), "off the spot (truth)", 3},
        sVio{{}, {}, cv::Scalar(255, 220, 60), "VIO error"};
    int rc = 0;

    auto setPh = [&](Ph p, double t) {
        ph = p; phT = t;
        std::printf("[sitl] t=%.1f s  %s\n", t - simStart, kPh[p]);
    };
    auto target = [&](double n, double e, double d) { tgtN = n; tgtE = e; tgtD = d; haveTgt = true; lastSendT = -1e9; };

    auto frame = [&](double simT, const FcTelemetry& tel) {
        cv::Mat fr(1080, 1920, CV_8UC3, cv::Scalar(18, 20, 22));
        auto put = [&](const cv::Mat& m, int x, int y) {
            if (!m.empty()) m.copyTo(fr(cv::Rect(x, y, m.cols, m.rows)));
        };
        vsnap = kshow::ShowSnap::of(f, haveSnap ? &vsnap : nullptr);
        haveSnap = true;
        {
            const MavlinkBackend::SimTruth& tr = plant.fc().simTruth();
            vsnap.speed = std::hypot(tr.vN, tr.vE);
            vsnap.stats.timeS = float(simT - simStart);
        }
        vview.update(vsnap);
        vsnap.phase = kPh[ph];
        const sim::CamPose& tp = f.truth();
        const float h = tp.u - f.floorZ() - 0.15f;
        // THE MAP FROM BEHIND AND ABOVE, with the paths in 3D, and two insets
        // as one reads such a map: the map from where the VIO thinks the
        // camera is, and what the camera sees -- they line up only if the
        // estimate is right.
        {
            const double gU = f.floorZ();
            const double aE = haveCamEst ? camEst.e : tp.e, aN = haveCamEst ? camEst.n : tp.n;
            const double aU = haveCamEst ? camEst.u + 0.08 : tp.u;
            const double H = std::max(5.0, aU - gU);
            // the heading: the way the estimate is moving, held while hovering
            if (est3.size() >= 2) {
                const cv::Point3f& b = est3.back();
                const cv::Point3f& q = est3[est3.size() >= 6 ? est3.size() - 6 : 0];
                const double de = b.x - q.x, dn = b.y - q.y;
                if (std::hypot(de, dn) > 1.5) {
                    const double want = std::atan2(de, dn);
                    if (!ovInit) { ovYaw = want; ovInit = true; }
                    ovYaw += std::remainder(want - ovYaw, 2.0 * kPi) * 0.05;
                }
            }
            if (!ovInit) { ovYaw = padYawRad; ovInit = true; }
            const double fe = std::sin(ovYaw), fn = std::cos(ovYaw);
            const double back = 0.9 * H + 25.0, up = 0.5 * H + 20.0;
            // aimed between the aircraft and the ground ahead: both in frame,
            // and the route ahead with them (at the ground ahead, the aircraft
            // 40 m above it sat at the top edge and the route ran off it)
            const kpm::View ov = kpm::lookAt(aE - fe * back, aN - fn * back, aU + up, aE + fe * 0.5 * H,
                                             aN + fn * 0.5 * H, gU + 0.35 * H, 1280, 720, 70.f);
            // THE ROUTE AHEAD, as the aircraft will fly it: the target now, the
            // legs still to fly, back to the spot -- in the frame it flies in.
            std::vector<cv::Point3f> ahead;
            auto via = [&](double e, double n) {
                if (ahead.empty()) { ahead.push_back({float(aE), float(aN), float(aU)}); }
                const cv::Point3f a0 = ahead.back();
                const cv::Point3f a1{float(e), float(n), float(aU)};
                const int k = std::max(1, int(cv::norm(a1 - a0) / 2.0));
                for (int i = 1; i <= k; ++i) ahead.push_back(a0 + (a1 - a0) * (float(i) / float(k)));
            };
            if (haveTgt && (ph == TRIP || ph == RETURN || ph == FIND)) {
                via(f.spawnE() + tgtE, f.spawnN() + tgtN);
                if (ph == TRIP)
                    for (size_t k = leg + 1; k < legs.size(); ++k) via(spotE + legs[k].y, spotN + legs[k].x);
                if (ph == TRIP || ph == RETURN) via(spotE, spotN);
            }
            auto ground = [&](const std::vector<cv::Point3f>& v) {
                std::vector<cv::Point3f> g = v;
                for (cv::Point3f& q : g) q.z = float(gU);
                return g;
            };
            std::vector<cv::Point3f> ring;
            for (int k = 0; k <= 36; ++k)
                ring.push_back({float(spotE + 4.0 * std::sin(k * kPi / 18)), float(spotN + 4.0 * std::cos(k * kPi / 18)), float(gU)});
            std::vector<kpm::Path> paths;
            paths.push_back({ground(est3), cv::Scalar(170, 170, 170), 1, false});
            paths.push_back({ground(ahead), cv::Scalar(120, 190, 120), 1, true});
            if (learnN > 0) {
                paths.push_back({ring, cv::Scalar(40, 150, 40), 2, false});
                paths.push_back({{{float(spotE), float(spotN), float(gU)}, {float(spotE), float(spotN), float(aU)}},
                                 cv::Scalar(40, 150, 40), 1, true});
            }
            paths.push_back({true3, cv::Scalar(40, 110, 235), 2, false});
            paths.push_back({est3, cv::Scalar(25, 25, 25), 3, false});
            paths.push_back({ahead, cv::Scalar(40, 150, 40), 3, true});
            // the aircraft, where it believes it is
            const float c = float(0.06 * H);
            paths.push_back({{{float(aE - c), float(aN), float(aU)}, {float(aE + c), float(aN), float(aU)}}, cv::Scalar(0, 0, 0), 3, false});
            paths.push_back({{{float(aE), float(aN - c), float(aU)}, {float(aE), float(aN + c), float(aU)}}, cv::Scalar(0, 0, 0), 3, false});
            cv::Mat main = kpm::render(pmap.points(), ov, paths);
            {
                cv::Mat band = main(cv::Rect(0, 0, 1280, 84));
                cv::Mat white(band.size(), band.type(), cv::Scalar(240, 240, 240));
                cv::addWeighted(band, 0.25, white, 0.75, 0.0, band);
            }
            cv::putText(main, "THE AIRCRAFT'S OWN MAP (downward camera, motion stereo, at its ESTIMATED poses)", {14, 28},
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(30, 30, 30), 1, cv::LINE_AA);
            cv::putText(main, "black: where it believes it flew   orange: where it truly flew   green, dashed: the route ahead   "
                              "green ring: the spot", {14, 52}, cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(60, 60, 60), 1, cv::LINE_AA);
            char b[160];
            std::snprintf(b, sizeof b, "%zu points from %d stereo pairs", pmap.points().size(), pmap.pairs());
            cv::putText(main, b, {14, 74}, cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(60, 60, 60), 1, cv::LINE_AA);
            // THE INSETS: the map from the estimated camera | the live frame,
            // the route ahead on the ground in both.
            if (haveCamEst) {
                std::vector<kpm::Path> fp{{ground(ahead), cv::Scalar(40, 150, 40), 3, true}};
                if (learnN > 0) fp.push_back({ring, cv::Scalar(40, 150, 40), 2, false});
                cv::Mat fm = kpm::render(pmap.points(), camEst, fp, 0.5f, 7);
                cv::Mat live;
                cv::cvtColor(down.grey(), live, cv::COLOR_GRAY2BGR);
                for (const kpm::Path& q : fp) kpm::drawPath(live, camEst, q);
                const cv::Size is(360, 270);
                cv::Mat a, bb;
                cv::resize(fm, a, is, 0, 0, cv::INTER_AREA);
                cv::resize(live, bb, is, 0, 0, cv::INTER_AREA);
                cv::rectangle(a, {0, 0}, {is.width - 1, is.height - 1}, cv::Scalar(90, 90, 90), 2);
                cv::rectangle(bb, {0, 0}, {is.width - 1, is.height - 1}, cv::Scalar(90, 90, 90), 2);
                cv::rectangle(a, {2, 2}, {is.width - 3, 28}, cv::Scalar(245, 245, 245), cv::FILLED);
                cv::rectangle(bb, {2, 2}, {is.width - 3, 28}, cv::Scalar(30, 30, 30), cv::FILLED);
                cv::putText(a, "the map, from where the VIO puts the camera", {8, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.45,
                            cv::Scalar(30, 30, 30), 1, cv::LINE_AA);
                cv::putText(bb, "what the camera sees", {8, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(240, 240, 240), 1,
                            cv::LINE_AA);
                a.copyTo(main(cv::Rect(30, 720 - 30 - is.height, is.width, is.height)));
                bb.copyTo(main(cv::Rect(1280 - 30 - is.width, 720 - 30 - is.height, is.width, is.height)));
            }
            put(main, 0, 0);
        }
        // STATUS.
        {
            cv::Mat hud(200, 640, CV_8UC3, cv::Scalar(26, 30, 34));
            auto line = [&](const std::string& t, int y, double k, cv::Scalar c, int th = 1) {
                cv::putText(hud, t, {14, y}, cv::FONT_HERSHEY_SIMPLEX, k, c, th, cv::LINE_AA);
            };
            line(kPh[ph], 36, 0.85, ph == FIND ? cv::Scalar(255, 120, 255) : cv::Scalar(120, 255, 140), 2);
            char b[220];
            std::snprintf(b, sizeof b, "t %5.1f s   height %5.1f m   flown %5.0f m   no GPS: VIO -> EKF", simT - simStart,
                          double(h), flownM);
            line(b, 68, 0.5, cv::Scalar(230, 230, 230));
            const double vioErr = dvio.started() ? std::hypot(dvio.e() - tp.e, dvio.n() - tp.n) : 0.0;
            std::snprintf(b, sizeof b, "VIO off the truth %.2f m (%.1f %% of %.0f m)", vioErr,
                          flownM > 1 ? 100.0 * vioErr / flownM : 0.0, flownM);
            line(b, 94, 0.5, cv::Scalar(255, 220, 60));
            if (errReturn >= 0) {
                std::snprintf(b, sizeof b, "back on the VIO alone: %.2f m off the spot", errReturn);
                line(b, 120, 0.55, cv::Scalar(80, 160, 255));
            }
            if (errHigh >= 0 && errFound < 0) {
                std::snprintf(b, sizeof b, "found from %.0f m: %.2f m off; now from 15 m", double(a.altM), errHigh);
                line(b, 146, 0.55, cv::Scalar(120, 255, 140), 2);
            } else if (errFound >= 0) {
                std::snprintf(b, sizeof b, "after the camera found it: %.2f m off the spot", errFound);
                line(b, 146, 0.55, cv::Scalar(120, 255, 140), 2);
            } else if (ph == FIND) {
                std::snprintf(b, sizeof b, "matches %d of %d   %s", findOk, finds, findWhy.c_str());
                line(b, 146, 0.5, cv::Scalar(255, 120, 255));
            }
            line("ArduPilot SITL, GNSS-denied | kestrel companion | " + fp.world + " seed " + std::to_string(fp.seed), 190,
                 0.4, cv::Scalar(140, 140, 140));
            put(hud, 1280, 0);
        }
        // WHAT IT LEARNED, AND WHAT IT SEES NOW.
        {
            cv::Mat pan(260, 640, CV_8UC3, cv::Scalar(26, 30, 34));
            auto tile = [&](const cv::Mat& g, int x, const std::string& t, cv::Scalar c) {
                if (g.empty()) return;
                cv::Mat b, s;
                cv::cvtColor(g, b, cv::COLOR_GRAY2BGR);
                cv::resize(b, s, {312, 234}, 0, 0, cv::INTER_AREA);
                s.copyTo(pan(cv::Rect(x, 22, 312, 234)));
                cv::putText(pan, t, {x + 2, 16}, cv::FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv::LINE_AA);
            };
            tile(learnImg, 4, "LEARNED over the dock (" + std::to_string(learnN) + " frames)", cv::Scalar(120, 255, 140));
            tile(down.grey(), 324, ph == FIND ? (lastFix.ok ? "NOW: matched, " + std::to_string(lastFix.inliers) + " inliers"
                                                           : "NOW: matching ...")
                                             : "NOW", cv::Scalar(255, 120, 255));
            put(pan, 1280, 200);
        }
        // THE TRACKS FROM ABOVE: the truth, the estimate, the spot.
        {
            cv::Mat m(260, 640, CV_8UC3, cv::Scalar(26, 30, 34));
            double e0 = -20, e1 = 20, n0 = -20, n1 = 20;
            for (const cv::Point2f& p : pathTrue) { e0 = std::min(e0, double(p.x)); e1 = std::max(e1, double(p.x)); n0 = std::min(n0, double(p.y)); n1 = std::max(n1, double(p.y)); }
            const double sc = std::min(600.0 / (e1 - e0 + 10), 220.0 / (n1 - n0 + 10));
            const double ce = 0.5 * (e0 + e1), cn = 0.5 * (n0 + n1);
            auto P = [&](double e, double n) { return cv::Point(int(320 + (e - ce) * sc), int(140 - (n - cn) * sc)); };
            auto poly = [&](const std::vector<cv::Point2f>& v, cv::Scalar c, int th) {
                std::vector<cv::Point> q;
                for (const cv::Point2f& p : v) q.push_back(P(p.x, p.y));
                if (q.size() > 1) cv::polylines(m, q, false, c, th, cv::LINE_AA);
            };
            poly(pathTrue, cv::Scalar(255, 255, 255), 2);
            poly(pathEst, cv::Scalar(255, 220, 60), 1);
            cv::circle(m, P(spotTrueE - f.spawnE(), spotTrueN - f.spawnN()), 6, cv::Scalar(120, 255, 140), 2, cv::LINE_AA);
            cv::putText(m, "FROM ABOVE  white: truth  yellow: what the FC believed  green: the spot", {8, 18},
                        cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
            put(m, 1280, 460);
        }
        // BOTTOM: the downward camera, the error plot, the dock.
        {
            // the true world, from behind the aircraft (the downward camera is
            // in the main view's inset now)
            put(vview.chase(vsnap, 480, 360), 0, 720);
        }
        {
            double top = 2.0;
            for (float v : sErr.v) top = std::max(top, double(v) * 1.15);
            for (float v : sVio.v) top = std::max(top, double(v) * 1.15);
            put(kvid::plotPanel(800, 360, "OFF THE SPOT / VIO ERROR, metres (truth)", {sErr, sVio}, 0.0,
                                std::max(60.0, simT - simStart), 0.0, std::ceil(top), "m"),
                480, 720);
        }
        {
            kvid::DockMarks dm;
            dm.trueE = tp.e - f.spawnE();
            dm.trueN = tp.n - f.spawnN();
            dm.height = h;
            dm.rotorR = rotorR;
            dm.halfM = fp.dockHalfM;
            double ce, cn;
            if (down.aircraftFromPad(tp, std::max(0.1f, dm.height + 0.07f), ce, cn)) { dm.camOk = true; dm.camE = ce; dm.camN = cn; }
            if (tel.localValid) { dm.gnssOk = true; dm.gnssE = tel.localE; dm.gnssN = tel.localN; }
            dm.status = ph == LAND ? "precision landing: camera -> PLND" : "no GPS: the FC's position is the VIO";
            dm.fcLabel = "FC (VIO) says";
            put(kvid::dockPanel(320, dm), 1280 + 160, 740);
        }
        return fr;
    };

    // the companion's IMU (fed below): its own noise, seeded by the world's seed
    std::mt19937 imuRng(fp.seed * 7919u + 13u);
    std::normal_distribution<double> imuNorm(0.0, 1.0);
    double imuT = -1, imuVE = 0, imuVN = 0;
    long imuCount = -1;
    double imuBF = 0, imuBR = 0;
    {
        const double th = std::uniform_real_distribution<double>(0.0, 2.0 * kPi)(imuRng);
        imuBF = 0.08 * std::cos(th); imuBR = 0.08 * std::sin(th);
    }
    while (true) {
        const double t0 = wallS();
        f.tick();
        if (plant.stage() == SitlPlant::Stage::FAILED) {
            std::fprintf(stderr, "[sitl] %s\n", plant.failure().c_str());
            rc = 3;
            break;
        }
        const double simT = plant.timeS();
        if (simT >= 0) {
            if (simStart < 0) simStart = simT;
            const sim::CamPose& tp = f.truth();
            const float h = tp.u - f.floorZ() - 0.15f;
            FcTelemetry tel;
            plant.fc().poll(tel);
            if (tel.armed && !armedSeen) {
                armedSeen = true; ekfD0 = tel.localValid ? tel.localD : 0.0; ekfD0Set = true;
                // THE DOCK'S HEADING: as it stood on the pad. Held the whole
                // sortie -- the downward view does not turn under it, and it
                // comes down nose-on: the first fused film touched down 0.01 m
                // from the pad's centre but 38 deg off square (pushers jam).
                padYawRad = tel.yawDeg * kPi / 180.0;
            }
            if (armedSeen && h > 0.5f) liftedOff = true;
            if (liftedOff && haveLastTrue) flownM += std::hypot(tp.e - lastTrue.x, tp.n - lastTrue.y);
            lastTrue = {tp.e, tp.n};
            haveLastTrue = true;
            if (ph == PAD && liftedOff) setPh(CLIMB, simT);
            // The height the companion knows: the EKF's (baro), from where it armed.
            const double ekfH = tel.localValid && ekfD0Set ? -(tel.localD - ekfD0) : 0.0;

            // THE COMPANION'S IMU: the true change of velocity between SITL's
            // truth frames (an IMU integrated between them), with --sensors
            // real an offset fixed to the airframe (~0.08 m/s^2, wandering --
            // downvio_bench --imu-real's) and noise. Until this the VIO's coast
            // (mode 3) ran here with no IMU at all: the last speed, held.
            {
                const MavlinkBackend::SimTruth& st = plant.fc().simTruth();
                if (st.valid && st.count != imuCount) {
                    imuCount = st.count;
                    if (imuT >= 0 && simT - imuT > 1e-3) {
                        const double dt = simT - imuT;
                        double aE = (double(st.vE) - imuVE) / dt, aN = (double(st.vN) - imuVN) / dt;
                        if (a.realSensors) {
                            imuBF += 0.002 * std::sqrt(dt) * imuNorm(imuRng);
                            imuBR += 0.002 * std::sqrt(dt) * imuNorm(imuRng);
                            const double hy = double(st.yawRad);
                            aE += imuBF * std::sin(hy) + imuBR * std::cos(hy) + 0.05 * imuNorm(imuRng);
                            aN += imuBF * std::cos(hy) - imuBR * std::sin(hy) + 0.05 * imuNorm(imuRng);
                        }
                        dvio.imuAccel(aE, aN, simT);
                        imuT = simT; imuVE = st.vE; imuVN = st.vN;
                    } else if (imuT < 0) {
                        imuT = simT; imuVE = st.vE; imuVN = st.vN;
                    }
                    // (SITL's clock not moved on since the last one: the
                    // reference is kept, so this change is in the next sample
                    // -- overwriting it here lost it from the integral.)
                }
            }

            // THE DOWNWARD CAMERA, 10 Hz: the VIO, the marker, and ODOMETRY to the FC.
            if (simT >= nextDownT) {
                nextDownT = simT + 0.1;
                feedMotion(plant, down, simT);
                down.render(f.world(), tp, f.floorZ(), f.spawnE(), f.spawnN(), unsigned(simT * 10.0));
                down.track();
                down.findPad();
                if (ph == LAND && down.haveFix() &&
                    plant.fc().sendLandingTarget(down.angleX(), down.angleY(), down.fix().distM))
                    ++targetsSent;
                // The VIO: at rest on the pad its own origin, the pad; anchored on
                // the marker while it can see it on the way up; odometry from there.
                bool anchored = false;
                if (liftedOff && ph == CLIMB && down.haveFix()) {
                    double ce, cn;
                    if (down.aircraftFromPad(tp, std::max(0.1f, h + 0.07f), ce, cn)) {
                        sim::CamPose an = tp;
                        an.e = float(f.spawnE() + ce); an.n = float(f.spawnN() + cn);
                        dvio.reset(an, ekfH, f.world());
                        anchored = true;
                    }
                }
                if (liftedOff && !dvio.started()) {
                    sim::CamPose an = tp;             // left the pad unseen: start at the pad's centre
                    an.e = float(f.spawnE()); an.n = float(f.spawnN());
                    dvio.reset(an, ekfH, f.world());
                }
                if (dvio.started() && !anchored && ph != DOWN) dvio.step(down, tp, ekfH, f.world(), simT);
                // THE MAP, for the film only: the frame at the pose the aircraft
                // BELIEVES -- the VIO's position (and the place fixes'), the IMU's
                // attitude, the baro's height -- never the truth.
                if (vid.isOpen() && dvio.started() && liftedOff && h > 3.f) {
                    kpm::View v;
                    v.e = dvio.e() + pfOffE; v.n = dvio.n() + pfOffN;
                    v.u = f.floorZ() + 0.15 + ekfH - 0.08;
                    const geo::CamPose gp = geo::CamPose::fromAttitude(v.e, v.n, 1.f, dvio.imuRoll(), dvio.imuPitch(),
                                                                       dvio.imuYaw());
                    std::copy(gp.R, gp.R + 9, v.R);
                    v.cam = down.cam();
                    camEst = v;
                    haveCamEst = true;
                    pmap.add(down.grey(), v, float(std::max(1.0, dvio.rangefinder())), simT);
                    const cv::Point3f pe(float(v.e), float(v.n), float(v.u + 0.08));
                    if (est3.empty() || cv::norm(pe - est3.back()) > 0.5) est3.push_back(pe);
                    const cv::Point3f pt(tp.e, tp.n, tp.u);
                    if (true3.empty() || cv::norm(pt - true3.back()) > 0.5) true3.push_back(pt);
                }
                if (dvio.started() && (ph == TRIP || ph == RETURN)) {
                    if (!pfInit) {
                        // the trip starts over the spot the camera just learned: trusted
                        pf.predict(dvio.e(), dvio.n(), 0);
                        pf.absolute(dvio.e(), dvio.n(), 1.0f);
                        pfInit = true;
                        pfLastT = simT;
                    }
                    pf.predict(dvio.e(), dvio.n(), simT - pfLastT);
                    const double frameDt = simT - pfLastT;
                    pfLastT = simT;
                    if (simT - pfTryT >= 1.0 && dvio.valid()) {
                        pfTryT = simT;
                        while (!pfPending.empty() && pfPending.front().first < simT - 30.0) {
                            mem.learn(pfPending.front().second, 2, float(pfPending.front().first - simStart));
                            pfPending.pop_front();
                        }
                        double we, wn;
                        pf.world(dvio.e(), dvio.n(), we, wn);
                        const float agl = float(std::max(1.0, dvio.rangefinder()));
                        // The attitude the frame was TAKEN at (the companion's IMU, as the
                        // VIO uses it): the FC's ATTITUDE arrives late, and 1 deg of a
                        // 10 deg lean at 40 m is 0.7 m on the ground.
                        const geo::CamPose pp =
                            geo::CamPose::fromAttitude(we, wn, agl, dvio.imuRoll(), dvio.imuPitch(), dvio.imuYaw());
                        const double radius = std::clamp(3.0 * double(pf.sigmaM()) + 10.0, 20.0, 200.0);
                        ++pfTried;
                        const geo::Fix fx = geo::localise(down.grey(), down.cam(), pp, radius, mem, lp);
                        if (fx.ok) {
                            ++pfFound;
                            double be, bn;
                            pf.world(dvio.e(), dvio.n(), be, bn);
                            const bool acc = pf.fix(fx, dvio.e(), dvio.n());
                            if (acc) ++pfAcc;
                            double ae, an;
                            pf.world(dvio.e(), dvio.n(), ae, an);
                            // Judged on SITL's truth (the camera's ground point is the airframe's
                            // here, to the lean): the fix's own error, and the estimate's before and after.
                            std::printf("[sitl] t=%.1f s  place fix %s: %.1f m from the truth (sigma %.1f, %d inliers: %d sat %d "
                                        "learned, level %d); the estimate %.1f -> %.1f m off\n",
                                        simT - simStart, acc ? "ACCEPTED" : "refused", std::hypot(fx.e - tp.e, fx.n - tp.n),
                                        double(fx.sigmaM), fx.inliers, fx.satInliers, fx.flightInliers, fx.level,
                                        std::hypot(be - tp.e, bn - tp.n), std::hypot(ae - tp.e, an - tp.n));
                        }
                        if (pf.sigmaM() < 4.f) {
                            const int l0 = geo::levelFor(agl / float(down.cam().fx));
                            for (int L = l0; L >= 0 && L <= l0 + 1 && L < geo::kLevels; ++L)
                                pfPending.push_back({simT, geo::orthorectify(down.grey(), down.cam(), pp, L)});
                            ++pfLearned;
                        }
                    }
                    // The correction, slewed in at 1 m/s at most.
                    double we, wn;
                    pf.world(dvio.e(), dvio.n(), we, wn);
                    const double dE = (we - dvio.e()) - pfOffE, dN = (wn - dvio.n()) - pfOffN, dd = std::hypot(dE, dN);
                    const double mx = 1.0 * std::max(0.0, frameDt);
                    const double k = dd > mx ? mx / dd : 1.0;
                    pfOffE += k * dE; pfOffN += k * dN;
                }
                if (dvio.started() && (ph == FIND || ph == DESCEND) && !fixes.empty()) {
                    // OVER THE SPOT THE CAMERA CORRECTS THE POSITION, all the
                    // time; the goal stands still.
                    fixMedian(pfOffE, pfOffN);
                }
                VisionOdom v;
                v.rollDeg = tel.rollDeg; v.pitchDeg = tel.pitchDeg; v.yawDeg = tel.yawDeg;
                v.quality = 80;
                bool send = true;
                // ON THE WAY DOWN, THE DOCK'S MARKER IS THE ODOMETRY. Low over the
                // box the VIO's flat ground is broken by its walls, and ArduPilot's
                // precision landing -- which predicts the target from the EKF's own
                // motion -- rejected the camera's fixes as outliers ("PrecLand:
                // Init Failed", over and over). While the marker is in view, the
                // position sent moves exactly as the aircraft moves over the pad
                // (its fix, at the rangefinder's height), OFFSET to where the VIO
                // left off: continuous, so the EKF sees no jump, only true motion.
                double mkE = 0, mkN = 0;
                const bool marker = (ph == DESCEND || ph == LAND) && down.haveFix() &&
                                    down.aircraftFromPad(tp, float(std::max(0.3, dvio.rangefinder())), mkE, mkN);
                if (marker && !markerOdo) {
                    markerOdo = true;
                    mkOffE = dvio.e() - (f.spawnE() + mkE);
                    mkOffN = dvio.n() - (f.spawnN() + mkN);
                    std::printf("[sitl] t=%.1f s  THE DOCK'S MARKER IN VIEW: it is the odometry from here down\n",
                                simT - simStart);
                }
                if (markerOdo) {
                    // Between fixes (the marker reads in only some frames from 8 m
                    // down -- sending nothing then starved the EKF into failsafe and
                    // the landing drifted 0.77 m onto the rim): the last sent
                    // position, carried on by the VIO's motion since it.
                    if (marker) {
                        lastOdoE = mkE + mkOffE; lastOdoN = mkN + mkOffN;
                        dvAtE = dvio.e(); dvAtN = dvio.n();
                        v.e = float(lastOdoE); v.n = float(lastOdoN);
                    } else {
                        v.e = float(lastOdoE + (dvio.e() - dvAtE)); v.n = float(lastOdoN + (dvio.n() - dvAtN));
                    }
                    v.u = float(ekfH);
                } else if (dvio.started() && ph != DOWN) {
                    if (!dvio.valid() && !anchored) send = false;
                    // THE ODOMETRY AS IT IS, WITHOUT THE CAMERA'S CORRECTION. That
                    // went in here once: a position walking at 1 m/s beside a
                    // velocity that said "still". The EKF believed the velocity,
                    // lagged 9 m behind, and held 11.6 m from the spot believing
                    // it was there. What the camera knows moves the GOAL instead
                    // (shiftE / shiftN, below).
                    v.e = float(dvio.e() - f.spawnE()); v.n = float(dvio.n() - f.spawnN()); v.u = float(ekfH);
                    v.ve = float(dvio.ve()); v.vn = float(dvio.vn());
                }
                if (send) { plant.vision(v); ++odomSent; }
                if (markerOdo) { meE = v.e - mkOffE; meN = v.n - mkOffN; }
                else if (dvio.started()) { meE = dvio.e() + pfOffE - f.spawnE(); meN = dvio.n() + pfOffN - f.spawnN(); }
                if (dvio.started() && liftedOff) {
                    pathTrue.push_back({tp.e - f.spawnE(), tp.n - f.spawnN()});
                    pathEst.push_back({float(dvio.e() - f.spawnE()), float(dvio.n() - f.spawnN())});
                    sVio.t.push_back(float(simT - simStart));
                    sVio.v.push_back(float(std::hypot(dvio.e() - tp.e, dvio.n() - tp.n)));
                    if (learnN > 0) {
                        sErr.t.push_back(float(simT - simStart));
                        sErr.v.push_back(float(std::hypot(tp.e - spotTrueE, tp.n - spotTrueN)));
                    }
                }
            }
            // THE SORTIE.
            const bool flying = plant.stage() == SitlPlant::Stage::FLYING;
            // TWO FRAMES. The FC flies in its odometry's, which drifts; goals are
            // in the world's, from the take-off point. Between them is a shift
            // that changes slowly -- where the companion says it is (the camera's
            // fixes in it, the pad's marker once that is seen), against where the
            // FC does. fcE / fcN below are the FC's position brought into the
            // world's frame, and what is sent to it is brought back.
            if (tel.localValid && dvio.started() && simT > shiftT) {
                const double k = shiftT < 0 ? 1.0 : std::min(1.0, simT - shiftT);      // 1 s
                shiftN += k * ((tel.localN - meN) - shiftN);
                shiftE += k * ((tel.localE - meE) - shiftE);
                shiftT = simT;
            }
            const double fcN = tel.localN - shiftN, fcE = tel.localE - shiftE;
            const double fcSp = std::hypot(tel.localVn, tel.localVe);
            auto arrived = [&](double tol) {
                const bool at = std::hypot(fcN - tgtN, fcE - tgtE) < tol && std::fabs(tel.localD - tgtD) < 1.0 && fcSp < 0.3;
                if (!at) { slowSince = -1; return false; }
                if (slowSince < 0) slowSince = simT;
                return simT - slowSince > 2.0;
            };
            auto prior = [&]() {
                // The attitude the frame was TAKEN at, the companion's IMU's (as
                // the place fixes do): the FC's ATTITUDE arrives late, and 1 deg
                // of a lean at 40 m is 0.7 m on the ground.
                if (dvio.started())
                    return geo::CamPose::fromAttitude(dvio.e() + pfOffE, dvio.n() + pfOffN,
                                                      float(std::max(1.0, dvio.rangefinder())), dvio.imuRoll(),
                                                      dvio.imuPitch(), dvio.imuYaw());
                return geo::CamPose::fromAttitude(dvio.e() + pfOffE, dvio.n() + pfOffN, float(std::max(1.0, dvio.rangefinder())),
                                                  tel.rollDeg, tel.pitchDeg, tel.yawDeg);
            };
            if (ph == CLIMB && h > 8.f && simT - lastLearnT >= 1.0 && dvio.started()) {
                // ON THE WAY UP, every second: the spot at every height, so the
                // memory has it fine enough to finish on from 15 m.
                lastLearnT = simT;
                const geo::CamPose pose = prior();
                const int l0 = geo::levelFor(float(pose.agl) / down.cam().fx);
                for (int L = l0; L >= 0 && L <= l0 + 1 && L < geo::kLevels; ++L)
                    mem.learn(geo::orthorectify(down.grey(), down.cam(), pose, L), 1, float(simT - simStart));
            }
            if (ph == CLIMB && flying && tel.localValid) {
                // The speed again, now ArduPilot is surely up: sent at the start
                // it was lost, and the first trips flew 10 m/s.
                plant.fc().setParam("WP_SPD", 5.f);
                plant.fc().setParam("WPNAV_SPEED", 500.f);
                holdD = ekfD0 - a.altM;                 // the learning height, over the take-off point
                target(fcN, fcE, holdD);
                setPh(LEARN, simT);
            } else if (ph == LEARN && simT - phT > 2.0 && simT - lastLearnT >= 0.5 && tel.localD < holdD + 0.5 &&
                       fcSp < 0.4) {
                // LEARN the ground below, at the VIO's position (the FC's own).
                lastLearnT = simT;
                const geo::CamPose pose = prior();
                const int l0 = geo::levelFor(float(pose.agl) / down.cam().fx);
                size_t added = 0;
                for (int L = l0; L >= 0 && L <= l0 + 1 && L < geo::kLevels; ++L)
                    added += mem.learn(geo::orthorectify(down.grey(), down.cam(), pose, L), 1, float(simT - simStart));
                if (learnN == 0) learnImg = down.grey().clone();
                spotE = (spotE * learnN + dvio.e()) / (learnN + 1);
                spotN = (spotN * learnN + dvio.n()) / (learnN + 1);
                spotTrueE = (spotTrueE * learnN + tp.e) / (learnN + 1);
                spotTrueN = (spotTrueN * learnN + tp.n) / (learnN + 1);
                ++learnN;
                if (learnN >= 10) {
                    mem.markPlace("dock", spotE, spotN, pose.agl);
                    std::printf("[sitl] t=%.1f s  LEARNED the spot: %zu memory entries from %d frames at %.1f m; "
                                "the VIO puts it %.2f m from the truth\n",
                                simT - simStart, mem.size(), learnN, double(pose.agl),
                                std::hypot(spotE - spotTrueE, spotN - spotTrueN));
                    leg = 0;
                    target(spotN - f.spawnN() + legs[0].x, spotE - f.spawnE() + legs[0].y, holdD);
                    setPh(TRIP, simT);
                }
            } else if (ph == TRIP && haveTgt && std::hypot(fcN - tgtN, fcE - tgtE) < 2.0) {
                if (++leg < legs.size()) target(spotN - f.spawnN() + legs[leg].x, spotE - f.spawnE() + legs[leg].y, holdD);
                else {
                    target(spotN - f.spawnN(), spotE - f.spawnE(), holdD);
                    setPh(RETURN, simT);
                }
            } else if (ph == RETURN && std::hypot(fcN - tgtN, fcE - tgtE) < 3.0 && fcSp < 1.5) {
                // NEAR ENOUGH TO LOOK. It had to stand still within 0.6 m for 2 s
                // first, and once hovered over the spot for 100 s without ever
                // having "arrived": on a VIO alone it does not stand that still.
                errReturn = std::hypot(tp.e - spotTrueE, tp.n - spotTrueN);
                vioErrReturn = std::hypot(dvio.e() + pfOffE - tp.e, dvio.n() + pfOffN - tp.n);
                std::printf("[sitl] t=%.1f s  PLACE FIXES on the way: %d tried, %d found, %d accepted, %d views learned; "
                            "the correction %.2f m (the VIO alone %.2f m off)\n", simT - simStart, pfTried, pfFound, pfAcc,
                            pfLearned, std::hypot(pfOffE, pfOffN), std::hypot(dvio.e() - tp.e, dvio.n() - tp.n));
                std::printf("[sitl] t=%.1f s  BACK where the VIO says the spot is: truly %.2f m off it (VIO error %.2f m "
                            "after %.0f m)\n", simT - simStart, errReturn, vioErrReturn, flownM);
                setPh(FIND, simT);
            } else if (ph == FIND && simT - phT > 150.0) {
                // Never matched (or never settled): say so, and go down on the VIO.
                std::printf("[sitl] t=%.1f s  THE CAMERA DID NOT FIND THE SPOT in 150 s (%d of %d matches; %s): "
                            "down on the VIO alone\n", simT - simStart, findOk, finds, findWhy.c_str());
                target(fcN, fcE, ekfD0 - 8.0);
                setPh(DESCEND, simT);
            } else if (ph == FIND && simT - lastFindT >= 0.4 && simT - phT > 1.0 && dvio.valid() && fcSp < 1.5 &&
                       std::hypot(dvio.imuRoll(), dvio.imuPitch()) < 28.0) {
                // WHERE DOES THE CAMERA SAY IT IS, in the frame it learned in? Asked
                // two and a half times a second and held against the VIO: the median
                // of the last fixes' offsets is the position from then on (above),
                // and ArduPilot holds the spot on it.
                //
                // It used to wait until the aircraft stood still, take three
                // fixes, move the TARGET by their median and wait again. Between
                // times it hovered on the VIO, whose scale is wrong over the
                // clearing: 0.4 to 1.5 m off and hunting, for 45 s, over a spot
                // the camera had to within 0.3 m in 39 looks of 41 (2026-12-24).
                lastFindT = simT;
                ++finds;
                const geo::Fix fx = geo::localise(down.grey(), down.cam(), prior(), 40.0, mem, lpFind);
                lastFix = fx;
                if (!fx.ok) findWhy = "no match: " + fx.why;
                if (!fx.ok && simT - findLogT >= 10.0) {
                    findLogT = simT;
                    std::printf("[sitl] t=%.1f s  looking (%d of %d matched): level %d, %d textured cells -- %s\n",
                                simT - simStart, findOk, finds, fx.level, fx.cells, fx.why.c_str());
                }
                if (fx.ok) {
                    ++findOk;
                    lastCorr = std::hypot(spotE - fx.e, spotN - fx.n);     // the fix is the camera's ground point; the spot was too
                    char wb[64];
                    std::snprintf(wb, sizeof wb, "the camera says %.2f m off", lastCorr);
                    findWhy = wb;
                    // FINE: from the finest level this height supports, or the next.
                    const int lh = geo::levelFor(float(std::max(1.0, dvio.rangefinder())) / down.cam().fx);
                    fixes.push_back({simT, fx.e - dvio.e(), fx.n - dvio.n(), fx.e, fx.n,
                                     fx.level <= lh + 1 && fx.inliers >= 25});
                    while (fixes.size() > kFixes) fixes.pop_front();
                    if (simT - fixLogT >= 2.0) {
                        fixLogT = simT;
                        std::printf("[sitl] t=%.1f s  the camera says %.2f m off the spot (%d inliers, level %d); truly %.2f m\n",
                                    simT - simStart, lastCorr, fx.inliers, fx.level,
                                    std::hypot(tp.e - spotTrueE, tp.n - spotTrueN));
                    }
                    // THERE: the last seven looks, all taken in the last 5 s, put it
                    // on the spot by their median, and it is slow.
                    std::vector<double> es, ns;
                    int fine = 0;
                    for (const FindFix& q : fixes) { es.push_back(q.e); ns.push_back(q.n); fine += q.fine; }
                    std::sort(es.begin(), es.end());
                    std::sort(ns.begin(), ns.end());
                    const double off = std::hypot(es[es.size() / 2] - spotE, ns[ns.size() / 2] - spotN);
                    const bool there = fixes.size() >= kFixes && simT - fixes.front().t <= 5.0 && 2 * fine > int(kFixes) &&
                                       fcSp < 0.5 && off < (findLow ? 0.4 : 1.5);
                    if (there && !findLow) {
                        // FROM HIGH UP: down to 15 m over it and again, finer.
                        errHigh = std::hypot(tp.e - spotTrueE, tp.n - spotTrueN);
                        std::printf("[sitl] t=%.1f s  FOUND IT FROM %.0f m (median of %zu: %.2f m): truly %.2f m off "
                                    "(was %.2f m); down to 15 m to look closer\n", simT - simStart, double(a.altM), kFixes,
                                    off, errHigh, errReturn);
                        findLow = true;
                        holdD = ekfD0 - 15.0;
                        target(spotN - f.spawnN(), spotE - f.spawnE(), holdD);
                    } else if (there && std::fabs(tel.localD - holdD) < 1.0) {
                        errFound = std::hypot(tp.e - spotTrueE, tp.n - spotTrueN);
                        std::printf("[sitl] t=%.1f s  OVER THE SPOT by the camera (median of %zu: %.2f m): truly "
                                    "%.2f m off it (was %.2f m)\n", simT - simStart, kFixes, off, errFound, errReturn);
                        target(spotN - f.spawnN(), spotE - f.spawnE(), ekfD0 - 8.0);   // 8 m over the take-off height
                        setPh(DESCEND, simT);
                    }
                }
            } else if (ph == DESCEND && markerOdo && (tgtN != 0.0 || tgtE != 0.0)) {
                target(0.0, 0.0, tgtD);                  // the marker is seen: over the pad itself
            } else if (ph == DESCEND && (arrived(0.8) || (simT - phT > 40.0 && markerOdo))) {
                plant.fc().setMode(FcMode::LAND);
                landAsked = true;
                setPh(LAND, simT);
            }
            if (ph == LAND && plant.fc().copterMode() != mav::COPTER_LAND && simT - phT > 3.0 && landAsked) {
                plant.fc().setMode(FcMode::LAND);
                phT = simT;
            }
            // VIO LOST IN FLIGHT: the EKF then has only the IMU, its velocity
            // walks off, and ArduPilot -- still in GUIDED -- flies faster and
            // faster while believing it holds; the VIO's jump gate then rejects
            // every frame and never re-acquires (the first --revisit at 40 m
            // flew off at 10 m/s, 178 m wrong). So after 1 s without a valid
            // frame: ALT_HOLD, level, neutral sticks -- no position needed --
            // until it has tracked for 1 s, then GUIDED and the target again.
            if (flying && ph >= LEARN && ph <= DESCEND && !markerOdo) {
                if (dvio.valid()) { vioBadSince = -1; if (vioGoodSince < 0) vioGoodSince = simT; }
                else { vioGoodSince = -1; if (vioBadSince < 0) vioBadSince = simT; }
                if (!holdingAtt && vioBadSince >= 0 && simT - vioBadSince > 1.0) {
                    holdingAtt = true;
                    ++vioLosses;
                    plant.fc().setMode(FcMode::ALT_HOLD);
                    std::printf("[sitl] t=%.1f s  VIO LOST: ALT_HOLD, level, until it tracks again\n", simT - simStart);
                }
                if (holdingAtt && vioGoodSince >= 0 && simT - vioGoodSince > 1.0) {
                    holdingAtt = false;
                    plant.fc().setMode(FcMode::OFFBOARD);
                    lastSendT = -1e9;
                    std::printf("[sitl] t=%.1f s  VIO TRACKING AGAIN: GUIDED\n", simT - simStart);
                }
                if (holdingAtt) { ControlCmd c; c.valid = true; plant.fc().sendControl(c); }
            }
            if (haveTgt && flying && !holdingAtt && ph >= LEARN && ph <= DESCEND && simT - lastSendT >= 0.5) {
                plant.fc().sendPositionLocal(float(tgtN + shiftN), float(tgtE + shiftE), float(tgtD), float(padYawRad));
                lastSendT = simT;
            }
            // THE BOX, on the truth.
            if (liftedOff && !touchedDown) {
                const double dx = tp.e - f.spawnE(), dy = tp.n - f.spawnN();
                const double A = fp.dockHalfM, w = std::max(0.125, double(f.world().cell()));
                auto rect = [](double x, double y, double x0, double x1, double y0, double y1) {
                    return std::hypot(std::max({x0 - x, 0.0, x - x1}), std::max({y0 - y, 0.0, y - y1}));
                };
                const double dmin = std::min({rect(dx, dy, -(A + w), A + w, A, A + w), rect(dx, dy, -(A + w), A + w, -(A + w), -A),
                                              rect(dx, dy, A, A + w, -A, A), rect(dx, dy, -(A + w), -A, -A, A)});
                if (h + 0.08f < fp.dockWallM && ph >= LAND) {
                    minRimClear = std::min(minRimClear, dmin - rotorR);
                    if (dmin < rotorR && !rimContact) {
                        rimContact = true;
                        std::printf("[sitl] t=%.1f s  CONTACT WITH THE DOCK'S RIM\n", simT - simStart);
                    }
                }
                if (armedSeen && !tel.armed) {
                    touchedDown = true; tdT = simT;
                    tdE = dx; tdN = dy; tdYaw = tp.yawDeg;
                    std::printf("[sitl] t=%.1f s  TOUCHDOWN %.2f m from the pad's centre\n", simT - simStart, std::hypot(dx, dy));
                    setPh(DOWN, simT);
                }
            }
            attSum += std::hypot(double(tp.rollDeg), double(tp.pitchDeg)); ++attN;
            if (std::hypot(double(tp.rollDeg), double(tp.pitchDeg)) > 10.0) ++attOver10;
            attMax[0] = std::max(attMax[0], std::fabs(double(tp.rollDeg)));
            attMax[1] = std::max(attMax[1], std::fabs(double(tp.pitchDeg)));
            attMax[2] = std::max(attMax[2], std::fabs(double(tel.rollDeg)));
            attMax[3] = std::max(attMax[3], std::fabs(double(tel.pitchDeg)));
            if (simT - lastPrint >= 10.0) {
                std::printf("[sitl]          tilt in 10 s: mean %.1f deg, over 10 deg %.0f %% of the time | largest: truth "
                            "roll %.1f pitch %.1f deg, FC ATTITUDE roll %.1f pitch %.1f deg\n",
                            attN ? attSum / attN : 0.0, attN ? 100.0 * attOver10 / attN : 0.0, attMax[0], attMax[1],
                            attMax[2], attMax[3]);
                attMax[0] = attMax[1] = attMax[2] = attMax[3] = 0;
                attSum = 0; attN = 0; attOver10 = 0;
                lastPrint = simT;
                std::printf("[sitl] t=%5.1f s  %-28s up %5.1f m  flown %5.0f m  VIO err %.2f m  ODOMETRY %ld  FC %s"
                            "  scale x%.2f (%d)\n",
                            simT - simStart, kPh[ph], double(h), flownM,
                            dvio.started() ? std::hypot(dvio.e() + pfOffE - tp.e, dvio.n() + pfOffN - tp.n) : 0.0, odomSent,
                            plant.stageName(), dvio.scaleCorr(), dvio.scaleUpdates());
            }
            if (vid.isOpen() && simT >= nextVideoT && liftedOff) {
                nextVideoT = simT + 0.1;
                vid.add(frame(simT, tel));
            }
            if (touchedDown && simT - tdT > 3.0) break;
            if (simT - simStart > a.seconds) { std::printf("[sitl] %.0f s of SITL time: stopping\n", double(a.seconds)); break; }
        }
        if (simT >= 0) { costSum += wallS() - t0; ++costN; }
        if (!a.realtime && simT >= 0) {
            if (nextSim < 0) nextSim = simT;
            nextSim = std::max(nextSim + period, simT - period);
            if (costN >= 10) {
                const double cost = costSum / costN;
                const double want = std::max(0.03, std::min(a.speedup, 0.6 * period / cost));
                if (want < 0.9 * speed || want > 1.25 * speed) { speed = want; plant.fc().setParam("SIM_SPEEDUP", float(speed)); }
                costSum = 0; costN = 0;
            }
            const double w0 = wallS();
            while (plant.timeS() < nextSim && wallS() - w0 < 3.0) {
                plant.fc().tick();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    // THE VERDICT, on the truth.
    std::string v;
    if (rc == 0) {
        const double A = fp.dockHalfM, off = std::hypot(tdE, tdN);
        const double sq = std::fabs(std::remainder(tdYaw, 90.0));
        std::printf("[sitl] REVISIT: back on the VIO alone %.2f m off the spot (VIO error %.2f m after %.0f m); the camera "
                    "found it from %.0f m to %.2f m, from 15 m to %.2f m; %d of %d matches\n",
                    errReturn, vioErrReturn, flownM, double(a.altM), errHigh, errFound, findOk, finds);
        if (f.stats().collisions) v = "HIT THE WORLD on the way: " + hitWords(f);
        else if (errFound < 0) v = "NEVER FOUND THE SPOT";
        else if (errFound > 1.0) v = "FOUND IT ONLY ROUGHLY";
        else if (rimContact) v = "FOUND THE SPOT, HIT THE RIM";
        else if (!touchedDown) v = "FOUND THE SPOT, NEVER TOUCHED DOWN";
        else if (std::fabs(tdE) > A || std::fabs(tdN) > A) v = "FOUND THE SPOT, MISSED THE BOX";
        else if (sq > 30.0) v = "FOUND THE SPOT, NOT SQUARED";
        else v = "FOUND THE SPOT AND DOCKED";
        std::printf("[sitl] DOCK: %ld LANDING_TARGET sent; touchdown %.2f m from the pad's centre, %.0f deg off square; "
                    "rotors' closest to a wall %.2f m\n", targetsSent, off, sq, minRimClear < 1e8 ? minRimClear : -1.0);
        std::printf("[sitl] REVISIT RESULT %s\n", v.c_str());
        rc = v == "FOUND THE SPOT AND DOCKED" ? 0 : 8;
    }
    if (vid.isOpen()) {
        FcTelemetry tel;
        plant.fc().poll(tel);
        cv::Mat last = frame(plant.timeS(), tel);
        if (!v.empty()) {
            cv::rectangle(last, {300, 440, 1320, 170}, cv::Scalar(20, 20, 20), cv::FILLED);
            cv::putText(last, v, {330, 505}, cv::FONT_HERSHEY_SIMPLEX, 1.3,
                        rc == 0 ? cv::Scalar(120, 255, 140) : cv::Scalar(80, 80, 255), 3, cv::LINE_AA);
            char b[200];
            std::snprintf(b, sizeof b, "no GPS: back on the VIO %.1f m off the spot; the camera brought it to %.2f m", errReturn,
                          errFound);
            cv::putText(last, b, {330, 560}, cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
            std::snprintf(b, sizeof b, "%.0f m flown at %.0f m up, ArduPilot SITL on kestrel's downward VIO", flownM, double(a.altM));
            cv::putText(last, b, {330, 595}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(200, 200, 200), 1, cv::LINE_AA);
        }
        for (int k = 0; k < 30; ++k) vid.add(last);
        const long n = vid.frames();
        std::printf("[sitl] video: %s (%ld frames)\n", vid.finish().c_str(), n);
    }
    return rc;
}

}  // namespace ksitl
