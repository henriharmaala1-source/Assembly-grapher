// downvio_bench -- the downward VIO (kvid::DownVio) over the revisit trip, arm
// against arm, on the SAME frames: each frame of the downward camera is
// rendered once and stepped through every arm.
//
//   plane         the flat-plane model the films flew (rangefinder gated
//                 against the baro, the canopy rule on)
//   fused-noimu   the surface filter + the beam's remembered track
//                 (DownVio::FusedParams), no IMU gate
//   fused-nobeam  the surface filter alone
//   fused-g2.5    + the IMU gate at 2.5 m/s
//   fused-g4      + the IMU gate at 4 m/s
//   fused-nocoast the surface filter + the beam's track, no IMU gate, and no
//                 coasting while a surface step is unconfirmed
//   fused-med     fused-nocoast, each beam cell the MEDIAN of its last 8 readings
//   fused-q       ... their UPPER QUARTILE (the surface seen from above)
//   fused-px      fused-nocoast + depth from PARALLAX (FusedParams::parallax)
//   fused-pxq     both: parallax, and beam cells by their upper quartile
//   fused-pxmed   parallax, and beam cells by their median
//   plane-hdg     plane, heading from the compass (DownVio::setCompassHeading)
//   fused-hdg     fused-nocoast, heading from the compass
//   plane-hdg-imu  plane-hdg; a LOST frame holds the last speed, changed by the IMU
//                 (DownVio::CoastParams), not the VIO's own decaying coast
//   plane-hdg-imuq ... and a frame with fewer than 40 inliers counts as bad too
//   plane-hdg-imug ... and one 2.5 m/s off the last speed + the IMU's change
//   plane-hdg-hold plane-hdg; a lost frame holds the last speed, the IMU not asked
//   <arm>-sc      that arm (a plane-hdg one) + the camera's SCALE measured
//                 against the IMU and divided out (DownVio::ScaleParams)
//   <arm>-fix     that arm + MID-TRIP PLACE FIXES: once a second the camera is
//                 localised (geo::localise) against a satellite map of the area
//                 (the world from straight above, sim::renderOrtho), and the
//                 fixes held against the VIO by geo::GeoFusion
//
//   plane-hdg-imub plane-hdg; a lost frame: the last speed + the IMU less its
//                 offset, measured while the camera works, kept in the
//                 airframe's frame; a deadband (CoastParams mode 3)
//   plane-hdg-imuw ... the offset kept in north/east (mode 4)
//
// --fly-through: no stop at the corners -- a banked curve at 5 m/s into the
// next leg, the nose along the travel; only the spot is stopped at.
// --imu-real: the IMU's offset fixed to the airframe (~0.08 m/s^2, wandering),
// turning with the heading -- not a small fixed north/east bias.
// --blackout S [--blackout-every P]: the camera blind (DownCam::blind) for S
// seconds of every P (25), from 20 s on: the error each arm piles up while
// it cannot see, printed per arm.
//
// --arms picks which (plane is always run: every arm is compared to it).
//
// The flight is not ArduPilot's but shaped like it: the revisit trip's legs
// (N,E metres from the dock) at --alt, turning on the spot at 45 deg/s,
// accelerating at 1 m/s^2 to 5 m/s and stopping at each corner; the lean
// ArduPilot's quad held in SITL (~10 deg at 4.7 m/s: drag, plus what the
// acceleration needs) and a sway. The sensors are the aircraft's: a baro with
// drift and noise, an IMU (horizontal acceleration, noise and bias), the
// downward rangefinder (DownVio's own, raycast). The truth is only the score.
//
//   downvio_bench [--seeds A-B] [--alt M] [--trip "N,E;N,E" | --trip lake] [--csv FILE] [--size M]
//                 [--real] [--wind M/S]
//
// --real: what real hardware adds (DownCam::Realism: rolling shutter, motion
// blur, the canopy swaying; DownVio::Sensors: the rangefinder's cone and
// dropouts, the IMU's and the compass's biases, latency, frame jitter).
// --snow F: fresh snow over every upward non-foliage face (DownCam::setSnow):
// the open fields go blank and the VIO loses them -- the case for coasting.
// --wind: a wind from 240 deg with gusts -- the lean the aircraft needs against
// it (drag on the AIRSPEED), and the sway it puts in the trees.
//
// Output: per seed and arm, the error at the end (back at the spot), the
// largest, frames coasted and frames the IMU refused; then each arm's mean
// over the seeds and the paired difference against plane.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "depth_camera.hpp"
#include "dock_video.hpp"
#include <deque>
#include "footage.hpp"
#include "geo_memory.hpp"
#include <opencv2/imgproc.hpp>
#include "voxel_world.hpp"

namespace katr {
const unsigned char* atrModelBytes() { return nullptr; }
size_t atrModelSize() { return 0; }
const unsigned char* atrAerialModelBytes() { return nullptr; }
size_t atrAerialModelSize() { return 0; }
}  // namespace katr

namespace {
constexpr double kPi = 3.14159265358979323846;

struct Arm {
    std::string name;
    kvid::DownVio::FusedParams fp;
    bool surfaceAware = true;
    bool compass = false;
    bool scale = false;
    kvid::DownVio::CoastParams coast;
    std::unique_ptr<kvid::DownVio> v;
    double maxErr = 0, sumErr = 0, endErr = 0, ms = 0;
    long n = 0;
    // THE DEPTH IT GAVE THE VIO against the truth, on a grid of pixels every
    // 10th frame: |relative error|, and how much of the image had a depth.
    std::vector<float> dRel;
    long dPix = 0, dHave = 0;
    // WHERE THE END ERROR COMES FROM: at each leg's start and end, the truth
    // and the estimate -- each leg's scale (estimated over true length) and
    // heading error (the angle between them).
    std::vector<std::array<double, 4>> legMarks;   // (true E, true N, est E, est N)
    // THE BLACKOUTS (--blackout): the error vector when the camera went blind
    // and how much it grew by the time it saw again.
    double boE = 0, boN = 0;
    std::vector<double> boGrowth;
    // MID-TRIP PLACE FIXES (an arm named ...-fix): the camera localised
    // against the satellite map once a second, through geo::GeoFusion.
    bool fixes = false;
    std::unique_ptr<geo::GeoFusion> fus;
    // ... and places THIS flight saw: learned while the estimate was trusted
    // (sigma under 4 m), into the arm's own memory only once 30 s old -- a
    // place seen a second ago would only confirm the drift since.
    std::unique_ptr<geo::Memory> mem;
    std::deque<std::pair<double, geo::GroundPatch>> pending;
    int learned = 0;
    int fxTried = 0, fxOk = 0, fxAcc = 0, fxWrong = 0, fxWrongAcc = 0;
    double estE() const { if (fus && fus->initialised()) { double a, b; fus->world(v->e(), v->n(), a, b); return a; } return v->e(); }
    double estN() const { if (fus && fus->initialised()) { double a, b; fus->world(v->e(), v->n(), a, b); return b; } return v->n(); }
};

// The downward camera's TRUE pose (DownVio's own construction, with the true
// attitude): rays from it are the truth the depth is measured against.
sim::CamPose trueDown(const sim::CamPose& a) {
    const geo::CamPose cp = geo::CamPose::fromAttitude(a.e, a.n, 1.f, a.rollDeg, a.pitchDeg, a.yawDeg);
    const double xA[3] = {cp.R[0], cp.R[3], cp.R[6]}, zA[3] = {cp.R[2], cp.R[5], cp.R[8]};
    sim::CamPose p;
    p.e = a.e; p.n = a.n; p.u = a.u - 0.08f;
    const double sp = std::max(-1.0, std::min(1.0, zA[2]));
    const double pitch = std::asin(sp), c = std::cos(pitch);
    double yaw, roll;
    if (c > 1e-6) {
        yaw = std::atan2(zA[0], zA[1]);
        roll = std::atan2(-xA[2] / c, xA[0] * std::cos(yaw) - xA[1] * std::sin(yaw));
    } else { roll = 0.0; yaw = std::atan2(-xA[1], xA[0]); }
    p.yawDeg = float(yaw * 180 / kPi); p.pitchDeg = float(pitch * 180 / kPi); p.rollDeg = float(roll * 180 / kPi);
    return p;
}

// Each arm's settings. Returns false for a name it does not know.
bool armConfig(const std::string& name0, Arm* A) {
    // "<arm>-fix": that arm, and mid-trip place fixes on top.
    const bool fixes = name0.size() > 4 && name0.compare(name0.size() - 4, 4, "-fix") == 0;
    std::string name = fixes ? name0.substr(0, name0.size() - 4) : name0;
    if (A) A->fixes = fixes;
    // "<arm>-sc": that arm, its motion rescaled by the scale it measures
    // against the IMU (DownVio::ScaleParams; plane arms with -hdg only).
    const bool scaled = name.size() > 3 && name.compare(name.size() - 3, 3, "-sc") == 0;
    if (scaled) name = name.substr(0, name.size() - 3);
    if (A) A->scale = scaled;
    kvid::DownVio::FusedParams fp;
    fp.on = true;
    bool sa = false;
    if (name == "plane") { fp.on = false; sa = true; }
    else if (name == "fused-noimu") { fp.coastOnStep = true; }
    else if (name == "fused-nobeam") { fp.beamMap = false; fp.coastOnStep = true; }
    else if (name == "fused-g2.5") { fp.imuGate = true; fp.gateMps = 2.5f; fp.coastOnStep = true; }
    else if (name == "fused-g4") { fp.imuGate = true; fp.gateMps = 4.f; fp.coastOnStep = true; }
    else if (name == "fused-nocoast") {}
    else if (name == "fused-med") { fp.beamStat = 1; }
    else if (name == "fused-q") { fp.beamStat = 2; }
    else if (name == "fused-px") { fp.parallax = true; }
    else if (name == "fused-pxq") { fp.parallax = true; fp.beamStat = 2; }
    else if (name == "fused-pxmed") { fp.parallax = true; fp.beamStat = 1; }
    else if (name == "plane-hdg") { fp.on = false; sa = true; }
    else if (name == "plane-hdg-imu") { fp.on = false; sa = true; }
    else if (name == "plane-hdg-hold") { fp.on = false; sa = true; }
    else if (name == "plane-hdg-imub") { fp.on = false; sa = true; }
    else if (name == "plane-hdg-imuw") { fp.on = false; sa = true; }
    else if (name == "plane-hdg-imuq") { fp.on = false; sa = true; }
    else if (name == "plane-hdg-imug") { fp.on = false; sa = true; }
    else if (name == "fused-hdg") {}
    else return false;
    if (A) {
        A->fp = fp; A->surfaceAware = sa;
        A->compass = name.find("-hdg") != std::string::npos;
        // a bad frame holds the last speed, changed by the IMU
        if (name.rfind("plane-hdg-imu", 0) == 0) A->coast.mode = 1;
        if (name == "plane-hdg-hold") A->coast.mode = 2;
        if (name == "plane-hdg-imub") A->coast.mode = 3;
        if (name == "plane-hdg-imuw") A->coast.mode = 4;
        if (name == "plane-hdg-imuq") A->coast.minInliers = 40;
        if (name == "plane-hdg-imug") { A->coast.minInliers = 40; A->coast.gateMps = 2.5f; }
    }
    return true;
}
}  // namespace

int main(int argc, char** argv) {
    int s0 = 1, s1 = 4;
    float alt = 40.f, sizeM = 1024.f;
    std::string trip = "0,-100;-60,-100;-60,0", csv;
    bool realCam = false, realSens = false;
    std::string armList = "plane,fused-noimu,fused-nobeam,fused-g2.5,fused-g4,fused-nocoast";
    float windMps = 0.f, snow = 0.f;
    double blackoutS = 0, blackoutEvery = 25;
    bool imuReal = false, flyThrough = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        const bool more = i + 1 < argc;
        if (a == "--seeds" && more) std::sscanf(argv[++i], "%d-%d", &s0, &s1);
        else if (a == "--alt" && more) alt = float(std::atof(argv[++i]));
        else if (a == "--trip" && more) trip = argv[++i];
        else if (a == "--csv" && more) csv = argv[++i];
        else if (a == "--size" && more) sizeM = float(std::atof(argv[++i]));
        else if (a == "--real") realCam = realSens = true;
        else if (a == "--real-cam") realCam = true;
        else if (a == "--real-sensors") realSens = true;
        else if (a == "--arms" && more) armList = argv[++i];
        else if (a == "--wind" && more) windMps = float(std::atof(argv[++i]));
        else if (a == "--snow" && more) snow = float(std::atof(argv[++i]));
        else if (a == "--blackout" && more) blackoutS = std::atof(argv[++i]);
        else if (a == "--imu-real") imuReal = true;
        else if (a == "--fly-through") flyThrough = true;
        else if (a == "--blackout-every" && more) blackoutEvery = std::atof(argv[++i]);
        else { std::fprintf(stderr, "usage: downvio_bench [--seeds A-B] [--alt M] [--trip \"N,E;...\"] [--csv F] [--size M]\n"
                                 "                     [--real | --real-cam | --real-sensors] [--wind M/S] [--arms a,b,...]\n"); return 2; }
    }
    std::vector<std::pair<double, double>> legs;           // (N, E)
    {
        std::stringstream ss(trip);
        std::string part;
        while (std::getline(ss, part, ';')) {
            double nn, ee;
            if (std::sscanf(part.c_str(), "%lf,%lf", &nn, &ee) == 2) legs.push_back({nn, ee});
        }
        legs.push_back({0, 0});                              // and back to the spot
    }
    std::FILE* out = csv.empty() ? nullptr : std::fopen(csv.c_str(), "a");
    if (out) std::fprintf(out, "seed,arm,alt_m,flown_m,end_err_m,max_err_m,mean_err_m,coasts,imu_rejects,surface_steps,lost\n");
    // THE ARMS, by name. plane is always first: every arm is compared to it.
    std::vector<std::string> names;
    {
        std::stringstream ss("plane," + armList);
        std::string a;
        while (std::getline(ss, a, ','))
            if (!a.empty() && std::find(names.begin(), names.end(), a) == names.end()) names.push_back(a);
    }
    for (const std::string& a : names)
        if (!armConfig(a, nullptr)) { std::fprintf(stderr, "downvio_bench: no arm '%s'\n", a.c_str()); return 2; }
    const int nArms = int(names.size());
    std::vector<std::vector<double>> endErr(nArms), meanErr(nArms);
    for (int seed = s0; seed <= s1; ++seed) {
        sim::RegionParams rp;
        rp.seed = unsigned(seed);
        rp.sizeM = sizeM;
        rp.verbose = false;
        sim::WorldSpawn sp;
        // Through the world cache: a seed built once loads in seconds after.
        sim::RegionLayout lay;
        const std::shared_ptr<sim::VoxelWorld> wp = sim::regionShared(rp, &sp, &lay);
        // --trip lake: straight from the dock across the region's lake to near
        // its far shore, and back -- the longest stretch of open, featureless
        // ground the region has (water in summer; snow on ice with --snow).
        std::vector<std::pair<double, double>> runLegs = legs;
        if (trip == "lake") {
            const double dx = lay.lakeX - sp.sx, dy = lay.lakeY - sp.sy, d = std::hypot(dx, dy);
            const double ux = dx / d, uy = dy / d;
            const double ca = std::cos(lay.lakeA), sa = std::sin(lay.lakeA);
            const double a = (ux * ca + uy * sa) / lay.lakeRx, b = (-ux * sa + uy * ca) / lay.lakeRy;
            const double r = 1.0 / std::sqrt(a * a + b * b);              // the lake's radius along the line
            const double far = d + 0.85 * r;
            runLegs = {{uy * far, ux * far}, {0, 0}};
            std::printf("seed %d: the lake trip: %.0f m out, %.0f m of it over the lake\n", seed, far, 1.85 * r);
        }
        const sim::VoxelWorld& w = *wp;
        const float floorZ = sp.sGround;
        kvid::DownCam cam;
        {
            kvid::DownCam::Realism r;
            r.on = realCam;
            r.windMps = std::max(1.f, windMps);
            cam.setRealism(r);
            cam.setSnow(snow);
        }
        // THE SATELLITE MAP, for the arms with place fixes: the world drawn from
        // straight above (sim::renderOrtho -- another renderer than the
        // camera's, as a satellite is another sensor) over the trip and 150 m
        // round it, at 0.5 m and coarser (levels 3-6).
        geo::Memory sat;
        if (std::any_of(names.begin(), names.end(), [](const std::string& x) {
                return x.size() > 4 && x.compare(x.size() - 4, 4, "-fix") == 0; })) {
            double e0 = sp.sx, e1 = sp.sx, n0 = sp.sy, n1 = sp.sy;
            for (const auto& L : runLegs) {
                e0 = std::min(e0, sp.sx + L.second); e1 = std::max(e1, sp.sx + L.second);
                n0 = std::min(n0, sp.sy + L.first); n1 = std::max(n1, sp.sy + L.first);
            }
            e0 -= 150; e1 += 150; n0 -= 150; n1 += 150;
            const int W = int((e1 - e0) / 0.5), Hh = int((n1 - n0) / 0.5);
            const cv::Mat rgb = sim::renderOrtho(w, float(e0), float(n1), W, Hh, 0.5f);
            cv::Mat lv;
            cv::cvtColor(rgb, lv, cv::COLOR_BGR2GRAY);
            lv.convertTo(lv, CV_32F, 1.0 / 255.0);
            sat.setOrigin(sp.sx, sp.sy);
            double pe = e0 + 0.25, pn = n1 - 0.25;
            for (int level = 3; level <= 6; ++level) {
                sat.addSatellite(geo::fromRaster(lv, pe, pn, level), 1);
                cv::Mat next;
                cv::resize(lv, next, cv::Size(lv.cols / 2, lv.rows / 2), 0, 0, cv::INTER_AREA);
                const double g = geo::levelGsd(level);
                pe += 0.5 * g; pn -= 0.5 * g;
                lv = next;
            }
            std::printf("seed %d: the satellite map, %.0f x %.0f m, %zu entries\n", seed, e1 - e0, n1 - n0, sat.size());
        }
        std::vector<Arm> arms(nArms);
        for (int k = 0; k < nArms; ++k) {
            arms[k].name = names[k];
            arms[k].v.reset(new kvid::DownVio);
            arms[k].v->init(cam);
            armConfig(names[k], &arms[k]);
            arms[k].v->setFused(arms[k].fp);
            arms[k].v->setSurfaceAware(arms[k].surfaceAware);
            arms[k].v->setCompassHeading(arms[k].compass);
            arms[k].v->setCoast(arms[k].coast);
            {
                kvid::DownVio::ScaleParams sp;
                sp.on = arms[k].scale;
                arms[k].v->setScale(sp);
            }
            kvid::DownVio::Sensors sn;
            sn.on = realSens;
            arms[k].v->setSensors(sn);
        }
        std::mt19937 rng(unsigned(seed) * 7919u + 13u);
        std::normal_distribution<double> N(0.0, 1.0);
        // The flight: position, velocity, heading, at 100 Hz.
        double e = sp.sx, n = sp.sy, yaw = 0, ve = 0, vn = 0;
        double baroDrift = 0, swayR = 0, swayP = 0, flown = 0;
        // THE WIND, from 240 deg (blowing towards 60), with gusts as a random walk.
        const double wdir = (240.0 + 180.0) * kPi / 180.0;
        double gustE = 0, gustN = 0;
        double lastRoll = 0, lastPitch = 0, lastYaw = 0;
        const double biasE = 0.03, biasN = -0.02;
        const double dt = 0.01;
        double t = 0, nextFrame = 0;
        auto pose = [&](double rollDeg, double pitchDeg) {
            sim::CamPose a;
            a.e = float(e); a.n = float(n); a.u = floorZ + alt; a.yawDeg = float(yaw);
            a.rollDeg = float(rollDeg); a.pitchDeg = float(pitchDeg);
            return a;
        };
        {
            const sim::CamPose a0 = pose(0, 0);
            cam.render(w, a0, floorZ, sp.sx, sp.sy, 1);
            for (Arm& A : arms) {
                A.v->reset(a0, alt, w);
                if (A.fixes) {
                    A.mem.reset(new geo::Memory(sat));
                    A.pending.clear();
                    A.fus.reset(new geo::GeoFusion);
                    A.fus->predict(A.v->e(), A.v->n(), 0);
                    A.fus->absolute(sp.sx, sp.sy, 0.5f);   // the dock: known exactly
                }
            }
        }
        long frame = 0;
        bool wasBlind = false;
        double bF = 0, bR = 0;
        {
            std::mt19937 br(unsigned(seed) * 31u + 5u);
            std::uniform_real_distribution<double> U(0.0, 2 * kPi);
            const double th = U(br);
            bF = 0.08 * std::cos(th); bR = 0.08 * std::sin(th);
        }
        auto markLegs = [&]() {
            for (Arm& A : arms) A.legMarks.push_back({e, n, A.estE(), A.estN()});
        };
        double fwdAcc = 0, latAcc = 0;
        auto tick = [&](double ae, double an) {
            // physics
            const double ve0 = ve, vn0 = vn;
            ve += ae * dt; vn += an * dt;
            e += ve * dt; n += vn * dt;
            flown += std::hypot(ve, vn) * dt;
            const double ax = (ve - ve0) / dt, ay = (vn - vn0) / dt;
            // the lean: drag along the velocity, plus the acceleration, in the body frame
            const double cy = std::cos(yaw * kPi / 180), sy = std::sin(yaw * kPi / 180);
            gustE += (-0.2 * gustE + 0.6 * N(rng)) * dt * double(windMps > 0.f);
            gustN += (-0.2 * gustN + 0.6 * N(rng)) * dt * double(windMps > 0.f);
            const double wE = windMps * std::sin(wdir) + gustE, wN = windMps * std::cos(wdir) + gustN;
            const double aE = ve - wE, aN = vn - wN;                  // the airspeed: what drag acts on
            const double vF = aE * sy + aN * cy, vR = aE * cy - aN * sy;
            fwdAcc = ax * sy + ay * cy; latAcc = ax * cy - ay * sy;
            swayR += (-swayR * 0.8 + 1.2 * N(rng)) * dt;
            swayP += (-swayP * 0.8 + 1.2 * N(rng)) * dt;
            const double pitch = -std::atan((fwdAcc + 0.37 * vF) / 9.81) * 180 / kPi + swayP;
            const double roll = std::atan((latAcc + 0.37 * vR) / 9.81) * 180 / kPi + swayR;
            baroDrift += 0.02 * std::sqrt(dt) * N(rng);
            // the IMU, every tick: the true horizontal acceleration, noise, bias
            // ONE IMU, the same samples to every arm. (Drawn per arm, as it once
            // was, the noise each arm saw depended on the arm list: seed 1's
            // fused+parallax ended 0.51 m off in one run and 6.77 m in another.)
            // --imu-real: the offset is the AIRFRAME's (an accelerometer bias
            // and gravity leaking through a 0.3 deg tilt error, ~0.08 m/s^2 in
            // a direction of its own per seed), wandering, turned into
            // north/east by the heading -- it follows the drone round a turn.
            double imuE, imuN;
            if (imuReal) {
                bF += 0.002 * std::sqrt(dt) * N(rng); bR += 0.002 * std::sqrt(dt) * N(rng);
                const double hy = yaw * kPi / 180;
                imuE = ax + bF * std::sin(hy) + bR * std::cos(hy) + 0.05 * N(rng);
                imuN = ay + bF * std::cos(hy) - bR * std::sin(hy) + 0.05 * N(rng);
            } else {
                imuE = ax + biasE + 0.05 * N(rng); imuN = ay + biasN + 0.05 * N(rng);
            }
            for (Arm& A : arms) A.v->imuAccel(imuE, imuN, t);
            t += dt;
            if (t >= nextFrame) {
                nextFrame += 0.1;
                const sim::CamPose a = pose(roll, pitch);
                cam.setMotion(float(ve), float(vn), 0.f, float((roll - lastRoll) / 0.1), float((pitch - lastPitch) / 0.1),
                              float(std::remainder(yaw - lastYaw, 360.0) / 0.1), t);
                lastRoll = roll; lastPitch = pitch; lastYaw = yaw;
                cam.render(w, a, floorZ, sp.sx, sp.sy, unsigned(frame + 2));
                // A BLACKOUT: from 20 s on, blackoutS of every blackoutEvery.
                const bool blindNow = blackoutS > 0 && t > 20.0 && std::fmod(t - 20.0, blackoutEvery) < blackoutS;
                if (blindNow) cam.blind(unsigned(frame + 2));
                const bool boStart = blindNow && !wasBlind, boEnd = !blindNow && wasBlind;
                wasBlind = blindNow;
                const double ekfH = alt + baroDrift + 0.05 * N(rng);
                for (Arm& A : arms) {
                    const auto c0 = std::chrono::steady_clock::now();
                    A.v->step(cam, a, ekfH, w, t);
                    A.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count();
                    if (A.fus) {
                        A.fus->predict(A.v->e(), A.v->n(), 0.1);
                        // once a second, if the camera can see
                        if (frame % 10 == 0 && !blindNow && sat.size() > 0) {
                            double pe = 0, pn = 0;
                            A.fus->world(A.v->e(), A.v->n(), pe, pn);
                            const double radius = std::clamp(3.0 * double(A.fus->sigmaM()) + 10.0, 20.0, 200.0);
                            const float agl = float(std::max(1.0, A.v->rangefinder()));
                            const geo::CamPose prior = geo::CamPose::fromAttitude(
                                pe, pn, agl, a.rollDeg, a.pitchDeg, a.yawDeg + (realSens ? 1.5f : 0.f));
                            ++A.fxTried;
                            // the places 30 s old or more join the memory now
                            while (!A.pending.empty() && A.pending.front().first < t - 30.0) {
                                A.mem->learn(A.pending.front().second, 2, float(A.pending.front().first));
                                A.pending.pop_front();
                            }
                            const geo::Fix fx = geo::localise(cam.grey(), cam.cam(), prior, radius, *A.mem, geo::LocaliseParams{});
                            if (fx.ok) {
                                ++A.fxOk;
                                const double ferr = std::hypot(fx.e - e, fx.n - n);
                                const bool wrong = ferr > std::max(5.0, 3.0 * double(fx.sigmaM));
                                const bool acc = A.fus->fix(fx, A.v->e(), A.v->n());
                                A.fxAcc += acc; A.fxWrong += wrong; A.fxWrongAcc += acc && wrong;
                            }
                            // LEARN this view where the estimate is trusted.
                            if (A.fus->sigmaM() < 4.f) {
                                double le = 0, ln = 0;
                                A.fus->world(A.v->e(), A.v->n(), le, ln);
                                const geo::CamPose lp = geo::CamPose::fromAttitude(
                                    le, ln, agl, a.rollDeg, a.pitchDeg, a.yawDeg + (realSens ? 1.5f : 0.f));
                                const int l0 = geo::levelFor(agl / float(cam.cam().fx));
                                for (int L = l0; L >= 0 && L <= l0 + 1 && L < geo::kLevels; ++L)
                                    A.pending.push_back({t, geo::orthorectify(cam.grey(), cam.cam(), lp, L)});
                                ++A.learned;
                            }
                        }
                    }
                    const double err = std::hypot(A.estE() - e, A.estN() - n);
                    A.maxErr = std::max(A.maxErr, err);
                    A.sumErr += err; ++A.n;
                    A.endErr = err;
                    if (boStart) { A.boE = A.estE() - e; A.boN = A.estN() - n; }
                    if (boEnd) A.boGrowth.push_back(std::hypot(A.estE() - e - A.boE, A.estN() - n - A.boN));
                    if (frame % 10 == 0) {
                        // The ray each pixel stands for, from the TRUE lens, against the world.
                        const cv::Mat& D = A.v->lastDepth();
                        if (!D.empty()) {
                            sim::CamParams cp;
                            const geo::Pinhole& pin = cam.cam();
                            cp.width = pin.w; cp.height = pin.h; cp.fxPx = pin.fx; cp.fyPx = pin.fy;
                            cp.ppxPx = pin.cx; cp.ppyPx = pin.cy;
                            cp.hfovDeg = float(2.0 * std::atan(0.5 * pin.w / pin.fx) * 180 / kPi);
                            static thread_local std::unique_ptr<sim::DepthCamera> dcam;
                            if (!dcam) dcam.reset(new sim::DepthCamera(cp));
                            const sim::CamPose tp = trueDown(a);
                            for (int v = 12; v < D.rows; v += 24)
                                for (int u = 12; u < D.cols; u += 24) {
                                    float dx, dy, dz;
                                    dcam->rayFor(tp, u, v, dx, dy, dz);
                                    const float t = w.raycast(tp.e, tp.n, tp.u, dx, dy, dz, 100.f);
                                    if (t >= 99.f) continue;
                                    ++A.dPix;
                                    const float d = D.at<float>(v, u);
                                    if (d <= 0.f) continue;
                                    ++A.dHave;
                                    A.dRel.push_back(std::fabs(d - t) / t);
                                }
                        }
                    }
                }
                ++frame;
            }
        };
        // Hover 2 s, then each leg: turn, accelerate, cruise, stop.
        for (int k = 0; k < 200; ++k) tick(0, 0);
        double tE = sp.sx, tN = sp.sy;
        markLegs();
        if (flyThrough) {
            // FLY THROUGH THE CORNERS: at 5 m/s toward each corner, turning for
            // the next ~15 m before it (a banked curve, ~1.5 m/s^2 sideways),
            // the nose along the travel; slowing only for the last, the spot.
            {
                const double gE = sp.sx + runLegs[0].second, gN = sp.sy + runLegs[0].first;
                const double brg = std::atan2(gE - e, gN - n) * 180 / kPi;
                double dy = std::remainder(brg - yaw, 360.0);
                while (std::fabs(dy) > 0.5) {
                    const double st = std::copysign(std::min(std::fabs(dy), 45.0 * dt), dy);
                    yaw += st; dy -= st;
                    tick(0, 0);
                }
            }
            size_t wi = 0;
            for (int guard = 0; guard < 400000 && wi < runLegs.size(); ++guard) {
                const double gE = sp.sx + runLegs[wi].second, gN = sp.sy + runLegs[wi].first;
                const double dE = gE - e, dN = gN - n, dist = std::hypot(dE, dN);
                const bool last = wi + 1 == runLegs.size();
                if (!last && dist < 15.0) { ++wi; markLegs(); continue; }
                const double sp0 = std::hypot(ve, vn);
                if (last && dist < 0.05 && sp0 < 0.05) { ++wi; markLegs(); break; }
                const double vWant = last ? std::min(5.0, std::sqrt(2.0 * 1.0 * dist)) : 5.0;
                const double vdE = dist > 1e-6 ? vWant * dE / dist : 0.0, vdN = dist > 1e-6 ? vWant * dN / dist : 0.0;
                double aE = (vdE - ve) / 1.0, aN = (vdN - vn) / 1.0;
                const double am = std::hypot(aE, aN);
                if (am > 1.5) { aE *= 1.5 / am; aN *= 1.5 / am; }
                if (sp0 > 0.5) {
                    double dy = std::remainder(std::atan2(ve, vn) * 180 / kPi - yaw, 360.0);
                    yaw += std::copysign(std::min(std::fabs(dy), 45.0 * dt), dy);
                }
                tick(aE, aN);
            }
            ve = vn = 0;
        }
        for (const auto& L : (flyThrough ? std::vector<std::pair<double, double>>{} : runLegs)) {
            const double gE = sp.sx + L.second, gN = sp.sy + L.first;
            const double brg = std::atan2(gE - tE, gN - tN) * 180 / kPi;
            // turn on the spot
            double dy = std::remainder(brg - yaw, 360.0);
            while (std::fabs(dy) > 0.5) {
                const double st = std::copysign(std::min(std::fabs(dy), 45.0 * dt), dy);
                yaw += st; dy -= st;
                tick(0, 0);
            }
            // fly the leg
            const double ux = std::sin(brg * kPi / 180), uy = std::cos(brg * kPi / 180);
            for (int guard = 0; guard < 100000; ++guard) {
                const double rem = (gE - e) * ux + (gN - n) * uy;
                const double v = ve * ux + vn * uy;
                if (rem < 0.05 && std::fabs(v) < 0.05) break;
                const double vWant = std::min(5.0, std::sqrt(std::max(0.0, 2.0 * 1.0 * rem)));
                const double a = std::max(-1.0, std::min(1.0, (vWant - v) / 0.5));
                // cross-track: hold the line
                const double ct = (e - tE) * uy - (n - tN) * ux;
                const double vc = ve * uy - vn * ux;
                const double ac = std::max(-1.0, std::min(1.0, -0.5 * ct - 1.0 * vc));
                tick(a * ux + ac * uy, a * uy - ac * ux);
            }
            ve = vn = 0;
            tE = gE; tN = gN;
            markLegs();
        }
        for (int k = 0; k < 200; ++k) tick(0, 0);
        std::printf("seed %d: %.0f m flown at %.0f m (dock at %.0f, %.0f)\n", seed, flown, double(alt), double(sp.sx),
                    double(sp.sy));
        for (int k = 0; k < nArms; ++k) {
            const Arm& A = arms[k];
            std::vector<float> dr = A.dRel;
            float med = -1, p90 = -1;
            if (!dr.empty()) {
                std::sort(dr.begin(), dr.end());
                med = dr[dr.size() / 2];
                p90 = dr[dr.size() * 9 / 10];
            }
            std::printf("  %-13s depth: %3.0f%% of rays, |err| median %4.1f%% p90 %4.1f%%\n", A.name.c_str(),
                        100.0 * double(A.dHave) / double(std::max(1L, A.dPix)), 100.0 * med, 100.0 * p90);
            std::printf("  %-13s end %6.2f m   max %6.2f m   mean %6.2f m   coasted %4d  IMU refused %4d  steps %3d  lost %d"
                        "   px %d/%ld   %.1f ms/frame\n",
                        A.name.c_str(), A.endErr, A.maxErr, A.sumErr / std::max(1L, A.n), A.v->coasts(),
                        A.v->imuRejects() + A.v->badFrames(), A.v->surfaceSteps(), A.v->lost(), A.v->parallaxSolves(), A.v->parallaxPoints(),
                        A.ms / std::max(1L, A.n));
            if (A.scale)
                std::printf("  %-13s scale: the camera's x%.3f (raw / true), %d measurements; applied x%.3f\n",
                            A.name.c_str(), A.v->scaleRaw(), A.v->scaleUpdates(), A.v->scaleCorr());
            {
                std::string legsS;
                for (size_t q = 1; q < A.legMarks.size(); ++q) {
                    const auto& a0 = A.legMarks[q - 1];
                    const auto& a1 = A.legMarks[q];
                    const double tx = a1[0] - a0[0], ty = a1[1] - a0[1], ex = a1[2] - a0[2], ey = a1[3] - a0[3];
                    const double lt = std::hypot(tx, ty);
                    if (lt < 5) continue;
                    const double sc = std::hypot(ex, ey) / lt;
                    const double ang = std::atan2(tx * ey - ty * ex, tx * ex + ty * ey) * 180 / kPi;
                    char b[64];
                    std::snprintf(b, sizeof b, "  %.0fm x%.3f %+.1fdeg", lt, sc, ang);
                    legsS += b;
                }
                std::printf("  %-13s legs:%s\n", A.name.c_str(), legsS.c_str());
                if (A.fixes) {
                    std::printf("  %-13s place fixes: %d tried, %d found, %d accepted; WRONG %d (%d accepted); %d views learned\n",
                                A.name.c_str(), A.fxTried, A.fxOk, A.fxAcc, A.fxWrong, A.fxWrongAcc, A.learned);
                    if (out)
                        std::fprintf(out, "# fixes %d %s %d %d %d %d %d\n", seed, A.name.c_str(), A.fxTried, A.fxOk, A.fxAcc,
                                     A.fxWrong, A.fxWrongAcc);
                }
                if (!A.boGrowth.empty()) {
                    double sg = 0;
                    for (double g : A.boGrowth) sg += g;
                    std::printf("  %-13s blackouts: %zu of %.0f s, the error grew %.2f m each on average\n", A.name.c_str(),
                                A.boGrowth.size(), blackoutS, sg / double(A.boGrowth.size()));
                    if (out)
                        std::fprintf(out, "# blackout %d %s %zu %.1f %.3f\n", seed, A.name.c_str(), A.boGrowth.size(),
                                     blackoutS, sg / double(A.boGrowth.size()));
                }
                if (out)
                    std::fprintf(out, "# legs %d %s%s\n", seed, A.name.c_str(), legsS.c_str());
            }
            endErr[k].push_back(A.endErr);
            meanErr[k].push_back(A.sumErr / std::max(1L, A.n));
            if (out)
                std::fprintf(out, "%d,%s,%.0f,%.1f,%.3f,%.3f,%.3f,%d,%d,%d,%d\n", seed, A.name.c_str(), double(alt), flown,
                             A.endErr, A.maxErr, A.sumErr / std::max(1L, A.n), A.v->coasts(), A.v->imuRejects(),
                             A.v->surfaceSteps(), A.v->lost());
        }
        std::fflush(stdout);
        if (out) std::fflush(out);
    }
    // Summary: means, and each arm against plane, paired by seed.
    const size_t S = endErr[0].size();
    std::printf("\n%zu seeds%s%s. Error back at the spot (m), and the mean over the trip:\n", S,
                realCam && realSens ? ", REAL camera and sensors"
                : realCam           ? ", REAL camera, ideal sensors"
                : realSens          ? ", ideal camera, REAL sensors"
                                    : ", ideal camera and sensors",
                (std::string(windMps > 0.f ? ", wind " + std::to_string(int(windMps)) + " m/s" : "") +
                 (snow > 0.f ? ", SNOW" : "")).c_str());
    for (int k = 0; k < nArms; ++k) {
        double m = 0, mm = 0;
        for (size_t i = 0; i < S; ++i) { m += endErr[k][i]; mm += meanErr[k][i]; }
        m /= double(S); mm /= double(S);
        double d = 0, d2 = 0;
        for (size_t i = 0; i < S; ++i) { const double x = endErr[k][i] - endErr[0][i]; d += x; d2 += x * x; }
        d /= double(S);
        const double sd = S > 1 ? std::sqrt(std::max(0.0, (d2 - double(S) * d * d) / double(S - 1))) : 0.0;
        std::printf("  %-13s end %6.2f   mean %6.2f   vs plane %+6.2f +/- %.2f (se, paired)\n", names[k].c_str(), m, mm, d,
                    sd / std::sqrt(double(std::max<size_t>(1, S))));
    }
    if (out) std::fclose(out);
    return 0;
}
