// StationTrip on real pictures: a printed pad in a box on 200 m of random ground, a
// downward camera drawn from it, and a flight controller of a page (modes, a position it
// has only from the ODOMETRY it is sent, LAND on the LANDING_TARGET). No simulator, no
// ArduPilot: what is tested is this program's own class, the one that flies.
//   test_station [SCENE]      one of them, talking
// Also: DownLens against the lens model it undoes, and the simulator's feed.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <random>
#include <string>
#include <thread>

#include <opencv2/imgproc.hpp>

#include "down_lens.hpp"
#include "mavlink_v2.hpp"
#include "station_feed.hpp"
#include "station_trip.hpp"

static int fails = 0;
static void check(const char* what, bool ok, const std::string& how = "") {
    std::printf("  %-78s %s  %s\n", what, ok ? "ok" : "FAIL", how.c_str());
    fails += !ok;
}

namespace {
constexpr double kDeg = 0.017453292519943295;
constexpr float kGsd = 0.05f;              // of the ground's picture, m a pixel
constexpr int kN = 4400;                   // 220 m of it

// Fields, tracks and bushes: noise at every scale, the pad in the middle.
cv::Mat ground() {
    cv::RNG rng(5);
    cv::Mat g(kN, kN, CV_32F, cv::Scalar(0.42f));
    for (int cell : {4, 16, 64, 256}) {
        cv::Mat n(kN / cell + 2, kN / cell + 2, CV_32F), b;
        rng.fill(n, cv::RNG::NORMAL, 0, cell == 4 ? 0.05 : cell == 16 ? 0.07 : 0.06);
        cv::resize(n, b, {kN, kN}, 0, 0, cv::INTER_CUBIC);
        g += b;
    }
    for (int i = 0; i < 900; ++i)
        cv::circle(g, {rng.uniform(0, kN), rng.uniform(0, kN)}, rng.uniform(6, 34), cv::Scalar(rng.uniform(0.1, 0.8)), cv::FILLED, cv::LINE_AA);
    const cv::Mat pad = fid::drawPad(fid::defaultPad(), 280);
    cv::Mat p, f;
    const int side = int(std::lround(fid::defaultPad().padM / kGsd));
    pad.convertTo(f, CV_32F, 1 / 255.0);
    if (f.channels() == 3) cv::cvtColor(f, f, cv::COLOR_BGR2GRAY);
    cv::resize(f, p, {side, side}, 0, 0, cv::INTER_AREA);
    p.copyTo(g(cv::Rect((kN - side) / 2, (kN - side) / 2, side, side)));
    cv::Mat o;
    g.convertTo(o, CV_8U, 255);
    return o;
}
// The pad again at 5 mm a pixel, for the last metres.
cv::Mat padFine() {
    cv::Mat g(800, 800, CV_8U, cv::Scalar(110)), pad = fid::drawPad(fid::defaultPad(), 280), p;
    if (pad.channels() == 3) cv::cvtColor(pad, pad, cv::COLOR_BGR2GRAY);
    cv::resize(pad, p, {280, 280}, 0, 0, cv::INTER_NEAREST);
    p.copyTo(g(cv::Rect(260, 260, 280, 280)));
    return g;
}
cv::Mat look(const cv::Mat& big, const cv::Mat& fine, const geo::Pinhole& c, double e, double n, double up, float r, float p, float y, cv::RNG& rng) {
    const geo::CamPose q = geo::CamPose::fromAttitude(e, n, float(up), r, p, y);
    auto onto = [&](const cv::Mat& src, float gsd, int flags, cv::Mat& dst) {
        // image pixel -> ground (east, north) -> the ground picture's pixel
        std::vector<cv::Point2f> a{{0, 0}, {float(c.w - 1), 0}, {float(c.w - 1), float(c.h - 1)}, {0, float(c.h - 1)}}, b;
        for (const cv::Point2f& u : a) {
            const float x = (u.x - c.cx) / c.fx, v = (u.y - c.cy) / c.fy;
            const double dx = q.R[0] * x + q.R[1] * v + q.R[2], dy = q.R[3] * x + q.R[4] * v + q.R[5], dz = q.R[6] * x + q.R[7] * v + q.R[8];
            const double k = up / -dz;
            b.push_back({float((e + k * dx) / gsd + 0.5 * src.cols - 0.5), float(0.5 * src.rows - 0.5 - (n + k * dy) / gsd)});
        }
        cv::warpPerspective(src, dst, cv::getPerspectiveTransform(b, a), {c.w, c.h}, flags, cv::BORDER_REFLECT);
    };
    cv::Mat out, noise(c.h, c.w, CV_8U);
    onto(big, kGsd, cv::INTER_LINEAR, out);
    if (up < 9 && std::hypot(e, n) < 3) {
        cv::Mat f, m;
        onto(fine, 0.005f, cv::INTER_AREA, f);
        // where the fine picture reaches
        const geo::CamPose& w = q;
        m = cv::Mat::zeros(c.h, c.w, CV_8U);
        for (int v = 0; v < c.h; ++v)
            for (int u = 0; u < c.w; ++u) {
                const float x = (float(u) - c.cx) / c.fx, yy = (float(v) - c.cy) / c.fy;
                const double dz = w.R[6] * x + w.R[7] * yy + w.R[8], k = up / -dz;
                m.at<uchar>(v, u) = std::fabs(e + k * (w.R[0] * x + w.R[1] * yy + w.R[2])) < 0.7 && std::fabs(n + k * (w.R[3] * x + w.R[4] * yy + w.R[5])) < 0.7 ? 255 : 0;
            }
        f.copyTo(out, m);
    }
    rng.fill(noise, cv::RNG::UNIFORM, 0, 8);
    cv::add(out, noise, out);
    return out;
}

struct Scene {
    double wind = 0;             // m/s from 240 deg
    double rangeScale = 1.0;     // the rangefinder reads this: every metre the camera counts is off by it
    double blindAt = -1, blindFor = 1e9;
    double charge = 1.0, perS = 0.0015;
    int    people = -1;          // someone takes LOITER at this second
    bool   async = false;
    bool   treeAhead = false;    // one stands on the way out
    double diesAt = -1;          // the program is gone at this second, and back 5 s later
};
struct End { double e = 0, n = 0, up = 0, t = 0, far = 0, vDown = 0, nearTree = 99, upOff = 0; bool landed = false; std::string said; uint32_t mode = 0; long odo = 0, targets = 0; };

// ArduCopter of a page: it knows its position only by the ODOMETRY it is sent, its height by a barometer.
End fly(const Scene& s, const cv::Mat& big, const cv::Mat& fine, bool talk) {
    static const geo::Pinhole cam = geo::Pinhole::fromHfov(480, 360, 100);
    struct Plant {
        double e = 0, n = 0, up = 0.15, vE = 0, vN = 0, vU = 0;
    } a;
    auto alive = std::make_unique<StationTrip>();
    StationTrip::Params p;
    p.async = s.async;
    End r;
    alive->init(cam, p);
    double t = 0;
    bool died = false;
    auto voice = [&](const std::string& w) {
        r.said += w + "; ";
        if (talk) std::printf("    %6.1f s (%6.1f %6.1f %5.1f) %s\n", t, a.e, a.n, a.up, w.c_str());
    };
    alive->say = voice;
    struct State { double be = 0, bn = 0, heard = -1, gE = 0, gN = 0, gU = 0, gY = 0, tx = 0, ty = 0, tT = -9, sT = -9; ControlCmd c; uint32_t mode = mav::COPTER_AUTO; } fc;
    struct L : StationTrip::Link {
        State& f; double& t; double& up;
        L(State& q, double& tt, double& u) : f(q), t(tt), up(u) {}
        bool vision(const VisionOdom& v) override { f.be = v.e; f.bn = v.n; f.heard = t; return true; }
        bool mode(FcMode m) override {
            const uint32_t want = m == FcMode::OFFBOARD ? uint32_t(mav::COPTER_GUIDED) : m == FcMode::LAND ? uint32_t(mav::COPTER_LAND)
                                : m == FcMode::MISSION ? uint32_t(mav::COPTER_AUTO) : m == FcMode::BRAKE ? uint32_t(mav::COPTER_BRAKE) : uint32_t(mav::COPTER_ALT_HOLD);
            if (want != f.mode && want == mav::COPTER_GUIDED) { f.gE = f.be; f.gN = f.bn; f.gU = up; }
            f.mode = want;
            return true;
        }
        bool goTo(float n, float e, float d, float y) override { f.gN = n; f.gE = e; f.gU = -d; f.gY = y; return true; }
        bool lean(const ControlCmd& c) override { f.c = c; f.sT = t; return true; }
        bool landingTarget(float x, float y, float) override { f.tx = std::tan(x); f.ty = std::tan(y); f.tT = t; return true; }
    } link(fc, t, a.up);
    cv::RNG noise(3);
    std::mt19937 g(9);
    std::normal_distribution<double> G(0, 1);
    const double wE = s.wind * std::sin(60 * kDeg), wN = s.wind * std::cos(60 * kDeg);
    const double way[4][2] = {{0, 60}, {55, 45}, {40, -10}, {0, 0}};
    int wp = 0;
    double yaw = 0, aE = 0, aN = 0, roll = 0, pitch = 0, landedT = -1;
    bool armed = true;
    const double dt = 0.05;
    std::vector<float> ring;
    float heldE = 0, heldN = 0, heldD = 0;
    const double treeE = 1.0, treeN = 33;
    for (int i = 0; i < 20 * 420; ++i) {
        t += dt;
        if (s.diesAt > 0 && !died && t > s.diesAt) { alive.reset(); died = true; }
        if (died && !alive && t > s.diesAt + 5) { alive = std::make_unique<StationTrip>(); alive->init(cam, p); alive->say = voice; }
        // Unheard, the FC reckons on by its IMU, a little wrong.
        if (t - fc.heard > 0.3) { fc.be += (a.vE + 0.15) * dt; fc.bn += (a.vN - 0.1) * dt; }
        // ---- the aircraft, by its mode
        double cE = 0, cN = 0, cU = 0, wantYaw = yaw, acc = 1.5;
        auto to = [&](double de, double dn, double vmax) {
            const double d = std::hypot(de, dn), v = std::min({vmax, d, std::sqrt(1.4 * d)});
            if (d > 1e-6) { cE = de / d * v; cN = dn / d * v; }
        };
        bool byLean = false;
        if (fc.mode == mav::COPTER_AUTO) {
            if (a.up < 14.5 && wp == 0) { cU = std::min(2.0, 15.3 - a.up); to(-fc.be, -fc.bn, 1); }
            else {
                if (std::hypot(way[wp][0] - fc.be, way[wp][1] - fc.bn) < 1.5 && wp < 3) ++wp;
                to(way[wp][0] - fc.be, way[wp][1] - fc.bn, 5);
                wantYaw = std::atan2(way[wp][0] - fc.be, way[wp][1] - fc.bn);
                cU = std::max(-1.0, std::min(1.0, 15 - a.up));
            }
        } else if (fc.mode == mav::COPTER_GUIDED) {
            to(fc.gE - fc.be, fc.gN - fc.bn, 5);
            cU = std::max(-1.5, std::min(1.5, fc.gU - a.up));
            wantYaw = fc.gY;
        } else if (fc.mode == mav::COPTER_LAND) {
            cU = a.up > 3 ? -0.8 : -0.4;
            if (t - fc.tT < 0.5) {                     // the target, body axes, by the height
                const double fw = -fc.ty * a.up, rt = fc.tx * a.up;
                to(fw * std::sin(yaw) + rt * std::cos(yaw), fw * std::cos(yaw) - rt * std::sin(yaw), 1.0);
            }
        } else if (fc.mode == mav::COPTER_BRAKE) acc = 3;
        else if (fc.mode == mav::COPTER_ALT_HOLD) { byLean = true; cU = t - fc.sT < 0.5 ? 0.8 * fc.c.throttle : 0; }
        const double dragE = 0.25 * (a.vE - wE), dragN = 0.25 * (a.vN - wN);
        double pushE, pushN;
        if (byLean) {
            const double k = 30 * kDeg, f = 9.81 * std::tan(fc.c.pitch * k), q = 9.81 * std::tan(fc.c.roll * k);     // nose DOWN +
            pushE = f * std::sin(yaw) + q * std::cos(yaw); pushN = f * std::cos(yaw) - q * std::sin(yaw);
        } else {
            double dE = 1.5 * (cE - a.vE), dN = 1.5 * (cN - a.vN);
            const double m = std::hypot(dE, dN);
            if (m > acc) { dE *= acc / m; dN *= acc / m; }
            pushE = dE + dragE; pushN = dN + dragN;
        }
        aE += dt * 6 * (pushE - aE); aN += dt * 6 * (pushN - aN);
        const double axE = aE - dragE, axN = aN - dragN;
        a.vE += axE * dt; a.vN += axN * dt; a.vU += dt * 3 * (cU - a.vU);
        a.e += a.vE * dt; a.n += a.vN * dt; a.up += a.vU * dt;
        const double yr = std::remainder(wantYaw - yaw, 6.283185307);
        yaw += std::max(-1.0 * dt, std::min(1.0 * dt, yr));
        const double f = aE * std::sin(yaw) + aN * std::cos(yaw), q = aE * std::cos(yaw) - aN * std::sin(yaw);
        pitch = -std::atan(f / 9.81) / kDeg; roll = std::atan(q / 9.81) / kDeg;
        if (landedT < 0 && fc.mode == mav::COPTER_LAND && a.up < 0.15) { landedT = t; r.vDown = -a.vU; }
        if (landedT >= 0) { a.up = 0.15; a.vE = a.vN = a.vU = 0; if (t > landedT + 1) armed = false; }
        r.far = std::max(r.far, std::hypot(a.e, a.n));
        if (s.treeAhead) r.nearTree = std::min(r.nearTree, std::hypot(a.e - treeE, a.n - treeN) - 1.2);
        // ---- what the companion is told
        StationTrip::Fc st;
        FcTelemetry& tel = st.tel;
        tel.armed = armed; tel.localValid = true; tel.linkUp = true;
        // With no position it stops sending one, height and all; the barometer's message goes on.
        if (t - fc.heard < 5) { heldE = float(fc.be); heldN = float(fc.bn); heldD = float(-(a.up - 0.15) + 0.05 * G(g)); }
        tel.localE = heldE; tel.localN = heldN; tel.localD = heldD;
        tel.baroAltM = float(a.up + 0.4 + 0.05 * G(g));
        tel.localVe = float(a.vE); tel.localVn = float(a.vN);
        tel.rollDeg = float(roll); tel.pitchDeg = float(pitch); tel.yawDeg = float(yaw / kDeg);
        tel.battV = 12; tel.battPct = float(std::max(0.0, s.charge - s.perS * t));
        tel.missionTotal = 6; tel.missionSeq = 1 + wp;
        if (s.people > 0 && t > s.people && t < s.people + 0.06) fc.mode = mav::COPTER_LOITER;
        st.mode = fc.mode; st.maxLeanDeg = 30;
        if (!alive) continue;
        StationTrip& trip = *alive;
        trip.fc(t, st);
        trip.imuAccel(axE + 0.05 * G(g), axN + 0.05 * G(g), t);
        if (i % 2 == 0) {
            StationTrip::Frame fr;
            const bool blind = t > s.blindAt && s.blindAt > 0 && t < s.blindAt + s.blindFor;
            if (!blind) fr.grey = look(big, fine, cam, a.e, a.n, std::max(0.05, a.up), float(roll), float(pitch), float(yaw / kDeg), noise);
            fr.sense.rollDeg = float(roll + 0.2 * G(g)); fr.sense.pitchDeg = float(pitch + 0.2 * G(g)); fr.sense.yawDeg = float(yaw / kDeg);
            fr.sense.heightM = a.up * (a.up > 2 ? s.rangeScale : 1.0) * (1 + 0.01 * G(g));
            fr.sense.rangeOk = true;
            if (s.treeAhead) {
                ring.assign(72, -1.f);
                for (int b = 0; b < 72; ++b) {
                    const double rel = std::remainder(b * 5.0, 360.0);
                    if (std::fabs(rel) > 43) continue;
                    const double an = yaw + rel * kDeg, x = (treeE - a.e) * std::sin(an) + (treeN - a.n) * std::cos(an),
                                 y = std::fabs((treeE - a.e) * std::cos(an) - (treeN - a.n) * std::sin(an));
                    if (x > 0 && y < 1.2 && x < 18) ring[size_t(b)] = float(x - 1.2);
                }
                fr.ring = &ring;
            }
            trip.frame(t, fr, link);
            if (s.async) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        r.upOff = std::max(r.upOff, std::fabs(trip.up() - (a.up - 0.15)));
        if (trip.landed()) { r.landed = true; break; }
        if (tel.battPct <= 0) { r.said += "FELL; "; break; }
        if (s.people > 0 && t > s.people + 20) break;
    }
    StationTrip& trip = *alive;
    r.e = a.e; r.n = a.n; r.up = a.up; r.t = t; r.mode = fc.mode; r.odo = trip.odometrySent(); r.targets = trip.targetsSent();
    if (talk) std::printf("    marker %d, looks %d matched %d, odometry sent %ld, targets %ld\n", int(trip.markerSeen()), trip.looks(), trip.looksMatched(), r.odo, r.targets);
    return r;
}
std::string str(const End& r) {
    char b[160];
    std::snprintf(b, sizeof b, "at %.2f %.2f up %.1f, %.0f s, been %.0f m out", r.e, r.n, r.up, r.t, r.far);
    return b;
}
}  // namespace

int main(int c, char** v) {
    const std::string only = c > 1 ? v[1] : "";
    const bool talk = !only.empty();
    auto run = [&](const char* n) { return only.empty() || only == n; };
    if (run("lens")) {
        // A lens of its own making, undone: straight lines through it come back straight.
        for (const bool fish : {false, true})
            for (const int turn : {0, 90, 180, 270}) {
                DownLens::Params p;
                p.w = 1280; p.h = 800; p.hfovDeg = fish ? 120 : 112; p.fisheye = fish; p.turnDeg = turn;
                p.fx = fish ? 560 : 0;
                p.k[0] = fish ? 0.02 : -0.06; p.k[1] = fish ? -0.004 : 0.004;
                DownLens L;
                L.init(p);
                const geo::Pinhole& o = L.cam();
                // The raw picture of a grid on the ground, drawn through the model...
                cv::Mat raw(800, 1280, CV_8U, cv::Scalar(30)), out;
                for (double a = -1.0; a <= 1.001; a += 0.25)
                    for (double b = -1.0; b <= 1.0; b += 0.002)
                        for (const bool h : {false, true}) {
                            double u, w;
                            L.raw(o.cx + o.fx * (h ? b : a), o.cy + o.fy * (h ? a : b), u, w);
                            if (u > 2 && w > 2 && u < 1277 && w < 797) cv::circle(raw, cv::Point(cvRound(u), cvRound(w)), 2, cv::Scalar(230), cv::FILLED);
                        }
                // ...and undone is bright on the grid's straight lines, dark between them.
                L.rectify(raw, out);
                double on = 0, off = 0; int k = 0;
                for (int y = 30; y < 330; y += 7) { on += out.at<uchar>(y, cvRound(o.cx + 0.25f * o.fx)); off += out.at<uchar>(y, cvRound(o.cx + 0.125f * o.fx)); ++k; }
                double nu, nw;                          // the nose's side of the picture
                L.raw(o.cx, 0, nu, nw);
                const char* side = std::fabs(nu - 640) > std::fabs(nw - 400) ? (nu < 640 ? "left" : "right") : (nw < 400 ? "top" : "bottom");
                const char* want = turn == 0 ? "top" : turn == 90 ? "left" : turn == 180 ? "bottom" : "right";
                char d[120];
                std::snprintf(d, sizeof d, "%s, turned %d: line %.0f, between %.0f, %.0f deg across, nose at the %s", fish ? "fisheye" : "pinhole", turn, on / k, off / k, L.hfovDeg(), side);
                check("the lens undone, turned as it is mounted", on / k > 150 && off / k < 70 && std::strcmp(side, want) == 0 && out.cols == 480, d);
            }
    }
    if (run("feed")) {
        const std::string dir = (std::filesystem::temp_directory_path() / "kestrel_feed_test").string();
        std::filesystem::create_directories(dir);
        station::FeedFrame a, b;
        a.t = 12.5; a.heightM = 7.25; a.rangeOk = true; a.ring = {1.f, -1.f, 3.f};
        a.grey = cv::Mat(360, 480, CV_8U);
        cv::randu(a.grey, 0, 255);
        const bool w = station::writeFeed(dir, a) && station::feedWaiting(dir) && station::readFeed(dir, b);
        station::feedDone(dir);
        check("a simulator's frame, there and back", w && !station::feedWaiting(dir) && b.t == a.t && b.ring == a.ring && b.heightM == a.heightM &&
              cv::countNonZero(a.grey != b.grey) == 0);
        std::filesystem::remove_all(dir);
    }
    if (only == "lens" || only == "feed") return fails != 0;
    const cv::Mat big = ground(), fine = padFine();
    auto in = [](const End& r) { return r.landed && std::hypot(r.e, r.n) < 0.4; };
    auto has = [](const End& r, const char* s) { return r.said.find(s) != std::string::npos; };
    if (run("calm")) { const End r = fly({}, big, fine, talk); check("out 60 m, round, and back into the box", in(r) && r.far > 55 && r.targets > 20 && !has(r, "BATTERY"), str(r)); }
    if (run("drift")) { Scene s; s.rangeScale = 1.25; s.wind = 3; const End r = fly(s, big, fine, talk); check("every metre counted 1.25: 10 m and more off, finds its box", in(r) && has(r, "box"), str(r)); }
    if (run("async")) { Scene s; s.rangeScale = 1.2; s.async = true; const End r = fly(s, big, fine, talk); check("...the looks on their own thread, as on the Pi", in(r), str(r)); }
    if (run("storm")) { Scene s; s.wind = 20; const End r = fly(s, big, fine, talk); check("a wind it could not come back against: felt over the box, down again", r.landed && has(r, "TOO MUCH WIND") && r.far < 8, str(r)); }
    if (run("blind")) { Scene s; s.blindAt = 30; s.blindFor = 12; s.wind = 3; const End r = fly(s, big, fine, talk); check("blind for 12 s on the way: holds, goes on, into the box", in(r) && has(r, "blind"), str(r)); }
    if (run("dead")) { Scene s; s.blindAt = 25; s.wind = 3; const End r = fly(s, big, fine, talk); check("blind for good: holds a minute, then down, slowly", r.landed && has(r, "NOT COMING BACK") && !has(r, "BATTERY") && !has(r, "FELL") && r.vDown < 1.2 && r.upOff < 1.5, str(r) + ", its height off by at most " + std::to_string(r.upOff).substr(0, 4)); }
    if (run("charge")) { Scene s; s.charge = 0.42; s.perS = 0.004; const End r = fly(s, big, fine, talk); check("the charge for the way home left: home from there", in(r) && has(r, "CHARGE LEFT"), str(r)); }
    if (run("tree")) { Scene s; s.treeAhead = true; const End r = fly(s, big, fine, talk); char d[60]; std::snprintf(d, sizeof d, "; %.1f m from the tree", r.nearTree); check("a tree on the line: stops, round it, home", in(r) && has(r, "IN THE WAY") && r.nearTree > 0.5, str(r) + d); }
    if (run("restart")) for (const double when : {45.0, 80.0}) { Scene s; s.diesAt = when; const End r = fly(s, big, fine, talk); check(when < 60 ? "the program dies on its lap and comes back 5 s later: home from there" : "...dies on the mission: on from there, home", in(r) && has(r, "STARTED IN THE AIR"), str(r)); }
    if (run("hands")) { Scene s; s.rangeScale = 1.2; s.people = 58; const End r = fly(s, big, fine, talk); check("someone takes another mode: it asks for nothing more", r.mode == mav::COPTER_LOITER, str(r)); }
    std::printf(fails ? "%d FAILED\n" : "test_station: all passed\n", fails);
    return fails != 0;
}
