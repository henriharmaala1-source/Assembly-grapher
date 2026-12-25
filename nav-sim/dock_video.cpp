#include "wind_hold.hpp"
#include "dock_video.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <queue>
#include <random>
#include <thread>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/videoio.hpp>

#include "flight_show.hpp"
#include "geo_world.hpp"   // kgeo::exposeFrame
#include "lock_tracker_fused.hpp"
#include "vio.hpp"

namespace kvid {

namespace {

constexpr double kPi = 3.14159265358979323846;

template <class F> void parallelRows(int h, F fn) {
    const unsigned nt = std::max(1u, std::thread::hardware_concurrency());
    std::atomic<int> next{0};
    std::vector<std::thread> th;
    for (unsigned k = 0; k < nt; ++k)
        th.emplace_back([&] {
            for (int r = next++; r < h; r = next++) fn(r);
        });
    for (auto& t : th) t.join();
}

inline uint32_t mix(uint32_t h) {
    h ^= h >> 16; h *= 0x7feb352dU; h ^= h >> 15; h *= 0x846ca68bU; h ^= h >> 16;
    return h;
}
inline float vnoise(double x, double y, unsigned seed) {
    const double fx = std::floor(x), fy = std::floor(y);
    const int ix = int(fx), iy = int(fy);
    auto h = [&](int a, int b) {
        return float(mix(uint32_t(a) * 0x9E3779B1U ^ mix(uint32_t(b) * 0x85EBCA77U ^ seed)) & 0xFFFFFF) / 16777216.f;
    };
    const float tx = float(x - fx), ty = float(y - fy);
    const float sx = tx * tx * (3 - 2 * tx), sy = ty * ty * (3 - 2 * ty);
    const float a = h(ix, iy), b = h(ix + 1, iy), c = h(ix, iy + 1), d = h(ix + 1, iy + 1);
    return (a + (b - a) * sx) + ((c + (d - c) * sx) - (a + (b - a) * sx)) * sy;
}

// Grey albedo of each material, as a mono belly camera sees it.
float albedoOf(uint8_t m) {
    static const float A[sim::M_COUNT] = {
        0.40f,                                            // none
        0.28f, 0.33f, 0.35f, 0.30f, 0.45f, 0.40f, 0.10f,  // grass dirt litter moss gravel rock water
        0.17f, 0.85f, 0.50f, 0.55f,                       // asphalt paint concrete kerb
        0.35f, 0.60f, 0.55f, 0.30f, 0.25f, 0.20f, 0.40f, 0.35f, 0.38f,
        0.45f, 0.20f, 0.45f, 0.30f, 0.80f, 0.14f, 0.10f,  // metal wire cars tyre
        0.25f, 0.60f, 0.22f, 0.26f, 0.15f, 0.20f, 0.30f, 0.40f};
    return m < sim::M_COUNT ? A[m] : 0.4f;
}

}  // namespace

// ---------------------------------------------------------------------------
// THE PATROL
// ---------------------------------------------------------------------------
bool planPatrol(const kshow::FlightShow& f, float altM, Patrol& out, std::string& why) {
    const float sx = f.spawnE(), sy = f.spawnN(), z = f.floorZ() + altM;
    auto clearAt = [&](float e, float n) { return f.clearance(e, n, z, 3.f); };
    auto segClear = [&](cv::Point2f a, cv::Point2f b) {
        const float L = float(cv::norm(b - a));
        for (float s = 0.f; s <= L; s += 0.35f) {
            const cv::Point2f p = a + (b - a) * (s / std::max(L, 1e-3f));
            // Leaving and reaching the dock, the box's own walls are allowed
            // close: it climbs straight out and comes straight down.
            const float need = cv::norm(p - cv::Point2f(sx, sy)) < 2.5f ? 0.f : 2.0f;
            if (clearAt(p.x, p.y) < need) return false;
        }
        return true;
    };
    const cv::Point2f home(sx, sy);
    // A COMPACT loop, flown in DIRECT legs (`nav direct`): the route is
    // checked here against the true world with 2 m of room, and the aircraft's
    // own certified move-stop-sense legs dithered in a street (a leg it could
    // not certify, scan, a leg away, back) without reaching the second
    // waypoint. The map still builds throughout (FlightParams::persistMap).
    for (float R : {9.f, 7.f, 11.f, 13.f}) {
        std::vector<cv::Point2f> c;
        std::vector<int> brg;
        for (int b = 0; b < 360; b += 10) {
            const float a = float(b * kPi / 180);
            const cv::Point2f p(sx + R * std::sin(a), sy + R * std::cos(a));
            if (clearAt(p.x, p.y) >= 3.f && segClear(home, p)) { c.push_back(p); brg.push_back(b); }
        }
        // Two waypoints, 70-170 deg apart in bearing, every leg clear (home ->
        // A -> B -> home): the biggest triangle wins.
        double best = -1;
        std::vector<cv::Point2f> pick;
        auto sep = [](int a, int b) { int d = std::abs(a - b) % 360; return std::min(d, 360 - d); };
        for (size_t i = 0; i < c.size(); ++i)
            for (size_t j = 0; j < c.size(); ++j) {
                if (sep(brg[i], brg[j]) < 70 || sep(brg[i], brg[j]) > 170) continue;
                if (!segClear(c[i], c[j]) || !segClear(c[j], home)) continue;
                const double per = cv::norm(c[i] - c[j]);
                if (per > best) { best = per; pick = {c[i], c[j]}; }
            }
        if (pick.empty() && !c.empty()) pick = {c[c.size() / 2]};   // out and back
        if (pick.empty()) continue;
        out.wps = pick;
        auto off = [&](cv::Point2f p) {
            const float dx = p.x - sx, dy = p.y - sy;
            char b[96];
            std::snprintf(b, sizeof b, "(%s %.1f, %s %.1f)", dx >= 0 ? "east" : "west", std::fabs(dx),
                          dy >= 0 ? "north" : "south", std::fabs(dy));
            return std::string(b);
        };
        char head[160];
        std::snprintf(head, sizeof head,
                      "mission \"dock patrol\"\nfence %.0f m\ntimeout 8 min\nlet home = here\nnav direct\n", R + 15.f);
        std::string s = head;
        for (const cv::Point2f& p : pick) {
            char line[200];
            std::snprintf(line, sizeof line, "goto home + %s height %.1f m radius 1.2 m\n", off(p).c_str(),
                          double(altM));
            s += line;
        }
        char tail[120];
        // Squared to the box before it comes down: the pushers turn an X quad
    // only within 30 deg (the box is axis-aligned at the spawn).
    std::snprintf(tail, sizeof tail, "goto home height %.1f m radius 0.6 m\nyaw to 0\nhold 2 s\nland\n", double(altM));
        s += tail;
        out.kms = s;
        return true;
    }
    why = "no clear loop round the dock (every bearing out to 7 m is blocked)";
    return false;
}

// ---------------------------------------------------------------------------
// THE DOWNWARD CAMERA
// ---------------------------------------------------------------------------
DownCam::DownCam(int w, int h, float hfovDeg) : cam_(geo::Pinhole::fromHfov(w, h, hfovDeg)) {}

void DownCam::render(const sim::VoxelWorld& world, const sim::CamPose& a, float floorZ, float padE, float padN,
                     unsigned seed) {
    const double el = 50 * kPi / 180, az = 135 * kPi / 180;
    const float sun[3] = {float(std::cos(el) * std::sin(az)), float(std::cos(el) * std::cos(az)), float(std::sin(el))};
    const float half = 0.5f * pad_.padM;
    cv::Mat rad(cam_.h, cam_.w, CV_32F);
    const float c = world.cell();
    const bool real = real_.on;
    const float wdir = real_.windDirDeg * float(kPi) / 180.f;
    auto foliage = [](uint8_t m) { return m == sim::M_LEAF || m == sim::M_LEAF2 || m == sim::M_CONIFER || m == sim::M_HEDGE; };
    // What snow buries whole: the ground and what lies low on it.
    auto snowGround = [](uint8_t m) {
        return m == sim::M_GRASS || m == sim::M_DIRT || m == sim::M_LITTER || m == sim::M_MOSS || m == sim::M_GRAVEL ||
               m == sim::M_ROCK || m == sim::M_WATER || m == sim::M_ASPHALT || m == sim::M_PAINT ||
               m == sim::M_CONCRETE || m == sim::M_KERB;
    };
    // One ray's radiance, from (ox, oy, oz) along d.
    auto shade = [&](float ox, float oy, float oz, const float* d) -> float {
        float tex = 0.f;
        // 80 m: from 25 m up (--revisit) a 100 deg lens's corners are 44 m
        // away. Low down every ray hits well inside 40, as before.
        float t = world.raycast(ox, oy, oz, d[0], d[1], d[2], 80.f, &tex);
        if (t >= 80.f) return 0.7f;
        float qx = ox + t * d[0], qy = oy + t * d[1], qz = oz + t * d[2];
        int cx, cy, cz;
        world.worldToCell(qx + 0.02f * d[0], qy + 0.02f * d[1], qz + 0.02f * d[2], cx, cy, cz);
        uint8_t mat = world.matAt(cx, cy, cz);
        if (real && foliage(mat) && real_.swayM > 0.f) {
            // THE TREE HAS MOVED: cast again from where the camera is relative
            // to a crown displaced by the sway (amplitude growing with height).
            const float hgt = std::max(0.f, qz - floorZ);
            const float amp = real_.swayM * hgt / 10.f * (real_.windMps / 5.f);
            const float ph = 6.2832f * float(vnoise(qx / 4.0, qy / 4.0, 77u));
            const float dir = wdir + 0.8f * (float(vnoise(qx / 6.0, qy / 6.0, 91u)) - 0.5f);
            const float sw = amp * std::sin(6.2832f * real_.swayHz * float(mt_) + ph);
            const float sx = sw * std::sin(dir), sy = sw * std::cos(dir);
            float tex2 = 0.f;
            const float t2 = world.raycast(ox - sx, oy - sy, oz, d[0], d[1], d[2], 80.f, &tex2);
            if (t2 < 80.f) {
                int c2x, c2y, c2z;
                const float px = ox - sx + t2 * d[0], py = oy - sy + t2 * d[1], pz = oz + t2 * d[2];
                world.worldToCell(px + 0.02f * d[0], py + 0.02f * d[1], pz + 0.02f * d[2], c2x, c2y, c2z);
                const uint8_t m2 = world.matAt(c2x, c2y, c2z);
                if (foliage(m2)) {            // still in the crown: that is what is seen, back where the eye is
                    t = t2; tex = tex2; mat = m2;
                    qx = px + sx; qy = py + sy; qz = pz;
                }
            }
        }
        float alb = albedoOf(mat);
        bool buried = false;
        // Which face: the coordinate nearest a cell boundary.
        const float fx = std::fabs(std::remainder((qx - world.ox()) / c, 1.f));
        const float fy = std::fabs(std::remainder((qy - world.oy()) / c, 1.f));
        const float fz = std::fabs(std::remainder((qz - world.oz()) / c, 1.f));
        float nrm[3] = {0, 0, 1};
        if (fx < fy && fx < fz) { nrm[0] = d[0] > 0 ? -1.f : 1.f; nrm[2] = 0; }
        else if (fy < fz) { nrm[1] = d[1] > 0 ? -1.f : 1.f; nrm[2] = 0; }
        // THE PAD, finer than any voxel: its marker on the dock's floor.
        const bool onPad = std::fabs(qz - floorZ) < 0.09f && std::fabs(qx - padE) < half && std::fabs(qy - padN) < half;
        if (onPad) {
            alb = std::max(0.f, fid::padAlbedo(pad_, qx - padE, qy - padN));
        } else {
            // Surface detail at 3 cm and 15 cm: what the corners are made of.
            const float a1 = nrm[2] > 0.5f ? qx : (nrm[0] != 0.f ? qy : qx);
            const float b1 = nrm[2] > 0.5f ? qy : qz;
            const float detail = 0.6f * vnoise(a1 / 0.03, b1 / 0.03, seed % 7u + 3u) + 0.4f * vnoise(a1 / 0.15, b1 / 0.15, 11u);
            alb *= 0.65f + (0.4f + 0.6f * tex) * 0.7f * detail;
            if (snow_ > 0.f && (snowGround(mat) || (nrm[2] > 0.5f && !foliage(mat)))) {
                // Fresh snow: 0.9, and only a 3 % ripple of what was underneath.
                // The ground's own clutter (tufts, stones, kerbs) is buried, on
                // every face: what is left showing is trees, walls and roofs' edges.
                const float snowAlb = 0.9f * (0.985f + 0.03f * detail);
                alb += snow_ * (snowAlb - alb);
                buried = snowGround(mat);
                // Snow lies smooth over the ground's 12.5 cm steps: lit as level.
                if (buried) { nrm[0] = nrm[1] = 0.f; nrm[2] = 1.f; }
            }
        }
        // Sun and shadow.
        const float cosI = std::max(0.f, nrm[0] * sun[0] + nrm[1] * sun[1] + nrm[2] * sun[2]);
        // Under snow the clutter casts no shadow: the ray starts above it.
        const float lift = buried ? 0.6f : 0.f;
        const float sh = world.raycast(qx + nrm[0] * 0.03f, qy + nrm[1] * 0.03f, qz + nrm[2] * 0.03f + lift, sun[0],
                                       sun[1], sun[2], 15.f) < 15.f;
        return alb * (0.35f * (0.6f + 0.4f * nrm[2]) + (sh ? 0.f : 0.75f * cosI));
    };
    // Where the lens is, and how it is turned, dt after the render's instant.
    struct At { float o[3]; float R[9]; };
    auto at = [&](float dt) {
        At r;
        const geo::CamPose cp = geo::CamPose::fromAttitude(a.e + mv_[0] * dt, a.n + mv_[1] * dt, 1.f,
                                                           a.rollDeg + mr_[0] * dt, a.pitchDeg + mr_[1] * dt,
                                                           a.yawDeg + mr_[2] * dt);
        std::copy(cp.R, cp.R + 9, r.R);
        r.o[0] = a.e + mv_[0] * dt; r.o[1] = a.n + mv_[1] * dt; r.o[2] = a.u - 0.08f + mv_[2] * dt;   // the lens, under the airframe
        return r;
    };
    const At still = at(0.f);
    parallelRows(cam_.h, [&](int v) {
        float* row = rad.ptr<float>(v);
        // ROLLING SHUTTER: this row's instant; MOTION BLUR: two samples about it.
        const float tRow = real ? (float(v) / float(std::max(1, cam_.h - 1)) - 0.5f) * real_.readoutS : 0.f;
        const int ns = real && real_.exposureS > 0.f ? 2 : 1;
        At poses[2];
        for (int k = 0; k < ns; ++k)
            poses[k] = real ? at(tRow + (ns == 2 ? (k == 0 ? -0.25f : 0.25f) * real_.exposureS : 0.f)) : still;
        for (int u = 0; u < cam_.w; ++u) {
            const float x = (u - cam_.cx) / cam_.fx, y = (v - cam_.cy) / cam_.fy;
            float sum = 0.f;
            for (int k = 0; k < ns; ++k) {
                const float* R = poses[k].R;
                float d[3] = {R[0] * x + R[1] * y + R[2], R[3] * x + R[4] * y + R[5], R[6] * x + R[7] * y + R[8]};
                const float l = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
                for (float& kk : d) kk /= l;
                sum += shade(poses[k].o[0], poses[k].o[1], poses[k].o[2], d);
            }
            row[u] = sum / float(ns);
        }
    });
    prev_ = grey_;
    grey_ = kgeo::exposeFrame(rad, cam_, seed);
}

void DownCam::blind(unsigned seed) {
    std::mt19937 rng(seed * 2654435761u + 17u);
    std::normal_distribution<float> N(0.f, 3.f);
    cv::Mat g(cam_.h, cam_.w, CV_8U);
    for (int v = 0; v < cam_.h; ++v)
        for (int u = 0; u < cam_.w; ++u) g.at<uint8_t>(v, u) = uint8_t(std::clamp(std::lround(140.f + N(rng)), 0L, 255L));
    grey_ = g;
}

void DownCam::track() {
    if (grey_.empty()) return;
    if (!prev_.empty() && !tracks_.empty()) {
        std::vector<cv::Point2f> p0, p1, pb;
        for (const Track& t : tracks_) p0.push_back(t.pts.back());
        std::vector<uchar> st, sb;
        std::vector<float> err;
        cv::calcOpticalFlowPyrLK(prev_, grey_, p0, p1, st, err, cv::Size(21, 21), 3);
        cv::calcOpticalFlowPyrLK(grey_, prev_, p1, pb, sb, err, cv::Size(21, 21), 3);
        std::vector<Track> keep;
        for (size_t i = 0; i < tracks_.size(); ++i) {
            if (!st[i] || !sb[i] || cv::norm(pb[i] - p0[i]) > 1.0) continue;   // forward-backward
            if (p1[i].x < 2 || p1[i].y < 2 || p1[i].x > grey_.cols - 3 || p1[i].y > grey_.rows - 3) continue;
            Track t = tracks_[i];
            t.pts.push_back(p1[i]);
            if (t.pts.size() > 12) t.pts.pop_front();
            keep.push_back(t);
        }
        tracks_.swap(keep);
    } else {
        tracks_.clear();
    }
    if (tracks_.size() < 150) {
        cv::Mat mask(grey_.size(), CV_8U, cv::Scalar(255));
        for (const Track& t : tracks_) cv::circle(mask, t.pts.back(), 10, cv::Scalar(0), -1);
        std::vector<cv::Point2f> fresh;
        cv::goodFeaturesToTrack(grey_, fresh, int(200 - tracks_.size()), 0.01, 10, mask);
        for (const cv::Point2f& p : fresh) { Track t; t.pts.push_back(p); tracks_.push_back(t); }
    }
}

void DownCam::findPad() {
    dets_ = fid::detect(grey_, pad_);
    fix_ = fid::padFix(dets_, pad_, cam_.fx);
}

int DownCam::tracked() const {
    int n = 0;
    for (const Track& t : tracks_) n += t.pts.size() >= 2;
    return n;
}

float DownCam::angleX() const { return float(std::atan((fix_.centre.x - cam_.cx) / cam_.fx)); }
float DownCam::angleY() const { return float(std::atan((fix_.centre.y - cam_.cy) / cam_.fy)); }

bool DownCam::aircraftFromPad(const sim::CamPose& a, float heightM, double& e, double& n) const {
    if (!fix_.ok || heightM <= 0.05f) return false;
    // The ray to the pad's centre in the camera (= body, image top = nose),
    // into the world by the attitude, down to the pad's plane.
    const geo::CamPose cp = geo::CamPose::fromAttitude(0, 0, 1.f, a.rollDeg, a.pitchDeg, a.yawDeg);
    const float x = (fix_.centre.x - cam_.cx) / cam_.fx, y = (fix_.centre.y - cam_.cy) / cam_.fy;
    const float* R = cp.R;
    const double d[3] = {R[0] * x + R[1] * y + R[2], R[3] * x + R[4] * y + R[5], R[6] * x + R[7] * y + R[8]};
    if (d[2] > -1e-3) return false;
    const double t = heightM / -d[2];
    e = -t * d[0];      // the aircraft relative to the pad: the negative of the ray
    n = -t * d[1];
    return true;
}

cv::Mat DownCam::annotated() const {
    cv::Mat c;
    if (grey_.empty()) return cv::Mat(cam_.h, cam_.w, CV_8UC3, cv::Scalar(30, 30, 30));
    cv::cvtColor(grey_, c, cv::COLOR_GRAY2BGR);
    const cv::Scalar yel(0, 230, 255);
    for (const Track& t : tracks_) {
        if (t.pts.size() < 2) continue;
        for (size_t i = 1; i < t.pts.size(); ++i) cv::line(c, t.pts[i - 1], t.pts[i], yel, 1, cv::LINE_AA);
        cv::circle(c, t.pts.back(), 2, yel, -1, cv::LINE_AA);
    }
    for (const fid::Detection& d : dets_)
        for (int i = 0; i < 4; ++i)
            cv::line(c, d.corners[i], d.corners[(i + 1) % 4], d.id == 0 ? cv::Scalar(60, 220, 60) : cv::Scalar(0, 160, 255),
                     2, cv::LINE_AA);
    if (fix_.ok) {
        cv::drawMarker(c, fix_.centre, cv::Scalar(255, 60, 255), cv::MARKER_CROSS, 26, 2, cv::LINE_AA);
        cv::line(c, {cam_.w / 2, cam_.h / 2}, fix_.centre, cv::Scalar(255, 60, 255), 1, cv::LINE_AA);
    }
    cv::drawMarker(c, {cam_.w / 2, cam_.h / 2}, cv::Scalar(255, 255, 255), cv::MARKER_TILTED_CROSS, 10, 1);
    return c;
}

// ---------------------------------------------------------------------------
// THE DOCK FROM ABOVE
// ---------------------------------------------------------------------------
cv::Mat dockPanel(int S, const DockMarks& m) {
    cv::Mat im(S, S, CV_8UC3, cv::Scalar(34, 40, 36));
    const double scale = S / 4.0;
    auto P = [&](double x, double y) { return cv::Point(int(S / 2 + x * scale), int(S / 2 - y * scale)); };
    const double a = m.halfM, w = m.wallM;
    cv::rectangle(im, P(-(a + w), a + w), P(a + w, -(a + w)), cv::Scalar(120, 120, 120), cv::FILLED);
    cv::rectangle(im, P(-a, a), P(a, -a), cv::Scalar(55, 55, 55), cv::FILLED);
    static cv::Mat padImg;
    const fid::PadLayout pad = fid::defaultPad();
    const int pp = int(pad.padM * scale);
    if (padImg.cols != pp) {
        cv::Mat g = fid::drawPad(pad, pp);
        cv::cvtColor(g, padImg, cv::COLOR_GRAY2BGR);
    }
    const cv::Point tl = P(-0.5 * pad.padM, 0.5 * pad.padM);
    if (tl.x >= 0 && tl.y >= 0 && tl.x + pp <= S && tl.y + pp <= S) padImg.copyTo(im(cv::Rect(tl.x, tl.y, pp, pp)));
    // The truth: the airframe and its rotors' reach.
    const cv::Point tp = P(m.trueE, m.trueN);
    cv::circle(im, tp, int(m.rotorR * scale), cv::Scalar(255, 200, 80), 2, cv::LINE_AA);
    cv::circle(im, tp, 3, cv::Scalar(255, 200, 80), -1, cv::LINE_AA);
    if (m.gnssOk) cv::drawMarker(im, P(m.gnssE, m.gnssN), cv::Scalar(0, 150, 255), cv::MARKER_DIAMOND, 14, 2, cv::LINE_AA);
    if (m.camOk) cv::drawMarker(im, P(m.camE, m.camN), cv::Scalar(255, 60, 255), cv::MARKER_CROSS, 18, 2, cv::LINE_AA);
    auto txt = [&](const std::string& s, int y, cv::Scalar col, double k = 0.45) {
        cv::putText(im, s, {8, y}, cv::FONT_HERSHEY_SIMPLEX, k, col, 1, cv::LINE_AA);
    };
    txt("DOCK  positioning (box frame, 4 m)", 18, cv::Scalar(235, 235, 235), 0.5);
    char b[128];
    std::snprintf(b, sizeof b, "truth: %.2f m from centre, %.1f m up", std::hypot(m.trueE, m.trueN), double(m.height));
    txt(b, S - 48, cv::Scalar(255, 200, 80));
    if (m.camOk) std::snprintf(b, sizeof b, "camera fix: %.2f m E, %.2f m N", m.camE, m.camN);
    else std::snprintf(b, sizeof b, "camera fix: no marker in view");
    txt(b, S - 30, cv::Scalar(255, 60, 255));
    if (m.gnssOk) std::snprintf(b, sizeof b, "%s: %.2f m from centre", m.fcLabel.c_str(), std::hypot(m.gnssE, m.gnssN));
    else std::snprintf(b, sizeof b, "GNSS: -");
    txt(b, S - 12, cv::Scalar(0, 150, 255));
    if (!m.status.empty()) txt(m.status, 38, cv::Scalar(120, 255, 120));
    return im;
}

// ---------------------------------------------------------------------------
// THE FILE
// ---------------------------------------------------------------------------
bool Video::open(const std::string& path, double fps, cv::Size size) {
    target_ = path;
    const bool mp4 = path.size() > 4 && path.substr(path.size() - 4) == ".mp4";
    avi_ = mp4 ? path.substr(0, path.size() - 4) + ".avi" : path;
    auto* w = new cv::VideoWriter(avi_, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps, size);
    if (!w->isOpened()) { delete w; return false; }
    writer_ = w;
    size_ = size;
    open_ = true;
    return true;
}

void Video::add(const cv::Mat& f) {
    if (!open_) return;
    cv::Mat g = f;
    if (f.size() != size_) cv::resize(f, g, size_);
    static_cast<cv::VideoWriter*>(writer_)->write(g);
    ++frames_;
}

std::string Video::finish() {
    if (!open_) return "";
    static_cast<cv::VideoWriter*>(writer_)->release();
    delete static_cast<cv::VideoWriter*>(writer_);
    writer_ = nullptr;
    open_ = false;
    if (avi_ == target_) return avi_;
    // To MP4 (H.264, playable anywhere) if there is an ffmpeg; else the .avi.
    const std::string cmd = "ffmpeg -y -loglevel error -i \"" + avi_ + "\" -c:v libx264 -pix_fmt yuv420p -crf 22 \"" +
                            target_ + "\"";
    if (std::system(cmd.c_str()) == 0) {
        std::remove(avi_.c_str());
        return target_;
    }
    std::printf("[video] no ffmpeg to make %s: the video is %s\n", target_.c_str(), avi_.c_str());
    return avi_;
}

// ---------------------------------------------------------------------------
// THE TOWN TOUR
// ---------------------------------------------------------------------------
bool planTour(const kshow::FlightShow& f, float altM, float targetM, Tour& out, std::string& why) {
    const sim::VoxelWorld& w = f.world();
    const float z = f.floorZ() + altM;
    const cv::Point2f home(f.spawnE(), f.spawnN());
    // THE SLAB: a 0.5 m grid, a cell solid if any voxel under it lies within
    // 1.6 m of the flight height.
    const float g = 0.5f, c = w.cell();
    const int W = int(w.nx() * c / g), H = int(w.ny() * c / g);
    if (W < 8 || H < 8) { why = "the world is too small for a tour"; return false; }
    int z0, z1, dx_, dy_;
    w.worldToCell(w.ox(), w.oy(), z - 1.6f, dx_, dy_, z0);
    w.worldToCell(w.ox(), w.oy(), z + 1.6f, dx_, dy_, z1);
    const int per = std::max(1, int(std::lround(g / c)));
    cv::Mat freeImg(H, W, CV_8U, cv::Scalar(255));
    parallelRows(H, [&](int gy) {
        for (int gx = 0; gx < W; ++gx) {
            bool solid = gx == 0 || gy == 0 || gx == W - 1 || gy == H - 1;   // the world's edge
            for (int y = gy * per; y < (gy + 1) * per && !solid; ++y)
                for (int x = gx * per; x < (gx + 1) * per && !solid; ++x)
                    for (int zz = z0; zz <= z1; ++zz)
                        if (w.solid(x, y, zz)) { solid = true; break; }
            if (solid) freeImg.at<uchar>(gy, gx) = 0;
        }
    });
    cv::Mat dist;
    cv::distanceTransform(freeImg, dist, cv::DIST_L2, 5);
    dist *= g;                                                  // metres
    auto toCell = [&](cv::Point2f p) { return cv::Point(int((p.x - w.ox()) / g), int((p.y - w.oy()) / g)); };
    auto toWorld = [&](cv::Point q) { return cv::Point2f(w.ox() + (q.x + 0.5f) * g, w.oy() + (q.y + 0.5f) * g); };
    const float needM = 2.3f;
    const cv::Point hc = toCell(home);
    auto pass = [&](int x, int y) {
        if (x < 0 || y < 0 || x >= W || y >= H) return false;
        if (std::hypot(x - hc.x, y - hc.y) * g < 2.5f) return true;   // climbing out of / into the dock
        return dist.at<float>(y, x) >= needM;
    };
    // Dijkstra, weighted to keep to the middle of a street.
    auto dijkstra = [&](cv::Point src, std::vector<float>& D, std::vector<int>& par) {
        D.assign(size_t(W) * H, 1e30f);
        par.assign(size_t(W) * H, -1);
        using QE = std::pair<float, int>;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
        const int s0 = src.y * W + src.x;
        D[size_t(s0)] = 0; q.push({0.f, s0});
        static const int ddx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, ddy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
        while (!q.empty()) {
            const auto [d, i] = q.top(); q.pop();
            if (d > D[size_t(i)]) continue;
            const int x = i % W, y = i / W;
            for (int k = 0; k < 8; ++k) {
                const int nx = x + ddx[k], ny = y + ddy[k];
                if (!pass(nx, ny)) continue;
                const float cl = dist.at<float>(ny, nx);
                const float step = (k < 4 ? 1.f : 1.4142f) * g * (1.f + 1.5f * std::max(0.f, 5.f - cl) / 5.f);
                const int j = ny * W + nx;
                if (d + step < D[size_t(j)]) { D[size_t(j)] = d + step; par[size_t(j)] = i; q.push({d + step, j}); }
            }
        }
    };
    auto pathTo = [&](const std::vector<int>& par, int dst) {
        std::vector<cv::Point> p;
        for (int i = dst; i >= 0; i = par[size_t(i)]) p.push_back({i % W, i / W});
        std::reverse(p.begin(), p.end());
        return p;
    };
    // EXACT check of a straight segment: 2 m of 3D clearance (the dock's
    // own walls allowed close, as the patrol does).
    auto segClear = [&](cv::Point2f a, cv::Point2f b) {
        const float L = float(cv::norm(b - a));
        for (float s = 0.f; s <= L; s += 0.35f) {
            const cv::Point2f p = a + (b - a) * (s / std::max(L, 1e-3f));
            const float need = cv::norm(p - home) < 2.5f ? 0.f : 2.0f;
            if (f.clearance(p.x, p.y, z, 2.5f) < need) return false;
        }
        return true;
    };
    auto lineOk = [&](cv::Point a, cv::Point b) {
        const int n = std::max(std::abs(b.x - a.x), std::abs(b.y - a.y));
        for (int k = 0; k <= n; ++k) {
            const int x = a.x + (b.x - a.x) * k / std::max(n, 1), y = a.y + (b.y - a.y) * k / std::max(n, 1);
            if (!pass(x, y)) return false;
        }
        return true;
    };
    // A cell path as straight segments, each verified exactly.
    auto simplify = [&](const std::vector<cv::Point>& p, std::vector<cv::Point2f>& outPts) {
        size_t i = 0;
        while (i + 1 < p.size()) {
            size_t j = p.size() - 1;
            while (j > i + 1 && !(lineOk(p[i], p[j]) && segClear(toWorld(p[i]), toWorld(p[j])))) --j;
            if (!segClear(toWorld(p[i]), toWorld(p[j]))) return false;
            outPts.push_back(toWorld(p[j]));
            i = j;
        }
        return true;
    };
    std::vector<float> D0;
    std::vector<int> P0;
    dijkstra(hc, D0, P0);
    double bestScore = -1;
    for (float R : {0.16f, 0.2f, 0.24f, 0.28f, 0.33f}) {
        const float rad = R * targetM;
        // Far points, by the weighted distance, inside `rad`, in open space.
        auto pick = [&](const std::vector<const std::vector<float>*>& from) {
            int best = -1; float bv = -1;
            for (int i = 0; i < W * H; ++i) {
                const float d0 = D0[size_t(i)];
                if (d0 > 1e29f || d0 > rad) continue;
                if (dist.at<float>(i / W, i % W) < 3.f) continue;
                float m = 1e30f;
                for (const auto* Dk : from) m = std::min(m, (*Dk)[size_t(i)]);
                if (m > bv) { bv = m; best = i; }
            }
            return best;
        };
        const int A = pick({&D0});
        if (A < 0) continue;
        std::vector<float> DA, DB; std::vector<int> PA, PB;
        dijkstra({A % W, A / W}, DA, PA);
        const int B = pick({&D0, &DA});
        if (B < 0) continue;
        dijkstra({B % W, B / W}, DB, PB);
        const int C = pick({&D0, &DA, &DB});
        if (C < 0) continue;
        std::vector<float> DC; std::vector<int> PC;
        dijkstra({C % W, C / W}, DC, PC);
        // home -> A -> B -> C -> home, or with B and C swapped: the shorter.
        const float l1 = D0[size_t(A)] + DA[size_t(B)] + DB[size_t(C)] + DC[size_t(hc.y * W + hc.x)];
        const float l2 = D0[size_t(A)] + DA[size_t(C)] + DC[size_t(B)] + DB[size_t(hc.y * W + hc.x)];
        std::vector<std::vector<cv::Point>> legs;
        if (l1 <= l2) legs = {pathTo(P0, A), pathTo(PA, B), pathTo(PB, C), pathTo(PC, hc.y * W + hc.x)};
        else legs = {pathTo(P0, A), pathTo(PA, C), pathTo(PC, B), pathTo(PB, hc.y * W + hc.x)};
        std::vector<cv::Point2f> pts;
        bool ok = true;
        for (const auto& leg : legs) ok = ok && simplify(leg, pts);
        if (!ok || pts.empty()) continue;
        pts.back() = home;
        float L = 0.f;
        cv::Point2f prev = home;
        for (const cv::Point2f& p : pts) { L += float(cv::norm(p - prev)); prev = p; }
        // Closest to the target length, and not over it by more than 30 %.
        const double score = L > 1.3f * targetM ? -1.0 : 1.0 / (1.0 + std::fabs(L - targetM));
        if (score > bestScore) {
            bestScore = score;
            out.wps.assign(pts.begin(), pts.end() - 1);   // the last is home
            out.lengthM = L;
        }
    }
    if (bestScore < 0) { why = "no loop through the town keeps 2 m from everything at this height"; return false; }
    // THE CROSSING: the longest segment away from the dock.
    out.haveCross = false;
    {
        float bestL = 0.f;
        cv::Point2f prev = home;
        for (size_t k = 0; k < out.wps.size(); ++k) {
            const cv::Point2f a = prev, b = out.wps[k];
            prev = b;
            const float L = float(cv::norm(b - a));
            if (k == 0 || L < 12.f || L <= bestL) continue;
            const cv::Point2f dir = (b - a) / L, nrm(-dir.y, dir.x);
            const cv::Point2f P = a + (b - a) * 0.55f;
            for (float side : {1.f, -1.f}) {
                const cv::Point2f S = P + nrm * (5.f * side);
                bool room = true;
                for (float t = 0.f; t <= 5.f && room; t += 0.25f) {
                    const cv::Point2f q = P + nrm * (t * side);
                    if (f.clearance(q.x, q.y, z, 1.f) < 0.8f) room = false;
                }
                if (room) { bestL = L; out.haveCross = true; out.crossAt = P; out.crossFrom = S; break; }
            }
        }
    }
    // THE SCRIPT.
    float far = 0.f;
    for (const cv::Point2f& p : out.wps) far = std::max(far, float(cv::norm(p - home)));
    char head[200];
    std::snprintf(head, sizeof head,
                  "mission \"dock: a tour of the town\"\nfence %.0f m\ntimeout 20 min\nlet home = here\nnav direct\n",
                  double(far + 15.f));
    // Out of the box: face the dock's heading and hold, so the camera takes in
    // what is round the dock -- the landmark is learned here (kvid::Landmark).
    std::string s = std::string(head) + "yaw to 0\nhold 2 s\n";
    for (const cv::Point2f& p : out.wps) {
        const float dx = p.x - home.x, dy = p.y - home.y;
        char line[200];
        std::snprintf(line, sizeof line, "goto home + (%s %.1f, %s %.1f) height %.1f m radius 1.5 m\n",
                      dx >= 0 ? "east" : "west", std::fabs(dx), dy >= 0 ? "north" : "south", std::fabs(dy),
                      double(altM));
        s += line;
    }
    char tail[120];
    // Over the box: turn to the DOCK'S HEADING (nose north, the contacts on
    // the south side) and hold there 3 s -- which also faces the landmark the
    // aircraft learned at liftoff, if it is still there to be found.
    std::snprintf(tail, sizeof tail, "goto home height %.1f m radius 0.6 m\nyaw to 0\nhold 3 s\nland\n", double(altM));
    out.kms = s + tail;
    return true;
}

// ---------------------------------------------------------------------------
// THE WOODS AND THE TOWN
// ---------------------------------------------------------------------------
// The squared distance transform along one line (Felzenszwalb & Huttenlocher).
static void edtLine(float* f, int n, ptrdiff_t st, std::vector<float>& d, std::vector<int>& v, std::vector<float>& z) {
    auto F = [&](int i) { return f[ptrdiff_t(i) * st]; };
    int k = 0;
    v[0] = 0; z[0] = -1e20f; z[1] = 1e20f;
    for (int q = 1; q < n; ++q) {
        float s = 0;
        for (;;) {
            s = ((F(q) + float(q) * float(q)) - (F(v[size_t(k)]) + float(v[size_t(k)]) * float(v[size_t(k)]))) /
                (2.f * float(q - v[size_t(k)]));
            if (s > z[size_t(k)] || k == 0) break;
            --k;
        }
        if (s <= z[size_t(k)]) { v[size_t(k)] = q; z[size_t(k)] = -1e20f; z[size_t(k) + 1] = 1e20f; continue; }
        ++k;
        v[size_t(k)] = q; z[size_t(k)] = s; z[size_t(k) + 1] = 1e20f;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[size_t(k) + 1] < float(q)) ++k;
        d[size_t(q)] = float(q - v[size_t(k)]) * float(q - v[size_t(k)]) + F(v[size_t(k)]);
    }
    for (int q = 0; q < n; ++q) f[ptrdiff_t(q) * st] = d[size_t(q)];
}

bool planWoodsTour(const kshow::FlightShow& f, float maxM, Tour& out, float& woodM, float& altM, std::string& why,
                   float roomWood, float roomTown) {
    const sim::VoxelWorld& w = f.world();
    const cv::Point2f home(f.spawnE(), f.spawnN());
    const float g = 0.25f, c = w.cell(), half = 140.f;
    const int N = int(2 * half / g), per = std::max(1, int(std::lround(g / c)));
    int cx0, cy0, tmp;
    w.worldToCell(home.x - half + 0.5f * c, home.y - half + 0.5f * c, f.floorZ(), cx0, cy0, tmp);
    const cv::Point2f org(w.ox() + cx0 * c, w.oy() + cy0 * c);
    auto toWorld = [&](cv::Point q) { return cv::Point2f(org.x + (q.x + 0.5f) * g, org.y + (q.y + 0.5f) * g); };
    const cv::Point hc(int((home.x - org.x) / g), int((home.y - org.y) / g));
    auto leafy = [](uint8_t m) { return m == sim::M_LEAF || m == sim::M_LEAF2 || m == sim::M_CONIFER; };
    auto built = [](uint8_t m) { return m >= sim::M_BRICK && m <= sim::M_ROOF2; };
    auto cellZ = [&](float z) { int a, b, k; w.worldToCell(home.x, home.y, z, a, b, k); return k; };

    // WHERE IS WOOD: columns with a canopy over 5 m, more than a third of
    // those within 6 m. WHERE IS TOWN: a house within 12 m.
    cv::Mat canopy(N, N, CV_32F, cv::Scalar(0)), house(N, N, CV_32F, cv::Scalar(0));
    {
        const int k0 = cellZ(f.floorZ() + 5.f), k1 = cellZ(f.floorZ() + 24.f), kb = cellZ(f.floorZ() + 2.5f);
        parallelRows(N, [&](int y) {
            for (int x = 0; x < N; ++x) {
                const int i = cx0 + x * per, j = cy0 + y * per;
                if (i < 0 || j < 0 || i >= w.nx() || j >= w.ny()) continue;
                for (int k = k0; k <= k1; k += 2)
                    if (leafy(w.matAt(i, j, k))) { canopy.at<float>(y, x) = 1.f; break; }
                if (built(w.matAt(i, j, kb))) house.at<float>(y, x) = 1.f;
            }
        });
    }
    cv::Mat share, near;
    cv::blur(canopy, share, {49, 49});
    cv::blur(house, near, {97, 97});
    const cv::Mat town = near > 0.01f;
    cv::Mat wood = (share > 0.35f) & ~town;
    // IN the wood: 7 m or more from where it opens up. Its edge is flown
    // beside, not through: the first film's route scored 61 m "of wood" and
    // had the open field on its right the whole way.
    cv::Mat inside;
    cv::distanceTransform(wood, inside, cv::DIST_L2, 5);
    inside *= g;
    cv::Mat deep = inside >= 7.f;

    // THE ROOM ROUND EVERY POINT, in 3D, from 1.5 m under the lowest height to
    // 1.5 m over the highest: a height at a time is a slice of it.
    const float lowM = 2.f, highM = 5.f;
    const float zb = f.floorZ() + lowM - 1.75f;
    const int Z = int((highM - lowM + 3.5f) / g);
    std::vector<float> room(size_t(N) * size_t(N) * size_t(Z), 1e9f);
    parallelRows(N, [&](int y) {
        for (int x = 0; x < N; ++x) {
            const int i0 = cx0 + x * per, j0 = cy0 + y * per;
            const bool out0 = i0 < 0 || j0 < 0 || i0 + per >= w.nx() || j0 + per >= w.ny();
            for (int k = 0; k < Z; ++k) {
                const int kz = cellZ(zb + float(k) * g + 0.5f * c);
                bool solid = out0;
                for (int a = 0; a < per * per * per && !solid; ++a)
                    solid = w.solid(i0 + a % per, j0 + (a / per) % per, kz + a / (per * per));
                if (solid) room[(size_t(k) * size_t(N) + size_t(y)) * size_t(N) + size_t(x)] = 0.f;
            }
        }
    });
    parallelRows(Z, [&](int k) {
        std::vector<float> d(size_t(N) + 1), q(size_t(N) + 2);
        std::vector<int> v(size_t(N) + 1);
        float* s = &room[size_t(k) * size_t(N) * size_t(N)];
        for (int y = 0; y < N; ++y) edtLine(s + ptrdiff_t(y) * N, N, 1, d, v, q);
        for (int x = 0; x < N; ++x) edtLine(s + x, N, N, d, v, q);
    });
    parallelRows(N, [&](int y) {
        std::vector<float> d(size_t(Z) + 1), q(size_t(Z) + 2);
        std::vector<int> v(size_t(Z) + 1);
        for (int x = 0; x < N; ++x) edtLine(&room[size_t(y) * size_t(N) + size_t(x)], Z, ptrdiff_t(N) * N, d, v, q);
    });

    struct Best { double score = -1; std::vector<cv::Point2f> pts; std::vector<uchar> inWood; float len = 0, wood = 0, alt = 0; } best;
    size_t tried = 0;
    for (float alt = lowM; alt <= highM + 1e-3f; alt += 0.25f) {
        const float z = f.floorZ() + alt;
        cv::Mat dist(N, N, CV_32F);
        const float* slice = &room[size_t(std::lround((z - zb) / g - 0.5f)) * size_t(N) * size_t(N)];
        parallelRows(N, [&](int y) {
            // Half a cell less: the distance is between cells' centres.
            for (int x = 0; x < N; ++x) dist.at<float>(y, x) = std::max(0.f, std::sqrt(slice[size_t(y) * size_t(N) + size_t(x)]) * g - 0.5f * g);
        });
        auto need = [&](int x, int y) { return wood.at<uchar>(y, x) ? roomWood : roomTown; };
        auto pass = [&](int x, int y) {
            if (x < 0 || y < 0 || x >= N || y >= N) return false;
            if (std::hypot(x - hc.x, y - hc.y) * g < 2.5f) return true;      // out of / into the dock
            return dist.at<float>(y, x) >= need(x, y);
        };
        // `open`: what a metre outside the wood costs against one inside it.
        // `used`: where the way in went (so the way out is another, if there is one).
        cv::Mat used(N, N, CV_8U, cv::Scalar(0));
        auto dijkstra = [&](cv::Point src, float open, std::vector<float>& D, std::vector<int>& par) {
            D.assign(size_t(N) * N, 1e30f);
            par.assign(size_t(N) * N, -1);
            using QE = std::pair<float, int>;
            std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
            const int s0 = src.y * N + src.x;
            D[size_t(s0)] = 0; q.push({0.f, s0});
            static const int ddx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, ddy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
            while (!q.empty()) {
                const auto [d, i] = q.top(); q.pop();
                if (d > D[size_t(i)]) continue;
                const int x = i % N, y = i / N;
                for (int k = 0; k < 8; ++k) {
                    const int nx = x + ddx[k], ny = y + ddy[k];
                    if (!pass(nx, ny)) continue;
                    const bool in = wood.at<uchar>(ny, nx) != 0;
                    const float room = in ? 2.f : 4.f, cl = dist.at<float>(ny, nx);
                    // The wood's edge costs half what open ground does.
                    const float step = (k < 4 ? 1.f : 1.4142f) * g * (deep.at<uchar>(ny, nx) ? 1.f : in ? std::max(1.f, 0.5f * open) : open) *
                                       (used.at<uchar>(ny, nx) ? 3.f : 1.f) *
                                       (1.f + 1.5f * std::max(0.f, room - cl) / room);
                    const int j = ny * N + nx;
                    if (d + step < D[size_t(j)]) { D[size_t(j)] = d + step; par[size_t(j)] = i; q.push({d + step, j}); }
                }
            }
        };
        auto pathTo = [&](const std::vector<int>& par, int dst) {
            std::vector<cv::Point> p;
            for (int i = dst; i >= 0; i = par[size_t(i)]) p.push_back({i % N, i / N});
            std::reverse(p.begin(), p.end());
            return p;
        };
        auto lengths = [&](const std::vector<cv::Point>& p, float& in) {
            float L = 0; in = 0;
            for (size_t k = 1; k < p.size(); ++k) {
                const float s = float(cv::norm(p[k] - p[k - 1])) * g;
                L += s;
                if (deep.at<uchar>(p[k])) in += s;
            }
            return L;
        };
        auto segClear = [&](cv::Point2f a, cv::Point2f b) {
            const float L = float(cv::norm(b - a));
            for (float s = 0.f; s <= L; s += 0.2f) {
                const cv::Point2f p = a + (b - a) * (s / std::max(L, 1e-3f));
                if (cv::norm(p - home) < 2.5f) continue;
                const cv::Point q(int((p.x - org.x) / g), int((p.y - org.y) / g));
                if (!pass(q.x, q.y) || f.clearance(p.x, p.y, z, 4.f) < need(q.x, q.y) - 0.15f) return false;
            }
            return true;
        };
        auto simplify = [&](const std::vector<cv::Point>& p, std::vector<cv::Point2f>& o) {
            size_t i = 0;
            while (i + 1 < p.size()) {
                size_t j = std::min(p.size() - 1, i + size_t(30.f / g));
                while (j > i + 1 && !segClear(toWorld(p[i]), toWorld(p[j]))) j -= std::max<size_t>(1, (j - i) / 12);
                if (!segClear(toWorld(p[i]), toWorld(p[j]))) return false;
                o.push_back(toWorld(p[j]));
                i = j;
            }
            return true;
        };
        // IN: to the places deepest in the wood it can reach. OUT: from there to
        // the town, by another way where there is one. HOME: by the streets and
        // the road.
        std::vector<float> Dw, Dh;
        std::vector<int> Pw, Ph;
        dijkstra(hc, 8.f, Dw, Pw);
        dijkstra(hc, 1.f, Dh, Ph);
        struct Cand { double score; int i; };
        std::vector<Cand> cands, far;
        for (int y = 4; y < N - 4; y += 4)
            for (int x = 4; x < N - 4; x += 4) {
                const int i = y * N + x;
                if (Dw[size_t(i)] > 1e29f || !deep.at<uchar>(y, x)) continue;
                cands.push_back({double(inside.at<float>(y, x)), i});
            }
        std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.score > b.score; });
        for (const Cand& k : cands) {           // not four neighbours of one place
            bool apart = true;
            for (const Cand& o : far) apart = apart && std::hypot(k.i % N - o.i % N, k.i / N - o.i / N) * g >= 12.0;
            if (apart) far.push_back(k);
            if (far.size() == 4) break;
        }
        tried += far.size();
        for (const Cand& k : far) {
            const std::vector<cv::Point> in = pathTo(Pw, k.i);
            used.setTo(0);
            for (const cv::Point& q : in) cv::circle(used, q, int(3.f / g), cv::Scalar(255), -1);
            cv::circle(used, cv::Point(k.i % N, k.i / N), int(4.f / g), cv::Scalar(0), -1);
            std::vector<float> Dd, Da;
            std::vector<int> Pd, Pa;
            dijkstra({k.i % N, k.i / N}, 2.f, Dd, Pd);
            used.setTo(0);
            // Where it comes out in the town: the least way, 3 m of room there.
            int A = -1; float av = 1e30f;
            for (int y = 8; y < N - 8; y += 4)
                for (int x = 8; x < N - 8; x += 4) {
                    const int i = y * N + x;
                    if (town.at<uchar>(y, x) && dist.at<float>(y, x) >= std::max(3.f, roomTown) && Dh[size_t(i)] < 1e29f && Dd[size_t(i)] < av) { av = Dd[size_t(i)]; A = i; }
                }
            if (A < 0) continue;
            float w1 = 0, w2 = 0;
            const float L1 = lengths(in, w1) + lengths(pathTo(Pd, A), w2);
            dijkstra({A % N, A / N}, 1.f, Da, Pa);
            // The far corner of the loop through the town: the point farthest
            // from both ends that the length still allows.
            int B = -1; float bv = -1;
            for (int y = 8; y < N - 8; y += 8)
                for (int x = 8; x < N - 8; x += 8) {
                    const int i = y * N + x;
                    if (!town.at<uchar>(y, x) || dist.at<float>(y, x) < std::max(3.f, roomTown) || Da[size_t(i)] > 1e29f) continue;
                    if (L1 + Da[size_t(i)] + Dh[size_t(i)] > maxM) continue;
                    const float v = std::min(Da[size_t(i)], Dh[size_t(i)]);
                    if (v > bv) { bv = v; B = i; }
                }
            if (B < 0) continue;
            std::vector<cv::Point> back = pathTo(Ph, B);
            std::reverse(back.begin(), back.end());
            std::vector<cv::Point2f> pts;
            if (!simplify(in, pts) || !simplify(pathTo(Pd, A), pts) || !simplify(pathTo(Pa, B), pts) || !simplify(back, pts)) continue;
            pts.back() = home;
            Best b;
            cv::Point2f prev = home;
            for (const cv::Point2f& p : pts) {
                const cv::Point q(int((p.x - org.x) / g), int((p.y - org.y) / g));
                const float s = float(cv::norm(p - prev));
                const cv::Point2f mid = (p + prev) * 0.5f;
                const cv::Point qm(int((mid.x - org.x) / g), int((mid.y - org.y) / g));
                for (float t = 0.125f; t < s; t += 0.25f) {
                    const cv::Point2f m = prev + (p - prev) * (t / s);
                    if (deep.at<uchar>(int((m.y - org.y) / g), int((m.x - org.x) / g))) b.wood += 0.25f;
                }
                b.inWood.push_back(wood.at<uchar>(q) || wood.at<uchar>(qm));
                b.len += s;
                prev = p;
            }
            b.pts = pts; b.alt = alt;
            b.score = double(b.wood) - 0.5 * double(pts.size());    // wood to fly through, but not a turn every metre
            if (b.score > best.score) best = b;
        }
    }
    if (best.score < 0) {
        why = tried ? "no loop from the dock through the wood to the town and back could be cut into clear straights"
                    : "no way into the wood keeps that far from the trees";
        return false;
    }
    out.wps.assign(best.pts.begin(), best.pts.end() - 1);
    out.lengthM = best.len;
    out.haveCross = false;
    woodM = best.wood;
    altM = best.alt;
    float far = 0.f;
    for (const cv::Point2f& p : out.wps) far = std::max(far, float(cv::norm(p - home)));
    char b[220];
    std::snprintf(b, sizeof b, "mission \"dock: the woods and the town\"\nfence %.0f m\ntimeout 30 min\nlet home = here\n"
                               "nav direct\nyaw to 0\nhold 2 s\n", double(far + 15.f));
    std::string s = b;
    for (size_t k = 0; k < out.wps.size(); ++k) {
        const float dx = out.wps[k].x - home.x, dy = out.wps[k].y - home.y;
        std::snprintf(b, sizeof b, "goto home + (%s %.1f, %s %.1f) height %.1f m radius %.1f m\n",
                      dx >= 0 ? "east" : "west", std::fabs(dx), dy >= 0 ? "north" : "south", std::fabs(dy),
                      double(altM), best.inWood[k] ? 0.6 : 1.2);
        s += b;
    }
    // HOME HIGHER, if the air over the last leg is clear all the way up: the
    // marker has to come into the downward camera's view although the estimate
    // is metres off by now. From 2.2 m it sees 1.8-2.6 m to each side, and the
    // first flight at that height was 2.2 m off: it found it, just.
    float homeM = altM;
    for (float up = altM + 0.25f; up <= 4.5f + 1e-3f; up += 0.25f) {
        bool clear = true;
        const cv::Point2f a = out.wps.back();
        const float L = float(cv::norm(home - a));
        for (float t = 0.f; t <= L && clear; t += 0.35f) {
            const cv::Point2f q = a + (home - a) * (t / std::max(L, 1e-3f));
            clear = f.clearance(q.x, q.y, f.floorZ() + up, 2.f) >= 1.85f;
        }
        if (!clear) break;
        homeM = up;
    }
    std::snprintf(b, sizeof b, "goto home height %.1f m radius 0.6 m\nyaw to 0\nhold 3 s\nland\n", double(homeM));
    out.kms = s + b;
    return true;
}

// ---------------------------------------------------------------------------
// THE INTRUDER
// ---------------------------------------------------------------------------
void Intruder::setup(cv::Point2f at, cv::Point2f from, float z, float triggerM, float hoverS) {
    set_ = true; phase_ = WAIT;
    at_ = at; from_ = from; z_ = z; triggerM_ = triggerM; hoverS_ = hoverS;
    pos_ = {from.x, from.y, z};
}

const char* Intruder::phaseName() const {
    switch (phase_) {
        case WAIT: return "waiting";
        case IN: return "flying into the track";
        case HOVER: return "hovering in the track";
        case OUT: return "leaving";
        default: return "gone";
    }
}

void Intruder::stamp(sim::VoxelWorld& w, bool on) {
    if (!on) {
        for (const Cell& k : cells_) w.set(k.x, k.y, k.z, false);
        cells_.clear();
        return;
    }
    const float c = w.cell();
    auto put = [&](float de, float dn, float du, uint8_t mat) {
        int x, y, z;
        w.worldToCell(pos_.x + de, pos_.y + dn, pos_.z + du, x, y, z);
        if (!w.inBounds(x, y, z) || w.solid(x, y, z)) return;
        w.set(x, y, z, true);
        w.setMat(x, y, z, mat);
        w.setTex(x, y, z, 0.85f);
        cells_.push_back({x, y, z});
    };
    // Airframe: a body, four arms on the diagonals, a rotor disc on each.
    for (float a = -0.12f; a <= 0.12f; a += c) for (float b = -0.12f; b <= 0.12f; b += c) put(a, b, 0.f, sim::M_CAR_RED);
    for (int k = 0; k < 4; ++k) {
        const float sx = (k & 1) ? 1.f : -1.f, sy = (k & 2) ? 1.f : -1.f;
        for (float r = 0.f; r <= 0.34f; r += c * 0.7f) put(sx * r * 0.7071f, sy * r * 0.7071f, 0.f, sim::M_METAL);
        const float mx = sx * 0.34f * 0.7071f, my = sy * 0.34f * 0.7071f;
        for (float a = -0.16f; a <= 0.16f; a += c)
            for (float b = -0.16f; b <= 0.16f; b += c)
                if (a * a + b * b <= 0.16f * 0.16f) put(mx + a, my + b, c, sim::M_CAR_DARK);
    }
    // The parcel, slung 0.25 m under it: 0.4 m on a side.
    for (float a = -0.2f; a <= 0.2f; a += c)
        for (float b = -0.2f; b <= 0.2f; b += c)
            for (float u = -0.65f; u <= -0.25f; u += c) put(a, b, u, sim::M_WOOD);
}

bool Intruder::update(sim::VoxelWorld& w, double t, const sim::CamPose& a) {
    if (!set_ || phase_ == GONE) return false;
    if (phase_ == WAIT) {
        // Short of the crossing point and within reach of it.
        const cv::Point2f to = at_ - cv::Point2f(a.e, a.n);
        if (cv::norm(to) > triggerM_) return false;
        phase_ = IN; t0_ = t;
    }
    const float L = float(cv::norm(at_ - from_));
    const double tin = L / speed_;
    cv::Point2f p;
    if (phase_ == IN) {
        const double k = std::min(1.0, (t - t0_) / tin);
        p = from_ + (at_ - from_) * float(k);
        if (k >= 1.0) { phase_ = HOVER; t0_ = t; }
    } else if (phase_ == HOVER) {
        p = at_;
        if (t - t0_ >= hoverS_) { phase_ = OUT; t0_ = t; }
    } else {
        const double k = std::min(1.0, (t - t0_) / tin);
        p = at_ + (from_ - at_) * float(k);
        if (k >= 1.0) { stamp(w, false); phase_ = GONE; return false; }
    }
    stamp(w, false);
    pos_ = {p.x, p.y, z_ + 0.03f * float(std::sin(t * 5.0))};
    stamp(w, true);
    return true;
}

// ---------------------------------------------------------------------------
// VIO ON THE DOWNWARD CAMERA
// ---------------------------------------------------------------------------
namespace {
// A camera with optical axis `zA` and image-right `xA` (ENU unit vectors) as a
// CamPose in navcore's Euler convention (depth_camera.cpp camToWorld; the
// same construction as nav-sim/test/downvio_sweep.cpp). Straight down is a
// gimbal lock: there roll is 0 and yaw takes it.
sim::CamPose camPoseOf(double e, double n, double u, const double zA[3], const double xA[3]) {
    sim::CamPose p;
    p.e = float(e); p.n = float(n); p.u = float(u);
    const double sp = std::max(-1.0, std::min(1.0, zA[2]));
    const double pitch = std::asin(sp), cp = std::cos(pitch);
    double yaw, roll;
    if (cp > 1e-6) {
        yaw = std::atan2(zA[0], zA[1]);
        const double sr = -xA[2] / cp;
        const double cr = xA[0] * std::cos(yaw) - xA[1] * std::sin(yaw);
        roll = std::atan2(sr, cr);
    } else {
        roll = 0.0;
        yaw = std::atan2(-xA[1], xA[0]);
    }
    p.yawDeg = float(yaw * 180 / kPi); p.pitchDeg = float(pitch * 180 / kPi); p.rollDeg = float(roll * 180 / kPi);
    return p;
}
// The downward camera's pose as navcore sees it, from the same rotation
// DownCam renders with (geo::CamPose::fromAttitude): columns 0 and 2 of R are
// image-right and the optical axis.
sim::CamPose downPose(const sim::CamPose& a, float rollDeg, float pitchDeg) {
    const geo::CamPose cp = geo::CamPose::fromAttitude(a.e, a.n, 1.f, rollDeg, pitchDeg, a.yawDeg);
    const double xA[3] = {cp.R[0], cp.R[3], cp.R[6]}, zA[3] = {cp.R[2], cp.R[5], cp.R[8]};
    return camPoseOf(a.e, a.n, a.u - 0.08, zA, xA);
}
}  // namespace

DownVio::~DownVio() {
    delete static_cast<sim::DepthVio*>(vio_);
    delete static_cast<sim::DepthCamera*>(cam_);
}

void DownVio::init(const DownCam& dc) {
    const geo::Pinhole& pin = dc.cam();
    sim::CamParams cp;
    cp.width = pin.w; cp.height = pin.h;
    cp.fxPx = pin.fx; cp.fyPx = pin.fy; cp.ppxPx = pin.cx; cp.ppyPx = pin.cy;
    cp.hfovDeg = float(2.0 * std::atan(0.5 * pin.w / pin.fx) * 180 / kPi);
    cp.maxRangeM = 80.f;
    delete static_cast<sim::DepthCamera*>(cam_);
    cam_ = new sim::DepthCamera(cp);
    sim::VioParams vp;
    // A downward lens sees the ground obliquely: 15 m was plenty at the dock
    // films' 3 m, and threw away every corner from 25 m up (kestrel sitl
    // --revisit: the VIO lost 27 m in its first 30). Low down nothing is that
    // far, so they are unchanged.
    vp.maxDepthM = 60.f;
    vp.maxJumpM = 1.0f;             // 10 Hz: up to ~4 m/s a frame
    delete static_cast<sim::DepthVio*>(vio_);
    auto* v = new sim::DepthVio;
    v->init(*static_cast<sim::DepthCamera*>(cam_), vp);
    vio_ = v;
    started_ = false;
}

double DownVio::rangeDown(const sim::CamPose& a, const sim::VoxelWorld& w) {
    // Along the body's down axis (the optical axis), from the lens, 1 % noise;
    // reported as the VERTICAL height it implies.
    const geo::CamPose cp = geo::CamPose::fromAttitude(a.e, a.n, 1.f, a.rollDeg, a.pitchDeg, a.yawDeg);
    float dx = cp.R[2], dy = cp.R[5], dz = cp.R[8];
    std::mt19937 rng(noise_ * 2246822519u + 7u);
    std::normal_distribution<double> N(0.0, 0.01);
    std::uniform_real_distribution<float> U(0.f, 1.f);
    if (sens_.on && sens_.beamHalfDeg > 0.f) {
        // THE BEAM IS A CONE: this reading lands somewhere in it.
        const float rr = std::sqrt(U(rng)) * sens_.beamHalfDeg * float(kPi) / 180.f, th = 6.2832f * U(rng);
        const float ux = cp.R[0], uy = cp.R[3], uz = cp.R[6], vx = cp.R[1], vy = cp.R[4], vz = cp.R[7];
        dx += std::tan(rr) * (std::cos(th) * ux + std::sin(th) * vx);
        dy += std::tan(rr) * (std::cos(th) * uy + std::sin(th) * vy);
        dz += std::tan(rr) * (std::cos(th) * uz + std::sin(th) * vz);
        const float l = std::sqrt(dx * dx + dy * dy + dz * dz);
        dx /= l; dy /= l; dz /= l;
    }
    // 100 m, a lidar-class rangefinder: --revisit flies at 40 m (low down the
    // reading is the same).
    const float r = w.raycast(a.e, a.n, a.u - 0.08f, dx, dy, dz, 100.f);
    rfOk_ = r < 99.9f;
    if (sens_.on && rfOk_ && sens_.dropouts) {
        int cx, cy, cz;
        w.worldToCell(a.e + (r + 0.02f) * dx, a.n + (r + 0.02f) * dy, a.u - 0.08f + (r + 0.02f) * dz, cx, cy, cz);
        const uint8_t m = w.matAt(cx, cy, cz);
        if ((m == sim::M_WATER && U(rng) < 0.85f) || (m == sim::M_GLASS && U(rng) < 0.5f)) rfOk_ = false;
    }
    if (!rfOk_) return rf_;                          // no return: the last good one stands
    return double(r) * (1.0 + N(rng)) * -double(dz);
}

sim::CamPose DownVio::imuPose(const sim::CamPose& a, double t, float& rollOut, float& pitchOut) {
    std::mt19937 rng(noise_++ * 2654435761u);
    std::normal_distribution<float> N(0.f, 0.2f);
    float roll = a.rollDeg + N(rng), pitch = a.pitchDeg + N(rng), yaw = a.yawDeg;
    if (sens_.on) {
        // Latency: the attitude as it was imuLatencyS ago (by the rate since
        // the last frame); biases; the compass wandering.
        if (lastAttT_ >= 0 && t > lastAttT_) {
            const float k = sens_.imuLatencyS / float(t - lastAttT_);
            roll -= k * (a.rollDeg - lastRoll_);
            pitch -= k * (a.pitchDeg - lastPitch_);
            yaw -= k * float(std::remainder(a.yawDeg - lastYaw_, 360.0));
            std::normal_distribution<double> W(0.0, 1.0);
            compassWalk_ += sens_.compassWalkDegPerMin / 60.0 * std::sqrt(std::max(0.0, t - lastAttT_)) * W(rng);
        }
        roll += sens_.tiltBiasDeg;
        pitch -= sens_.tiltBiasDeg * 0.7f;
        yaw += sens_.compassBiasDeg + float(compassWalk_);
        lastAttT_ = t; lastRoll_ = a.rollDeg; lastPitch_ = a.pitchDeg; lastYaw_ = a.yawDeg;
    }
    rollOut = roll; pitchOut = pitch;
    imuRoll_ = roll; imuPitch_ = pitch; imuYaw_ = yaw;
    sim::CamPose b = a;
    b.yawDeg = yaw;
    return downPose(b, roll, pitch);
}

void DownVio::reset(const sim::CamPose& a, double ekfHeightM, const sim::VoxelWorld& w) {
    if (!vio_) return;
    static_cast<sim::DepthVio*>(vio_)->reset(downPose(a, a.rollDeg, a.pitchDeg));
    started_ = true; valid_ = false;
    e_ = a.e; n_ = a.n; ve_ = vn_ = 0;
    outE_ = leanE_ = a.e; outN_ = leanN_ = a.n; vfE_ = vfN_ = 0; leanT_ = -1;
    plE_ = a.e; plN_ = a.n;
    hdgInit_ = false; hdgF_ = 0; hdgT_ = -1;
    cvE_ = cvN_ = 0; cT_ = -1; cvInit_ = false; badRun_ = 0;
    prevVE_ = a.e; prevVN_ = a.n; prevT_ = -1; prevValid_ = false; warm_ = 0;
    sInit_ = false; pendN_ = 0;
    pxHist_.clear();
    lastGoodT_ = -1e9;
    refusedRun_ = 0;
    hist_.clear();
    evenHist_.clear();
    rf_ = rangeDown(a, w);
    offset_ = rf_ - ekfHeightM;       // the ground under the start, against the EKF's zero
    hUsed_ = rf_;
}

void DownVio::imuAccel(double aE, double aN, double t) {
    accE_ += aE; accN_ += aN; ++accK_; accT_ = t;
    if (imuLastT_ >= 0 && t > imuLastT_) { imuIntE_ += aE * (t - imuLastT_); imuIntN_ += aN * (t - imuLastT_); }
    imuLastT_ = t;
    haveImu_ = true;
}

namespace {
// Where the camera's NOSE points (image up: geo::CamPose puts the tail at
// +y), as a compass heading, degrees -- well defined looking straight down,
// where the Euler yaw is not.
double noseHeading(const sim::CamPose& p) {
    float wx, wy, wz;
    sim::DepthCamera::camToWorld(p, 0.f, -1.f, 0.f, wx, wy, wz);
    return std::atan2(double(wx), double(wy)) * 180.0 / kPi;
}
}  // namespace

void DownVio::headingUpdate(const sim::CamPose& imu, const sim::CamPose& vio, double t) {
    const double d = std::remainder(noseHeading(imu) - noseHeading(vio), 360.0);
    if (!hdgInit_) { hdgF_ = d; hdgInit_ = true; hdgT_ = t; return; }
    const double dt = std::max(0.0, t - hdgT_);
    hdgT_ = t;
    const double k = std::min(1.0, dt / std::max(0.1, double(hdgTau_)));
    hdgF_ += k * std::remainder(d - hdgF_, 360.0);
}

void DownVio::scaleUpdate(double rawE, double rawN, bool good, double t) {
    if (!good) { scH_.clear(); return; }       // a gap: the camera's velocity across it is unknown
    scRawE_ += rawE; scRawN_ += rawN;
    scH_.push_back({t, scRawE_, scRawN_, imuIntE_, imuIntN_});
    while (!scH_.empty() && scH_.front().t < t - 2.0) scH_.pop_front();
    if (!haveImu_) return;
    auto at = [&](double tt) -> const ScS* {
        const ScS* best = nullptr;
        for (const ScS& c : scH_) if (!best || std::fabs(c.t - tt) < std::fabs(best->t - tt)) best = &c;
        return best && std::fabs(best->t - tt) < 0.08 ? best : nullptr;
    };
    const ScS *n1 = &scH_.back(), *n0 = at(t - 0.5), *o1 = at(t - 1.0), *o0 = at(t - 1.5);
    if (!n0 || !o1 || !o0 || n1->t - n0->t < 0.2 || o1->t - o0->t < 0.2) return;
    // y: the camera's velocity change over ~1 s; x: the IMU's over the same.
    const double y[2] = {(n1->cE - n0->cE) / (n1->t - n0->t) - (o1->cE - o0->cE) / (o1->t - o0->t),
                         (n1->cN - n0->cN) / (n1->t - n0->t) - (o1->cN - o0->cN) / (o1->t - o0->t)};
    const double x[2] = {0.5 * (n1->iE + n0->iE) - 0.5 * (o1->iE + o0->iE),
                         0.5 * (n1->iN + n0->iN) - 0.5 * (o1->iN + o0->iN)};
    const double dt = scLastT_ >= 0 ? std::max(0.0, t - scLastT_) : 0.1;
    scLastT_ = t;
    // forgetting by time AND by ground covered: another ground, another scale
    const double L = std::max(5.0, double(scp_.groundFrac) * std::max(1.0, hUsed_));
    const double d = std::exp(-dt / std::max(0.5, double(scp_.tauS)) - std::hypot(rawE, rawN) / L);
    scW_ = scW_ * d + 1.0;
    scXX_ *= d; scXY_ *= d;
    for (int a = 0; a < 2; ++a) {
        scX_[a] = scX_[a] * d + x[a]; scY_[a] = scY_[a] * d + y[a];
        scXX_ += x[a] * x[a]; scXY_ += x[a] * y[a];
    }
    if (scW_ < 5.0) return;
    double varX = scXX_ / scW_, cov = scXY_ / scW_;
    for (int a = 0; a < 2; ++a) {
        varX -= (scX_[a] / scW_) * (scX_[a] / scW_);
        cov -= (scX_[a] / scW_) * (scY_[a] / scW_);
    }
    if (varX < double(scp_.minExciteMps) * double(scp_.minExciteMps)) return;   // nothing to measure: hold
    scK_ = std::max(double(scp_.lo), std::min(double(scp_.hi), cov / varX));
    ++scN_;
    scSinceM_ = 0.0;                           // measured here, over this ground
    sc_ += (1.0 / scK_ - sc_) * std::min(1.0, dt / std::max(0.1, double(scp_.slewS)));
}

void DownVio::turn(double& dE, double& dN) const {
    if (!hdgOn_ || !hdgInit_) return;
    const double c = std::cos(hdgF_ * kPi / 180.0), s = std::sin(hdgF_ * kPi / 180.0);
    const double e = dE * c + dN * s, n = -dE * s + dN * c;
    dE = e; dN = n;
}

void DownVio::beamPut(double e, double n, float elev) {
    const int cx = int(std::floor(e)), cy = int(std::floor(n));
    for (int dy = -2; dy <= 2; ++dy)
        for (int dx = -2; dx <= 2; ++dx) {
            if (dx * dx + dy * dy > 4) continue;
            const int x = cx + dx, y = cy + dy;
            BeamCell& c = beam_[size_t(((x & 255) << 8) | (y & 255))];
            const bool same = c.cx == x && c.cy == y;
            const uint8_t kind = (dx == 0 && dy == 0) ? 2 : 1;        // 2 measured, 1 near one
            if (!same) { c.cx = x; c.cy = y; c.sum = 0.f; c.n = 0; c.kind = 0; ++beamCount_; }
            if (kind < c.kind) continue;                                // a measured cell keeps its own
            if (kind > c.kind) { c.sum = 0.f; c.n = 0; c.kind = kind; }
            if (c.n < 60000) { c.last[c.n & 7] = elev; c.sum += elev; ++c.n; }
        }
}

bool DownVio::beamGet(double e, double n, float& elev, int* kind) const {
    const int x = int(std::floor(e)), y = int(std::floor(n));
    const BeamCell& c = beam_[size_t(((x & 255) << 8) | (y & 255))];
    if (c.cx != x || c.cy != y || c.n == 0) return false;
    if (kind) *kind = c.kind;
    if (fp_.beamStat == 0 || c.n == 1) {
        elev = c.sum / float(c.n);
        return true;
    }
    // The last (up to) 8 readings, sorted: their median, or upper quartile.
    float v[8];
    const int k = std::min<int>(8, c.n);
    std::copy(c.last, c.last + k, v);
    std::sort(v, v + k);
    elev = fp_.beamStat == 1 ? (k % 2 ? v[k / 2] : 0.5f * (v[k / 2 - 1] + v[k / 2])) : v[(3 * (k - 1) + 2) / 4];
    return true;
}

bool DownVio::pxGet(double e, double n, float& elev, float& sigma) const {
    if (px_.empty()) return false;
    const int x = int(std::floor(e)), y = int(std::floor(n));
    const PxCell& c = px_[size_t(((x & 255) << 8) | (y & 255))];
    if (c.cx != x || c.cy != y || c.n == 0) return false;
    elev = c.m;
    sigma = std::sqrt(c.var);
    return true;
}

// DEPTH FROM PARALLAX (FusedParams::parallax). After the frame's motion is
// known: this frame against one ~pxBaselineM of flight ago.
//  1. A grid of points is tracked back to the old frame (pyramidal LK, a
//     forward-backward check), started where the plane would put them.
//  2. THE BASELINE: T, this camera minus the old one, is what makes every
//     pair of rays meet. Its height is the baro's; its horizontal part is
//     solved from the points whose depth is already KNOWN -- those landing on
//     cells the beam has measured -- so the scale is still the rangefinder's.
//     Two passes, the second without the points the first fitted worst.
//  3. Every other point is triangulated against T (the two rays' closest
//     approach), its depth uncertainty from the angle between them, and folded
//     into its cell's elevation (a Kalman update; a reading 3 sigma off a
//     settled cell is a swaying crown and is dropped).
void DownVio::parallaxUpdate(const DownCam& dc, const sim::CamPose& imu, double ekfH, double t) {
    const sim::DepthCamera& cam = *static_cast<sim::DepthCamera*>(cam_);
    if (px_.empty()) px_.assign(256 * 256, PxCell());
    // The old frame: the newest within 1 s that is at least the baseline back.
    const PxFrame* old = nullptr;
    for (auto it = pxHist_.rbegin(); it != pxHist_.rend(); ++it) {
        if (t - it->t > 1.0) break;
        if (std::hypot(outE_ - it->e, outN_ - it->n) >= fp_.pxBaselineM) { old = &*it; break; }
    }
    auto keep = [&]() {
        pxHist_.push_back({dc.grey().clone(), imu, outE_, outN_, ekfH, t});
        while (pxHist_.size() > 12 || (!pxHist_.empty() && pxHist_.front().t < t - 1.2)) pxHist_.pop_front();
    };
    if (!old) { keep(); return; }
    const float fx = cam.fpx(), fy = cam.fy(), cx0 = cam.ppx(), cy0 = cam.ppy();
    const sim::CamRot rc(imu), ro(old->imu);
    // The old camera's rotation as a matrix (columns: its axes in the world),
    // to take a world direction into it.
    float Ro[9];
    ro.apply(1, 0, 0, Ro[0], Ro[3], Ro[6]);
    ro.apply(0, 1, 0, Ro[1], Ro[4], Ro[7]);
    ro.apply(0, 0, 1, Ro[2], Ro[5], Ro[8]);
    auto ray = [&](const sim::CamRot& r, float u, float v, double d[3]) {
        float a, b, c;
        r.apply((u - cx0) / fx, (v - cy0) / fy, 1.f, a, b, c);
        const double l = std::sqrt(double(a) * a + double(b) * b + double(c) * c);
        d[0] = a / l; d[1] = b / l; d[2] = c / l;
    };
    const double Tz = ekfH - old->h;
    const double Te0 = outE_ - old->e, Tn0 = outN_ - old->n;      // the fused motion: where to start looking
    // 1. The points: a 12-pixel grid, each started where its plane depth says.
    constexpr int G = 12;
    const int w = dc.grey().cols, h = dc.grey().rows;
    std::vector<cv::Point2f> cur, prv;
    std::vector<double> zGuess;
    for (int v = G / 2; v < h; v += G)
        for (int u = G / 2; u < w; u += G) {
            double d[3];
            ray(rc, float(u), float(v), d);
            if (d[2] > -0.1) continue;
            double z = (ekfH - S_) / -d[2];
            float elev, sg;
            int kind;
            if (beamGet(outE_ + z * d[0], outN_ + z * d[1], elev, &kind)) z = std::max(0.5, (ekfH - elev) / -d[2]);
            else if (pxGet(outE_ + z * d[0], outN_ + z * d[1], elev, sg) && sg < fp_.pxMaxSigmaM)
                z = std::max(0.5, (ekfH - elev) / -d[2]);
            // The point, from the old camera: T + z d; into its frame; projected.
            const double X = Te0 + z * d[0], Y = Tn0 + z * d[1], Z = Tz + z * d[2];
            const double qx = Ro[0] * X + Ro[3] * Y + Ro[6] * Z, qy = Ro[1] * X + Ro[4] * Y + Ro[7] * Z,
                         qz = Ro[2] * X + Ro[5] * Y + Ro[8] * Z;
            if (qz < 0.5) continue;
            const float pu = float(cx0 + fx * qx / qz), pv = float(cy0 + fy * qy / qz);
            if (pu < 4 || pv < 4 || pu > w - 5 || pv > h - 5) continue;
            cur.push_back({float(u), float(v)});
            prv.push_back({pu, pv});
            zGuess.push_back(z);
        }
    if (cur.size() < 30) { keep(); return; }
    std::vector<uchar> st, st2;
    std::vector<float> err;
    std::vector<cv::Point2f> back = cur;
    const cv::TermCriteria tc(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, 0.03);
    cv::calcOpticalFlowPyrLK(dc.grey(), old->grey, cur, prv, st, err, {15, 15}, 2, tc, cv::OPTFLOW_USE_INITIAL_FLOW);
    cv::calcOpticalFlowPyrLK(old->grey, dc.grey(), prv, back, st2, err, {15, 15}, 2, tc, cv::OPTFLOW_USE_INITIAL_FLOW);
    struct Obs { double d[3], o[3]; };
    std::vector<Obs> obs;
    obs.reserve(cur.size());
    for (size_t i = 0; i < cur.size(); ++i) {
        if (!st[i] || !st2[i]) continue;
        if (std::hypot(back[i].x - cur[i].x, back[i].y - cur[i].y) > 0.5f) continue;
        if (prv[i].x < 2 || prv[i].y < 2 || prv[i].x > w - 3 || prv[i].y > h - 3) continue;
        Obs ob;
        ray(rc, cur[i].x, cur[i].y, ob.d);
        ray(ro, prv[i].x, prv[i].y, ob.o);
        obs.push_back(ob);
    }
    if (obs.size() < 20) { keep(); return; }
    // 2. THE BASELINE from the points of known depth: T + z d = z' o, i.e.
    // o x T = -z (o x d), linear in (Te, Tn) with Tz the baro's.
    std::vector<double> zk(obs.size(), -1.0);
    for (size_t i = 0; i < obs.size(); ++i) {
        const double* d = obs[i].d;
        double z = (ekfH - S_) / -d[2];
        float elev;
        int kind = 0;
        for (int it = 0; it < 2; ++it) {
            if (!beamGet(outE_ + z * d[0], outN_ + z * d[1], elev, &kind)) { kind = 0; break; }
            z = std::max(0.5, (ekfH - elev) / -d[2]);
        }
        if (kind >= 1) zk[i] = z;
    }
    double Te = Te0, Tn = Tn0;
    std::vector<double> res(obs.size(), 0.0);
    double cut = 1e9;
    int used = 0;
    for (int pass = 0; pass < 2; ++pass) {
        double A00 = 0, A01 = 0, A11 = 0, b0 = 0, b1 = 0;
        used = 0;
        for (size_t i = 0; i < obs.size(); ++i) {
            if (zk[i] < 0 || res[i] > cut) continue;
            const double *d = obs[i].d, *o = obs[i].o, z = zk[i];
            const double r[3] = {-z * (o[1] * d[2] - o[2] * d[1]) - o[1] * Tz, -z * (o[2] * d[0] - o[0] * d[2]) + o[0] * Tz,
                                 -z * (o[0] * d[1] - o[1] * d[0])};
            // rows of (o x T) in (Te, Tn): [0, -oz], [oz, 0], [-oy, ox]
            const double a[3][2] = {{0, -o[2]}, {o[2], 0}, {-o[1], o[0]}};
            for (int k = 0; k < 3; ++k) {
                A00 += a[k][0] * a[k][0]; A01 += a[k][0] * a[k][1]; A11 += a[k][1] * a[k][1];
                b0 += a[k][0] * r[k]; b1 += a[k][1] * r[k];
            }
            ++used;
        }
        const double det = A00 * A11 - A01 * A01;
        if (used < 8 || det < 1e-9) { keep(); return; }
        Te = (A11 * b0 - A01 * b1) / det;
        Tn = (A00 * b1 - A01 * b0) / det;
        std::vector<double> rr;
        for (size_t i = 0; i < obs.size(); ++i) {
            if (zk[i] < 0) continue;
            const double *d = obs[i].d, *o = obs[i].o, z = zk[i];
            const double p[3] = {Te + z * d[0], Tn + z * d[1], Tz + z * d[2]};
            const double c[3] = {o[1] * p[2] - o[2] * p[1], o[2] * p[0] - o[0] * p[2], o[0] * p[1] - o[1] * p[0]};
            res[i] = std::sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
            rr.push_back(res[i]);
        }
        std::nth_element(rr.begin(), rr.begin() + long(rr.size() / 2), rr.end());
        cut = std::max(0.05, 3.0 * rr[rr.size() / 2]);
    }
    // A baseline the fused motion cannot have flown is a bad solve.
    const double T = std::hypot(Te, Tn);
    if (T < 0.5 * fp_.pxBaselineM || std::hypot(Te - Te0, Tn - Tn0) > 0.5 * T) { keep(); return; }
    ++pxSolves_;
    // 3. Triangulate the rest; fold each into its cell.
    const double sigTheta = 0.006;                     // ~1 px of track and the IMU's tilt noise
    for (const Obs& ob : obs) {
        const double *d = ob.d, *o = ob.o;
        const double a = d[0] * o[0] + d[1] * o[1] + d[2] * o[2];
        const double s2 = 1.0 - a * a;
        if (s2 < 1e-6) continue;
        const double Td = Te * d[0] + Tn * d[1] + Tz * d[2], To = Te * o[0] + Tn * o[1] + Tz * o[2];
        const double z = (a * To - Td) / s2;
        if (z < 1.0 || z > 90.0) continue;
        const double perp = std::sqrt(std::max(1e-9, Te * Te + Tn * Tn + Tz * Tz - Td * Td));
        const double sz = z * z * sigTheta / perp;      // range uncertainty
        const double sElev = sz * -d[2];
        if (sElev > 4.0) continue;
        const double ge = outE_ + z * d[0], gn = outN_ + z * d[1];
        const float elev = float(ekfH - z * -d[2]);
        const int x = int(std::floor(ge)), y = int(std::floor(gn));
        PxCell& c = px_[size_t(((x & 255) << 8) | (y & 255))];
        const float var = float(std::max(0.09, sElev * sElev));
        if (c.cx != x || c.cy != y) { c.cx = x; c.cy = y; c.m = elev; c.var = var; c.n = 1; ++pxCount_; ++pxPoints_; continue; }
        if (c.n >= 3 && std::fabs(elev - c.m) > 3.f * std::sqrt(c.var + var)) continue;
        const float k = c.var / (c.var + var);
        c.m += k * (elev - c.m);
        c.var = std::max(0.09f, (1.f - k) * c.var) + 0.01f;   // a little process noise: the world sways
        if (c.n < 60000) ++c.n;
        ++pxPoints_;
    }
    keep();
}

bool DownVio::stepFused(const DownCam& dc, const sim::CamPose& a, double ekfH, const sim::VoxelWorld& world, double t) {
    auto* vio = static_cast<sim::DepthVio*>(vio_);
    const sim::DepthCamera& cam = *static_cast<sim::DepthCamera*>(cam_);
    // The IMU's attitude: the truth with 0.2 deg of tilt noise (and, with
    // Sensors on, its biases, the compass's and the latency).
    float rollI, pitchI;
    const sim::CamPose imu = imuPose(a, t, rollI, pitchI);
    // 1. THE SURFACE UNDER THE BEAM.
    rf_ = rangeDown(a, world);                       // vertical height over what the beam hit
    const double sMeas = ekfH - rf_;                 // that surface's elevation, EKF frame
    if (!sInit_) { S_ = sMeas; sInit_ = true; }
    if (!rfOk_) pendN_ = 0;                          // no return this frame: the surface stands
    else {
    const double tol = std::max(0.5, 0.02 * rf_);
    if (std::fabs(sMeas - S_) < tol) {
        S_ += 0.3 * (sMeas - S_);
        pendN_ = 0;
    } else {
        if (pendN_ > 0 && std::fabs(sMeas - pendS_) < std::max(1.0, 0.03 * rf_)) {
            pendS_ = 0.5 * (pendS_ + sMeas);
            ++pendN_;
        } else {
            pendS_ = sMeas;
            pendN_ = 1;
        }
        if (pendN_ >= 3) { S_ = pendS_; pendN_ = 0; ++steps_; }
    }
    }
    gated_ = pendN_ > 0;
    onSurface_ = std::fabs(S_) > 2.0;                // over something 2 m off the take-off level
    hUsed_ = std::max(0.3, ekfH - S_);
    // 2. THE BEAM'S TRACK: where it hit, from the fused position and the tilt.
    const geo::CamPose bp = geo::CamPose::fromAttitude(outE_, outN_, 1.f, rollI, pitchI, imu.yawDeg);
    const double bdz = std::min(-0.05, double(bp.R[8]));
    const double slant = rf_ / -bdz;
    const double hitE = outE_ + slant * bp.R[2], hitN = outN_ + slant * bp.R[5];
    if (fp_.beamMap && rfOk_) beamPut(hitE, hitN, float(sMeas));
    // The depth image: on an 8-pixel grid (the depth varies slowly; ~2700 rays
    // a frame, not 172 800), each ray against the remembered surface where it
    // lands, else the current surface's plane, else nothing.
    constexpr int G = 8;
    const int w = dc.grey().cols, h = dc.grey().rows;
    cv::Mat depth(h, w, CV_32F, cv::Scalar(0));
    const bool mask = fp_.beamMap && beamCount_ >= 30;
    for (int v = G / 2; v < h + G / 2; v += G) {
        for (int u = G / 2; u < w + G / 2; u += G) {
            float dx, dy, dz;
            cam.rayFor(imu, float(u), float(v), dx, dy, dz);
            if (dz > -0.05f) continue;
            // The ray's direction in the fused frame: rayFor gives it in the
            // camera pose's world frame, whose horizontal axes are the same.
            double tr = (ekfH - S_) / -dz;
            const double ge = outE_ + tr * dx, gn = outN_ + tr * dy;
            float elev;
            float d = 0.f;
            int kind = 0;
            float sg = 1e9f;
            const bool fromBeam = fp_.beamMap && beamGet(ge, gn, elev, &kind);
            if (fromBeam && (kind == 2 || !fp_.parallax)) {
                tr = std::max(0.3, (ekfH - elev) / -dz);
                d = float(tr);
            } else if (fp_.parallax && pxGet(ge, gn, elev, sg) && sg < fp_.pxMaxSigmaM) {
                // THE PARALLAX AS A VERIFIER (measured: its depth is ~7 %
                // off where the plane's is ~1.5 %, so it must not replace the
                // plane where the plane is right). Agreeing with the surface
                // within its own noise, it CONFIRMS the plane -- that pixel is
                // anchored, beam or no beam; clearly off it (a crown, a roof),
                // its own elevation is the depth, cut twice (against the
                // plane, then against the map).
                if (std::fabs(elev - S_) > std::max(1.5f, 3.f * sg)) {
                    tr = std::max(0.3, (ekfH - elev) / -dz);
                    float e2, s2;
                    if (pxGet(outE_ + tr * dx, outN_ + tr * dy, e2, s2) && s2 < fp_.pxMaxSigmaM)
                        tr = std::max(0.3, (ekfH - e2) / -dz);
                    d = float(tr);
                } else if (fromBeam) {
                    d = float(std::max(0.3, (ekfH - elev) / -dz));
                    float eb;
                    if (beamGet(ge, gn, eb)) d = float(std::max(0.3, (ekfH - eb) / -dz));
                } else {
                    d = float(std::max(0.3, tr));
                }
            } else if (fromBeam) {
                tr = std::max(0.3, (ekfH - elev) / -dz);
                d = float(tr);
            } else if (!mask || std::hypot(ge - hitE, gn - hitN) < fp_.beamRadiusM) {
                d = float(std::max(0.3, tr));
            }
            if (d <= 0.f) continue;
            depth(cv::Rect(u - G / 2, v - G / 2, G, G) & cv::Rect(0, 0, w, h)).setTo(d);
        }
    }
    const sim::VioResult r = vio->step(dc.grey(), depth, imu);
    lastDepth_ = depth;
    lastImu_ = imu;
    inliers_ = r.inliers; tracked_ = r.tracked;
    if (!r.valid) ++lost_;
    // 3. THE IMU'S WORD.
    const double dt = prevT_ >= 0 ? t - prevT_ : 0.1;
    if (accK_ > 0) { vfE_ += accE_ / accK_ * dt; vfN_ += accN_ / accK_ * dt; }
    accE_ = accN_ = 0; accK_ = 0;
    bool accept = false;
    if (hdgOn_ && r.valid) headingUpdate(imu, r.pose, t);
    if (r.valid && prevValid_ && dt > 1e-3) {
        double vmE = (r.pose.e - prevVE_) / dt, vmN = (r.pose.n - prevVN_) / dt;
        turn(vmE, vmN);
        const bool warm = warm_ < 5;                      // the first frames set the velocity
        // A JUMP is one frame or two that the IMU did not feel. A disagreement
        // that LASTS is the IMU's integrated velocity having drifted (its bias),
        // not the camera: after 4 in a row the camera is believed and the
        // velocity re-synced -- without that, one refusal fed the next and the
        // first bench run coasted 974 frames to 486 m.
        const bool resync = refusedRun_ >= 4;
        const bool agrees = !fp_.imuGate || !haveImu_ || warm || resync ||
                            std::hypot(vmE - vfE_, vmN - vfN_) < fp_.gateMps;
        if (agrees && (pendN_ == 0 || !fp_.coastOnStep)) {
            accept = true;
            outE_ += vmE * dt; outN_ += vmN * dt;
            const double k = (warm || !haveImu_ || resync) ? 1.0 : 0.3;
            vfE_ += k * (vmE - vfE_); vfN_ += k * (vmN - vfN_);
            ++warm_;
            if (resync) ++resyncs_;
            refusedRun_ = 0;
        } else if (!agrees) {
            ++imuRejects_;
            ++refusedRun_;
        }
    }
    if (!accept) {                                        // COAST on the IMU's velocity
        outE_ += vfE_ * dt; outN_ += vfN_ * dt;
        ++coasts_;
    } else {
        lastGoodT_ = t;
    }
    prevVE_ = r.pose.e; prevVN_ = r.pose.n; prevValid_ = r.valid; prevT_ = t;
    valid_ = accept || (t - lastGoodT_ < fp_.coastMaxS && lastGoodT_ > -1e8);
    if (fp_.parallax) parallaxUpdate(dc, imu, ekfH, t);
    e_ = outE_; n_ = outN_;
    ve_ = vfE_; vn_ = vfN_;
    return valid_;
}

bool DownVio::step(const DownCam& dc, const sim::CamPose& a, double ekfHeightM, const sim::VoxelWorld& world, double t) {
    if (!started_ || dc.grey().empty()) return false;
    if (fp_.on) return stepFused(dc, a, ekfHeightM, world, t);
    auto* vio = static_cast<sim::DepthVio*>(vio_);
    const sim::DepthCamera& cam = *static_cast<sim::DepthCamera*>(cam_);
    // THE HEIGHT: the rangefinder where it agrees with the EKF (+ the ground
    // offset it has learned), else the EKF with that offset.
    rf_ = rangeDown(a, world);
    const double pred = ekfHeightM + offset_;
    gated_ = !rfOk_ || std::fabs(rf_ - pred) > 0.3;
    if (!gated_) offset_ += 0.3 * (rf_ - pred);
    // EVEN FOR TWO SECONDS OF FLYING, that is the ground, whatever it was before. A step
    // the gate refused stayed refused: over flat grass 5.1 m under it a tour went on by
    // the 3.6 m of a rise it had left, 28 % short on every metre, 1 -> 31 m off in 120 m
    // (region 5, 2026-12-25). Over bushes and crowns the reading jumps: not taken.
    // FARTHER is what lies past the end of a thing; NEARER is a thing until it has
    // lasted 6 s and 20 m.
    // LOW DOWN ONLY, where the camera sees what the beam does. From 20 m it sees 48 m
    // across and one point says little: there the right ground height took the roofs of a
    // village over surfaceAware_'s 4 m, and region 7 went 22 -> 32 m off.
    if (rfOk_) evenHist_.push_back({t, rf_ - ekfHeightM, std::hypot(ve_, vn_)});
    while (!evenHist_.empty() && evenHist_.front().x < t - 6.0) evenHist_.pop_front();
    const double need = rf_ > pred ? 2.0 : 6.0;
    if (gated_ && rfOk_ && std::max(rf_, pred) < 8.0 && !evenHist_.empty() && t - evenHist_.front().x > need - 0.3) {
        std::vector<double> d;
        double sp = 0;
        for (const cv::Point3d& q : evenHist_) if (q.x >= t - need) { d.push_back(q.y); sp += q.z; }
        std::sort(d.begin(), d.end());
        const size_t k = d.size();
        if (k >= size_t(6 * need) && d[k * 9 / 10] - d[k / 10] < std::max(0.35, 0.02 * rf_) &&
            need * sp / double(k) > (need > 3.0 ? 20.0 : 1.0)) {
            offset_ = d[k / 2];
            gated_ = std::fabs(rf_ - ekfHeightM - offset_) > 0.3;
        }
    }
    hUsed_ = gated_ ? ekfHeightM + offset_ : rf_;
    onSurface_ = false;
    if (surfaceAware_) {
        rfHist_.push_back({t, rf_, pred});
        while (!rfHist_.empty() && rfHist_.front().x < t - 2.0) rfHist_.pop_front();
        int off = 0;
        std::vector<double> v;
        for (const cv::Point3d& q : rfHist_) {
            v.push_back(q.y);
            off += std::fabs(q.y - q.z) > std::max(1.5, 0.2 * q.z);
        }
        if (rfHist_.size() >= 10 && off >= int(0.7 * double(rfHist_.size()))) {
            std::nth_element(v.begin(), v.begin() + long(v.size() / 2), v.end());
            hUsed_ = v[v.size() / 2];
            onSurface_ = true;
        }
    }
    const float heightM = float(std::max(0.3, hUsed_));
    // The IMU's attitude: the truth with 0.2 deg of tilt noise (and, with
    // Sensors on, its biases, the compass's and the latency).
    float rI, pI;
    const sim::CamPose imu = imuPose(a, t, rI, pI);
    // MONO + HEIGHT: each pixel's ray, by the IMU's attitude, cut against the
    // ground plane heightM below the lens.
    const int w = dc.grey().cols, h = dc.grey().rows;
    cv::Mat depth(h, w, CV_32F);
    for (int v = 0; v < h; ++v) {
        float* row = depth.ptr<float>(v);
        for (int u = 0; u < w; ++u) {
            float dx, dy, dz;
            cam.rayFor(imu, float(u), float(v), dx, dy, dz);
            row[u] = dz < -0.05f ? heightM / -dz : 0.f;
        }
    }
    const sim::VioResult r = vio->step(dc.grey(), depth, imu);
    lastDepth_ = depth;
    lastImu_ = imu;
    valid_ = r.valid;
    inliers_ = r.inliers; tracked_ = r.tracked;
    if (!r.valid) ++lost_;
    if (hdgOn_ || coast_.mode != 0) {
        // The VIO's motion this frame, turned onto the compass's heading.
        if (hdgOn_ && r.valid) headingUpdate(imu, r.pose, t);
        double dE = r.pose.e - plE_, dN = r.pose.n - plN_;
        turn(dE, dN);
        if (scp_.on) {
            const double dtv = scVt_ >= 0 ? std::max(0.0, t - scVt_) : 0.0;
            const double kv = std::min(1.0, dtv / std::max(0.1, double(scp_.travelTauS)));
            scVe_ += (ve_ - scVe_) * kv; scVn_ += (vn_ - scVn_) * kv;
            scVt_ = t;
        }
        if (scp_.on && std::hypot(scVe_, scVn_) > scp_.maxSpeedMps) {
            // TRAVELLING: none of it, and the measurement starts afresh.
            scH_.clear();
            scW_ = scXX_ = scXY_ = 0; scX_[0] = scX_[1] = scY_[0] = scY_[1] = 0;
            sc_ = scApplied_ = 1.0;
            scLastT_ = -1;
        } else if (scp_.on) {
            // THE CAMERA'S SCALE (ScaleParams): measured on the raw motion,
            // applied to it -- the coast and everything after see true metres.
            scaleUpdate(dE, dN, r.valid, t);
            const double L = std::max(5.0, double(scp_.groundFrac) * std::max(1.0, hUsed_));
            scApplied_ = 1.0 + (sc_ - 1.0) * std::exp(-scSinceM_ / L);
            if (r.valid) { dE *= scApplied_; dN *= scApplied_; }
            scSinceM_ += std::hypot(dE, dN);
        }
        if (coast_.mode >= 1 && coast_.mode <= 4) {
            // THE LAST SPEED, AS THE IMU SAYS IT CHANGED.
            const double dt = cT_ >= 0 ? std::max(1e-3, t - cT_) : 0.1;
            double pE = cvE_, pN = cvN_;                  // predicted: the last velocity + the IMU's change
            if (coast_.mode == 1 && accK_ > 0) { pE += accE_ / accK_ * dt; pN += accN_ / accK_ * dt; }
            const double hdg = noseHeading(imu) * kPi / 180.0;
            const double fE = std::sin(hdg), fN = std::cos(hdg), rE = std::cos(hdg), rN = -std::sin(hdg);
            if ((coast_.mode == 3 || coast_.mode == 4) && accK_ > 0) {
                // The IMU less its measured offset; a deadband for the noise.
                double oE = off_[0], oN = off_[1];
                if (coast_.mode == 3) { oE = off_[0] * fE + off_[1] * rE; oN = off_[0] * fN + off_[1] * rN; }
                double aE = accE_ / accK_ - (offN_ ? oE : 0.0), aN = accN_ / accK_ - (offN_ ? oN : 0.0);
                if (std::hypot(aE, aN) < coast_.deadbandMps2) aE = aN = 0;
                pE += aE * dt; pN += aN * dt;
            }
            accE_ = accN_ = 0; accK_ = 0;
            const double vmE = dE / dt, vmN = dN / dt;
            bool bad = !r.valid;
            if (!bad && coast_.minInliers > 0 && r.inliers < coast_.minInliers) bad = true;
            if (!bad && coast_.gateMps > 0.f && cvInit_ && badRun_ < coast_.resyncAfter &&
                std::hypot(vmE - pE, vmN - pN) > coast_.gateMps)
                bad = true;
            if ((coast_.mode == 3 || coast_.mode == 4) && !bad && r.valid) {
                // THE OFFSET, from the camera: over the last ~3 s, the velocity
                // change the IMU integrated against the one the camera saw.
                camE_ += dE; camN_ += dN;
                calib_.push_back({t, camE_, camN_, imuIntE_, imuIntN_, hdg});
                while (!calib_.empty() && calib_.front().t < t - 4.0) calib_.pop_front();
                auto at = [&](double tt) -> const Calib* {
                    const Calib* best = nullptr;
                    for (const Calib& c : calib_) if (!best || std::fabs(c.t - tt) < std::fabs(best->t - tt)) best = &c;
                    return best && std::fabs(best->t - tt) < 0.15 ? best : nullptr;
                };
                const Calib *n1 = &calib_.back(), *n0 = at(t - 0.5), *o1 = at(t - 3.0), *o0 = at(t - 3.5);
                if (n0 && o1 && o0) {
                    const double turned = std::fabs(std::remainder((n1->hdg - o0->hdg) * 180.0 / kPi, 360.0));
                    if (turned < 15.0) {
                        const double vnE = (n1->camE - n0->camE) / (n1->t - n0->t), vnN = (n1->camN - n0->camN) / (n1->t - n0->t);
                        const double voE = (o1->camE - o0->camE) / (o1->t - o0->t), voN = (o1->camN - o0->camN) / (o1->t - o0->t);
                        const double T = 0.5 * (n1->t + n0->t) - 0.5 * (o1->t + o0->t);
                        const double iE = 0.5 * (n1->iE + n0->iE) - 0.5 * (o1->iE + o0->iE);
                        const double iN = 0.5 * (n1->iN + n0->iN) - 0.5 * (o1->iN + o0->iN);
                        const double wE = (iE - (vnE - voE)) / T, wN = (iN - (vnN - voN)) / T;   // the offset, north/east
                        double a = wE, b = wN;
                        if (coast_.mode == 3) { a = wE * fE + wN * fN; b = wE * rE + wN * rN; }   // forward, right
                        const double k = offN_ < 20 ? 1.0 / (offN_ + 1) : 0.01;
                        off_[0] += k * (a - off_[0]); off_[1] += k * (b - off_[1]);
                        ++offN_;
                    }
                }
            }
            if (bad && cvInit_) {
                ++badFrames_; ++badRun_;
                dE = pE * dt; dN = pN * dt;
                cvE_ = pE; cvN_ = pN;
            } else {
                badRun_ = 0;
                // The velocity: the camera's, smoothed with the IMU's prediction.
                const double k = cvInit_ ? 0.5 : 1.0;
                cvE_ = pE + k * (vmE - pE); cvN_ = pN + k * (vmN - pN);
                cvInit_ = cvInit_ || r.valid;
            }
            cT_ = t;
        }
        outE_ += dE; outN_ += dN;
        if (leanOn_) {
            const double dt = leanT_ >= 0 ? t - leanT_ : 0.1;
            leanT_ = t;
            double aE, aN;
            nav::WindHold::push(rI, pI, imuYaw_, aE, aN);
            lean_.step(dt, aE, aN, r.valid && std::hypot(dE, dN) < 2.0, dE, dN);
            if (dt > 0 && dt < 1.0) {
                double oE, oN;
                lean_.motion(dt, r.valid, dE, dN, oE, oN);
                leanE_ += oE; leanN_ += oN;
            }
        }
        plE_ = r.pose.e; plN_ = r.pose.n;
        e_ = leanOn_ ? leanE_ : outE_; n_ = leanOn_ ? leanN_ : outN_;
    } else {
        e_ = r.pose.e; n_ = r.pose.n;
    }
    hist_.push_back({t, e_, n_});
    while (hist_.size() > 2 && hist_.front().x < t - 0.5) hist_.pop_front();
    if (hist_.size() >= 2) {
        const double dt = hist_.back().x - hist_.front().x;
        if (dt > 1e-3) { ve_ = (hist_.back().y - hist_.front().y) / dt; vn_ = (hist_.back().z - hist_.front().z) / dt; }
    }
    return valid_;
}

// ---------------------------------------------------------------------------
// PLOTS AND THE MAP
// ---------------------------------------------------------------------------
cv::Mat plotPanel(int w, int h, const std::string& title, const std::vector<Series>& ss, double t0, double t1,
                  double y0, double y1, const std::string& unit) {
    cv::Mat im(h, w, CV_8UC3, cv::Scalar(26, 30, 34));
    const int L = 46, R = 12, T = 30, B = 22;
    const int pw = w - L - R, ph = h - T - B;
    auto X = [&](double t) { return L + int((t - t0) / std::max(1e-6, t1 - t0) * pw); };
    auto Y = [&](double v) { return T + ph - int((std::max(y0, std::min(y1, v)) - y0) / std::max(1e-6, y1 - y0) * ph); };
    cv::rectangle(im, {L, T}, {L + pw, T + ph}, cv::Scalar(60, 64, 70), 1);
    const double ystep = (y1 - y0) / 4.0;
    for (int k = 0; k <= 4; ++k) {
        const double v = y0 + k * ystep;
        cv::line(im, {L, Y(v)}, {L + pw, Y(v)}, cv::Scalar(48, 52, 58), 1);
        char b[32]; std::snprintf(b, sizeof b, ystep < 1 ? "%.1f" : "%.0f", v);
        cv::putText(im, b, {4, Y(v) + 4}, cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(170, 170, 170), 1, cv::LINE_AA);
    }
    for (double t = std::ceil(t0 / 10) * 10; t <= t1; t += 10) {
        cv::line(im, {X(t), T}, {X(t), T + ph}, cv::Scalar(44, 48, 54), 1);
        char b[32]; std::snprintf(b, sizeof b, "%.0f", t);
        cv::putText(im, b, {X(t) - 8, h - 6}, cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(150, 150, 150), 1, cv::LINE_AA);
    }
    cv::putText(im, title, {10, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.52, cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
    cv::putText(im, unit, {w - 8 - 9 * int(unit.size()), 20}, cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(160, 160, 160), 1,
                cv::LINE_AA);
    int lx = 10 + 9 * int(title.size()) + 16;
    for (const Series& s : ss) {
        std::vector<cv::Point> pts;
        for (size_t i = 0; i < s.t.size(); ++i)
            if (s.t[i] >= t0) pts.push_back({X(s.t[i]), Y(s.v[i])});
        if (pts.size() >= 2) cv::polylines(im, pts, false, s.col, s.thick, cv::LINE_AA);
        cv::line(im, {lx, 16}, {lx + 16, 16}, s.col, 3, cv::LINE_AA);
        cv::putText(im, s.name, {lx + 20, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.42, s.col, 1, cv::LINE_AA);
        lx += 26 + 8 * int(s.name.size());
    }
    return im;
}

// ---------------------------------------------------------------------------
// THE LANDMARK
// ---------------------------------------------------------------------------
Landmark::~Landmark() { delete static_cast<track::LockTracker*>(trk_); }

Landmark::View Landmark::viewOf(const cv::Mat& bgr, const cv::Rect& r0) const {
    View v;
    const cv::Rect r = r0 & cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (r.width < 8 || r.height < 8) return v;
    cv::Mat g;
    cv::cvtColor(bgr(r), g, cv::COLOR_BGR2GRAY);
    cv::resize(g, v.grey, {64, 40}, 0, 0, cv::INTER_AREA);
    cv::Mat hsv;
    cv::cvtColor(bgr(r), hsv, cv::COLOR_BGR2HSV);
    const int ch[] = {0, 1}, bins[] = {16, 8};
    const float hr[] = {0, 180}, sr[] = {0, 256};
    const float* ranges[] = {hr, sr};
    cv::calcHist(&hsv, 1, ch, cv::Mat(), v.hist, 2, bins, ranges);
    cv::normalize(v.hist, v.hist, 1, 0, cv::NORM_L1);
    return v;
}

float Landmark::score(const View& c) const {
    if (c.grey.empty()) return -1.f;
    float best = -1.f;
    for (const View& v : views_) {
        cv::Mat r;
        cv::matchTemplate(c.grey, v.grey, r, cv::TM_CCOEFF_NORMED);
        const float ncc = r.at<float>(0, 0);
        const float hc = float(cv::compareHist(c.hist, v.hist, cv::HISTCMP_CORREL));
        best = std::max(best, 0.6f * ncc + 0.4f * hc);
    }
    return best;
}

void Landmark::step(const cv::Mat& bgr, const std::vector<katr::Detection>& dets, double t, bool outbound,
                    bool inbound, float headingDeg) {
    if (bgr.empty()) return;
    if (!trk_) {
        // COLOUR CUES, in the reference's order (edge, chroma, luma), as the
        // tracker bench runs colour video. The default -- luma alone -- does
        // not lock on this render even on a frame held still: its panels are
        // flat-shaded, and luma NCC has nothing to correlate on a flat panel.
        auto* t = new track::LockTracker;
        t->setCues({track::CropFilter::EDGE, track::CropFilter::CHROMA, track::CropFilter::NONE});
        trk_ = t;
    }
    auto* trk = static_cast<track::LockTracker*>(trk_);
    const track::GrayFrame g = track::GrayFrame::fromBgr(bgr.data, bgr.cols, bgr.rows, int(bgr.step), 3);
    locked_ = false;
    if (phase_ == WAITING && outbound && !dets.empty()) {
        // The nearest vehicle: the biggest box, not at the frame's edge.
        const katr::Detection* pick = nullptr;
        for (const katr::Detection& d : dets) {
            const cv::Point c = (d.box.tl() + d.box.br()) / 2;
            if (c.x < bgr.cols * 0.1 || c.x > bgr.cols * 0.9) continue;
            if (!pick || d.box.area() > pick->box.area()) pick = &d;
        }
        if (pick) {
            const cv::Point2f c = (cv::Point2f(pick->box.tl()) + cv::Point2f(pick->box.br())) * 0.5f;
            trk->designate(g, c.x, c.y, float(std::min(160, std::max(pick->box.width, pick->box.height))));
            phase_ = LEARNING; t0_ = t;
            learnYaw_ = headingDeg;
            std::printf("[landmark] LEARNING: vehicle at (%d,%d) %dx%d, heading %.0f\n", pick->box.x, pick->box.y,
                        pick->box.width, pick->box.height, double(headingDeg));
            box_ = pick->box;
            views_.push_back(viewOf(bgr, pick->box));
            lastView_ = t;
            return;
        }
    }
    if (phase_ == LEARNING || phase_ == FOUND) {
        const track::LockTracker::Result r = trk->update(g, t);
        locked_ = r.state == track::LockTracker::State::LOCKED;
        if (r.state == track::LockTracker::State::LOCKED || r.state == track::LockTracker::State::COASTING) {
            // The tracker's centre, the box's last known shape scaled to its size.
            const float k = r.w > 0 ? float(r.w) / float(std::max(box_.width, box_.height)) : 1.f;
            const int bw = int(box_.width * k), bh = int(box_.height * k);
            box_ = cv::Rect(r.x + r.w / 2 - bw / 2, r.y + r.h / 2 - bh / 2, bw, bh);
        }
        if (phase_ == LEARNING) {
            if (locked_ && t - lastView_ >= 0.15 && views_.size() < 12) {
                views_.push_back(viewOf(bgr, box_));
                lastView_ = t;
            }
            const bool gone = r.state == track::LockTracker::State::LOST || r.state == track::LockTracker::State::SEARCHING ||
                              (box_ & cv::Rect(0, 0, bgr.cols, bgr.rows)).area() < 0.3 * box_.area();
            if (gone || t - t0_ > 12.0) {
                phase_ = LEARNED;
                std::printf("[landmark] learned: %d views\n", views());
            }
            return;
        }
        // FOUND: the lock must keep agreeing with an ATR box that still matches.
        for (const katr::Detection& d : dets)
            if (katr::iou(d.box, box_) > 0.3 && score(viewOf(bgr, d.box)) >= 0.5f) { lastConfirm_ = t; break; }
        if (t - lastConfirm_ > 1.0) {
            std::printf("[landmark] lock no longer on a matching vehicle: searching again\n");
            phase_ = SEARCHING;
            streak_ = 0;
        }
        return;
    }
    const float off = std::fabs(std::remainder(headingDeg - learnYaw_, 360.f));
    if ((phase_ == LEARNED || phase_ == SEARCHING) && inbound && off < 25.f) {
        phase_ = SEARCHING;
        scored_.clear();
        float best = -1.f, second = -1.f;
        cv::Rect bestBox;
        for (const katr::Detection& d : dets) {
            const float s = score(viewOf(bgr, d.box));
            scored_.push_back({d.box, s});
            if (s > best) { second = best; best = s; bestBox = d.box; }
            else if (s > second) second = s;
        }
        match_ = std::max(0.f, best); runnerUp_ = std::max(0.f, second);
        const bool clear = best >= 0.6f && best - std::max(0.f, second) >= 0.1f;
        if (clear && (streak_ == 0 || katr::iou(bestBox, cand_) > 0.3)) ++streak_;
        else streak_ = clear ? 1 : 0;
        cand_ = bestBox;
        if (streak_ >= 3) {
            const cv::Point2f c = (cv::Point2f(bestBox.tl()) + cv::Point2f(bestBox.br())) * 0.5f;
            trk->reset();
            trk->designate(g, c.x, c.y, float(std::min(160, std::max(bestBox.width, bestBox.height))));
            box_ = bestBox;
            phase_ = FOUND;
            lastConfirm_ = t;
            std::printf("[landmark] RE-DETECTED: match %.2f (next best %.2f), heading %.0f\n", double(best),
                        double(std::max(0.f, second)), double(headingDeg));
        }
    }
}

std::string Landmark::status() const {
    char b[160];
    switch (phase_) {
        case WAITING: return "LANDMARK: waiting for a vehicle near the dock";
        case LEARNING: std::snprintf(b, sizeof b, "LANDMARK: LEARNING (locked, %d views)", views()); return b;
        case LEARNED: std::snprintf(b, sizeof b, "LANDMARK: learned, %d views", views()); return b;
        case SEARCHING: std::snprintf(b, sizeof b, "LANDMARK: searching, best match %.2f", double(match_)); return b;
        default: std::snprintf(b, sizeof b, "LANDMARK: RE-DETECTED (match %.2f), locked", double(match_)); return b;
    }
}

void Landmark::draw(cv::Mat& im) const {
    const cv::Scalar mag(255, 80, 255);
    if (phase_ == SEARCHING)
        for (const auto& c : scored_) {
            char b[16]; std::snprintf(b, sizeof b, "%.2f", double(c.second));
            cv::putText(im, b, {c.first.x, c.first.y + c.first.height + 14}, cv::FONT_HERSHEY_SIMPLEX, 0.45, mag, 1, cv::LINE_AA);
        }
    if ((phase_ == LEARNING || phase_ == FOUND) && locked_) {
        cv::rectangle(im, box_, mag, 3, cv::LINE_AA);
        const char* t = phase_ == LEARNING ? "LEARNING landmark" : "LANDMARK found";
        cv::putText(im, t, {box_.x, std::max(14, box_.y - 6)}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 0}, 3, cv::LINE_AA);
        cv::putText(im, t, {box_.x, std::max(14, box_.y - 6)}, cv::FONT_HERSHEY_SIMPLEX, 0.5, mag, 1, cv::LINE_AA);
    }
}

}  // namespace kvid
