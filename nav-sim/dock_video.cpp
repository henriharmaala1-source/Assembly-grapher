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
// THE DOWNWARD ODOMETRY'S SIMULATED SENSORS
// ---------------------------------------------------------------------------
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
    ok_ = r < 99.9f;
    if (sens_.on && ok_ && sens_.dropouts) {
        int cx, cy, cz;
        w.worldToCell(a.e + (r + 0.02f) * dx, a.n + (r + 0.02f) * dy, a.u - 0.08f + (r + 0.02f) * dz, cx, cy, cz);
        const uint8_t m = w.matAt(cx, cy, cz);
        if ((m == sim::M_WATER && U(rng) < 0.85f) || (m == sim::M_GLASS && U(rng) < 0.5f)) ok_ = false;
    }
    if (!ok_) return height_;                          // no return: the last good one stands
    return height_ = double(r) * (1.0 + N(rng)) * -double(dz);
}

void DownVio::imuAttitude(const sim::CamPose& a, double t, Sense& s) {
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
    s.rollDeg = roll; s.pitchDeg = pitch; s.yawDeg = yaw;
}

DownVio::Sense DownVio::sense(const sim::CamPose& a, const sim::VoxelWorld& w, double t) {
    Sense s;
    s.heightM = rangeDown(a, w);
    s.rangeOk = ok_;
    imuAttitude(a, t, s);
    return s;
}

void DownVio::reset(const sim::CamPose& a, double ekfHeightM, const sim::VoxelWorld& w) {
    Sense s;
    s.rollDeg = a.rollDeg; s.pitchDeg = a.pitchDeg; s.yawDeg = a.yawDeg;
    s.heightM = rangeDown(a, w);
    s.rangeOk = ok_;
    nav::DownOdometry::reset(a.e, a.n, s, ekfHeightM);
}

bool DownVio::step(const DownCam& dc, const sim::CamPose& a, double ekfHeightM, const sim::VoxelWorld& w, double t) {
    if (!started() || dc.grey().empty()) return false;
    return nav::DownOdometry::step(dc.grey(), sense(a, w, t), ekfHeightM, t);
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
