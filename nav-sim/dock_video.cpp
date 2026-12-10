#include "dock_video.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/videoio.hpp>

#include "flight_show.hpp"
#include "geo_world.hpp"   // kgeo::exposeFrame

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
    const geo::CamPose cp = geo::CamPose::fromAttitude(a.e, a.n, 1.f, a.rollDeg, a.pitchDeg, a.yawDeg);
    const float* R = cp.R;
    const float ox = a.e, oy = a.n, oz = a.u - 0.08f;        // the lens, under the airframe
    const double el = 50 * kPi / 180, az = 135 * kPi / 180;
    const float sun[3] = {float(std::cos(el) * std::sin(az)), float(std::cos(el) * std::cos(az)), float(std::sin(el))};
    const float half = 0.5f * pad_.padM;
    cv::Mat rad(cam_.h, cam_.w, CV_32F);
    const float c = world.cell();
    parallelRows(cam_.h, [&](int v) {
        float* row = rad.ptr<float>(v);
        for (int u = 0; u < cam_.w; ++u) {
            const float x = (u - cam_.cx) / cam_.fx, y = (v - cam_.cy) / cam_.fy;
            float d[3] = {R[0] * x + R[1] * y + R[2], R[3] * x + R[4] * y + R[5], R[6] * x + R[7] * y + R[8]};
            const float l = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            for (float& k : d) k /= l;
            float tex = 0.f;
            const float t = world.raycast(ox, oy, oz, d[0], d[1], d[2], 40.f, &tex);
            if (t >= 40.f) { row[u] = 0.7f; continue; }
            const float qx = ox + t * d[0], qy = oy + t * d[1], qz = oz + t * d[2];
            int cx, cy, cz;
            world.worldToCell(qx + 0.02f * d[0], qy + 0.02f * d[1], qz + 0.02f * d[2], cx, cy, cz);
            float alb = albedoOf(world.matAt(cx, cy, cz));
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
            }
            // Sun and shadow.
            const float cosI = std::max(0.f, nrm[0] * sun[0] + nrm[1] * sun[1] + nrm[2] * sun[2]);
            const float sh = world.raycast(qx + nrm[0] * 0.03f, qy + nrm[1] * 0.03f, qz + nrm[2] * 0.03f, sun[0], sun[1],
                                           sun[2], 15.f) < 15.f;
            row[u] = alb * (0.35f * (0.6f + 0.4f * nrm[2]) + (sh ? 0.f : 0.75f * cosI));
        }
    });
    prev_ = grey_;
    grey_ = kgeo::exposeFrame(rad, cam_, seed);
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
    if (m.gnssOk) std::snprintf(b, sizeof b, "GNSS says: %.2f m from centre", std::hypot(m.gnssE, m.gnssN));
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

}  // namespace kvid
