#include "point_map.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace kpm {
namespace {

constexpr double kPi = 3.14159265358979323846;

// world = R * cam (row-major): cam = R^T * world.
inline void toCam(const View& v, double x, double y, double z, double& cx, double& cy, double& cz) {
    const double dx = x - v.e, dy = y - v.n, dz = z - v.u;
    cx = v.R[0] * dx + v.R[3] * dy + v.R[6] * dz;
    cy = v.R[1] * dx + v.R[4] * dy + v.R[7] * dz;
    cz = v.R[2] * dx + v.R[5] * dy + v.R[8] * dz;
}

cv::Matx33d K(const geo::Pinhole& c) { return {c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1}; }
cv::Matx33d Rm(const float* R) { return {R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8]}; }

uint64_t cellKey(float e, float n, float u, float c) {
    const int64_t a = int64_t(std::floor(e / c)) + (1 << 20), b = int64_t(std::floor(n / c)) + (1 << 20),
                  d = int64_t(std::floor(u / c)) + (1 << 20);
    return (uint64_t(a & 0x1fffff) << 42) | (uint64_t(b & 0x1fffff) << 21) | uint64_t(d & 0x1fffff);
}

}  // namespace

View lookAt(double e, double n, double u, double te, double tn, double tu, int w, int h, float hfovDeg) {
    View v;
    v.e = e; v.n = n; v.u = u;
    v.cam = geo::Pinhole::fromHfov(w, h, hfovDeg);
    double z[3] = {te - e, tn - n, tu - u};
    const double zl = std::sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
    for (double& q : z) q /= std::max(1e-9, zl);
    // x = z x up (right), y = z x x (down).
    double x[3] = {z[1] * 1.0 - z[2] * 0.0, z[2] * 0.0 - z[0] * 1.0, 0.0};
    const double xl = std::sqrt(x[0] * x[0] + x[1] * x[1]);
    if (xl < 1e-6) { x[0] = 1; x[1] = 0; } else { x[0] /= xl; x[1] /= xl; }
    const double y[3] = {z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
    const float R[9] = {float(x[0]), float(y[0]), float(z[0]), float(x[1]), float(y[1]), float(z[1]),
                        float(x[2]), float(y[2]), float(z[2])};
    std::copy(R, R + 9, v.R);
    return v;
}

void PointMap::clear() {
    pts_.clear();
    cells_.clear();
    haveKf_ = false;
    pairs_ = 0;
    lastDisp_.release();
}

bool PointMap::add(const cv::Mat& grey0, const View& v, float heightM, double /*t*/) {
    if (grey0.empty() || !(heightM > 2.f)) return false;
    // Looking down? The optical axis is R's third column.
    const double tilt = std::acos(std::max(-1.0, std::min(1.0, -double(v.R[8])))) * 180.0 / kPi;
    if (tilt > p_.maxTiltDeg) return false;
    cv::Mat grey;
    if (grey0.type() == CV_8U) grey = grey0;
    else grey0.convertTo(grey, CV_8U, grey0.depth() == CV_32F ? 255.0 : 1.0);
    if (!haveKf_) {
        kfGrey_ = grey.clone(); kf_ = v; kfH_ = heightM; haveKf_ = true;
        return false;
    }
    const double H = 0.5 * (double(kfH_) + double(heightM));
    const double be = v.e - kf_.e, bn = v.n - kf_.n, B = std::hypot(be, bn);
    const double want = std::max(double(p_.minBaselineM), double(p_.baselineFrac) * H);
    if (B < want) return false;
    auto restart = [&]() { kfGrey_ = grey.clone(); kf_ = v; kfH_ = heightM; return false; };
    // Too far (a gap in the frames) or climbing: not a pair, start again here.
    if (B > 2.5 * want || std::fabs(v.u - kf_.u) > p_.maxClimbFrac * H) return restart();

    // THE RECTIFIED PAIR: both turned to look straight down, x along the move.
    const double xe = be / B, xn = bn / B;
    // Columns: x = (xe, xn, 0) along the move; z = (0, 0, -1) straight down;
    // y = z cross x = (xn, -xe, 0).
    const float Rv[9] = {float(xe), float(xn), 0.f, float(xn), float(-xe), 0.f, 0.f, 0.f, -1.f};
    const int side = int(std::lround(1.25 * std::max(grey.cols, grey.rows)));
    geo::Pinhole kv = v.cam;
    kv.w = side; kv.h = side; kv.cx = 0.5f * (side - 1); kv.cy = 0.5f * (side - 1);
    const cv::Matx33d Kv = K(kv), Rvt = Rm(Rv).t();
    const cv::Matx33d H1 = Kv * Rvt * Rm(kf_.R) * K(kf_.cam).inv();
    const cv::Matx33d H2 = Kv * Rvt * Rm(v.R) * K(v.cam).inv();
    cv::Mat L, Rt, mL, mR;
    const cv::Mat ones(grey.size(), CV_8U, cv::Scalar(255));
    cv::warpPerspective(kfGrey_, L, cv::Mat(H1), {side, side}, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::warpPerspective(grey, Rt, cv::Mat(H2), {side, side}, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::warpPerspective(ones, mL, cv::Mat(H1), {side, side}, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::warpPerspective(ones, mR, cv::Mat(H2), {side, side}, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));

    // The depths believed: from a little under the ground below the beam (the
    // ground falls away) up to minDepthFrac of the height (a mast, a roof).
    const double f = kv.fx;
    const double zFar = 1.25 * H + 3.0, zNear = std::max(2.0, double(p_.minDepthFrac) * H);
    int dMin = std::max(0, int(std::floor(f * B / zFar)));
    int dMax = int(std::ceil(f * B / zNear));
    int nd = ((dMax - dMin + 1 + 15) / 16) * 16;
    nd = std::max(16, std::min(256, nd));
    cv::Ptr<cv::StereoSGBM> sg = cv::StereoSGBM::create(dMin, nd, 5);
    sg->setP1(8 * 25); sg->setP2(32 * 25);
    sg->setUniquenessRatio(15);
    sg->setSpeckleWindowSize(80); sg->setSpeckleRange(2);
    sg->setDisp12MaxDiff(1);
    sg->setMode(cv::StereoSGBM::MODE_SGBM);
    cv::Mat disp;
    sg->compute(L, Rt, disp);   // CV_16S, x16
    ++pairs_;
    {
        cv::Mat d8;
        disp.convertTo(d8, CV_8U, 255.0 / (16.0 * (dMin + nd)), 0);
        cv::applyColorMap(d8, lastDisp_, cv::COLORMAP_TURBO);
        lastDisp_.setTo(cv::Scalar(128, 128, 128), disp <= dMin * 16);
    }
    // ... into the world.
    const int g = std::max(1, p_.gridPx);
    for (int r = 0; r < side; r += g) {
        const short* dr = disp.ptr<short>(r);
        const uchar* lr = L.ptr<uchar>(r);
        const uchar* ml = mL.ptr<uchar>(r);
        for (int c = 0; c < side; c += g) {
            if (!ml[c] || dr[c] <= dMin * 16) continue;
            const double d = dr[c] / 16.0;
            if (d > double(dMin + nd) - 1.5) continue;   // pinned at the near end: a mismatch
            // the right image must have seen it too
            const int cr = int(std::lround(c - d));
            if (cr < 0 || cr >= side || !mR.at<uchar>(r, cr)) continue;
            const double Z = f * B / d;
            const double cx = (c - kv.cx) / kv.fx * Z, cy = (r - kv.cy) / kv.fy * Z;
            const float pe = float(kf_.e + Rv[0] * cx + Rv[1] * cy + Rv[2] * Z);
            const float pn = float(kf_.n + Rv[3] * cx + Rv[4] * cy + Rv[5] * Z);
            const float pu = float(kf_.u + Rv[6] * cx + Rv[7] * cy + Rv[8] * Z);
            if (pts_.size() >= p_.maxPoints) break;
            const uint64_t k = cellKey(pe, pn, pu, p_.cellM);
            if (cells_.count(k)) continue;
            cells_.emplace(k, uint32_t(pts_.size()));
            pts_.push_back({pe, pn, pu, lr[c]});
        }
    }
    kfGrey_ = grey.clone(); kf_ = v; kfH_ = heightM;
    return true;
}

cv::Mat render(const std::vector<MapPoint>& pts, const View& v, const std::vector<Path>& paths, float splatK,
               int maxSplat, float fogM) {
    const int w = v.cam.w, h = v.cam.h;
    // THE FOG: what nothing was seen of. A light grain, so it reads as
    // unknown and not as a white field.
    cv::Mat im(h, w, CV_8UC3);
    for (int r = 0; r < h; ++r) {
        cv::Vec3b* p = im.ptr<cv::Vec3b>(r);
        for (int c = 0; c < w; ++c) {
            uint32_t s = uint32_t(r) * 73856093u ^ uint32_t(c) * 19349663u;
            s ^= s >> 13; s *= 0x5bd1e995u; s ^= s >> 15;
            const int g = 226 + int(s % 17u);
            p[c] = cv::Vec3b(uchar(g), uchar(g), uchar(g + 2 > 255 ? 255 : g + 2));
        }
    }
    cv::Mat zb(h, w, CV_32F, cv::Scalar(1e30f));
    const double fx = v.cam.fx, fy = v.cam.fy, cx0 = v.cam.cx, cy0 = v.cam.cy;
    for (const MapPoint& q : pts) {
        double x, y, z;
        toCam(v, q.e, q.n, q.u, x, y, z);
        if (z < 0.5) continue;
        const double u = fx * x / z + cx0, vv = fy * y / z + cy0;
        const int s = std::max(1, std::min(maxSplat, int(splatK * fx / z + 0.5)));
        const int u0 = int(u) - s / 2, v0 = int(vv) - s / 2;
        if (u0 >= w || v0 >= h || u0 + s <= 0 || v0 + s <= 0) continue;
        // the grey level, inked a little darker, fading into the fog with distance
        const double a = 0.15 + 0.85 * std::exp(-z / fogM);
        const int ink = int(0.82 * q.g);
        const uchar c = uchar(std::max(0, std::min(255, int(232 + (ink - 232) * a))));
        const float zf = float(z);
        for (int r = std::max(0, v0); r < std::min(h, v0 + s); ++r) {
            float* zr = zb.ptr<float>(r);
            cv::Vec3b* ir = im.ptr<cv::Vec3b>(r);
            for (int k = std::max(0, u0); k < std::min(w, u0 + s); ++k)
                if (zf < zr[k]) { zr[k] = zf; ir[k] = cv::Vec3b(c, c, c); }
        }
    }
    for (const Path& p : paths) drawPath(im, v, p);
    return im;
}

void drawPath(cv::Mat& im, const View& v, const Path& p, float nearM) {
    if (p.pts.size() < 2) return;
    const double fx = v.cam.fx * double(im.cols) / double(v.cam.w), fy = v.cam.fy * double(im.rows) / double(v.cam.h);
    const double cx0 = v.cam.cx * double(im.cols) / double(v.cam.w), cy0 = v.cam.cy * double(im.rows) / double(v.cam.h);
    double run = 0;   // pixels along the path, for the dashes
    const cv::Rect box(0, 0, im.cols, im.rows);
    for (size_t i = 1; i < p.pts.size(); ++i) {
        double a[3], b[3];
        toCam(v, p.pts[i - 1].x, p.pts[i - 1].y, p.pts[i - 1].z, a[0], a[1], a[2]);
        toCam(v, p.pts[i].x, p.pts[i].y, p.pts[i].z, b[0], b[1], b[2]);
        if (a[2] < nearM && b[2] < nearM) continue;
        // CLIPPED AT THE NEAR PLANE: the part in front of the eye is drawn.
        if (a[2] < nearM || b[2] < nearM) {
            const double t = (nearM - a[2]) / (b[2] - a[2]);
            double* q = a[2] < nearM ? a : b;
            const double o[3] = {a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), double(nearM)};
            q[0] = o[0]; q[1] = o[1]; q[2] = o[2];
        }
        cv::Point2d pa(fx * a[0] / a[2] + cx0, fy * a[1] / a[2] + cy0), pb(fx * b[0] / b[2] + cx0, fy * b[1] / b[2] + cy0);
        // far off-screen coordinates: keep them in int range before clipping
        auto lim = [](cv::Point2d q) { return cv::Point(int(std::max(-1e5, std::min(1e5, q.x))), int(std::max(-1e5, std::min(1e5, q.y)))); };
        cv::Point ia = lim(pa), ib = lim(pb);
        const double len = std::hypot(pb.x - pa.x, pb.y - pa.y);
        const bool on = !p.dashed || std::fmod(run, 24.0) < 14.0;
        run += len;
        if (!on) continue;
        if (cv::clipLine(box, ia, ib)) cv::line(im, ia, ib, p.col, p.width, cv::LINE_AA);
    }
}

}  // namespace kpm
