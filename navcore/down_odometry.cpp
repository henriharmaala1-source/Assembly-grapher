#include "down_odometry.hpp"

#include <cmath>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include "vio.hpp"
#include "wind_hold.hpp"

namespace nav {
namespace {
constexpr double kPi = 3.14159265358979323846;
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

DownOdometry::~DownOdometry() {
    delete static_cast<sim::DepthVio*>(vio_);
    delete static_cast<sim::DepthCamera*>(cam_);
}

void DownOdometry::init(const geo::Pinhole& pin) {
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



// The IMU's attitude and the rangefinder's height, kept for whoever asks.
void DownOdometry::sense(const Sense& s) {
    imuRoll_ = s.rollDeg; imuPitch_ = s.pitchDeg; imuYaw_ = s.yawDeg;
    rfOk_ = s.rangeOk;
    if (s.rangeOk) rf_ = s.heightM;                  // no return: the last good one stands
}

void DownOdometry::reset(double e, double n, const Sense& s, double ekfHeightM) {
    if (!vio_) return;
    sim::CamPose a;
    a.e = float(e); a.n = float(n); a.u = float(ekfHeightM); a.yawDeg = s.yawDeg;
    static_cast<sim::DepthVio*>(vio_)->reset(downPose(a, s.rollDeg, s.pitchDeg));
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
    rfOk_ = s.rangeOk;
    if (s.rangeOk) rf_ = s.heightM;
    offset_ = rf_ - ekfHeightM;       // the ground under the start, against the EKF's zero
    hUsed_ = rf_;
}

void DownOdometry::imuAccel(double aE, double aN, double t) {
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

void DownOdometry::headingUpdate(const sim::CamPose& imu, const sim::CamPose& vio, double t) {
    const double d = std::remainder(noseHeading(imu) - noseHeading(vio), 360.0);
    if (!hdgInit_) { hdgF_ = d; hdgInit_ = true; hdgT_ = t; return; }
    const double dt = std::max(0.0, t - hdgT_);
    hdgT_ = t;
    const double k = std::min(1.0, dt / std::max(0.1, double(hdgTau_)));
    hdgF_ += k * std::remainder(d - hdgF_, 360.0);
}

void DownOdometry::scaleUpdate(double rawE, double rawN, bool good, double t) {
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

void DownOdometry::turn(double& dE, double& dN) const {
    if (!hdgOn_ || !hdgInit_) return;
    const double c = std::cos(hdgF_ * kPi / 180.0), s = std::sin(hdgF_ * kPi / 180.0);
    const double e = dE * c + dN * s, n = -dE * s + dN * c;
    dE = e; dN = n;
}

void DownOdometry::beamPut(double e, double n, float elev) {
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

bool DownOdometry::beamGet(double e, double n, float& elev, int* kind) const {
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

bool DownOdometry::pxGet(double e, double n, float& elev, float& sigma) const {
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
void DownOdometry::parallaxUpdate(const cv::Mat& grey, const sim::CamPose& imu, double ekfH, double t) {
    const sim::DepthCamera& cam = *static_cast<sim::DepthCamera*>(cam_);
    if (px_.empty()) px_.assign(256 * 256, PxCell());
    // The old frame: the newest within 1 s that is at least the baseline back.
    const PxFrame* old = nullptr;
    for (auto it = pxHist_.rbegin(); it != pxHist_.rend(); ++it) {
        if (t - it->t > 1.0) break;
        if (std::hypot(outE_ - it->e, outN_ - it->n) >= fp_.pxBaselineM) { old = &*it; break; }
    }
    auto keep = [&]() {
        pxHist_.push_back({grey.clone(), imu, outE_, outN_, ekfH, t});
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
    const int w = grey.cols, h = grey.rows;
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
    cv::calcOpticalFlowPyrLK(grey, old->grey, cur, prv, st, err, {15, 15}, 2, tc, cv::OPTFLOW_USE_INITIAL_FLOW);
    cv::calcOpticalFlowPyrLK(old->grey, grey, prv, back, st2, err, {15, 15}, 2, tc, cv::OPTFLOW_USE_INITIAL_FLOW);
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

bool DownOdometry::stepFused(const cv::Mat& grey, const Sense& s, double ekfH, double t) {
    auto* vio = static_cast<sim::DepthVio*>(vio_);
    const sim::DepthCamera& cam = *static_cast<sim::DepthCamera*>(cam_);
    const float rollI = s.rollDeg, pitchI = s.pitchDeg;
    sim::CamPose air;
    air.yawDeg = s.yawDeg;
    const sim::CamPose imu = downPose(air, rollI, pitchI);
    // 1. THE SURFACE UNDER THE BEAM.
    sense(s);                                        // rf_: vertical height over what the beam hit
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
    const int w = grey.cols, h = grey.rows;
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
    const sim::VioResult r = vio->step(grey, depth, imu);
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
    if (fp_.parallax) parallaxUpdate(grey, imu, ekfH, t);
    e_ = outE_; n_ = outN_;
    ve_ = vfE_; vn_ = vfN_;
    return valid_;
}

bool DownOdometry::step(const cv::Mat& grey, const Sense& s, double ekfHeightM, double t) {
    if (!started_ || grey.empty()) return false;
    if (fp_.on) return stepFused(grey, s, ekfHeightM, t);
    auto* vio = static_cast<sim::DepthVio*>(vio_);
    const sim::DepthCamera& cam = *static_cast<sim::DepthCamera*>(cam_);
    // THE HEIGHT: the rangefinder where it agrees with the EKF (+ the ground
    // offset it has learned), else the EKF with that offset.
    sense(s);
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
    const float rI = s.rollDeg, pI = s.pitchDeg;
    sim::CamPose air;
    air.yawDeg = s.yawDeg;
    const sim::CamPose imu = downPose(air, rI, pI);
    // MONO + HEIGHT: each pixel's ray, by the IMU's attitude, cut against the
    // ground plane heightM below the lens.
    const int w = grey.cols, h = grey.rows;
    cv::Mat depth(h, w, CV_32F);
    for (int v = 0; v < h; ++v) {
        float* row = depth.ptr<float>(v);
        for (int u = 0; u < w; ++u) {
            float dx, dy, dz;
            cam.rayFor(imu, float(u), float(v), dx, dy, dz);
            row[u] = dz < -0.05f ? heightM / -dz : 0.f;
        }
    }
    const sim::VioResult r = vio->step(grey, depth, imu);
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


}  // namespace nav
