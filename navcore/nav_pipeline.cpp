#include "nav_pipeline.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

VoxelMapParams fineMapParams(const DepthCamera& cam, float cell, int stride,
                             float subpixelPx) {
    const CamParams& cp = cam.params();
    const float s = std::max(0.02f, subpixelPx);
    VoxelMapParams mp;
    mp.cell = cell;
    mp.depthSigCoef = s / (cam.fpx() * cp.baselineM);
    mp.maxIntegM = std::sqrt(cell * cam.fpx() * cp.baselineM / s) * 0.75f;
    mp.integrateStride = stride;
    mp.minIntegM = cam.fpx() * cp.baselineM / 126.f * 1.2f;
    return mp;
}

std::vector<float> obstacleDistanceFromFrame(const cv::Mat& depthM,
                                             const DepthCamera& cam,
                                             const CamPose& attitude,
                                             int bins, float elBandDeg,
                                             int minPixels, int stride,
                                             float maxM, float bodyHalfM) {
    bins = std::max(1, bins);
    std::vector<float> out(size_t(bins), -1.f);
    if (depthM.empty() || depthM.type() != CV_32F) return out;
    // Body frame: position at the origin, heading zero, so an azimuth is a
    // bearing from the nose. Roll and pitch stay: they decide which pixels
    // look level.
    CamPose body;
    body.rollDeg = attitude.rollDeg;
    body.pitchDeg = attitude.pitchDeg;
    // Per-sector histogram at 0.1 m: robust k-th nearest without sorting.
    const float res = 0.1f;
    const int nb = std::max(1, int(maxM / res) + 1);
    std::vector<int> hist(size_t(bins) * nb, 0), count(size_t(bins), 0);
    const float sinBand = std::sin(elBandDeg * 3.14159265f / 180.f);
    stride = std::max(1, stride);
    const CamRot bodyRot(body);
    for (int v = 0; v < depthM.rows; v += stride) {
        const float* row = depthM.ptr<float>(v);
        for (int u = 0; u < depthM.cols; u += stride) {
            const float r = row[u];
            if (!(r > 0.f)) continue;
            float dx, dy, dz;
            cam.rayFor(bodyRot, u, v, dx, dy, dz);     // unit ray, body frame
            if (std::fabs(dz) > sinBand && std::fabs(dz) * r > bodyHalfM) continue;       // not at our height
            const float horiz = r * std::sqrt(std::max(0.f, 1.f - dz * dz));
            if (horiz > maxM) continue;
            float az = std::atan2(dx, dy) * 180.f / 3.14159265f;   // cw from nose
            if (az < 0.f) az += 360.f;
            const int b = int(az / (360.f / float(bins)) + 0.5f) % bins;
            ++hist[size_t(b) * nb + std::min(nb - 1, int(horiz / res))];
            ++count[size_t(b)];
        }
    }
    for (int b = 0; b < bins; ++b) {
        if (count[size_t(b)] < minPixels) continue;      // unknown, not clear
        int acc = 0;
        for (int i = 0; i < nb; ++i) {
            acc += hist[size_t(b) * nb + i];
            if (acc >= minPixels) { out[size_t(b)] = (float(i) + 0.5f) * res; break; }
        }
    }
    return out;
}

GroundSeen groundSeenFromFrame(const cv::Mat& depthM, const DepthCamera& cam, const CamPose& attitude, float heightM,
                               float needM, int bins, int minPixels, int stride) {
    GroundSeen out;
    out.to.assign(size_t(std::max(1, bins)), -1.f);
    out.back.assign(out.to.size(), 1.f);
    if (depthM.empty() || depthM.type() != CV_32F || heightM < 0.5f) return out;
    CamPose body;
    body.rollDeg = attitude.rollDeg;
    body.pitchDeg = attitude.pitchDeg;
    const CamRot rot(body);
    // As far as one pixel of disparity reaches; ground is asked for to half of it.
    const float reach = 0.5f * std::min(20.f, cam.fpx() * cam.params().baselineM);
    const float from = std::min(needM, 0.6f * reach);             // (a short-sighted camera: nearer)
    const float res = 0.25f, maxM = 25.f;
    const int nb = int(maxM / res) + 1;
    std::vector<int> hist(out.to.size() * size_t(nb), 0), asked(out.to.size(), 0), came(out.to.size(), 0);
    for (int v = 0; v < depthM.rows; v += stride) {
        const float* row = depthM.ptr<float>(v);
        for (int u = 0; u < depthM.cols; u += stride) {
            float dx, dy, dz;
            cam.rayFor(rot, u, v, dx, dy, dz);
            if (dz > -0.017f) continue;                           // from a degree below level down
            const float level = std::sqrt(std::max(0.f, 1.f - dz * dz)), r = row[u];
            float az = std::atan2(dx, dy) * 180.f / 3.14159265f;
            if (az < 0.f) az += 360.f;
            const size_t b = size_t(int(az / (360.f / float(bins)) + 0.5f) % bins);
            const float ground = heightM * level / -dz;           // where it would meet open, level ground
            if (ground > from && ground < reach) { ++asked[b]; came[b] += r > 0.f; }
            if (r > 0.f) ++hist[b * size_t(nb) + size_t(std::min(nb - 1, int(r * level / res)))];
        }
    }
    for (size_t b = 0; b < out.to.size(); ++b) {
        for (int i = nb - 1, acc = 0; i >= 0; --i)
            if ((acc += hist[b * size_t(nb) + size_t(i)]) >= minPixels) { out.to[b] = (float(i) + 0.5f) * res; break; }
        if (asked[b] >= 12) out.back[b] = float(came[b]) / float(asked[b]);
    }
    return out;
}

int closeUnseen(std::vector<float>& ring, const GroundSeen& ground, const DepthCamera& cam, float needM, float minBack) {
    const int n = int(ring.size());
    if (n == 0 || ground.to.size() != ring.size() || ground.back.size() != ring.size()) return 0;
    const float half = cam.params().hfovDeg * 0.5f - 4.f, bin = 360.f / float(n);
    int filled = 0;
    for (int i = 0; i < n; ++i) {
        const float a = i <= n / 2 ? float(i) * bin : float(i - n) * bin;
        const float to = ground.to[size_t(i)];
        if (std::fabs(a) > half || ring[size_t(i)] > 0.f || to >= needM || ground.back[size_t(i)] >= minBack) continue;
        ring[size_t(i)] = to > 0.f ? std::max(0.6f, to) : 0.5f * needM;
        ++filled;
    }
    return filled;
}

int closeWindows(std::vector<float>& ring, float maxGapM, float maxRangeM) {
    const int n = int(ring.size());
    if (n < 12) return 0;
    const float bin = 2.f * 3.14159265f / float(n);
    const std::vector<float> in = ring;
    const auto at = [&](int i) { return in[size_t(((i % n) + n) % n)]; };
    const auto known = [&](int i) { const float d = at(i); return d > 0.f && d <= maxRangeM; };
    const int flank = 3;
    int filled = 0;
    for (int i = 0; i < n; ++i) {
        if (at(i) > 0.f || !known(i - 1)) continue;             // a run without a return begins here
        int len = 1;
        while (len < n / 4 && !(at(i + len) > 0.f)) ++len;
        bool wall = true;
        for (int k = 1; k <= flank && wall; ++k) wall = known(i - k) && known(i + len - 1 + k);
        if (!wall) continue;
        // One straight line through three points on either side of it.
        double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
        const int m = 2 * flank;
        float px[2 * 3], py[2 * 3];
        for (int k = 0; k < m; ++k) {
            const int j = k < flank ? i - flank + k : i + len + (k - flank);
            const float a = float(j) * bin, d = at(j);
            px[k] = d * std::sin(a); py[k] = d * std::cos(a);
            sx += px[k]; sy += py[k];
        }
        sx /= m; sy /= m;
        for (int k = 0; k < m; ++k) {
            sxx += (px[k] - sx) * (px[k] - sx); syy += (py[k] - sy) * (py[k] - sy); sxy += (px[k] - sx) * (py[k] - sy);
        }
        const double th = 0.5 * std::atan2(2 * sxy, sxx - syy), nx = -std::sin(th), ny = std::cos(th);   // its normal
        const double c = nx * sx + ny * sy;
        double worst = 0;
        for (int k = 0; k < m; ++k) worst = std::max(worst, std::fabs(nx * px[k] + ny * py[k] - c));
        const float gap = std::hypot(px[flank] - px[flank - 1], py[flank] - py[flank - 1]);
        if (worst > 0.05 + 0.03 * std::sqrt(sx * sx + sy * sy) || gap > maxGapM) continue;
        for (int k = 0; k < len; ++k) {
            const float a = float(i + k) * bin;
            const double q = nx * std::sin(a) + ny * std::cos(a);
            if (std::fabs(q) < 1e-3) continue;
            const float d = float(c / q);
            if (d > 0.f && d <= maxRangeM * 1.5f) { ring[size_t(((i + k) % n + n) % n)] = d; ++filled; }
        }
    }
    return filled;
}

void NavPipeline::init(const DepthCamera& cam, const NavPipelineParams& p,
                       const CamPose& origin) {
    cam_ = &cam;
    p_ = p;
    mp_ = fineMapParams(cam, p.cell, p.stride, p.subpixelPx);
    mp_.maxCarveM = p.maxCarveM;
    if (p.mapSpanM > 0.f) mp_.nx = mp_.ny = int(std::ceil(p.mapSpanM / p.cell));

    TrajParams tp;
    tp.robotR = p.robotR;
    tp.vMax = p.vMax;
    tp.dt = 0.1f;
    tp.goalWeight = p.goalWeight;
    tp.coreFrac = p.coreFrac;
    traj_.reset(new TrajectoryPlanner(tp));

    reset(origin);
}

void NavPipeline::reset(const CamPose& origin) {
    // THE EYE IN THE MIDDLE OF ITS LAYER, not on the seam between two. A quarter of
    // nz cells above the map's floor is a cell boundary, so the layer a leg's core
    // is checked in was the one wholly ABOVE the camera: seen only by rays that go
    // up and hit something. Under trees they do; in the open they meet the sky,
    // which gives no return, and no leg was certified at all (the town, 24 headings:
    // 0.0-0.1 m, every one ending at air not seen). In the middle, the rays that
    // look a few degrees down on the ground confirm it.
    float u = origin.u;
    if (p_.legCoreM > 0.f) {
        const float at = float(mp_.nz) * 0.25f;
        u += (at - std::floor(at) - 0.5f) * mp_.cell;
    }
    map_.init(mp_, origin.e, origin.n, u);
    if (p_.seedBodyM > 0.f)
        map_.seedFree(origin.e, origin.n, origin.u, p_.seedBodyM);
    BearingFieldParams bp;
    bp.maxRangeM = 30.f;
    bp.minFillFrac = p_.fillFrac;
    bp.tableTolDeg = p_.bearingTableTolDeg;
    bfield_.init(bp);
    // The planner too: it holds its last choice for hysteresis, and a choice
    // made from another vantage is not a reason to prefer anything here.
    if (traj_) traj_.reset(new TrajectoryPlanner(traj_->params()));
    frames_ = 0;
}

float NavPipeline::straightFreeM(const CamPose& from, float azDeg,
                                 float maxM, float elDeg, float* seenAt) const {
    if (seenAt) *seenAt = 0.f;
    if (!cam_) return 0.f;
    // NOTHING PAST THE MARKING RANGE. Returns beyond maxIntegM are never
    // marked OCCUPIED -- that is what the honest range means -- but the rays
    // that pass BESIDE an object out there still carve FREE up to maxCarveM.
    // So a trunk at 3 m, with a 2.5 m marking range, sits in the map as a
    // column of UNKNOWN inside a sea of FREE, and a coreFrac-0 ball walks
    // straight past it. Found by test_voxel_nav's closed loop: legs certified
    // to 5.25 m whose ground-truth clearance was 0.10 m. A ball is only
    // evidence where every cell it touches COULD have been marked.
    maxM = std::min(maxM, mp_.maxIntegM - p_.robotR);
    const float a = azDeg * 3.14159265f / 180.f;
    const float el = elDeg * 3.14159265f / 180.f;
    const float de = std::sin(a) * std::cos(el), dn = std::cos(a) * std::cos(el);
    const float du = std::sin(el);
    const float step = mp_.cell * 0.5f;     // no sample skips a whole cell
    float d = 0.f, ended = 0.f;
    bool open = true;
    for (float t = step; t <= maxM + 1e-4f; t += step) {
        const float x = from.e + de * t, y = from.n + dn * t, z = from.u + du * t;
        if (!map_.sphereClear(x, y, z, p_.robotR, p_.coreFrac)) { if (seenAt) *seenAt = t - step; return open ? d : ended; }
        if (!open) continue;                                  // past the end: only looking for what was seen
        bool ok = map_.stateAt(x, y, z) == VoxelMap::FREE;
        if (ok && p_.legCoreM > 0.f) ok = coreFree(x, y, z, p_.legCoreM, from.e, from.n);
        if (!ok) {
            if (!seenAt) return d;
            open = false; ended = d;
            continue;
        }
        d = t;
    }
    if (seenAt) *seenAt = std::max(0.f, maxM);
    return d;
}

bool NavPipeline::coreFree(float x, float y, float z, float r,
                           float sx, float sy) const {
    const float h = mp_.cell * 0.5f;
    int x0, y0, x1, y1, cz, dummy;
    map_.worldToCell(x - r, y - r, z, x0, y0, cz);
    map_.worldToCell(x + r, y + r, z, x1, y1, dummy);
    for (int cy = y0; cy <= y1; ++cy)
        for (int cx = x0; cx <= x1; ++cx) {
            float bx, by, bz; map_.cellCentre(cx, cy, cz, bx, by, bz);
            // Nearest point of the cell's square to (x,y): box, not centre --
            // the same correction sphereClear needed.
            const float nx = std::max(0.f, std::fabs(x - bx) - h);
            const float ny = std::max(0.f, std::fabs(y - by) - h);
            if (nx * nx + ny * ny > r * r) continue;
            const float qx = std::max(0.f, std::fabs(sx - bx) - h);
            const float qy = std::max(0.f, std::fabs(sy - by) - h);
            if (qx * qx + qy * qy <= r * r) continue;         // standing in it
            if (!map_.inBounds(cx, cy, cz)) return false;     // unknown
            if (map_.stateAt(bx, by, bz) != VoxelMap::FREE) return false;
        }
    return true;
}

cv::Mat NavPipeline::renderFpv(const CamPose& pose, int w, int h,
                               float hfovDeg) const {
    return renderFpv(map_, mp_.maxIntegM, bfield_, p_.farRangeM, pose, w, h, hfovDeg);
}

cv::Mat NavPipeline::renderFpv(const VoxelMap& map, float maxIntegM,
                               const BearingField& field, float farRangeM,
                               const CamPose& pose, int w, int h, float hfovDeg) {
    return renderFpv(std::vector<VoxelMap::Layer>{{&map, 0.f, maxIntegM}}, maxIntegM, field,
                     farRangeM, pose, w, h, hfovDeg);
}

cv::Mat NavPipeline::renderFpv(const std::vector<VoxelMap::Layer>& fine, float maxIntegM,
                               const BearingField& field, float farRangeM,
                               const CamPose& pose, int w, int h, float hfovDeg) {
    cv::Mat maskNear, maskFar;
    cv::Mat fpv = VoxelMap::renderLadder(fine, pose.e, pose.n, pose.u,
                                         pose.yawDeg, pose.pitchDeg, w, h,
                                         hfovDeg, FpvStyle(), &maskNear);
    const cv::Mat far_ = BearingField::render(field, pose.yawDeg,
                                              pose.pitchDeg, w, h, hfovDeg,
                                              maxIntegM, farRangeM,
                                              pose.u, &maskFar);
    for (int v = 0; v < fpv.rows; ++v) {
        const uchar* mn = maskNear.ptr<uchar>(v);
        const uchar* mf = maskFar.ptr<uchar>(v);
        const cv::Vec3b* fr = far_.ptr<cv::Vec3b>(v);
        cv::Vec3b* out = fpv.ptr<cv::Vec3b>(v);
        for (int u = 0; u < fpv.cols; ++u)
            if (!mn[u] && mf[u]) out[u] = fr[u];
    }
    return fpv;
}

GeneralResult NavPipeline::step(const cv::Mat& depthM, const CamPose& pose) {
    if (!cam_ || depthM.empty()) {
        GeneralResult r; r.blocked = true; return r;
    }
    map_.integrate(depthM, *cam_, pose);
    // A no-op while the pose is fixed -- recentre returns early on a zero
    // shift -- and required the moment a translation estimate exists.
    map_.recentre(pose.e, pose.n, pose.u);
    bfield_.update(depthM, *cam_, pose, 1);
    ++frames_;
    // Awareness comes from the bearing field; it scores a DIRECTION and
    // nothing else. Every safety test in plan() reads map_ alone.
    const TrajectoryPlanner::FarBearings fb{&bfield_, p_.farRangeM};
    return traj_->plan(map_, pose.e, pose.n, pose.u, pose.yawDeg,
                       pose.yawDeg, 0.f, {}, &fb);
}

}  // namespace sim
