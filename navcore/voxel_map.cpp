#include "voxel_map.hpp"

#include <cstddef>

#include <vector>
#include <algorithm>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include <opencv2/imgproc.hpp>
#include <opencv2/core/utility.hpp>
#if defined(_MSC_VER)
#include <intrin.h>
#endif

namespace sim {

namespace {
// Relaxed atomics on the map's own float cells, for integrateBanded. C++17
// has no atomic_ref, so these are the compilers' intrinsics -- one line each,
// the same logic on every platform.
inline uint32_t loadBits(const float* p) {
#if defined(_MSC_VER)
    return uint32_t(__iso_volatile_load32(reinterpret_cast<const volatile __int32*>(p)));
#else
    return __atomic_load_n(reinterpret_cast<const uint32_t*>(p), __ATOMIC_RELAXED);
#endif
}
inline bool casBits(float* p, uint32_t& expected, uint32_t desired) {
#if defined(_MSC_VER)
    const uint32_t prev = uint32_t(_InterlockedCompareExchange(reinterpret_cast<volatile long*>(p), long(desired), long(expected)));
#else
    uint32_t prev = expected;
    __atomic_compare_exchange_n(reinterpret_cast<uint32_t*>(p), &prev, desired, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED);
#endif
    const bool ok = prev == expected;
    expected = prev;
    return ok;
}
inline void orBits(uint64_t* p, uint64_t m) {
#if defined(_MSC_VER)
    _InterlockedOr64(reinterpret_cast<volatile __int64*>(p), __int64(m));
#else
    __atomic_fetch_or(p, m, __ATOMIC_RELAXED);
#endif
}
inline void addI32(int32_t* p, int32_t v) {
#if defined(_MSC_VER)
    _InterlockedExchangeAdd(reinterpret_cast<volatile long*>(p), long(v));
#else
    __atomic_fetch_add(p, v, __ATOMIC_RELAXED);
#endif
}
inline int floorDiv(int a, int b) { const int q = a / b; return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q; }
inline int posMod(int a, int m) { const int r = a % m; return r < 0 ? r + m : r; }
inline uint32_t bitsOf(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
inline float floatOf(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }
}  // namespace

// Half-width of the height colour key, metres: red at your altitude, green at
// HEIGHT_KEY_M below, blue at HEIGHT_KEY_M above. Shared by the isometric and
// first-person renderers so the two panes cannot disagree about what a colour
// means -- that is the whole value of having a key.
//
// It was 8 m, which was wrong in both views for the same reason: the terrain
// sits ~2 m under the aircraft, and at 8 m that is still three quarters of the
// way to "at your altitude". The ground rendered red. Red has to mean "this
// will hit you", so the band has to be about the size of the thing that would.
static const float HEIGHT_KEY_M = 3.5f;

void VoxelMap::init(const VoxelMapParams& p, float cx, float cy, float cz) {
    p_ = p;
    log_.assign(size_t(p_.nx) * p_.ny * p_.nz, 0.f);
    ox_ = cx - p_.nx * p_.cell * 0.5f;
    oy_ = cy - p_.ny * p_.cell * 0.5f;
    oz_ = cz - p_.nz * p_.cell * 0.25f;   // more headroom above than below
    gox_ = goy_ = goz_ = 0;
    rebuildBlocks();
}

// ------------------------------------------------------------- inflated layer
size_t VoxelMap::slotOf(int x, int y, int z) const {
    const int bx = posMod(floorDiv(x + gox_, kBlock), bnx_);
    const int by = posMod(floorDiv(y + goy_, kBlock), bny_);
    const int bz = posMod(floorDiv(z + goz_, kBlock), bnz_);
    return (size_t(bz) * size_t(bny_) + size_t(by)) * size_t(bnx_) + size_t(bx);
}

void VoxelMap::slotOfIndex(size_t at, size_t& slot) const {
    const size_t nxy = size_t(p_.nx) * size_t(p_.ny);
    const int z = int(at / nxy);
    const size_t r = at % nxy;
    slot = slotOf(int(r % size_t(p_.nx)), int(r / size_t(p_.nx)), z);
}

void VoxelMap::noteChange(size_t at, float was, float now) {
    const int dOcc = int(now > p_.occThresh) - int(was > p_.occThresh);
    const int dNf = int(!(now < p_.freeThresh)) - int(!(was < p_.freeThresh));
    if (!dOcc && !dNf) return;
    size_t s;
    slotOfIndex(at, s);
    bOcc_[s] += dOcc;
    bNotFree_[s] += dNf;
}

void VoxelMap::noteChangeAtomic(size_t at, float was, float now) {
    const int dOcc = int(now > p_.occThresh) - int(was > p_.occThresh);
    const int dNf = int(!(now < p_.freeThresh)) - int(!(was < p_.freeThresh));
    if (!dOcc && !dNf) return;
    size_t s;
    slotOfIndex(at, s);
    if (dOcc) addI32(&bOcc_[s], dOcc);
    if (dNf) addI32(&bNotFree_[s], dNf);
}

void VoxelMap::recountBlocks(std::vector<int32_t>& occ, std::vector<int32_t>& notFree) const {
    occ.assign(size_t(bnx_) * bny_ * bnz_, 0);
    notFree.assign(occ.size(), 0);
    for (int z = 0; z < p_.nz; ++z)
        for (int y = 0; y < p_.ny; ++y)
            for (int x = 0; x < p_.nx; ++x) {
                const float l = log_[idx(x, y, z)];
                const size_t sl = slotOf(x, y, z);
                occ[sl] += int(l > p_.occThresh);
                notFree[sl] += int(!(l < p_.freeThresh));
            }
}

void VoxelMap::rebuildBlocks() {
    // Two blocks of slack per axis: a window n cells wide spans at most
    // n/8 + 1 world blocks, so no two of them ever share a ring slot.
    bnx_ = p_.nx / kBlock + 2;
    bny_ = p_.ny / kBlock + 2;
    bnz_ = p_.nz / kBlock + 2;
    // THE CELLS ARE ALL UNKNOWN HERE (init has just zeroed them), so nothing is
    // occupied and every cell is "not free": a block's count is its size. This
    // used to be found by reading all 5.5 M cells back -- 40-80 ms, and the
    // slowest frame of every stop. blocksMatch() still counts them, in tests.
    bOcc_.assign(size_t(bnx_) * bny_ * bnz_, 0);
    bNotFree_.assign(bOcc_.size(), 0);
    auto inRing = [](int n, int g, int slots) {      // window cells per ring slot, one axis
        std::vector<int32_t> c(static_cast<size_t>(slots), 0);
        for (int i = 0; i < n; ++i) ++c[size_t(posMod(floorDiv(i + g, kBlock), slots))];
        return c;
    };
    const auto cx = inRing(p_.nx, gox_, bnx_), cy = inRing(p_.ny, goy_, bny_), cz = inRing(p_.nz, goz_, bnz_);
    for (int z = 0; z < bnz_; ++z)
        for (int y = 0; y < bny_; ++y)
            for (int x = 0; x < bnx_; ++x)
                bNotFree_[(size_t(z) * size_t(bny_) + size_t(y)) * size_t(bnx_) + size_t(x)] =
                    cx[size_t(x)] * cy[size_t(y)] * cz[size_t(z)];
}

bool VoxelMap::blocksHold(const std::vector<int32_t>& cnt, int x0, int y0, int z0, int x1, int y1,
                          int z1) const {
    const int bx0 = floorDiv(x0 + gox_, kBlock), bx1 = floorDiv(x1 + gox_, kBlock);
    const int by0 = floorDiv(y0 + goy_, kBlock), by1 = floorDiv(y1 + goy_, kBlock);
    const int bz0 = floorDiv(z0 + goz_, kBlock), bz1 = floorDiv(z1 + goz_, kBlock);
    for (int bz = bz0; bz <= bz1; ++bz)
        for (int by = by0; by <= by1; ++by)
            for (int bx = bx0; bx <= bx1; ++bx) {
                const size_t sl = (size_t(posMod(bz, bnz_)) * size_t(bny_) + size_t(posMod(by, bny_))) * size_t(bnx_) +
                                  size_t(posMod(bx, bnx_));
                if (cnt[sl] != 0) return true;
            }
    return false;
}

void VoxelMap::worldToCell(float wx, float wy, float wz, int& x, int& y, int& z) const {
    x = int(std::floor((wx - ox_) / p_.cell));
    y = int(std::floor((wy - oy_) / p_.cell));
    z = int(std::floor((wz - oz_) / p_.cell));
}
void VoxelMap::cellCentre(int x, int y, int z, float& wx, float& wy, float& wz) const {
    wx = ox_ + (x + 0.5f) * p_.cell;
    wy = oy_ + (y + 0.5f) * p_.cell;
    wz = oz_ + (z + 0.5f) * p_.cell;
}

void VoxelMap::imprint(const VoxelWorld& truth, float cx, float cy, float cz,
                       float radiusM, float halfHeightM) {
    int x0, y0, z0, x1, y1, z1;
    worldToCell(cx - radiusM, cy - radiusM, cz - halfHeightM, x0, y0, z0);
    worldToCell(cx + radiusM, cy + radiusM, cz + halfHeightM, x1, y1, z1);
    const float q = p_.cell * 0.3f;          // corner-inset sample offsets
    const float r2 = radiusM * radiusM;
    for (int z = std::max(0, z0); z <= std::min(p_.nz - 1, z1); ++z)
        for (int y = std::max(0, y0); y <= std::min(p_.ny - 1, y1); ++y)
            for (int x = std::max(0, x0); x <= std::min(p_.nx - 1, x1); ++x) {
                float wx, wy, wz; cellCentre(x, y, z, wx, wy, wz);
                if ((wx - cx) * (wx - cx) + (wy - cy) * (wy - cy) > r2) continue;
                bool solid = false;
                for (int k = 0; k < 8 && !solid; ++k) {
                    int tx, ty, tz;
                    truth.worldToCell(wx + ((k & 1) ? q : -q), wy + ((k & 2) ? q : -q),
                                      wz + ((k & 4) ? q : -q), tx, ty, tz);
                    solid = truth.solid(tx, ty, tz);
                }
                const size_t i = idx(x, y, z);
                const float was = log_[i];
                log_[i] = solid ? p_.lClamp : -p_.lClamp;
                noteChange(i, was, log_[i]);
            }
}

bool VoxelMap::discFree(float x, float y, float z, float r, float halfH) const {
    int x0, y0, z0, x1, y1, z1;
    worldToCell(x - r, y - r, z - halfH, x0, y0, z0);
    worldToCell(x + r, y + r, z + halfH, x1, y1, z1);
    if (x0 < 0 || y0 < 0 || z0 < 0 || x1 >= p_.nx || y1 >= p_.ny || z1 >= p_.nz) return false;
    if (useBlocks_ && !bNotFree_.empty() && !blocksHold(bNotFree_, x0, y0, z0, x1, y1, z1)) return true;
    const float h = p_.cell * 0.5f, r2 = r * r;
    for (int cz = z0; cz <= z1; ++cz)
        for (int cy = y0; cy <= y1; ++cy)
            for (int cx = x0; cx <= x1; ++cx) {
                float bx, by, bz;
                cellCentre(cx, cy, cz, bx, by, bz);
                const float nx = std::max(0.f, std::fabs(x - bx) - h), ny = std::max(0.f, std::fabs(y - by) - h);
                if (nx * nx + ny * ny > r2) continue;
                if (!(log_[idx(cx, cy, cz)] < p_.freeThresh)) return false;
            }
    return true;
}

bool VoxelMap::occupiedNear(float x, float y, float z, float R) const {
    int x0, y0, z0, x1, y1, z1;
    worldToCell(x - R, y - R, z - R, x0, y0, z0);
    worldToCell(x + R, y + R, z + R, x1, y1, z1);
    x0 = std::max(0, x0); y0 = std::max(0, y0); z0 = std::max(0, z0);
    x1 = std::min(p_.nx - 1, x1); y1 = std::min(p_.ny - 1, y1); z1 = std::min(p_.nz - 1, z1);
    if (x0 > x1 || y0 > y1 || z0 > z1) return false;
    if (useBlocks_ && !bOcc_.empty() && !blocksHold(bOcc_, x0, y0, z0, x1, y1, z1)) return false;
    const float h = p_.cell * 0.5f, R2 = R * R;
    for (int cz = z0; cz <= z1; ++cz)
        for (int cy = y0; cy <= y1; ++cy)
            for (int cx = x0; cx <= x1; ++cx) {
                if (!(log_[idx(cx, cy, cz)] > p_.occThresh)) continue;
                float bx, by, bz;
                cellCentre(cx, cy, cz, bx, by, bz);
                const float nx = std::max(0.f, std::fabs(x - bx) - h), ny = std::max(0.f, std::fabs(y - by) - h),
                            nz = std::max(0.f, std::fabs(z - bz) - h);
                if (nx * nx + ny * ny + nz * nz <= R2) return true;
            }
    return false;
}

void VoxelMap::seedFree(float cx, float cy, float cz, float radiusM) {
    int x0, y0, z0, x1, y1, z1;
    worldToCell(cx - radiusM, cy - radiusM, cz - radiusM, x0, y0, z0);
    worldToCell(cx + radiusM, cy + radiusM, cz + radiusM, x1, y1, z1);
    const float r2 = radiusM * radiusM;
    for (int z = z0; z <= z1; ++z)
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                if (!inBounds(x, y, z)) continue;
                float wx, wy, wz; cellCentre(x, y, z, wx, wy, wz);
                float dx = wx-cx, dy = wy-cy, dz = wz-cz;
                if (dx*dx + dy*dy + dz*dz > r2) continue;
                const size_t i = idx(x, y, z);
                const float was = log_[i];
                log_[i] = -p_.lClamp;
                noteChange(i, was, log_[i]);
            }
}

VoxelMap::State VoxelMap::stateAt(float wx, float wy, float wz) const {
    int x, y, z; worldToCell(wx, wy, wz, x, y, z);
    if (!inBounds(x, y, z)) return UNKNOWN;
    float l = log_[idx(x, y, z)];
    if (l > p_.occThresh) return OCCUPIED;
    if (l < p_.freeThresh) return FREE;
    return UNKNOWN;
}

VoxelMap::Hit VoxelMap::raycast(float px, float py, float pz,
                                float dx, float dy, float dz,
                                float maxRange) const {
    Hit h;
    float len = std::sqrt(dx*dx + dy*dy + dz*dz);
    if (len < 1e-9f) return h;
    dx /= len; dy /= len; dz /= len;

    int x, y, z; worldToCell(px, py, pz, x, y, z);
    const int sx = dx > 0 ? 1 : (dx < 0 ? -1 : 0);
    const int sy = dy > 0 ? 1 : (dy < 0 ? -1 : 0);
    const int sz = dz > 0 ? 1 : (dz < 0 ? -1 : 0);

    const float INF = 1e30f;
    auto firstT = [&](float p, float o, int c, int s, float d) -> float {
        if (s == 0) return INF;
        float bound = o + (c + (s > 0 ? 1 : 0)) * p_.cell;
        return (bound - p) / d;
    };
    float tMaxX = firstT(px, ox_, x, sx, dx);
    float tMaxY = firstT(py, oy_, y, sy, dy);
    float tMaxZ = firstT(pz, oz_, z, sz, dz);
    const float tDX = sx ? p_.cell / std::fabs(dx) : INF;
    const float tDY = sy ? p_.cell / std::fabs(dy) : INF;
    const float tDZ = sz ? p_.cell / std::fabs(dz) : INF;

    float t = 0.f;
    int face = 5;
    for (int guard = 0; guard < 100000; ++guard) {
        if (inBounds(x, y, z)) {
            float l = log_[idx(x, y, z)];
            if (l > p_.occThresh) {
                h.hit = true; h.t = t; h.face = face;
                h.x = x; h.y = y; h.z = z;
                return h;
            }
        }
        if (t > maxRange) break;
        if ((x < 0 && sx <= 0) || (x >= p_.nx && sx >= 0) ||
            (y < 0 && sy <= 0) || (y >= p_.ny && sy >= 0) ||
            (z < 0 && sz <= 0) || (z >= p_.nz && sz >= 0)) break;

        float tPrev = t;
        if (tMaxX < tMaxY && tMaxX < tMaxZ) { t = tMaxX; x += sx; tMaxX += tDX; face = sx > 0 ? 0 : 1; }
        else if (tMaxY < tMaxZ)             { t = tMaxY; y += sy; tMaxY += tDY; face = sy > 0 ? 2 : 3; }
        else                                { t = tMaxZ; z += sz; tMaxZ += tDZ; face = sz > 0 ? 4 : 5; }
        // Segment length just travelled, attributed to the cell we were in.
        if (inBounds(x, y, z)) {
            float l = logAt(x, y, z);
            if (!(l < p_.freeThresh) && !(l > p_.occThresh)) h.unknownM += t - tPrev;
        } else {
            h.unknownM += t - tPrev;      // outside the map is unknown too
        }
    }
    h.t = std::min(t, maxRange);
    return h;
}


// --- first-person projection, forward and inverse ---------------------------
// Camera frame: +X right, +Y down, +Z forward; then pitch, then yaw clockwise
// from North. Identical to DepthCamera::rayFor, because two conventions for the
// same thing is a bug waiting to happen.
void VoxelMap::fpvRay(float yawDeg, float pitchDeg, int outW, int outH,
                      float hfovDeg, float u, float v,
                      float& dx, float& dy, float& dz) {
    const float f = (outW * 0.5f) / std::tan(hfovDeg * 0.5f * PI_F / 180.f);
    const float cx = (outW - 1) * 0.5f, cy = (outH - 1) * 0.5f;
    const float cy_ = std::cos(yawDeg * PI_F / 180.f), sy_ = std::sin(yawDeg * PI_F / 180.f);
    const float cp = std::cos(pitchDeg * PI_F / 180.f), sp = std::sin(pitchDeg * PI_F / 180.f);
    const float rx = (u - cx) / f, ry = (v - cy) / f;
    const float y2 = ry * cp - sp, z2 = ry * sp + cp;
    const float fE = rx, fN = z2, fU = -y2;
    dx = fE * cy_ + fN * sy_;
    dy = -fE * sy_ + fN * cy_;
    dz = fU;
}

bool VoxelMap::fpvProject(float px, float py, float pz,
                          float yawDeg, float pitchDeg, int outW, int outH,
                          float hfovDeg, float wx, float wy, float wz,
                          float& u, float& v) {
    const float f = (outW * 0.5f) / std::tan(hfovDeg * 0.5f * PI_F / 180.f);
    const float cx = (outW - 1) * 0.5f, cy = (outH - 1) * 0.5f;
    const float cy_ = std::cos(yawDeg * PI_F / 180.f), sy_ = std::sin(yawDeg * PI_F / 180.f);
    const float cp = std::cos(pitchDeg * PI_F / 180.f), sp = std::sin(pitchDeg * PI_F / 180.f);

    const float dx = wx - px, dy = wy - py, dz = wz - pz;
    // Undo the yaw. (The forward map is dx = fE*cy + fN*sy, dy = -fE*sy + fN*cy.)
    const float fE = dx * cy_ - dy * sy_;
    const float fN = dx * sy_ + dy * cy_;
    const float fU = dz;
    // Undo the pitch. lambda is the distance along the optical axis; solving
    // the two pitch equations for it gives fN*cos + fU*sin, and it is negative
    // exactly when the point is behind the image plane.
    const float lam = fN * cp + fU * sp;
    if (lam <= 1e-4f) return false;
    u = (fE / lam) * f + cx;
    v = ((fN * sp - fU * cp) / lam) * f + cy;
    return u >= 0.f && v >= 0.f && u < float(outW) && v < float(outH);
}

cv::Mat VoxelMap::fpvImage(float px, float py, float pz,
                           float yawDeg, float pitchDeg,
                           int outPx, float hfovDeg, float maxRange) const {
    return fpvImageWH(px, py, pz, yawDeg, pitchDeg, outPx, outPx, hfovDeg,
                      maxRange, nullptr);
}

cv::Mat VoxelMap::fpvImageWH(float px, float py, float pz,
                             float yawDeg, float pitchDeg,
                             int outW, int outH, float hfovDeg,
                             float maxRange, cv::Mat* hitMask,
                             const FpvStyle& style, cv::Mat* hitT) const {
    cv::Mat img(outH, outW, CV_8UC3);
    if (hitMask) *hitMask = cv::Mat(outH, outW, CV_8U, cv::Scalar(0));
    if (hitT) *hitT = cv::Mat(outH, outW, CV_32F, cv::Scalar(0.f));
    // One focal length for both axes: the vertical FOV then falls out of the
    // aspect ratio, which is what a pinhole does and what makes this line up
    // with the depth image pixel for pixel.
    const float f = (outW * 0.5f) / std::tan(hfovDeg * 0.5f * PI_F / 180.f);
    const float cx_ = (outW - 1) * 0.5f, cy2_ = (outH - 1) * 0.5f;
    const float cy_ = std::cos(yawDeg * PI_F / 180.f), sy_ = std::sin(yawDeg * PI_F / 180.f);
    const float cp = std::cos(pitchDeg * PI_F / 180.f), sp = std::sin(pitchDeg * PI_F / 180.f);
    // Same colour key as the isometric pane so the two views agree: red is at
    // your altitude and is what you would hit, green below, blue above.
    const cv::Vec3f LOW(90, 150, 80), AT(55, 60, 235), HIGH(210, 160, 90);
    // Face shading, and the ordering matters more than the values: a cube grid
    // with one brightness per cube reads as noise, and with one per FACE reads
    // as geometry. 0/1 = -x/+x, 2/3 = -y/+y, 4/5 = -z/+z (5 is a top face).
    static const float FACE[6] = {0.62f, 0.62f, 0.45f, 0.45f, 0.30f, 1.00f};
    const cv::Vec3f FOG(238, 240, 244);      // matches the iso pane background

    for (int v = 0; v < outH; ++v) {
        cv::Vec3b* row = img.ptr<cv::Vec3b>(v);
        uchar* mrow = hitMask ? hitMask->ptr<uchar>(v) : nullptr;
        float* trow = hitT ? hitT->ptr<float>(v) : nullptr;
        for (int u = 0; u < outW; ++u) {
            // Camera frame: +X right, +Y down, +Z forward, then pitch, then yaw
            // clockwise from North -- identical to DepthCamera::rayFor, because
            // two conventions for the same thing is a bug waiting to happen.
            float dx, dy, dz;
            fpvRay(yawDeg, pitchDeg, outW, outH, hfovDeg, float(u), float(v),
                   dx, dy, dz);

            Hit h = raycast(px, py, pz, dx, dy, dz, maxRange);
            cv::Vec3f col;
            if (h.hit) {
                float wx, wy, wz; cellCentre(h.x, h.y, h.z, wx, wy, wz);
                float k = (wz - pz) / HEIGHT_KEY_M;
                k = std::max(-1.f, std::min(1.f, k));
                col = (k < 0.f) ? LOW + (AT - LOW) * (1.f + k) : AT + (HIGH - AT) * k;
                col *= FACE[h.face];
                // Distance haze, so depth is readable without a depth number.
                float d = std::min(1.f, h.t / maxRange);
                col = col * (1.f - 0.55f * d) + FOG * (0.55f * d);
                // Uncertainty fog: how much UNKNOWN we looked through to see
                // this. A surface behind 4 m of unknown is a guess, and it
                // should look like one.
                float ufog = std::min(style.unknownFogMax,
                                      h.unknownM / std::max(0.01f, style.unknownFogM));
                col = col * (1.f - ufog) + FOG * ufog;
            } else {
                col = FOG;
            }
            row[u] = cv::Vec3b(uchar(col[0]), uchar(col[1]), uchar(col[2]));
            if (mrow) mrow[u] = h.hit ? 255 : 0;
            if (trow) trow[u] = h.hit ? h.t : 0.f;
        }
    }
    // Caption strips, top and bottom. Unlike every other pane here the content
    // of this one is arbitrary -- a trunk can be anywhere -- so labels drawn
    // straight onto it become unreadable exactly when the view is interesting.
    // A translucent band costs two rectangles and makes them always legible.
    //
    // NOT drawn when a hit mask was asked for: the caller is compositing this
    // over a camera image, and washing two bands of that image is vandalism
    // rather than legibility.
    for (const cv::Rect& r : hitMask ? std::vector<cv::Rect>{}
                                     : std::vector<cv::Rect>{
                                           cv::Rect(0, 0, outW, 50),
                                           cv::Rect(0, outH - 44, outW, 44)}) {
        cv::Mat band = img(r);
        cv::Mat wash(band.size(), band.type(), cv::Scalar(238, 240, 244));
        cv::addWeighted(band, 0.55, wash, 0.45, 0.0, band);
    }
    return img;
}

cv::Mat VoxelMap::renderLadder(const std::vector<Layer>& layers,
                               float px, float py, float pz,
                               float yawDeg, float pitchDeg,
                               int outW, int outH, float hfovDeg,
                               const FpvStyle& style, cv::Mat* hitMask,
                               cv::Mat* hitDist) {
    cv::Mat out(outH, outW, CV_8UC3, cv::Scalar(238, 240, 244));   // FOG
    cv::Mat any(outH, outW, CV_8U, cv::Scalar(0));
    cv::Mat best(outH, outW, CV_32F, cv::Scalar(0.f));             // 0 = no hit

    for (const Layer& L : layers) {                   // finest first
        if (!L.map || L.range <= 0.f) continue;
        cv::Mat m, t;
        cv::Mat img = L.map->fpvImageWH(px, py, pz, yawDeg, pitchDeg,
                                        outW, outH, hfovDeg, L.range,
                                        &m, style, &t);
        for (int v = 0; v < outH; ++v) {
            const uchar* mr = m.ptr<uchar>(v);
            const float* tr = t.ptr<float>(v);
            const cv::Vec3b* ir = img.ptr<cv::Vec3b>(v);
            cv::Vec3b* orow = out.ptr<cv::Vec3b>(v);
            uchar* ar = any.ptr<uchar>(v);
            float* br = best.ptr<float>(v);
            for (int u = 0; u < outW; ++u) {
                if (ar[u]) continue;                     // a finer level already spoke
                if (!mr[u]) continue;
                // A LEVEL MAY BORROW INTO THE BAND BELOW IT BY THE POSITION
                // ERROR IT IS WILLING TO ASSERT -- NOT BY A FRACTION OF ITS OWN
                // COARSENESS.
                //
                // `minRange` is derived from where a SURFACE stops being
                // trustworthy; `tr[u]` is where the ray entered the CELL. They
                // differ by up to one cell, so the strict test throws away every
                // hit whose cell straddles the handover -- and because range
                // grows as D/cos(theta), what it throws away is a DISC centred
                // on the axis. Measured on a 1 m rung: the pane went from 38.5 %
                // covered to 68.6 % when this was allowed at half a cell.
                //
                // But it cannot simply be half a cell, because half of an 8 m
                // cell is four metres of asserted position error. Measured: the
                // 8 m rung then filled 99.9 % of the pane with a solid wall of
                // near faces -- the exact disease the banding was written to
                // cure. So the slack is capped in METRES, and the cap is what
                // says how wrong a drawn surface is allowed to be.
                //
                // The consequence is deliberate: a rung so coarse that it cannot
                // place a surface inside kBorrowM stays banded out of the near
                // field, which is the honest answer rather than a full pane.
                // 0.5 m and half a cell. Swept both: the centre fog on the sim
                // wood goes 67 % / 58 % / 38 % as the cap goes 0.25 / 0.35 /
                // 0.5 m and then PLATEAUS, because half of the 1 m far cell is
                // 0.5 m and becomes the binding term. Closing the last of it
                // needs a whole cell of asserted position error, which fails
                // the straddle bound below. That residual disc is a seam
                // between resolution levels and it is not fixable by tuning
                // these two numbers -- see NOTES on why the far field wants a
                // bearing-space representation rather than cubes.
                const float kBorrowM = 0.5f;
                if (tr[u] + std::min(0.5f * L.map->params().cell, kBorrowM)
                        < L.minRange) continue;
                orow[u] = ir[u]; ar[u] = 255; br[u] = tr[u];
            }
        }
    }
    // Same rule as fpvImageWH: caption bands unless the caller is compositing
    // this over a camera image, in which case washing two strips of that image
    // is vandalism rather than legibility.
    if (hitDist) *hitDist = best;
    if (hitMask) { *hitMask = any; }
    else {
        for (const cv::Rect& r : {cv::Rect(0, 0, outW, 50),
                                  cv::Rect(0, outH - 44, outW, 44)}) {
            cv::Mat band = out(r);
            cv::Mat wash(band.size(), band.type(), cv::Scalar(238, 240, 244));
            cv::addWeighted(band, 0.55, wash, 0.45, 0.0, band);
        }
    }
    return out;
}

// Carve free space along the ray, mark the endpoint occupied. Same DDA as the
// world raycaster; kept separate because this one writes rather than reads and
// must stop exactly at `range`.
// carveTo: how far to mark FREE. hitAt: where to mark OCCUPIED, or < 0 for
// "this return is too far to trust as an obstacle -- carve only".
bool VoxelMap::sphereClear(float x, float y, float z, float r,
                           float coreFrac) const {
    const float h = p_.cell * 0.5f;
    const float r2 = r * r;
    const float core = r * coreFrac, core2 = core * core;
    // The cell range the ball can touch, taken from the float position rather
    // than from the cell the centre happens to fall in.
    int x0, y0, z0, x1, y1, z1;
    worldToCell(x - r, y - r, z - r, x0, y0, z0);
    worldToCell(x + r, y + r, z + r, x1, y1, z1);
    // THE HOT LOOP of a simulator step (thousands of calls: every primitive,
    // every rollout point). The per-axis distances depend on one coordinate
    // each, so they are computed once per axis instead of once per cell, and
    // a slice or row already out of reach is skipped whole. Same arithmetic in
    // the same order as computing them per cell, so the answer is identical.
    // THE INFLATED LAYER: nothing occupied in any block under the ball (and,
    // with a core, nothing un-free under the core) -- clear, from the counts.
    // Anything else is the scan below, so the answer is the scan's.
    if (useBlocks_ && !bOcc_.empty() && x0 >= 0 && y0 >= 0 && z0 >= 0 && x1 < p_.nx && y1 < p_.ny &&
        z1 < p_.nz && !blocksHold(bOcc_, x0, y0, z0, x1, y1, z1)) {
        if (!(coreFrac > 0.f)) return true;
        int a0, b0, c0, a1, b1, c1;
        worldToCell(x - core, y - core, z - core, a0, b0, c0);
        worldToCell(x + core, y + core, z + core, a1, b1, c1);
        if (a0 >= 0 && b0 >= 0 && c0 >= 0 && a1 < p_.nx && b1 < p_.ny && c1 < p_.nz &&
            !blocksHold(bNotFree_, a0, b0, c0, a1, b1, c1))
            return true;
    }
    float nx2[32], ny2[32], nz2[32];
    const int nX = x1 - x0 + 1, nY = y1 - y0 + 1, nZ = z1 - z0 + 1;
    if (nX > 32 || nY > 32 || nZ > 32) return sphereClearSlow(x, y, z, r, coreFrac);
    for (int i = 0; i < nX; ++i) {
        float bx, by, bz; cellCentre(x0 + i, 0, 0, bx, by, bz);
        const float n = std::max(0.f, std::fabs(x - bx) - h); nx2[i] = n * n;
    }
    for (int i = 0; i < nY; ++i) {
        float bx, by, bz; cellCentre(0, y0 + i, 0, bx, by, bz);
        const float n = std::max(0.f, std::fabs(y - by) - h); ny2[i] = n * n;
    }
    for (int i = 0; i < nZ; ++i) {
        float bx, by, bz; cellCentre(0, 0, z0 + i, bx, by, bz);
        const float n = std::max(0.f, std::fabs(z - bz) - h); nz2[i] = n * n;
    }
    for (int cz = z0; cz <= z1; ++cz) {
        if (nz2[cz - z0] > r2) continue;
        for (int cy = y0; cy <= y1; ++cy) {
            if (ny2[cy - y0] + nz2[cz - z0] > r2) continue;
            for (int cx = x0; cx <= x1; ++cx) {
                // Nearest point of this voxel's box to the sphere centre.
                const float d2 = nx2[cx - x0] + ny2[cy - y0] + nz2[cz - z0];
                if (d2 > r2) continue;              // the box does not reach
                if (!inBounds(cx, cy, cz)) {
                    // Outside the map is unknown. Treat it like any unknown.
                    if (coreFrac > 0.f && d2 <= core2) return false;
                    continue;
                }
                const float l = log_[idx(cx, cy, cz)];
                if (l > p_.occThresh) return false;                  // blocked
                if (coreFrac > 0.f && d2 <= core2 && !(l < p_.freeThresh))
                    return false;                                    // not confirmed
            }
        }
    }
    return true;
}

// The original per-cell form, for a ball too large for the fixed buffers
// above (radius past 16 cells). Kept rather than allocated around: it is the
// reference the fast path is checked against.
bool VoxelMap::sphereClearSlow(float x, float y, float z, float r, float coreFrac) const {
    const float h = p_.cell * 0.5f;
    const float r2 = r * r;
    const float core = r * coreFrac, core2 = core * core;
    int x0, y0, z0, x1, y1, z1;
    worldToCell(x - r, y - r, z - r, x0, y0, z0);
    worldToCell(x + r, y + r, z + r, x1, y1, z1);
    for (int cz = z0; cz <= z1; ++cz)
        for (int cy = y0; cy <= y1; ++cy)
            for (int cx = x0; cx <= x1; ++cx) {
                float bx, by, bz; cellCentre(cx, cy, cz, bx, by, bz);
                // Nearest point of this voxel's box to the sphere centre.
                const float nx = std::max(0.f, std::fabs(x - bx) - h);
                const float ny = std::max(0.f, std::fabs(y - by) - h);
                const float nz = std::max(0.f, std::fabs(z - bz) - h);
                const float d2 = nx * nx + ny * ny + nz * nz;
                if (d2 > r2) continue;              // the box does not reach
                if (!inBounds(cx, cy, cz)) {
                    // Outside the map is unknown. Treat it like any unknown.
                    if (coreFrac > 0.f && d2 <= core2) return false;
                    continue;
                }
                const float l = log_[idx(cx, cy, cz)];
                if (l > p_.occThresh) return false;                  // blocked
                if (coreFrac > 0.f && d2 <= core2 && !(l < p_.freeThresh))
                    return false;                                    // not confirmed
            }
    return true;
}

// THE RAY WALK, shared by rayInsert and the banded integrate. Amanatides-Woo
// from (px,py,pz) along the UNIT direction (dx,dy,dz) while t < range, calling
// onCell(index) for every in-bounds cell entered. The parameters are copied
// out of the loop (floats like the cells written, so the compiler would
// otherwise reload them per step) and the index moves with the walk.
template <class OnCell>
void VoxelMap::walkRay(float px, float py, float pz, float dx, float dy, float dz,
                       float range, OnCell&& onCell) const {
    int x, y, z; worldToCell(px, py, pz, x, y, z);
    const int sx = dx > 0 ? 1 : (dx < 0 ? -1 : 0);
    const int sy = dy > 0 ? 1 : (dy < 0 ? -1 : 0);
    const int sz = dz > 0 ? 1 : (dz < 0 ? -1 : 0);
    const float INF = 1e30f;
    auto firstT = [&](float p, float o, int c, int s, float d) -> float {
        if (s == 0) return INF;
        float bound = o + (c + (s > 0 ? 1 : 0)) * p_.cell;
        return (bound - p) / d;
    };
    float tMaxX = firstT(px, ox_, x, sx, dx);
    float tMaxY = firstT(py, oy_, y, sy, dy);
    float tMaxZ = firstT(pz, oz_, z, sz, dz);
    const float tdx = sx ? p_.cell / std::fabs(dx) : INF;
    const float tdy = sy ? p_.cell / std::fabs(dy) : INF;
    const float tdz = sz ? p_.cell / std::fabs(dz) : INF;

    const int nx = p_.nx, ny = p_.ny, nz = p_.nz;
    const ptrdiff_t stepX = sx, stepY = ptrdiff_t(sy) * nx, stepZ = ptrdiff_t(sz) * nx * ny;
    ptrdiff_t at = (ptrdiff_t(z) * ny + y) * nx + x;
    float t = 0.f;
    for (int guard = 0; guard < 20000 && t < range; ++guard) {
        if (unsigned(x) < unsigned(nx) && unsigned(y) < unsigned(ny) && unsigned(z) < unsigned(nz))
            onCell(at);
        if (tMaxX < tMaxY && tMaxX < tMaxZ) { t = tMaxX; x += sx; at += stepX; tMaxX += tdx; }
        else if (tMaxY < tMaxZ)             { t = tMaxY; y += sy; at += stepY; tMaxY += tdy; }
        else                                { t = tMaxZ; z += sz; at += stepZ; tMaxZ += tdz; }
    }
}

// The cell a UNIT ray's return at `hitAt` lands in; false outside the map.
bool VoxelMap::endpointCell(float px, float py, float pz, float dx, float dy, float dz,
                            float hitAt, ptrdiff_t& at) const {
    int ex, ey, ez;
    worldToCell(px + dx * hitAt, py + dy * hitAt, pz + dz * hitAt, ex, ey, ez);
    if (!inBounds(ex, ey, ez)) return false;
    at = ptrdiff_t(idx(ex, ey, ez));
    return true;
}

void VoxelMap::rayInsert(float px, float py, float pz,
                         float dx, float dy, float dz,
                         float carveTo, float hitAt) {
    float len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-9f) return;
    dx /= len; dy /= len; dz /= len;
    const float lMiss = p_.lMiss, lFloor = -p_.lClamp;
    float* const cells = log_.data();
    walkRay(px, py, pz, dx, dy, dz, carveTo, [&](ptrdiff_t at) {
        float& l = cells[at];
        const float was = l;
        l = std::max(l - lMiss, lFloor);
        if (l != was) noteChange(size_t(at), was, l);
    });
    // Endpoint: occupied. Note this happens AFTER the free carve so a cell that
    // is both traversed and terminated-in ends up occupied, which is correct --
    // the return is the stronger evidence.
    if (hitAt < 0.f) return;         // far return: free space only, no obstacle
    ptrdiff_t at;
    if (endpointCell(px, py, pz, dx, dy, dz, hitAt, at)) {
        float& l = log_[size_t(at)];
        const float was = l;
        l = std::min(l + p_.lHit, p_.lClamp);
        if (l != was) noteChange(size_t(at), was, l);
    }
}

// HOW FAR ONE RAY MAY CARVE. The per-pixel half of integrate(), shared by the
// serial loop and the banded one so the two cannot drift apart. `lmRow` holds
// each pyramid level's row for this pixel's v.
float VoxelMap::carveLimit(const float* const* lmRow, size_t nLev, const float* lmWinPx,
                           float floorWinPx, float cellPx, int u, float r) const {
    // How far can this ray's free space be trusted? Up to the hit minus
    // a few sigma of its own depth uncertainty, capped at maxCarveM.
    float sig = p_.depthSigCoef > 0.f ? p_.depthSigCoef * r * r : 0.f;
    float carve = std::min(p_.maxCarveM, r - p_.carveSigK * sig);
    // Never claim free space beyond the nearest thing seen nearby.
    for (size_t k = 0; k < nLev; ++k) {
        const float lm = lmRow[k][u >> k];
        if (lm > 1e8f) continue;         // nothing valid in this window
        // Two ways a level may speak, and it needs BOTH.
        //
        // (1) The angular test: does a surface at lm, seen this far off
        //     axis, share a CELL with the ray? Only then may it
        //     constrain the carve. Without it the widest level would
        //     clamp on anything anywhere in the frame and the map would
        //     never call anything free -- which is a vehicle that never
        //     moves, a failure this project has already had.
        //
        // (2) carveWinPx as a FLOOR, always. The angular test alone is
        //     a REGRESSION where cells are fine and the surface is far:
        //     0.25 m cells at 8 m span 7 px, so it would consult a 6 px
        //     window where the old code used 9, and a foliage gap of 8
        //     px then carves straight through. Measured, that exact
        //     case: 30 occupied samples before, 0 after. The angular
        //     rule is allowed to WIDEN the guard and never to narrow
        //     it, because the fixed window was not wrong, only blind
        //     past its own width.
        if (lmWinPx[k] > floorWinPx && lm * lmWinPx[k] > cellPx) continue;
        // MINUS ONE CELL, and this is the whole point of the clamp.
        //
        // Carving to `lm + slack` stops 0.5 m past the nearest
        // neighbourhood return. On a 0.25 m map that is two cells past
        // it, which is the intended tolerance. On a 4 m map it is an
        // eighth of a cell -- so the carve runs straight through the
        // middle of the very cell the return came from, and the guard
        // does nothing at all.
        //
        // Every anti-carve-through mechanism in this file was written in
        // METRES against 0.25 m cells: carveSigK*sigma is 1.43 m at 8 m,
        // which is 5.7 fine cells and 0.36 coarse ones. On the coarse
        // layer they all stop inside the obstacle. That is why a hedge
        // plainly visible at 8 m produced no voxels: the rays passing
        // through its gaps carved the cell its own twigs had marked.
        //
        // So the rule is CELLS, not metres: carve up to, never INTO,
        // the cell holding the nearest neighbourhood return. That is
        // `lm - cell`, and it supersedes carveSlackM in this expression
        // -- a positive tolerance is what let the carve overshoot in the
        // first place. My first attempt kept the slack (lm + 0.5 - cell)
        // and the new test failed on the FINE grid too, because
        // lm + 0.25 is still past lm.
        carve = std::min(carve, lm - p_.cell);
    }
    return carve;
}

void VoxelMap::integrate(const cv::Mat& depth, const DepthCamera& cam,
                         const CamPose& pose) {
    integrate(depth, cv::Mat(), cam, pose);
}

void VoxelMap::integrate(const cv::Mat& depth, const cv::Mat& intensity,
                         const DepthCamera& cam, const CamPose& pose) {
    const bool wantTex = !intensity.empty()
                      && intensity.rows == depth.rows && intensity.cols == depth.cols;
    if (wantTex && tex_.empty()) tex_.assign(log_.size(), 0);

    // THE CARVE GUARD IS AN ANGULAR QUESTION AND IT WAS ASKED IN PIXELS.
    //
    // Nearest valid return in each pixel's neighbourhood -- see carveWinPx.
    // Invalid pixels are set to +inf so they never win the minimum; what
    // constrains carving is a nearer SURFACE, not the absence of one.
    //
    // The old version was ONE erode at a FIXED width, and that is the defect.
    // The question the guard actually needs to answer is "could a surface I can
    // see nearby be inside the same CELL this ray is about to carve", and a
    // cell's angular width is cell/r radians -- so the right neighbourhood is
    // cell*f/r pixels wide and changes with range by two orders of magnitude:
    //
    //     0.25 m cells, f = 447 px:   at 8 m -> 14 px      at 2 m -> 56 px
    //     2.00 m cells, f = 447 px:   at 8 m -> 112 px     at 2 m -> 447 px
    //
    // Five pixels answers it correctly at 22 m and nowhere else. Measured
    // consequence, sim forest, perfect depth, static camera, 20 frames: SIX
    // occupied cells in the entire 0.25 m grid, and 76 % of the returns between
    // 2.2 and 3.5 m landing in a cell the map called FREE. Not a stereo
    // problem -- truth depth did the same, which is what proves it is this and
    // not the sensor.
    //
    // The mechanism is specific and worth naming, because it is invisible on
    // the coarse layer. A return beyond maxIntegM carves WITHOUT marking: it is
    // trusted to say "the space in front of me is empty" and not trusted to say
    // "and there is a surface here". On the 0.25 m layer, whose honest range is
    // 3.5 m, that is 95 % of a forest's returns -- thousands of rays per frame
    // erasing, and only the few short ones marking. One hit at +0.85 against a
    // hundred misses at -0.40 is not a contest.
    //
    // So: a PYRAMID of minimum filters, and each level applies only over the
    // range where its own width is still under one cell. Built by min-pooling
    // rather than by widening the kernel, so the whole ladder costs about 1.33
    // passes of a 3x3 erode instead of one 200x200 one.
    std::vector<cv::Mat> lmPyr;     // level k is downsampled by 2^k
    std::vector<float>   lmWinPx;   // its effective full-res width
    if (p_.carveWinPx > 1) {
        cv::Mat cur = depth.clone();
        cur.setTo(1e9f, depth <= std::max(0.f, p_.minIntegM));
        const cv::Mat k3 = cv::getStructuringElement(cv::MORPH_RECT, {3, 3});
        for (int k = 0; k < 7; ++k) {
            cv::Mat e; cv::erode(cur, e, k3);
            lmPyr.push_back(e);
            lmWinPx.push_back(3.f * float(1 << k));
            if (e.cols < 8 || e.rows < 8) break;
            // Min-pool to the next level. cv::resize has no min, and averaging
            // here would defeat the whole point -- a mean lets one far pixel
            // wash out the near return that the guard exists to notice.
            cv::Mat half((cur.rows + 1) / 2, (cur.cols + 1) / 2, CV_32F);
            for (int y = 0; y < half.rows; ++y) {
                const float* a = cur.ptr<float>(std::min(2 * y, cur.rows - 1));
                const float* b = cur.ptr<float>(std::min(2 * y + 1, cur.rows - 1));
                float* o = half.ptr<float>(y);
                for (int x = 0; x < half.cols; ++x) {
                    const int x0 = std::min(2 * x, cur.cols - 1);
                    const int x1 = std::min(2 * x + 1, cur.cols - 1);
                    o[x] = std::min(std::min(a[x0], a[x1]), std::min(b[x0], b[x1]));
                }
            }
            cur = half;
        }
    }
    // One cell subtends cellPx/r pixels. A level of the pyramid is consulted
    // only where its width is under that, which is what makes this a geometric
    // statement rather than a tuned one.
    const float cellPx = p_.cell * cam.fpx();
    // The old fixed window, rounded up to the nearest level the pyramid has.
    const float floorWinPx = float(p_.carveWinPx) * 1.5f;

    const int stride = std::max(1, p_.integrateStride);
    if (!wantTex && p_.integrateBands > 1 && log_.size() < (size_t(1) << 31)) {
        integrateBanded(depth, cam, pose, lmPyr, lmWinPx, floorWinPx, cellPx, stride);
        return;
    }
    const CamRot rot(pose);
    for (int v = 0; v < depth.rows; v += stride) {
        const float* row = depth.ptr<float>(v);
        const uchar* irow = wantTex ? intensity.ptr<uchar>(v) : nullptr;
        // Each pyramid level's row for this v, found once per row, not per
        // pixel per level.
        const float* lmRow[16];
        const size_t nLev = std::min(lmPyr.size(), size_t(16));
        for (size_t k = 0; k < nLev; ++k) lmRow[k] = lmPyr[k].ptr<float>(v >> k);
        for (int u = 0; u < depth.cols; u += stride) {
            float r = row[u];
            // THE RULE. No measurement -> no information. Not free, not
            // occupied, nothing. Do not be tempted to carve free space out to
            // maxRange on a miss "because there was clearly nothing there" --
            // on an untextured wall there very clearly was.
            if (!(r > 0.f)) continue;
            // ... and a return inside the sensor's minimum range is not a
            // measurement either. Same rule, same reason. See minIntegM.
            if (r < p_.minIntegM) continue;
            float dx, dy, dz; cam.rayFor(rot, u, v, dx, dy, dz);
            const float carve = carveLimit(lmRow, nLev, lmWinPx.data(), floorWinPx, cellPx, u, r);
            bool markHit = (r <= p_.maxIntegM);
            if (carve <= 0.f && !markHit) continue;
            rayInsert(pose.e, pose.n, pose.u, dx, dy, dz,
                      std::max(0.f, carve), markHit ? r : -1.f);
            // Paint the hit cell with what the camera saw there. Only on a
            // marked hit -- painting a carved cell would colour thin air.
            if (wantTex && markHit) {
                int hx, hy, hz;
                worldToCell(pose.e + dx * r, pose.n + dy * r, pose.u + dz * r, hx, hy, hz);
                if (inBounds(hx, hy, hz)) tex_[idx(hx, hy, hz)] = irow[u];
            }
        }
    }
}

void VoxelMap::integrateBanded(const cv::Mat& depth, const DepthCamera& cam, const CamPose& pose,
                               const std::vector<cv::Mat>& lmPyr,
                               const std::vector<float>& lmWinPx,
                               float floorWinPx, float cellPx, int stride) {
    const int nRows = (depth.rows + stride - 1) / stride;      // sampled rows
    const int B = std::max(1, std::min(p_.integrateBands, nRows));
    bandJobs_.resize(size_t(B));
    bandEvents_.resize(size_t(B));
    hitBits_.assign((log_.size() + 63) / 64, 0ull);
    const CamRot rot(pose);
    const float px = pose.e, py = pose.n, pz = pose.u;
    const float lMiss = p_.lMiss, lFloor = -p_.lClamp, lHit = p_.lHit, lCeil = p_.lClamp;
    float* const cells = log_.data();
    uint64_t* const marks = hitBits_.data();
    const size_t nLev = std::min(lmPyr.size(), size_t(16));
    const uint32_t HIT = 0x80000000u;

    // 1. Every ray's carve and unit direction, exactly as the serial loop and
    //    rayInsert compute them; and the cells that take a hit, marked.
    cv::parallel_for_(cv::Range(0, B), [&](const cv::Range& br) {
        for (int b = br.start; b < br.end; ++b) {
            // In a local for the loop: the bands' vector headers sit side by
            // side, and each push from another core would take the line away.
            std::vector<RayJob> J;
            J.swap(bandJobs_[size_t(b)]);
            J.clear();
            for (int i = b * nRows / B; i < (b + 1) * nRows / B; ++i) {
                const int v = i * stride;
                const float* row = depth.ptr<float>(v);
                const float* lmRow[16];
                for (size_t k = 0; k < nLev; ++k) lmRow[k] = lmPyr[k].ptr<float>(v >> k);
                for (int u = 0; u < depth.cols; u += stride) {
                    const float r = row[u];
                    if (!(r > 0.f)) continue;            // no measurement: no information
                    if (r < p_.minIntegM) continue;
                    float dx, dy, dz; cam.rayFor(rot, u, v, dx, dy, dz);
                    const float carve = carveLimit(lmRow, nLev, lmWinPx.data(), floorWinPx, cellPx, u, r);
                    const bool markHit = (r <= p_.maxIntegM);
                    if (carve <= 0.f && !markHit) continue;
                    // rayInsert's own preamble.
                    const float len = std::sqrt(dx * dx + dy * dy + dz * dz);
                    if (len < 1e-9f) continue;
                    dx /= len; dy /= len; dz /= len;
                    RayJob j{dx, dy, dz, std::max(0.f, carve), -1};
                    ptrdiff_t at;
                    if (markHit && endpointCell(px, py, pz, dx, dy, dz, r, at)) {
                        j.hitAt = at;
                        orBits(&marks[size_t(at) >> 6], 1ull << (size_t(at) & 63));
                    }
                    J.push_back(j);
                }
            }
            J.swap(bandJobs_[size_t(b)]);
        }
    });

    // 2. The walks. A cell nobody hits this frame takes only misses, and k
    //    misses give one value in any order: applied here, atomically, and
    //    skipped outright once the cell sits at the floor (the miss is then
    //    the identity). Every operation on a marked cell is logged instead.
    cv::parallel_for_(cv::Range(0, B), [&](const cv::Range& br) {
        for (int b = br.start; b < br.end; ++b) {
            std::vector<uint32_t> E;
            E.swap(bandEvents_[size_t(b)]);
            E.clear();
            for (const RayJob& j : bandJobs_[size_t(b)]) {
                walkRay(px, py, pz, j.dx, j.dy, j.dz, j.range, [&](ptrdiff_t at) {
                    if ((marks[size_t(at) >> 6] >> (size_t(at) & 63)) & 1ull) {
                        E.push_back(uint32_t(at));
                        return;
                    }
                    float* c = cells + at;
                    uint32_t cur = loadBits(c);
                    for (;;) {
                        const float was = floatOf(cur);
                        const uint32_t nb = bitsOf(std::max(was - lMiss, lFloor));
                        if (nb == cur) break;
                        if (casBits(c, cur, nb)) { noteChangeAtomic(size_t(at), was, floatOf(nb)); break; }
                    }
                });
                if (j.hitAt >= 0) E.push_back(uint32_t(j.hitAt) | HIT);
            }
            E.swap(bandEvents_[size_t(b)]);
        }
    });

    // 3. The marked cells' histories, band after band: the serial order.
    for (int b = 0; b < B; ++b)
        for (const uint32_t e : bandEvents_[size_t(b)]) {
            float& l = cells[e & ~HIT];
            const float was = l;
            l = (e & HIT) ? std::min(l + lHit, lCeil) : std::max(l - lMiss, lFloor);
            if (l != was) noteChange(size_t(e & ~HIT), was, l);
        }
}

bool VoxelMap::exportXyz(const std::string& path) const {
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) return false;
    std::fprintf(f, "# voxel map export: x y z tex   cell %.3f  grid %dx%dx%d\n",
                 p_.cell, p_.nx, p_.ny, p_.nz);
    std::fprintf(f, "# OCCUPIED cells only. Unknown is not representable here;\n"
                    "# on reload everything absent reads as free. See the header.\n");
    long n = 0;
    for (int z = 0; z < p_.nz; ++z)
        for (int y = 0; y < p_.ny; ++y)
            for (int x = 0; x < p_.nx; ++x) {
                if (log_[idx(x, y, z)] <= p_.occThresh) continue;
                float wx, wy, wz; cellCentre(x, y, z, wx, wy, wz);
                std::fprintf(f, "%.3f %.3f %.3f %.3f\n", wx, wy, wz,
                             tex_.empty() ? 0.5f : tex_[idx(x, y, z)] / 255.f);
                ++n;
            }
    std::fclose(f);
    std::printf("[map] wrote %ld occupied cells to %s\n", n, path.c_str());
    return n > 0;
}

bool VoxelMap::importXyz(const std::string& path, bool markRestFree) {
    std::FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return false;
    char line[256];
    long n = 0;
    while (std::fgets(line, sizeof(line), f)) {
        if (line[0] == '#' || line[0] == '\n') continue;
        float x, y, z, t = 0.5f;
        if (std::sscanf(line, "%f %f %f %f", &x, &y, &z, &t) < 3) continue;
        int cx, cy, cz; worldToCell(x, y, z, cx, cy, cz);
        if (!inBounds(cx, cy, cz)) continue;
        {
            const size_t i = idx(cx, cy, cz);
            const float was = log_[i];
            log_[i] = p_.lClamp;                // seen, and certain
            noteChange(i, was, log_[i]);
        }
        if (!tex_.empty()) tex_[idx(cx, cy, cz)] = uint8_t(t * 255.f + 0.5f);
        ++n;
    }
    std::fclose(f);
    if (markRestFree) {
        // Occupied cells are already at +lClamp, so only the untouched ones
        // move. See the header for why this is admissible only as truth.
        for (size_t i = 0; i < log_.size(); ++i)
            if (log_[i] <= p_.occThresh) {
                const float was = log_[i];
                log_[i] = -p_.lClamp;
                noteChange(i, was, log_[i]);
            }
    }
    std::printf("[map] loaded %ld occupied cells from %s%s\n", n, path.c_str(),
                markRestFree ? ", everything else marked FREE (truth mode)" : "");
    return n > 0;
}

void VoxelMap::recentre(float cx, float cy, float cz) {
    float nox = cx - p_.nx * p_.cell * 0.5f;
    float noy = cy - p_.ny * p_.cell * 0.5f;
    float noz = cz - p_.nz * p_.cell * 0.25f;
    int sx = int(std::lround((nox - ox_) / p_.cell));
    int sy = int(std::lround((noy - oy_) / p_.cell));
    int sz = int(std::lround((noz - oz_) / p_.cell));
    if (!sx && !sy && !sz) return;

    // IN PLACE, whole rows at a time. Cell d takes its value from cell
    // d + off, off = (sz*ny + sy)*nx + sx, so walking the rows in the
    // direction of off reads every source before anything overwrites it:
    // ascending when the source row is the same or a later one, descending
    // otherwise. Within a row memmove handles the overlap, and the part with
    // no source is zeroed (unknown) after the copy. No second buffer: the
    // first version allocated and zeroed a fresh 22 MB vector and
    // bounds-checked all 5.5 M cells per shift, three map levels a step; the
    // second kept a scratch copy, which was fast and cost 22 MB per map for
    // good. The result is identical to both.
    // THE INFLATED LAYER: what scrolls OUT takes its counts with it, what
    // scrolls IN arrives unknown. Rows wholly out are taken whole; otherwise
    // only the x run that leaves -- the slabs, not the volume.
    const int NX = p_.nx, NY = p_.ny, NZ = p_.nz;
    auto outside = [](int v, int n) { return v < 0 || v >= n; };
    auto xRun = [&](int lo, int hi, int y, int z, int sign) {
        for (int x = std::max(0, lo); x < std::min(NX, hi); ++x) {
            const float l = log_[idx(x, y, z)];
            const int o = int(l > p_.occThresh), f = int(!(l < p_.freeThresh));
            if (!o && !f) continue;
            const size_t sl = slotOf(x, y, z);
            bOcc_[sl] += sign * o;
            bNotFree_[sl] += sign * f;
        }
    };
    for (int z = 0; z < NZ; ++z)
        for (int y = 0; y < NY; ++y) {
            if (outside(z - sz, NZ) || outside(y - sy, NY)) xRun(0, NX, y, z, -1);
            else if (sx > 0) xRun(0, sx, y, z, -1);
            else if (sx < 0) xRun(NX + sx, NX, y, z, -1);
        }
    const int xa = std::max(0, -sx), xb = std::min(p_.nx, p_.nx - sx);   // x range whose source is inside
    const bool ascending = sz > 0 || (sz == 0 && sy >= 0);
    const int rows = p_.ny * p_.nz;
    for (int i = 0; i < rows; ++i) {
        const int r = ascending ? i : rows - 1 - i;
        const int z = r / p_.ny, y = r % p_.ny;
        const int oz = z + sz, oy = y + sy;
        float* dst = &log_[idx(0, y, z)];
        if (oz < 0 || oz >= p_.nz || oy < 0 || oy >= p_.ny || xa >= xb) {
            std::fill(dst, dst + p_.nx, 0.f);
            continue;
        }
        std::memmove(dst + xa, &log_[idx(xa + sx, oy, oz)], sizeof(float) * size_t(xb - xa));
        std::fill(dst, dst + xa, 0.f);
        std::fill(dst + xb, dst + p_.nx, 0.f);
    }
    ox_ += sx * p_.cell; oy_ += sy * p_.cell; oz_ += sz * p_.cell;
    gox_ += sx; goy_ += sy; goz_ += sz;
    for (int z = 0; z < NZ; ++z)
        for (int y = 0; y < NY; ++y) {
            if (outside(z + sz, NZ) || outside(y + sy, NY)) xRun(0, NX, y, z, +1);
            else if (sx > 0) xRun(NX - sx, NX, y, z, +1);
            else if (sx < 0) xRun(0, -sx, y, z, +1);
        }
}

VoxelMap::Score VoxelMap::score(const VoxelWorld& truth, float cx, float cy, float cz,
                                float radiusM, float maxZ) const {
    Score s;
    for (int z = 0; z < p_.nz; ++z)
        for (int y = 0; y < p_.ny; ++y)
            for (int x = 0; x < p_.nx; ++x) {
                float wx, wy, wz; cellCentre(x, y, z, wx, wy, wz);
                float dx = wx - cx, dy = wy - cy;
                if (dx * dx + dy * dy > radiusM * radiusM) continue;
                if (wz > maxZ) continue;
                int tx, ty, tz; truth.worldToCell(wx, wy, wz, tx, ty, tz);
                if (!truth.inBounds(tx, ty, tz)) continue;
                bool solid = truth.solid(tx, ty, tz);
                float l = log_[idx(x, y, z)];
                State st = (l > p_.occThresh) ? OCCUPIED
                         : (l < p_.freeThresh) ? FREE : UNKNOWN;
                ++s.total;
                if (st == UNKNOWN) { ++s.unknown; continue; }
                ++s.observed;
                if (st == OCCUPIED) { if (solid) ++s.occTP; else ++s.occFP; }
                else { if (solid) { ++s.falseFree; } else { ++s.freeTP; } }
            }
    s.freeFP = s.falseFree;
    return s;
}

// --- visualisation ---------------------------------------------------------

cv::Mat VoxelMap::sliceImage(float wz, int outPx) const {
    int z; { int a, b; worldToCell(ox_, oy_, wz, a, b, z); }
    cv::Mat img(p_.ny, p_.nx, CV_8UC3, cv::Scalar(128, 128, 128));
    if (z >= 0 && z < p_.nz) {
        for (int y = 0; y < p_.ny; ++y)
            for (int x = 0; x < p_.nx; ++x) {
                float l = log_[idx(x, y, z)];
                cv::Vec3b c(128, 128, 128);                       // unknown
                if (l > p_.occThresh) c = cv::Vec3b(40, 40, 40);  // occupied
                else if (l < p_.freeThresh) c = cv::Vec3b(245, 245, 245);
                img.at<cv::Vec3b>(p_.ny - 1 - y, x) = c;
            }
    }
    cv::Mat out; cv::resize(img, out, cv::Size(outPx, outPx), 0, 0, cv::INTER_NEAREST);
    return out;
}

// Simple painter's-algorithm isometric. Draw back-to-front so nearer cells
// overwrite; height gives colour. Not pretty, but it is honest about what the
// map contains and needs no GPU or extra dependency.
static void isoDraw(cv::Mat& img, int gx, int gy, int gz,
                    int nx, int ny, int nz, float cell, int outPx,
                    const cv::Vec3b& col, float yawDeg = 0.f, int rad = 1) {
    float sx = float(outPx) / float(nx + ny);
    // Rotate in the ground plane about the grid centre before projecting, so
    // the model can be spun without rebuilding anything.
    float cxg = nx * 0.5f, cyg = ny * 0.5f;
    float a = yawDeg * sim::PI_F / 180.f, ca = std::cos(a), sa = std::sin(a);
    float rx = (gx - cxg) * ca - (gy - cyg) * sa + cxg;
    float ry = (gx - cxg) * sa + (gy - cyg) * ca + cyg;
    int px = int((rx - ry) * sx * 0.5f + outPx * 0.5f);
    int py = int((rx + ry) * sx * 0.25f - gz * sx * 0.5f + outPx * 0.30f);
    if (px < rad || py < rad || px >= img.cols - rad || py >= img.rows - rad) return;
    cv::rectangle(img, cv::Point(px - rad, py - rad), cv::Point(px + rad, py + rad),
                  cv::Scalar(col[0], col[1], col[2]), cv::FILLED);
}

// Isometric CUBE, three visible faces. Top is brightest, then left, then right,
// which is what makes a grid of them read as solid blocks rather than as dots.
static void isoCube(cv::Mat& img, float rx, float ry, float gz, float s,
                    int outPx, const cv::Vec3b& base) {
    const float hw = s * 0.5f, hh = s * 0.25f, vh = s * 0.5f;
    float px = (rx - ry) * hw + outPx * 0.5f;
    float py = (rx + ry) * hh - gz * vh + outPx * 0.58f;
    if (px < -s || py < -s || px > img.cols + s || py > img.rows + s) return;
    auto P = [&](float dx, float dy) { return cv::Point(int(px + dx), int(py + dy)); };
    auto shade = [&](float k) {
        return cv::Scalar(std::min(255.f, base[0]*k), std::min(255.f, base[1]*k),
                          std::min(255.f, base[2]*k));
    };
    cv::Point top[4]  = {P(0,-hh), P(hw,0),  P(0,hh),      P(-hw,0)};
    cv::Point left[4] = {P(-hw,0), P(0,hh),  P(0,hh+vh),   P(-hw,vh)};
    cv::Point rght[4] = {P(hw,0),  P(0,hh),  P(0,hh+vh),   P(hw,vh)};
    cv::fillConvexPoly(img, left, 4, shade(0.62f));
    cv::fillConvexPoly(img, rght, 4, shade(0.42f));
    cv::fillConvexPoly(img, top,  4, shade(1.00f));
}

cv::Mat VoxelMap::isoImage(int outPx, float maxZ, float yawDeg, IsoView* view,
                           float blockM, float spanM, bool colourByTexture) const {
    const bool useTex = colourByTexture && !tex_.empty();
    cv::Mat img(outPx, outPx, CV_8UC3, cv::Scalar(238, 240, 244));
    // RENDER PITCH, and this is why the pane looked like static rather than like
    // blocks. The old code drew one cube per map cell: 240 x 240 cells across a
    // 440 px pane is 1.05 px per cube, so every "cube" was a single pixel and
    // the three shaded faces were invisible. Cube rendering was there; you just
    // could not see it.
    //
    // So draw at a chosen pitch in METRES instead, independent of the map's
    // resolution. 1.5 m blocks over a 60 m map is 40 across, ~6 px each -- big
    // enough to read as geometry. The map itself is unchanged; this is purely
    // how it is displayed, and the pane is labelled with the pitch so nobody
    // mistakes the display resolution for the map's.
    //
    // Downsampling is an OR, never an average: a block is drawn if ANY cell in
    // it is occupied. On a map whose whole purpose is not to lose obstacles,
    // the only acceptable rounding is the one that keeps them.
    const int step = std::max(1, int(std::lround(blockM / p_.cell)));
    const int nbx = (p_.nx + step - 1) / step, nby = (p_.ny + step - 1) / step;
    const int nbz = (p_.nz + step - 1) / step;
    const float a = yawDeg * PI_F / 180.f, ca = std::cos(a), sa = std::sin(a);
    const float cxg = float(nbx) * 0.5f, cyg = float(nby) * 0.5f;
    // Span in blocks, half-width. The rotation means a square crop can present
    // its diagonal to the viewer, so scale on the diagonal to guarantee the
    // requested span is visible at every yaw rather than clipping at 45 deg.
    const int spanB = (spanM > 0.f)
        ? std::max(4, std::min(std::min(nbx, nby) / 2,
                               int(std::lround(spanM * 0.5f / (step * p_.cell)))))
        : std::min(nbx, nby) / 2;
    const float s = float(outPx) / (2.f * float(spanB) * 1.42f) * 1.15f;
    // Vertical datum: the vehicle's own height, which is the map's z centre.
    // Anchoring on the map floor instead pushes tall city blocks off the top of
    // the pane and leaves the aircraft's own altitude band unreadable.
    const float czg = float(nbz) * 0.5f;
    if (view) *view = IsoView{outPx, step, s, ca, sa, cxg, cyg, czg,
                              ox_, oy_, oz_, p_.cell, true};

    // Block occupancy: OR over the cells inside it. Intensity, when wanted, is
    // a MEAN over the occupied cells -- the OR is right for occupancy because
    // losing an obstacle to display rounding is unacceptable, but a max would
    // make every block the brightest speck it contains.
    std::vector<uint8_t> occ(size_t(nbx) * nby * nbz, 0);
    std::vector<uint32_t> texSum, texCnt;
    if (useTex) { texSum.assign(size_t(nbx)*nby*nbz, 0); texCnt.assign(texSum.size(), 0); }
    auto bidx = [&](int bx, int by, int bz) {
        return (size_t(bz) * nby + by) * nbx + bx;
    };
    for (int z = 0; z < p_.nz; ++z)
        for (int y = 0; y < p_.ny; ++y) {
            const float* row = &log_[idx(0, y, z)];
            for (int x = 0; x < p_.nx; ++x)
                if (row[x] > p_.occThresh) {
                    size_t b = bidx(x/step, y/step, z/step);
                    occ[b] = 1;
                    if (useTex) {
                        uint8_t t = tex_[idx(x, y, z)];
                        if (t) { texSum[b] += t; ++texCnt[b]; }
                    }
                }
        }

    // Painter's algorithm: far blocks first. After rotation the depth key is
    // (rx + ry), so sort on it and draw ascending.
    struct Cell { float rx, ry, z; float f; size_t b; };
    std::vector<Cell> cells;
    cells.reserve(8000);
    const int bx0 = std::max(0, int(cxg) - spanB), bx1 = std::min(nbx, int(cxg) + spanB);
    const int by0 = std::max(0, int(cyg) - spanB), by1 = std::min(nby, int(cyg) + spanB);
    for (int bz = 0; bz < nbz; ++bz)
        for (int by = by0; by < by1; ++by)
            for (int bx = bx0; bx < bx1; ++bx) {
                if (!occ[bidx(bx, by, bz)]) continue;
                float wz = oz_ + (bz + 0.5f) * step * p_.cell;
                if (wz > maxZ) continue;
                // EXPOSED-FACE CULLING. A block with occupied neighbours on all
                // six sides is invisible, and in a solid map that is most of
                // them. Same trick Minecraft uses, and it is what makes filled
                // cubes affordable: typically 90%+ never reach the rasteriser.
                auto solidB = [&](int x, int y, int z) {
                    return x >= 0 && y >= 0 && z >= 0 && x < nbx && y < nby && z < nbz
                           && occ[bidx(x, y, z)];
                };
                if (solidB(bx+1,by,bz) && solidB(bx-1,by,bz) &&
                    solidB(bx,by+1,bz) && solidB(bx,by-1,bz) &&
                    solidB(bx,by,bz+1) && solidB(bx,by,bz-1)) continue;
                float dx = bx - cxg, dy = by - cyg;
                // Colour key is height RELATIVE TO THE VEHICLE, not absolute
                // height. Absolute height coloured the whole model one shade of
                // blue -- the map spans 24 m and a forest occupies 8 of them --
                // and it answered a question nobody asked. Relative height
                // answers "what is at my altitude", i.e. what I am going to
                // hit, which is the reason to look at this pane at all.
                cells.push_back({dx*ca - dy*sa, dx*sa + dy*ca, bz - czg,
                                 (wz - (oz_ + p_.nz * p_.cell * 0.5f)) / HEIGHT_KEY_M,
                                 bidx(bx, by, bz)});
            }
    std::sort(cells.begin(), cells.end(),
              [](const Cell& a, const Cell& b) { return (a.rx + a.ry) < (b.rx + b.ry); });
    // BGR anchors: below the aircraft, at its altitude, above it.
    const cv::Vec3f LOW(90, 150, 80), AT(55, 60, 235), HIGH(210, 160, 90);
    for (const Cell& c : cells) {
        cv::Vec3f m;
        if (useTex && texCnt[c.b]) {
            // The world's own appearance. Slightly warmed rather than pure
            // grey, because a monochrome model against a grey background is
            // harder to read than it sounds.
            float g = float(texSum[c.b]) / float(texCnt[c.b]);
            m = cv::Vec3f(g * 0.88f, g * 0.94f, g);
        } else {
            float t = std::max(-1.f, std::min(1.f, c.f));
            m = (t < 0.f) ? LOW  + (AT - LOW ) * (1.f + t)
                          : AT   + (HIGH - AT) * t;
        }
        isoCube(img, c.rx, c.ry, c.z, s, outPx,
                cv::Vec3b(uchar(m[0]), uchar(m[1]), uchar(m[2])));
    }
    return img;
}

static cv::Mat isoOfWorld(const VoxelWorld& w, int outPx, float maxZ) {
    cv::Mat img(outPx, outPx, CV_8UC3, cv::Scalar(250, 248, 245));
    int step = std::max(1, w.nx() / 200);
    for (int z = 0; z < w.nz(); z += step)
        for (int y = w.ny() - 1; y >= 0; y -= step)
            for (int x = 0; x < w.nx(); x += step) {
                if (!w.solid(x, y, z)) continue;
                float wx, wy, wz; w.cellCentre(x, y, z, wx, wy, wz);
                if (wz > maxZ) continue;
                float f = std::min(1.f, std::max(0.f, wz / std::max(1.f, maxZ)));
                cv::Vec3b col(uchar(220 - 150 * f), uchar(90 + 60 * f), uchar(40 + 180 * f));
                isoDraw(img, x, y, z, w.nx(), w.ny(), w.nz(), w.cell(), outPx, col);
            }
    return img;
}

}  // namespace sim
