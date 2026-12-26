#include "geo_memory.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <random>

#include <opencv2/imgproc.hpp>

namespace geo {

namespace {
constexpr double kPi = 3.14159265358979323846;
inline double sq(double v) { return v * v; }
}  // namespace

int levelFor(float footM, float oversample) {
    const float want = footM * oversample;
    for (int k = 0; k < kLevels; ++k)
        if (levelGsd(k) >= want) return k;
    return -1;
}

Pinhole Pinhole::fromHfov(int w, int h, float hfovDeg) {
    Pinhole c;
    c.w = w; c.h = h;
    c.fx = c.fy = float(0.5 * w / std::tan(0.5 * hfovDeg * kPi / 180.0));
    c.cx = 0.5f * float(w - 1);
    c.cy = 0.5f * float(h - 1);
    return c;
}

CamPose CamPose::fromAttitude(double e, double n, float agl, float rollDeg, float pitchDeg,
                              float yawDeg) {
    CamPose p;
    p.e = e; p.n = n; p.agl = agl;
    const double r = rollDeg * kPi / 180, t = pitchDeg * kPi / 180, y = yawDeg * kPi / 180;
    const double cr = std::cos(r), sr = std::sin(r), ct = std::cos(t), st = std::sin(t);
    const double cy = std::cos(y), sy = std::sin(y);
    // Body FRD -> NED, aerospace Z-Y-X.
    const double Rnb[3][3] = {
        {cy * ct, cy * st * sr - sy * cr, cy * st * cr + sy * sr},
        {sy * ct, sy * st * sr + cy * cr, sy * st * cr - cy * sr},
        {-st, ct * sr, ct * cr}};
    // Camera (x right, y down the image, z optical) in body FRD: x = right
    // wing, y = TAIL (image top is the nose), z = down.
    const double C[3][3] = {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}};
    // NED -> ENU.
    const double T[3][3] = {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}};
    double A[3][3] = {}, B[3][3] = {};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) A[i][j] += Rnb[i][k] * C[k][j];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) B[i][j] += T[i][k] * A[k][j];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) p.R[i * 3 + j] = float(B[i][j]);
    return p;
}

// ---------------------------------------------------------------------------
// ORTHORECTIFY
// ---------------------------------------------------------------------------
GroundPatch orthorectify(const cv::Mat& frame, const Pinhole& cam0, const CamPose& pose, int level,
                         int maxPx) {
    GroundPatch out;
    if (frame.empty() || level < 0 || level >= kLevels || pose.agl <= 0.05f) return out;
    const float gsd = levelGsd(level);
    cv::Mat f;
    if (frame.type() == CV_32F) f = frame;
    else frame.convertTo(f, CV_32F, 1.0 / 255.0);

    // Shrink the frame first where the level is much coarser than its pixels:
    // bilinear sampling of a fine image at a coarse grid aliases.
    Pinhole cam = cam0;
    const float foot = pose.agl / cam.fx;
    const int shrink = std::max(1, int(std::floor(gsd / std::max(foot, 1e-4f))));
    if (shrink >= 2) {
        cv::Mat s;
        cv::resize(f, s, cv::Size(std::max(2, f.cols / shrink), std::max(2, f.rows / shrink)), 0, 0,
                   cv::INTER_AREA);
        const float kx = float(s.cols) / float(f.cols), ky = float(s.rows) / float(f.rows);
        cam.fx *= kx; cam.fy *= ky;
        cam.cx = (cam.cx + 0.5f) * kx - 0.5f;
        cam.cy = (cam.cy + 0.5f) * ky - 0.5f;
        cam.w = s.cols; cam.h = s.rows;
        f = s;
    }
    const float* R = pose.R;

    // The footprint: where the edge rays meet the ground.
    double minE = 1e18, maxE = -1e18, minN = 1e18, maxN = -1e18;
    const double half = 0.5 * maxPx * gsd;
    for (int k = 0; k < 16; ++k) {
        // Points round the border, so a strongly oblique frame is bounded too.
        const float s = float(k % 4) / 4.f;
        float u = 0, v = 0;
        switch (k / 4) {
        case 0: u = s * float(cam.w - 1); v = 0; break;
        case 1: u = float(cam.w - 1); v = s * float(cam.h - 1); break;
        case 2: u = (1 - s) * float(cam.w - 1); v = float(cam.h - 1); break;
        default: u = 0; v = (1 - s) * float(cam.h - 1); break;
        }
        const double x = (u - cam.cx) / cam.fx, y = (v - cam.cy) / cam.fy;
        const double dE = R[0] * x + R[1] * y + R[2], dN = R[3] * x + R[4] * y + R[5],
                     dU = R[6] * x + R[7] * y + R[8];
        double gE, gN;
        if (dU < -1e-3) {
            const double t = pose.agl / -dU;
            gE = pose.e + t * dE; gN = pose.n + t * dN;
        } else {
            const double l = std::hypot(dE, dN) + 1e-9;
            gE = pose.e + dE / l * half; gN = pose.n + dN / l * half;
        }
        gE = std::clamp(gE, pose.e - half, pose.e + half);
        gN = std::clamp(gN, pose.n - half, pose.n + half);
        minE = std::min(minE, gE); maxE = std::max(maxE, gE);
        minN = std::min(minN, gN); maxN = std::max(maxN, gN);
    }
    // Pixel centres on the world grid of this level, so patches line up.
    const double e0 = std::floor(minE / gsd) * gsd, n0 = std::ceil(maxN / gsd) * gsd;
    const int W = int(std::ceil((maxE - e0) / gsd)) + 1, H = int(std::ceil((n0 - minN) / gsd)) + 1;
    if (W < kCellPx || H < kCellPx) return out;

    cv::Mat mx(H, W, CV_32F), my(H, W, CV_32F);
    out.valid = cv::Mat::zeros(H, W, CV_8U);
    for (int i = 0; i < H; ++i) {
        float* px = mx.ptr<float>(i);
        float* py = my.ptr<float>(i);
        uint8_t* vv = out.valid.ptr<uint8_t>(i);
        const double PN = (n0 - i * gsd) - pose.n;
        for (int j = 0; j < W; ++j) {
            const double PE = (e0 + j * gsd) - pose.e, PU = -pose.agl;
            // camera = R^T * P
            const double x = R[0] * PE + R[3] * PN + R[6] * PU;
            const double y = R[1] * PE + R[4] * PN + R[7] * PU;
            const double z = R[2] * PE + R[5] * PN + R[8] * PU;
            px[j] = -1; py[j] = -1;
            if (z <= 0.1) continue;
            const double u = cam.fx * x / z + cam.cx, v = cam.fy * y / z + cam.cy;
            if (u < 0.5 || v < 0.5 || u > cam.w - 1.5 || v > cam.h - 1.5) continue;
            px[j] = float(u); py[j] = float(v);
            vv[j] = 255;
        }
    }
    cv::remap(f, out.img, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
    out.level = level;
    out.gsd = gsd;
    out.e0 = e0;
    out.n0 = n0;
    out.nadirE = pose.e;
    out.nadirN = pose.n;
    out.agl = pose.agl;
    return out;
}

GroundPatch fromRaster(const cv::Mat& grey, double e0, double n0, int level) {
    GroundPatch p;
    if (grey.empty() || level < 0 || level >= kLevels) return p;
    if (grey.type() == CV_32F) p.img = grey.clone();
    else grey.convertTo(p.img, CV_32F, 1.0 / 255.0);
    p.valid = cv::Mat(grey.rows, grey.cols, CV_8U, cv::Scalar(255));
    p.level = level;
    p.gsd = levelGsd(level);
    p.e0 = e0;
    p.n0 = n0;
    p.nadirE = e0 + 0.5 * (grey.cols - 1) * p.gsd;
    p.nadirN = n0 - 0.5 * (grey.rows - 1) * p.gsd;
    return p;
}

// ---------------------------------------------------------------------------
// DESCRIBE
// ---------------------------------------------------------------------------
std::vector<Cell> describe(const GroundPatch& p, const DescribeParams& dp) {
    std::vector<Cell> cells;
    if (!p.ok()) return cells;
    const int H = p.img.rows, W = p.img.cols;
    // Both imagery and frames go through the same small blur: it evens out
    // the difference in sharpness between a satellite's optics and the camera's.
    cv::Mat g, gx, gy;
    cv::GaussianBlur(p.img, g, cv::Size(0, 0), 0.7);
    cv::Sobel(g, gx, CV_32F, 1, 0, 3, 1.0 / 8.0);
    cv::Sobel(g, gy, CV_32F, 0, 1, 3, 1.0 / 8.0);
    cv::Mat ok;
    // A gradient needs its neighbours: the mask shrinks by the kernel's reach.
    cv::erode(p.valid, ok, cv::Mat(), cv::Point(-1, -1), 2);

    constexpr int B = 4, NB = 8;                 // 4-px blocks, 8 orientation bins
    const int bw = W / B, bh = H / B;
    if (bw < 4 || bh < 4) return cells;
    std::vector<float> hist(size_t(bw) * bh * NB, 0.f), mag(size_t(bw) * bh, 0.f);
    std::vector<uint8_t> bok(size_t(bw) * bh, 1);
    for (int i = 0; i < bh * B; ++i) {
        const float* ax = gx.ptr<float>(i);
        const float* ay = gy.ptr<float>(i);
        const uint8_t* m = ok.ptr<uint8_t>(i);
        for (int j = 0; j < bw * B; ++j) {
            const size_t b = size_t(i / B) * bw + size_t(j / B);
            if (!m[j]) { bok[b] = 0; continue; }
            const float x = ax[j], y = ay[j];
            const float mg = std::sqrt(x * x + y * y);
            if (mg <= 0) continue;
            float a = std::atan2(y, x);
            if (a < 0) a += float(kPi);
            if (a >= float(kPi)) a -= float(kPi);  // UNSIGNED orientation
            const float bf = a / float(kPi) * NB - 0.5f;
            const int b0 = int(std::floor(bf));
            const float w1 = bf - float(b0);
            const int i0 = (b0 + NB) % NB, i1 = (b0 + 1 + NB) % NB;
            hist[b * NB + i0] += mg * (1 - w1);
            hist[b * NB + i1] += mg * w1;
            mag[b] += mg;
        }
    }
    const int ncx = (bw - 4) / 2 + 1, ncy = (bh - 4) / 2 + 1;   // cells: 4x4 blocks, step 2 blocks
    cells.reserve(size_t(ncx) * ncy);
    float v[kDim];
    for (int cy = 0; cy < ncy; ++cy) {
        for (int cx = 0; cx < ncx; ++cx) {
            bool good = true;
            float tex = 0;
            int k = 0;
            for (int by = 0; by < 4 && good; ++by)
                for (int bx = 0; bx < 4; ++bx) {
                    const size_t b = size_t(cy * 2 + by) * bw + size_t(cx * 2 + bx);
                    if (!bok[b]) { good = false; break; }
                    tex += mag[b];
                    for (int o = 0; o < NB; ++o) v[k++] = hist[b * NB + o];
                }
            if (!good) continue;
            if (tex / float(kCellPx * kCellPx) < dp.minTexture) continue;
            // L2, clip, then RootSIFT (L1 + sqrt): no single edge dominates.
            double n2 = 0;
            for (float x : v) n2 += double(x) * x;
            const float inv = float(1.0 / std::sqrt(n2 + 1e-12));
            double n1 = 0;
            for (float& x : v) { x = std::min(x * inv, 0.2f); n1 += x; }
            const float inv1 = float(1.0 / (n1 + 1e-12));
            Cell c;
            for (int q = 0; q < kDim; ++q)
                c.d[q] = uint8_t(std::lround(std::sqrt(v[q] * inv1) * 255.f));
            const double pxc = cx * kStridePx + 0.5 * (kCellPx - 1);
            const double pyc = cy * kStridePx + 0.5 * (kCellPx - 1);
            c.e = p.e0 + pxc * p.gsd;
            c.n = p.n0 - pyc * p.gsd;
            cells.push_back(c);
        }
    }
    return cells;
}

static inline int dot128(const uint8_t* a, const uint8_t* b) {
    int s = 0;
    for (int i = 0; i < kDim; ++i) s += int(a[i]) * int(b[i]);
    return s;
}

float similarity(const uint8_t* a, const uint8_t* b) {
    return float(dot128(a, b)) / (255.f * 255.f);
}

// ---------------------------------------------------------------------------
// MEMORY
// ---------------------------------------------------------------------------
int64_t Memory::key(int level, float e, float n) const {
    const double b = kStridePx * levelGsd(level);
    const int64_t ix = int64_t(std::floor(e / b)) + (int64_t(1) << 30);
    const int64_t iy = int64_t(std::floor(n / b)) + (int64_t(1) << 30);
    return (ix << 31) | iy;
}

void Memory::insert(int level, const Entry& en) {
    Level& L = lv_[level];
    L.buckets[key(level, en.e, en.n)].push_back(int(L.ents.size()));
    L.ents.push_back(en);
}

size_t Memory::addSatellite(const GroundPatch& p, uint16_t tag, const DescribeParams& dp) {
    if (!p.ok()) return 0;
    const auto cells = describe(p, dp);
    for (const Cell& c : cells) {
        Entry en;
        en.e = float(c.e - oe_);
        en.n = float(c.n - on_);
        std::memcpy(en.d, c.d, kDim);
        en.src = Source::SATELLITE;
        en.level = uint8_t(p.level);
        en.tag = tag;
        insert(p.level, en);
    }
    return cells.size();
}

size_t Memory::learn(const GroundPatch& p, uint16_t flight, float t, const LearnParams& lp,
                     const DescribeParams& dp) {
    if (!p.ok()) return 0;
    const auto cells = describe(p, dp);
    Level& L = lv_[p.level];
    const double b = kStridePx * p.gsd;
    const int sameSim = int(lp.sameSim * 255.f * 255.f);
    size_t added = 0;
    for (const Cell& c : cells) {
        const float e = float(c.e - oe_), n = float(c.n - on_);
        // Already known? Look in this bucket and its neighbours for a flight
        // entry this close that looks the same.
        bool known = false;
        for (int dy = -1; dy <= 1 && !known; ++dy)
            for (int dx = -1; dx <= 1 && !known; ++dx) {
                auto it = L.buckets.find(key(p.level, float(e + dx * b), float(n + dy * b)));
                if (it == L.buckets.end()) continue;
                for (int idx : it->second) {
                    Entry& x = L.ents[size_t(idx)];
                    if (x.src != Source::FLIGHT) continue;
                    if (sq(x.e - e) + sq(x.n - n) > sq(0.75 * b)) continue;
                    if (dot128(x.d, c.d) >= sameSim) {
                        x.tag = flight;           // seen again: keep it, freshly dated
                        x.t = t;
                        known = true;
                        break;
                    }
                }
            }
        if (known) continue;
        Entry en;
        en.e = e;
        en.n = n;
        std::memcpy(en.d, c.d, kDim);
        en.src = Source::FLIGHT;
        en.level = uint8_t(p.level);
        en.tag = flight;
        en.t = t;
        // A bucket keeps a few conditions of the same place; past that the
        // oldest is replaced in place.
        auto& bucket = L.buckets[key(p.level, e, n)];
        int nFlight = 0, oldest = -1;
        for (int idx : bucket) {
            const Entry& x = L.ents[size_t(idx)];
            if (x.src != Source::FLIGHT) continue;
            ++nFlight;
            if (oldest < 0) { oldest = idx; continue; }
            const Entry& o = L.ents[size_t(oldest)];
            if (x.tag < o.tag || (x.tag == o.tag && x.t < o.t)) oldest = idx;
        }
        if (nFlight >= lp.maxPerBucket && oldest >= 0) {
            L.ents[size_t(oldest)] = en;
        } else {
            bucket.push_back(int(L.ents.size()));
            L.ents.push_back(en);
        }
        ++added;
    }
    return added;
}

void Memory::markPlace(const std::string& name, double e, double n, float agl) {
    for (Place& p : places_)
        if (p.name == name) { p.e = e; p.n = n; p.agl = agl; return; }
    places_.push_back({name, e, n, agl});
}

const Place* Memory::place(const std::string& name) const {
    for (const Place& p : places_)
        if (p.name == name) return &p;
    return nullptr;
}

size_t Memory::size() const {
    size_t s = 0;
    for (const Level& L : lv_) s += L.ents.size();
    return s;
}

size_t Memory::size(int level, Source src) const {
    size_t s = 0;
    for (const Entry& e : lv_[level].ents)
        if (e.src == src) ++s;
    return s;
}

void Memory::query(int level, double e, double n, double r, std::vector<int>& out) const {
    out.clear();
    if (level < 0 || level >= kLevels) return;
    const Level& L = lv_[level];
    if (L.ents.empty()) return;
    const double le = e - oe_, ln = n - on_;
    const double b = kStridePx * levelGsd(level);
    const int64_t x0 = int64_t(std::floor((le - r) / b)), x1 = int64_t(std::floor((le + r) / b));
    const int64_t y0 = int64_t(std::floor((ln - r) / b)), y1 = int64_t(std::floor((ln + r) / b));
    if ((x1 - x0 + 1) * (y1 - y0 + 1) > int64_t(L.buckets.size()) * 2) {
        // A window bigger than the memory: scan the entries.
        for (size_t i = 0; i < L.ents.size(); ++i) {
            const Entry& en = L.ents[i];
            if (std::fabs(en.e - le) <= r && std::fabs(en.n - ln) <= r) out.push_back(int(i));
        }
        return;
    }
    for (int64_t y = y0; y <= y1; ++y)
        for (int64_t x = x0; x <= x1; ++x) {
            const int64_t k = ((x + (int64_t(1) << 30)) << 31) | (y + (int64_t(1) << 30));
            auto it = L.buckets.find(k);
            if (it == L.buckets.end()) continue;
            for (int idx : it->second) {
                const Entry& en = L.ents[size_t(idx)];
                if (std::fabs(en.e - le) <= r && std::fabs(en.n - ln) <= r) out.push_back(idx);
            }
        }
}

void Memory::clear() {
    for (Level& L : lv_) { L.ents.clear(); L.buckets.clear(); }
    places_.clear();
}

namespace {
const char kMagic[8] = {'K', 'G', 'E', 'O', 'M', 'E', 'M', '1'};
template <class T> void put(std::ofstream& f, const T& v) { f.write(reinterpret_cast<const char*>(&v), sizeof v); }
template <class T> bool get(std::ifstream& f, T& v) { return bool(f.read(reinterpret_cast<char*>(&v), sizeof v)); }
}  // namespace

bool Memory::save(const std::string& path, std::string& why) const {
    std::ofstream f(path, std::ios::binary);
    if (!f) { why = "cannot write " + path; return false; }
    f.write(kMagic, 8);
    put(f, oe_); put(f, on_);
    put(f, uint32_t(places_.size()));
    for (const Place& p : places_) {
        put(f, uint32_t(p.name.size()));
        f.write(p.name.data(), std::streamsize(p.name.size()));
        put(f, p.e); put(f, p.n); put(f, p.agl);
    }
    for (int k = 0; k < kLevels; ++k) {
        put(f, uint32_t(lv_[k].ents.size()));
        for (const Entry& e : lv_[k].ents) {
            put(f, e.e); put(f, e.n);
            f.write(reinterpret_cast<const char*>(e.d), kDim);
            put(f, uint8_t(e.src)); put(f, e.level); put(f, e.tag); put(f, e.t);
        }
    }
    if (!f) { why = "write failed: " + path; return false; }
    return true;
}

bool Memory::load(const std::string& path, std::string& why) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { why = "cannot read " + path; return false; }
    char m[8];
    if (!f.read(m, 8) || std::memcmp(m, kMagic, 8) != 0) { why = path + ": not a geo memory"; return false; }
    clear();
    uint32_t np = 0;
    if (!get(f, oe_) || !get(f, on_) || !get(f, np) || np > 100000) { why = path + ": truncated"; return false; }
    for (uint32_t i = 0; i < np; ++i) {
        uint32_t len = 0;
        if (!get(f, len) || len > 4096) { why = path + ": truncated"; return false; }
        Place p;
        p.name.resize(len);
        f.read(&p.name[0], len);
        if (!get(f, p.e) || !get(f, p.n) || !get(f, p.agl)) { why = path + ": truncated"; return false; }
        places_.push_back(p);
    }
    for (int k = 0; k < kLevels; ++k) {
        uint32_t ne = 0;
        if (!get(f, ne) || ne > 200000000u) { why = path + ": truncated"; return false; }
        for (uint32_t i = 0; i < ne; ++i) {
            Entry e;
            uint8_t src = 0;
            if (!get(f, e.e) || !get(f, e.n) || !f.read(reinterpret_cast<char*>(e.d), kDim) || !get(f, src) ||
                !get(f, e.level) || !get(f, e.tag) || !get(f, e.t)) {
                why = path + ": truncated";
                return false;
            }
            e.src = src ? Source::FLIGHT : Source::SATELLITE;
            insert(k, e);
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// LOCALISE
// ---------------------------------------------------------------------------
namespace {

struct Corr {
    double oe, on;     // cell offset from the pose's ground point
    double me, mn;     // the memory entry's world position
    float w;
    Source src;
};

// Least-squares 2D rigid fit: m = t + Rot(a) * o.
void fitRigid(const std::vector<Corr>& c, const std::vector<int>& idx, double& a, double& te, double& tn) {
    double so_e = 0, so_n = 0, sm_e = 0, sm_n = 0;
    for (int i : idx) { so_e += c[size_t(i)].oe; so_n += c[size_t(i)].on; sm_e += c[size_t(i)].me; sm_n += c[size_t(i)].mn; }
    const double n = double(idx.size());
    so_e /= n; so_n /= n; sm_e /= n; sm_n /= n;
    double sxx = 0, sxy = 0;
    for (int i : idx) {
        const double ox = c[size_t(i)].oe - so_e, oy = c[size_t(i)].on - so_n;
        const double mx = c[size_t(i)].me - sm_e, my = c[size_t(i)].mn - sm_n;
        sxx += ox * mx + oy * my;
        sxy += ox * my - oy * mx;
    }
    a = std::atan2(sxy, sxx);
    const double ca = std::cos(a), sa = std::sin(a);
    te = sm_e - (ca * so_e - sa * so_n);
    tn = sm_n - (sa * so_e + ca * so_n);
}

}  // namespace

Fix localisePatch(const GroundPatch& p, double radiusM, const Memory& mem, const LocaliseParams& lp) {
    Fix fx;
    fx.level = p.level;
    if (!p.ok()) { fx.why = "no ground patch"; return fx; }
    if (!mem.hasLevel(p.level)) { fx.why = "no memory at this level"; return fx; }
    const auto cells = describe(p, lp.describe);
    fx.cells = int(cells.size());
    if (int(cells.size()) < lp.minInliers) { fx.why = "too little texture"; return fx; }

    double maxOff = 0;
    for (const Cell& c : cells) maxOff = std::max(maxOff, std::max(std::fabs(c.e - p.nadirE), std::fabs(c.n - p.nadirN)));
    std::vector<int> win;
    mem.query(p.level, p.nadirE, p.nadirN, radiusM + maxOff + 1.0, win);
    if (win.empty()) { fx.why = "memory has nothing here"; return fx; }
    if (double(win.size()) * double(cells.size()) > lp.maxPairs) { fx.why = "cost"; return fx; }

    const double oe = mem.originE(), on = mem.originN();
    const int minSim = int(lp.minSim * 255.f * 255.f);
    const double bs = kStridePx * p.gsd;
    // Candidates: each cell's best few entries in the window that are where
    // the prior allows (its offset from the ground point, within the radius).
    std::vector<Corr> corr;
    std::vector<int> cellOf;
    std::vector<std::pair<int, int>> best;   // (sim, idx)
    for (size_t ci = 0; ci < cells.size(); ++ci) {
        const Cell& c = cells[ci];
        const double ofe = c.e - p.nadirE, ofn = c.n - p.nadirN;
        const double lo_e = c.e - radiusM - oe - bs, hi_e = c.e + radiusM - oe + bs;
        const double lo_n = c.n - radiusM - on - bs, hi_n = c.n + radiusM - on + bs;
        best.clear();
        for (int idx : win) {
            const Entry& en = mem.entry(p.level, idx);
            if (en.e < lo_e || en.e > hi_e || en.n < lo_n || en.n > hi_n) continue;
            const int s = dot128(c.d, en.d);
            if (s < minSim) continue;
            if (int(best.size()) < lp.topK) {
                best.emplace_back(s, idx);
                std::sort(best.begin(), best.end(), std::greater<>());
            } else if (s > best.back().first) {
                best.back() = {s, idx};
                std::sort(best.begin(), best.end(), std::greater<>());
            }
        }
        if (best.empty()) continue;
        // A cell with many lookalikes says less about where it is.
        const float share = 1.f / float(best.size());
        for (const auto& b : best) {
            const Entry& en = mem.entry(p.level, b.second);
            const float sim = float(b.first) / (255.f * 255.f);
            Corr k;
            k.oe = ofe; k.on = ofn;
            k.me = en.e + oe; k.mn = en.n + on;
            k.w = share * (0.25f + (sim - lp.minSim) / (1.f - lp.minSim + 1e-6f));
            k.src = en.src;
            corr.push_back(k);
            cellOf.push_back(int(ci));
        }
    }
    fx.candidates = int(corr.size());
    if (int(corr.size()) < lp.minInliers) { fx.why = "too few look-alikes in memory"; return fx; }

    // VOTE for the ground point, on a grid one stride wide.
    const double R = radiusM + bs;
    const int nb = std::min(2001, int(std::ceil(2 * R / bs)) + 1);
    const double cell = std::max(bs, 2 * R / (nb - 1));
    std::vector<float> acc(size_t(nb) * nb, 0.f);
    auto binOf = [&](double ve, double vn, int& bx, int& by) {
        bx = int(std::floor((ve - (p.nadirE - R)) / cell));
        by = int(std::floor((vn - (p.nadirN - R)) / cell));
        return bx >= 0 && by >= 0 && bx < nb && by < nb;
    };
    for (const Corr& k : corr) {
        int bx, by;
        if (binOf(k.me - k.oe, k.mn - k.on, bx, by)) acc[size_t(by) * nb + bx] += k.w;
    }
    // Smooth 3x3 (a true position straddling a bin edge splits its votes).
    std::vector<float> sm(acc.size(), 0.f);
    for (int y = 0; y < nb; ++y)
        for (int x = 0; x < nb; ++x) {
            float s = 0;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    const int yy = y + dy, xx = x + dx;
                    if (yy >= 0 && xx >= 0 && yy < nb && xx < nb) s += acc[size_t(yy) * nb + xx];
                }
            sm[size_t(y) * nb + x] = s;
        }
    int px = 0, py = 0;
    float peak = -1;
    for (int y = 0; y < nb; ++y)
        for (int x = 0; x < nb; ++x)
            if (sm[size_t(y) * nb + x] > peak) { peak = sm[size_t(y) * nb + x]; px = x; py = y; }
    // The best OTHER place: any separate local peak two or more bins away.
    // Not "more than 3 bins": mowing stripes, tramlines and crop rows repeat
    // every 10-24 m, and a road across them pins only one axis -- the twin
    // peak 10 m along the road was inside a 3-bin exclusion and never seen,
    // so the fix slid onto the next stripe with a confident ratio.
    float second = 0;
    for (int y = 0; y < nb; ++y)
        for (int x = 0; x < nb; ++x) {
            if (std::max(std::abs(x - px), std::abs(y - py)) < 2) continue;
            const float v = sm[size_t(y) * nb + x];
            if (v <= second) continue;
            bool localMax = true;
            for (int dy = -1; dy <= 1 && localMax; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    const int yy = y + dy, xx = x + dx;
                    if ((dx || dy) && yy >= 0 && xx >= 0 && yy < nb && xx < nb && sm[size_t(yy) * nb + xx] > v) {
                        localMax = false;
                        break;
                    }
                }
            if (localMax) second = v;
        }
    fx.peakRatio = second > 0 ? peak / second : 99.f;

    // The peak's correspondences: per cell, the candidate voting nearest it.
    const double pe = p.nadirE - R + (px + 0.5) * cell, pn = p.nadirN - R + (py + 0.5) * cell;
    std::vector<int> pick(cells.size(), -1);
    std::vector<double> pickD(cells.size(), 1e18);
    for (size_t i = 0; i < corr.size(); ++i) {
        const double d = std::hypot(corr[i].me - corr[i].oe - pe, corr[i].mn - corr[i].on - pn);
        if (d > 2.5 * cell) continue;
        const int ci = cellOf[i];
        if (d < pickD[size_t(ci)]) { pickD[size_t(ci)] = d; pick[size_t(ci)] = int(i); }
    }
    std::vector<Corr> pc;
    for (int i : pick)
        if (i >= 0) pc.push_back(corr[size_t(i)]);
    if (int(pc.size()) < lp.minInliers) { fx.why = "peak too weak (" + std::to_string(pc.size()) + " cells)"; return fx; }

    // VERIFY: RANSAC, rigid in 2D.
    std::mt19937 rng(lp.seed);
    std::uniform_int_distribution<int> pickU(0, int(pc.size()) - 1);
    const double thr = lp.inlierStrides * bs;
    const double maxYaw = lp.maxYawDeg * kPi / 180;
    std::vector<int> bestIn, in;
    for (int it = 0; it < lp.ransacIters; ++it) {
        const int a = pickU(rng), b = pickU(rng);
        if (a == b) continue;
        const Corr &A = pc[size_t(a)], &Bc = pc[size_t(b)];
        const double doe = Bc.oe - A.oe, don = Bc.on - A.on, dme = Bc.me - A.me, dmn = Bc.mn - A.mn;
        if (std::hypot(doe, don) < 2 * bs) continue;
        const double ang = std::atan2(dmn, dme) - std::atan2(don, doe);
        const double yaw = std::remainder(ang, 2 * kPi);
        if (std::fabs(yaw) > maxYaw) continue;
        const double ca = std::cos(yaw), sa = std::sin(yaw);
        const double te = A.me - (ca * A.oe - sa * A.on), tn = A.mn - (sa * A.oe + ca * A.on);
        in.clear();
        for (size_t i = 0; i < pc.size(); ++i) {
            const double re = te + ca * pc[i].oe - sa * pc[i].on - pc[i].me;
            const double rn = tn + sa * pc[i].oe + ca * pc[i].on - pc[i].mn;
            if (re * re + rn * rn <= thr * thr) in.push_back(int(i));
        }
        if (in.size() > bestIn.size()) bestIn = in;
    }
    if (int(bestIn.size()) < lp.minInliers) {
        fx.why = "geometry does not agree (" + std::to_string(bestIn.size()) + " inliers)";
        fx.inliers = int(bestIn.size());
        return fx;
    }
    double yaw, te, tn;
    fitRigid(pc, bestIn, yaw, te, tn);
    // Re-collect inliers under the refined model, refit once.
    in.clear();
    double ca = std::cos(yaw), sa = std::sin(yaw);
    for (size_t i = 0; i < pc.size(); ++i) {
        const double re = te + ca * pc[i].oe - sa * pc[i].on - pc[i].me;
        const double rn = tn + sa * pc[i].oe + ca * pc[i].on - pc[i].mn;
        if (re * re + rn * rn <= thr * thr) in.push_back(int(i));
    }
    if (int(in.size()) >= lp.minInliers) { bestIn = in; fitRigid(pc, bestIn, yaw, te, tn); }
    ca = std::cos(yaw); sa = std::sin(yaw);
    double ss = 0;
    for (int i : bestIn) {
        const double re = te + ca * pc[size_t(i)].oe - sa * pc[size_t(i)].on - pc[size_t(i)].me;
        const double rn = tn + sa * pc[size_t(i)].oe + ca * pc[size_t(i)].on - pc[size_t(i)].mn;
        ss += re * re + rn * rn;
        if (pc[size_t(i)].src == Source::FLIGHT) ++fx.flightInliers;
        else ++fx.satInliers;
    }
    fx.inliers = int(bestIn.size());
    fx.yawCorrDeg = float(yaw * 180 / kPi);
    fx.e = te;
    fx.n = tn;
    const double rms = std::sqrt(ss / (2.0 * bestIn.size()));
    // Cells sit on a grid one stride apart: the fit cannot beat a fraction of
    // a pixel however many there are, nor the model (flat ground, the tilt).
    // Plus what no number of inliers averages away: a degree of attitude or a
    // percent of height error moves the whole patch by ~2 % of the height;
    // and the cells sit on a grid one stride apart, ALL of a frame's cells at
    // the same sub-stride offset from the satellite's grid, so that offset is
    // a uniform error of stride/sqrt(12) per axis however many agree (a 1 m
    // level fix 6.2 m off claimed 1.4 m before this term).
    fx.sigmaM = float(std::sqrt(rms * rms / double(bestIn.size()) + sq(bs / std::sqrt(12.0)) + sq(0.02 * p.agl)));
    if (std::fabs(yaw) > maxYaw) { fx.why = "yaw correction too large"; return fx; }

    // SLIDE THE ANSWER. A frame of mowing stripes crossed by a road is pinned
    // across the road and free along it in steps of the stripes: the votes
    // form a RIDGE, not twin peaks, and no peak test sees it. So score the
    // fitted pose against every candidate, then the same pose shifted 6-20 m
    // in every direction: if some shift explains nearly as many cells, the
    // place is not known, only a family of places.
    {
        const double sthr = 0.5 * bs;
        auto score = [&](double de, double dn) {
            std::vector<uint8_t> hit(cells.size(), 0);
            int n = 0;
            for (size_t i = 0; i < corr.size(); ++i) {
                const Corr& k = corr[i];
                const double re = te + de + ca * k.oe - sa * k.on - k.me;
                const double rn = tn + dn + sa * k.oe + ca * k.on - k.mn;
                if (re * re + rn * rn <= sthr * sthr && !hit[size_t(cellOf[i])]) { hit[size_t(cellOf[i])] = 1; ++n; }
            }
            return n;
        };
        const int best0 = score(0, 0);
        const double minShift = std::max(6.0, 1.5 * bs), maxShift = std::max(20.0, 5.0 * bs);
        const double step = std::max(1.0, 0.5 * bs);
        int rival = 0;
        for (double dn = -maxShift; dn <= maxShift + 1e-9; dn += step)
            for (double de = -maxShift; de <= maxShift + 1e-9; de += step) {
                if (std::hypot(de, dn) < minShift) continue;
                rival = std::max(rival, score(de, dn));
            }
        const float shiftRatio = rival > 0 ? float(best0) / float(rival) : 99.f;
        fx.peakRatio = std::min(fx.peakRatio, shiftRatio);
    }
    if (fx.peakRatio < lp.minPeakRatio) {
        fx.why = "ambiguous: another place nearly as good (ratio " + std::to_string(fx.peakRatio).substr(0, 4) + ")";
        return fx;
    }
    fx.ok = true;
    return fx;
}

Fix localise(const cv::Mat& frame, const Pinhole& cam, const CamPose& pose, double radiusM,
             const Memory& mem, const LocaliseParams& lp) {
    Fix last;
    last.why = "no level fits this height";
    const int l0 = levelFor(pose.agl / cam.fx);
    if (l0 < 0) return last;
    int flatLeft = lp.flatLevelsUp;
    for (int L = l0; L < kLevels; ++L) {
        if (!mem.hasLevel(L)) continue;
        GroundPatch p = orthorectify(frame, cam, pose, L);
        if (!p.ok()) break;
        Fix f = localisePatch(p, radiusM, mem, lp);
        if (!f.ok) {
            // (Why not: of the level that got furthest. A coarse one has too few cells whatever is under it, and
            // "too little texture" stood for every reason there was.)
            if (last.level < 0 || f.cells >= lp.minInliers) last = f;
            if (f.cells < lp.minInliers && flatLeft-- <= 0) break;   // coarser has fewer cells (LocaliseParams)
            continue;
        }
        // Refine a coarse fix at the finer levels that were too costly to search.
        for (int Lf = L - 1; Lf >= l0; --Lf) {
            if (!mem.hasLevel(Lf)) continue;
            CamPose q = pose;
            q.e = f.e;
            q.n = f.n;
            GroundPatch pf = orthorectify(frame, cam, q, Lf);
            const Fix g = localisePatch(pf, std::max(4.0 * f.sigmaM, 2.0 * kStridePx * levelGsd(Lf)), mem, lp);
            if (!g.ok) break;   // keep the coarse fix
            f = g;              // same heading in, so its yaw correction stands as is
        }
        return f;
    }
    return last;
}

// ---------------------------------------------------------------------------
// FUSION
// ---------------------------------------------------------------------------
void GeoFusion::predict(double vioE, double vioN, double dtS) {
    if (haveLast_) {
        const double d = std::hypot(vioE - lastE_, vioN - lastN_);
        // Drift is mostly a heading and scale error: it grows with distance
        // (sigma = k * metres since the anchor), plus a floor per second.
        const double sig0 = std::sqrt(P_);
        const double s = sig0 + p_.driftPerM * d;
        P_ = s * s + sq(p_.driftFloor) * dtS;
    }
    lastE_ = vioE;
    lastN_ = vioN;
    haveLast_ = true;
}

void GeoFusion::absolute(double e, double n, float sigmaM) {
    if (!haveLast_) return;
    const double zE = e - lastE_, zN = n - lastN_, R = sq(sigmaM);
    if (!init_) { oE_ = zE; oN_ = zN; P_ = R; init_ = true; return; }
    const double K = P_ / (P_ + R);
    oE_ += K * (zE - oE_);
    oN_ += K * (zN - oN_);
    P_ = (1 - K) * P_;
    pendingOk_ = false;
}

bool GeoFusion::fix(const Fix& f, double vioE, double vioN, std::string* why) {
    if (!f.ok) return false;
    const double zE = f.e - vioE, zN = f.n - vioN, R = sq(std::max(0.2f, f.sigmaM));
    if (!init_) {
        oE_ = zE; oN_ = zN; P_ = R; init_ = true;
        ++accepted_;
        return true;
    }
    const double yE = zE - oE_, yN = zN - oN_;
    const double d2 = (yE * yE + yN * yN) / (P_ + R);
    if (d2 <= p_.gateChi2) {
        const double K = P_ / (P_ + R);
        oE_ += K * yE;
        oN_ += K * yN;
        P_ = (1 - K) * P_;
        pendingOk_ = false;
        ++accepted_;
        return true;
    }
    // Out of the gate. Long blind, the gate may be wrong rather than the fix:
    // two fixes that agree with EACH OTHER re-acquire.
    if (std::sqrt(P_) >= p_.reacquireSigma) {
        if (pendingOk_ && std::hypot(zE - pendE_, zN - pendN_) <= p_.reacquireAgreeM) {
            oE_ = 0.5 * (zE + pendE_);
            oN_ = 0.5 * (zN + pendN_);
            P_ = R;
            pendingOk_ = false;
            ++accepted_;
            if (why) *why = "re-acquired (two fixes agree)";
            return true;
        }
        pendingOk_ = true;
        pendE_ = zE;
        pendN_ = zN;
        if (why) *why = "outside the gate; held as a candidate";
    } else if (why) {
        *why = "outside the gate (" + std::to_string(std::sqrt(d2)).substr(0, 4) + " sigma)";
    }
    ++rejected_;
    return false;
}

void GeoFusion::world(double vioE, double vioN, double& e, double& n) const {
    e = vioE + oE_;
    n = vioN + oN_;
}

float GeoFusion::sigmaM() const { return float(std::sqrt(P_)); }

}  // namespace geo
