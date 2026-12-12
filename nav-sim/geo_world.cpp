#include "geo_world.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <random>
#include <thread>

#include <opencv2/imgproc.hpp>

namespace kgeo {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr float kHmax = 25.f;   // nothing in the world is taller

inline uint32_t mix(uint32_t h) {
    h ^= h >> 16; h *= 0x7feb352dU; h ^= h >> 15; h *= 0x846ca68bU; h ^= h >> 16;
    return h;
}
inline uint32_t hash3(int x, int y, int salt, unsigned seed) {
    return mix(uint32_t(x) * 0x9E3779B1U ^ mix(uint32_t(y) * 0x85EBCA77U ^ mix(uint32_t(salt) * 0xC2B2AE3DU ^ seed)));
}
inline float u01(uint32_t h) { return float(h & 0xFFFFFF) / float(0x1000000); }
inline float smooth(float t) { return t * t * (3 - 2 * t); }
inline float clamp01(float v) { return std::min(1.f, std::max(0.f, v)); }
// How much of a pattern with wavelength `lambda` survives a pixel `foot` wide.
inline float keep(float foot, float lambda) {
    const float x = 2.f * foot / lambda;
    return std::exp(-x * x);
}
// A smoothed square wave in [0,1]: 1 for the first `duty` of each period.
inline float stripes(double u, float period, float duty) {
    const float f = float(u / period - std::floor(u / period));
    if (f >= duty) return 0.f;
    const float edge = 0.08f;
    return std::min(smooth(clamp01(f / edge)), smooth(clamp01((duty - f) / edge)));
}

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
}  // namespace

const char* seasonName(int s) {
    static const char* n[] = {"summer", "autumn", "winter", "snow", "spring"};
    return (s >= 0 && s < NSEASON) ? n[s] : "?";
}

int seasonFromName(const std::string& s) {
    for (int k = 0; k < NSEASON; ++k)
        if (s == seasonName(k)) return k;
    return -1;
}

float Landscape::noise(double x, double y, int salt) const {
    const double fx = std::floor(x), fy = std::floor(y);
    const int ix = int(fx), iy = int(fy);
    const float tx = smooth(float(x - fx)), ty = smooth(float(y - fy));
    const float a = u01(hash3(ix, iy, salt, seed_)), b = u01(hash3(ix + 1, iy, salt, seed_));
    const float c = u01(hash3(ix, iy + 1, salt, seed_)), d = u01(hash3(ix + 1, iy + 1, salt, seed_));
    return 2.f * ((a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * ty) - 1.f;
}

float Landscape::fbm(double x, double y, double scale, int oct, float foot, int salt) const {
    float s = 0, tot = 0, amp = 1;
    double f = 1.0 / scale;
    float lambda = float(scale);
    for (int k = 0; k < oct; ++k) {
        const float a = keep(foot, lambda);
        if (a < 0.02f) break;
        s += amp * a * noise(x * f + 17.3 * k, y * f - 9.1 * k, salt + k);
        tot += amp;
        amp *= 0.5f;
        f *= 2;
        lambda *= 0.5f;
    }
    float t2 = 0;
    amp = 1;
    for (int k = 0; k < oct; ++k) { t2 += amp; amp *= 0.5f; }
    return t2 > 0 ? s / t2 : 0.f;
}

// ---------------------------------------------------------------------------
// BUILD
// ---------------------------------------------------------------------------
void Landscape::build(unsigned seed, float sizeM) {
    seed_ = seed * 2654435761u + 1u;
    size_ = sizeM;
    std::mt19937 rng(seed_);
    std::uniform_real_distribution<float> U(0, 1);

    // Fields: a jittered grid of seeds; a field is everything nearest one.
    fnx_ = int(std::ceil(size_ / fieldCell_)) + 3;
    fe_.assign(size_t(fnx_) * fnx_, 0);
    fn_.assign(size_t(fnx_) * fnx_, 0);
    for (int j = 0; j < fnx_; ++j)
        for (int i = 0; i < fnx_; ++i) {
            const uint32_t h = hash3(i, j, 1, seed_);
            fe_[size_t(j) * fnx_ + i] = (float(i - 1) + 0.15f + 0.7f * u01(h)) * fieldCell_;
            fn_[size_t(j) * fnx_ + i] = (float(j - 1) + 0.15f + 0.7f * u01(mix(h))) * fieldCell_;
        }

    // Roads: two main ones crossing the area, a few minor.
    roads_.clear();
    for (int k = 0; k < 5; ++k) {
        Road r;
        r.main = k < 2;
        r.alongE = (k % 2) == 0;
        r.base = size_ * (0.2f + 0.6f * U(rng));
        r.amp = (r.main ? 40.f : 25.f) * (0.3f + U(rng));
        r.wave = (r.main ? 300.f : 160.f) * (0.7f + 0.6f * U(rng));
        r.phase = U(rng) * 6.28f;
        r.width = r.main ? 7.f : 4.f;
        roads_.push_back(r);
    }
    riverBase_ = size_ * (0.15f + 0.7f * U(rng));
    riverAmp_ = 60.f + 60.f * U(rng);
    riverWave_ = 220.f + 120.f * U(rng);
    riverPhase_ = U(rng) * 6.28f;

    // Villages, strung along the main roads.
    villages_.clear();
    const int nv = std::max(2, int(std::lround(size_ * size_ / 1e6 * 2.0)));
    for (int k = 0; k < nv; ++k) {
        const Road& r = roads_[size_t(k % 2)];
        const float s = size_ * (0.12f + 0.76f * U(rng));
        const float off = r.base + r.amp * std::sin(s / r.wave + r.phase);
        villages_.push_back(r.alongE ? cv::Point2f(s, off) : cv::Point2f(off, s));
    }

    // Houses on an 18 m grid, densest at a village's centre.
    hnx_ = int(std::ceil(size_ / hCell_)) + 1;
    hIdx_.assign(size_t(hnx_) * hnx_, -1);
    houses_.clear();
    for (int j = 0; j < hnx_; ++j)
        for (int i = 0; i < hnx_; ++i) {
            const float ce = (i + 0.5f) * hCell_, cn = (j + 0.5f) * hCell_;
            const float v = village(ce, cn);
            const uint32_t h = hash3(i, j, 2, seed_);
            if (u01(h) >= 0.6f * v) continue;
            int which;
            if (roadDist(ce, cn, which) < 9.f || riverDist(ce, cn) < 14.f) continue;
            House hs;
            hs.e = ce + (u01(mix(h)) - 0.5f) * 4.f;
            hs.n = cn + (u01(mix(h + 1)) - 0.5f) * 4.f;
            hs.hw = 3.5f + 1.5f * u01(mix(h + 2));
            hs.hl = 4.5f + 2.5f * u01(mix(h + 3));
            // A village's houses share a grid; each turns a little.
            size_t vi = 0;
            float best = 1e9f;
            for (size_t q = 0; q < villages_.size(); ++q) {
                const float d = std::hypot(villages_[q].x - ce, villages_[q].y - cn);
                if (d < best) { best = d; vi = q; }
            }
            const float ang = float(u01(hash3(int(vi), 0, 3, seed_)) * kPi) + (u01(mix(h + 4)) - 0.5f) * 0.25f;
            hs.ca = std::cos(ang);
            hs.sa = std::sin(ang);
            hs.eave = 4.5f + u01(mix(h + 5));
            hs.ridge = hs.eave + 2.5f + u01(mix(h + 6));
            hs.roof = 0.2f + 0.2f * u01(mix(h + 7));
            hIdx_[size_t(j) * hnx_ + i] = int(houses_.size());
            houses_.push_back(hs);
        }

    // Trees: forests, hedgerows, gardens -- one candidate per 4.5 m cell.
    cnx_ = int(std::ceil(size_ / cCell_)) + 1;
    cIdx_.assign(size_t(cnx_) * cnx_, -1);
    crowns_.clear();
    for (int j = 0; j < cnx_; ++j)
        for (int i = 0; i < cnx_; ++i) {
            const uint32_t h = hash3(i, j, 4, seed_);
            const float ce = (i + 0.5f) * cCell_ + (u01(mix(h)) - 0.5f) * 2.f;
            const float cn = (j + 0.5f) * cCell_ + (u01(mix(h + 1)) - 0.5f) * 2.f;
            int which;
            if (roadDist(ce, cn, which) < roads_[size_t(which)].width * 0.5f + 2.5f) continue;
            if (riverDist(ce, cn) < 9.f) continue;
            float top;
            if (houseAt(ce, cn, top)) continue;
            const float p = u01(mix(h + 2));
            Crown c{};
            c.e = ce; c.n = cn;
            const float forest = fbm(ce, cn, 260.0, 3, 0.f, 50);
            const float vil = village(ce, cn);
            int fid, other;
            float edge;
            fieldAt(ce, cn, fid, other, edge);
            if (forest > 0.22f && vil < 0.3f) {
                if (p > 0.92f) continue;
                c.r = 2.0f + 1.2f * u01(mix(h + 3));
                c.h = 14.f + 8.f * u01(mix(h + 4));
                c.conifer = uint8_t(noise(ce / 400.0, cn / 400.0, 51) > 0.1f);
            } else if (edge < 1.6f && hedged(fid, other) && vil < 0.3f) {
                if (p > 0.5f) continue;
                c.r = 1.8f + 1.2f * u01(mix(h + 3));
                c.h = 8.f + 6.f * u01(mix(h + 4));
                c.hedge = 1;
            } else if (vil > 0.3f) {
                if (p > 0.07f) continue;
                c.r = 1.5f + 1.5f * u01(mix(h + 3));
                c.h = 6.f + 6.f * u01(mix(h + 4));
                c.conifer = uint8_t(u01(mix(h + 5)) < 0.3f);
            } else {
                if (p > 0.0015f) continue;   // the odd tree alone in a field
                c.r = 3.f + u01(mix(h + 3));
                c.h = 12.f + 6.f * u01(mix(h + 4));
            }
            cIdx_[size_t(j) * cnx_ + i] = int(crowns_.size());
            crowns_.push_back(c);
        }

    // Home: a garden near the first village's centre.
    homeE_ = villages_[0].x;
    homeN_ = villages_[0].y;
    for (int k = 0; k < 400; ++k) {
        const double e = villages_[0].x + (k % 20 - 10) * 3.0 + 25, n = villages_[0].y + (k / 20 - 10) * 3.0 + 25;
        float top;
        int which;
        if (houseAt(e, n, top) || crownAt(e, n, top) || roadDist(e, n, which) < 8.f) continue;
        if (e < 50 || n < 50 || e > size_ - 50 || n > size_ - 50) continue;
        homeE_ = e;
        homeN_ = n;
        break;
    }
}

// ---------------------------------------------------------------------------
// GEOMETRY
// ---------------------------------------------------------------------------
void Landscape::fieldAt(double e, double n, int& id, int& other, float& edgeDist) const {
    const int ci = int(std::floor(e / fieldCell_)) + 1, cj = int(std::floor(n / fieldCell_)) + 1;
    double d1 = 1e18, d2 = 1e18;
    int i1 = 0, i2 = 0;
    for (int dj = -1; dj <= 1; ++dj)
        for (int di = -1; di <= 1; ++di) {
            const int i = std::clamp(ci + di, 0, fnx_ - 1), j = std::clamp(cj + dj, 0, fnx_ - 1);
            const int k = j * fnx_ + i;
            const double d = (fe_[size_t(k)] - e) * (fe_[size_t(k)] - e) + (fn_[size_t(k)] - n) * (fn_[size_t(k)] - n);
            if (d < d1) { d2 = d1; i2 = i1; d1 = d; i1 = k; }
            else if (d < d2 && k != i1) { d2 = d; i2 = k; }
        }
    id = i1;
    other = i2;
    // Distance to the bisector between the two nearest seeds.
    const double ax = fe_[size_t(i1)], ay = fn_[size_t(i1)], bx = fe_[size_t(i2)], by = fn_[size_t(i2)];
    const double mx = 0.5 * (ax + bx), my = 0.5 * (ay + by), dx = bx - ax, dy = by - ay;
    const double l = std::hypot(dx, dy) + 1e-9;
    edgeDist = float(std::fabs(((mx - e) * dx + (my - n) * dy) / l));
}

bool Landscape::hedged(int a, int b) const {
    const int lo = std::min(a, b), hi = std::max(a, b);
    return u01(hash3(lo, hi, 6, seed_)) < 0.35f;
}

float Landscape::roadDist(double e, double n, int& which) const {
    float best = 1e9f;
    which = 0;
    for (size_t k = 0; k < roads_.size(); ++k) {
        const Road& r = roads_[k];
        const double s = r.alongE ? e : n, o = r.alongE ? n : e;
        const double f = r.base + r.amp * std::sin(s / r.wave + r.phase);
        const double fp = r.amp / r.wave * std::cos(s / r.wave + r.phase);
        const float d = float(std::fabs(o - f) / std::sqrt(1 + fp * fp));
        if (d < best) { best = d; which = int(k); }
    }
    return best;
}

float Landscape::riverDist(double e, double n) const {
    const double f = riverBase_ + riverAmp_ * std::sin(n / riverWave_ + riverPhase_);
    const double fp = riverAmp_ / riverWave_ * std::cos(n / riverWave_ + riverPhase_);
    return float(std::fabs(e - f) / std::sqrt(1 + fp * fp));
}

float Landscape::village(double e, double n) const {
    float v = 0;
    for (const auto& c : villages_) {
        const float d = float(std::hypot(e - c.x, n - c.y));
        v = std::max(v, clamp01((150.f - d) / 50.f));
    }
    return v;
}

const Landscape::Crown* Landscape::crownAt(double e, double n, float& top) const {
    const int ci = int(std::floor(e / cCell_)), cj = int(std::floor(n / cCell_));
    const Crown* best = nullptr;
    top = 0;
    for (int dj = -1; dj <= 1; ++dj)
        for (int di = -1; di <= 1; ++di) {
            const int i = ci + di, j = cj + dj;
            if (i < 0 || j < 0 || i >= cnx_ || j >= cnx_) continue;
            const int k = cIdx_[size_t(j) * cnx_ + i];
            if (k < 0) continue;
            const Crown& c = crowns_[size_t(k)];
            const float r = float(std::hypot(e - c.e, n - c.n));
            if (r >= c.r) continue;
            const float q = r / c.r;
            const float z = c.conifer ? c.h - 7.f * q : c.h - 3.f * q * q;
            if (z > top) { top = z; best = &c; }
        }
    return best;
}

const Landscape::House* Landscape::houseAt(double e, double n, float& top) const {
    const int ci = int(std::floor(e / hCell_)), cj = int(std::floor(n / hCell_));
    top = 0;
    for (int dj = -1; dj <= 1; ++dj)
        for (int di = -1; di <= 1; ++di) {
            const int i = ci + di, j = cj + dj;
            if (i < 0 || j < 0 || i >= hnx_ || j >= hnx_) continue;
            const int k = hIdx_[size_t(j) * hnx_ + i];
            if (k < 0) continue;
            const House& h = houses_[size_t(k)];
            const double dx = e - h.e, dy = n - h.n;
            const double along = dx * h.ca + dy * h.sa, across = -dx * h.sa + dy * h.ca;
            if (std::fabs(along) > h.hl || std::fabs(across) > h.hw) continue;
            top = h.eave + (h.ridge - h.eave) * float(1.0 - std::fabs(across) / h.hw);
            return &h;
        }
    return nullptr;
}

bool Landscape::occupied(double e, double n, double z, const Condition& c, Hit* hit, bool forShadow) const {
    if (z >= kHmax) return false;
    const bool bareSeason = c.season == WINTER || c.season == SNOW;
    // Houses: a box with a pitched roof.
    float top;
    if (const House* hs = houseAt(e, n, top)) {
        if (z <= top) {
            if (hit) { hit->kind = z < top - 0.3f && z < hs->eave ? Hit::WALL : Hit::ROOF; hit->hs = hs; }
            return true;
        }
    }
    // Crowns: deciduous ellipsoids, conifer cones, on trunks too thin to see.
    const int ci = int(std::floor(e / cCell_)), cj = int(std::floor(n / cCell_));
    for (int dj = -1; dj <= 1; ++dj)
        for (int di = -1; di <= 1; ++di) {
            const int i = ci + di, j = cj + dj;
            if (i < 0 || j < 0 || i >= cnx_ || j >= cnx_) continue;
            const int k = cIdx_[size_t(j) * cnx_ + i];
            if (k < 0) continue;
            const Crown& cr = crowns_[size_t(k)];
            const double dx = e - cr.e, dy = n - cr.n;
            const double r2 = dx * dx + dy * dy;
            if (r2 >= double(cr.r) * cr.r) continue;
            bool in;
            if (cr.conifer) {
                const float cd = 0.7f * cr.h;
                in = z <= cr.h && z >= cr.h - cd && std::sqrt(r2) <= cr.r * (cr.h - z) / cd;
            } else {
                const float cd = 0.55f * cr.h, zc = cr.h - 0.5f * cd;
                const double q = r2 / (double(cr.r) * cr.r) + (z - zc) * (z - zc) / (0.25 * cd * cd);
                in = q <= 1.0;
            }
            if (!in) continue;
            const bool bare = !cr.conifer && bareSeason;
            if (bare && !forShadow) continue;     // light passes bare branches
            if (hit) { hit->kind = bare ? Hit::BARE : Hit::CROWN; hit->cr = &cr; }
            return true;
        }
    // Hedges: a band of shrub along some field edges.
    if (z <= 2.2) {
        int a, b;
        float edge;
        fieldAt(e, n, a, b, edge);
        if (edge < 1.1f && hedged(a, b) && village(e, n) < 0.3f) {
            if (hit) hit->kind = Hit::HEDGE;
            return true;
        }
    }
    return false;
}

float Landscape::height(double e, double n) const {
    float h = 0;
    for (float z = kHmax - 0.25f; z > 0.f; z -= 0.5f)
        if (occupied(e, n, z, Condition{}, nullptr, false)) { h = z; break; }
    return h;
}

bool Landscape::shadowed(double e, double n, double z, const Condition& c, float& strength) const {
    const double el = c.sunElevDeg * kPi / 180, az = c.sunAzDeg * kPi / 180;
    const double se = std::sin(az), sn = std::cos(az), t = std::tan(el);
    static const float ds[] = {0.4f, 0.9f, 1.5f, 2.2f, 3.f, 4.f, 5.2f, 6.6f, 8.2f, 10.f, 12.5f, 15.5f, 19.f, 23.f, 28.f, 34.f, 41.f};
    for (float d : ds) {
        const double zz = z + d * t;
        if (zz > kHmax) break;
        Hit h;
        if (occupied(e + se * d, n + sn * d, zz, c, &h, true)) {
            strength = h.kind == Hit::BARE ? 0.35f : 0.8f;
            return true;
        }
    }
    strength = 0;
    return false;
}

// ---------------------------------------------------------------------------
// WHAT THINGS LOOK LIKE
// ---------------------------------------------------------------------------
float Landscape::fieldAlbedo(int fid, double e, double n, float foot, const Condition& c) const {
    const uint32_t h = hash3(fid, 0, 7, seed_);
    const bool pasture = u01(h) < 0.25f;
    enum { WHEAT, MAIZE, GRASS, RAPE, FALLOW };
    int crop = pasture ? GRASS : int(u01(hash3(fid, c.year, 8, seed_)) * 5.f);
    if (crop > FALLOW) crop = FALLOW;
    const float ang = u01(hash3(fid, c.year, 9, seed_)) * float(kPi);
    const double u = e * std::cos(ang) + n * std::sin(ang);
    const float tone = (u01(mix(h + 11)) - 0.5f) * 0.06f + 0.03f * fbm(e, n, 35.0, 2, foot, 60);
    const float fine = 0.025f * fbm(e, n, 1.5, 2, foot, 61);
    auto rows = [&](float period, float duty, float lo, float hi) {
        return lo + (hi - lo) * (1 - keep(foot, period)) * duty + (hi - lo) * keep(foot, period) * stripes(u, period, duty);
    };
    // Tramlines: two wheel tracks every 24 m, visible from far up.
    auto tram = [&](float base, float track) {
        const double w = std::fmod(std::fabs(u + 3.7 * fid), 24.0);
        const float k = keep(foot, 1.2f);
        const bool on = (std::fabs(w - 12.0 + 0.9) < 0.25) || (std::fabs(w - 12.0 - 0.9) < 0.25);
        const float m = on ? 1.f : 0.f;
        // Far up a track is thinner than a pixel: it shows as a faint line.
        return base + (track - base) * (k * m + (1 - k) * m * std::min(1.f, 0.5f / std::max(foot, 0.05f)));
    };
    const bool plough = u01(hash3(fid, c.year, 10, seed_)) < 0.5f;
    float a = 0.3f;
    switch (c.season) {
    case SUMMER:
        if (crop == WHEAT) a = tram(0.42f, 0.30f);
        else if (crop == MAIZE) a = rows(0.75f, 0.5f, 0.22f, 0.30f);
        else if (crop == GRASS) a = 0.30f + 0.03f * (stripes(u, 10.f, 0.5f) * 2 - 1);
        else if (crop == RAPE) a = 0.34f;
        else a = 0.36f + 0.06f * fbm(e, n, 12.0, 3, foot, 62);
        break;
    case AUTUMN:
        if (crop == WHEAT) a = plough ? rows(0.4f, 0.5f, 0.16f, 0.24f) : rows(6.f, 0.25f, 0.55f, 0.66f);
        else if (crop == MAIZE) a = rows(0.75f, 0.4f, 0.33f, 0.42f);
        else if (crop == GRASS) a = 0.29f + 0.03f * (stripes(u, 10.f, 0.5f) * 2 - 1);
        else if (crop == RAPE) a = rows(0.4f, 0.5f, 0.17f, 0.25f);
        else a = 0.38f + 0.06f * fbm(e, n, 12.0, 3, foot, 62);
        break;
    case WINTER:
        if (crop == GRASS) a = 0.36f;
        else if (plough) a = rows(0.4f, 0.5f, 0.15f, 0.23f);
        else a = tram(0.27f, 0.20f);
        break;
    case SNOW:
        if (crop == GRASS) a = 0.88f;
        else if (plough) a = rows(0.4f, 0.5f, 0.76f, 0.88f);
        else a = tram(0.85f, 0.78f);
        break;
    case SPRING:
        if (crop == WHEAT) a = tram(0.30f, 0.21f);
        else if (crop == MAIZE) a = rows(0.75f, 0.5f, 0.19f, 0.25f);
        else if (crop == GRASS) a = 0.31f;
        else if (crop == RAPE) a = 0.62f;
        else a = 0.32f + 0.06f * fbm(e, n, 12.0, 3, foot, 62);
        break;
    }
    return clamp01(a + tone * (c.season == SNOW ? 0.3f : 1.f) + fine);
}

float Landscape::groundAlbedo(double e, double n, float foot, const Condition& c) const {
    const bool snow = c.season == SNOW;
    const float rd = riverDist(e, n);
    if (rd < 7.f) return snow ? 0.72f + 0.05f * fbm(e, n, 8.0, 2, foot, 70) : 0.07f + 0.02f * fbm(e, n, 3.0, 2, foot, 70);
    if (rd < 9.5f) return snow ? 0.86f : 0.27f + 0.04f * fbm(e, n, 2.0, 2, foot, 71);
    int which;
    const float dr = roadDist(e, n, which);
    const Road& r = roads_[size_t(which)];
    if (dr < r.width * 0.5f) {
        if (snow && !r.main) return 0.7f + 0.05f * fbm(e, n, 1.0, 2, foot, 72);
        float a = (snow ? 0.24f : 0.15f) + 0.02f * fbm(e, n, 0.6, 2, foot, 72);
        if (r.main) {
            // A dashed centre line and solid edge lines.
            const double s = r.alongE ? e : n;
            const bool dash = std::fmod(std::fabs(s), 12.0) < 3.0;
            const float k = std::min(1.f, 0.15f / std::max(foot, 0.05f));
            if (dr < 0.08f + foot * 0.5f && dash) a += 0.55f * k;
            if (std::fabs(dr - (r.width * 0.5f - 0.3f)) < 0.08f + foot * 0.5f) a += 0.55f * k;
        }
        return clamp01(a);
    }
    if (dr < r.width * 0.5f + 2.f) return snow ? 0.82f : 0.31f + 0.03f * fbm(e, n, 1.0, 2, foot, 73);
    const float vil = village(e, n);
    if (vil > 0.35f) {
        // Gardens: lawn, beds, paths.
        const float g = fbm(e, n, 6.0, 3, foot, 74);
        if (snow) return 0.84f + 0.04f * g;
        return clamp01(0.30f + 0.08f * g + (g > 0.45f ? 0.12f : 0.f));
    }
    int fid, other;
    float edge;
    fieldAt(e, n, fid, other, edge);
    if (edge < 1.6f) {
        const bool track = u01(hash3(std::min(fid, other), std::max(fid, other), 12, seed_)) < 0.15f;
        if (track && edge < 1.4f) return snow ? 0.8f : 0.48f + 0.05f * fbm(e, n, 0.8, 2, foot, 75);
        return snow ? 0.85f : 0.33f;
    }
    if (fbm(e, n, 260.0, 3, 0.f, 50) > 0.22f) return snow ? 0.7f : 0.12f;   // forest floor
    return fieldAlbedo(fid, e, n, foot, c);
}

float Landscape::shade(double e, double n, double z, const Hit& hit, const double d[3], float foot,
                       const Condition& c) const {
    const double el = c.sunElevDeg * kPi / 180, az = c.sunAzDeg * kPi / 180;
    const double s3[3] = {std::cos(el) * std::sin(az), std::cos(el) * std::cos(az), std::sin(el)};
    const bool snow = c.season == SNOW;
    const float sky = snow ? 0.45f : 0.35f, sun = 0.75f;
    float alb = 0.3f;
    double nrm[3] = {0, 0, 1};
    switch (hit.kind) {
    case Hit::GROUND:
        alb = groundAlbedo(e, n, foot, c);
        break;
    case Hit::WALL: {
        // The wall faces the camera; lit if it also faces the sun.
        const double l = std::hypot(d[0], d[1]) + 1e-9;
        nrm[0] = -d[0] / l; nrm[1] = -d[1] / l; nrm[2] = 0;
        alb = 0.45f;
        break;
    }
    case Hit::ROOF: {
        const House* hs = hit.hs;
        const double dx = e - hs->e, dy = n - hs->n;
        const double across = -dx * hs->sa + dy * hs->ca;
        const double slope = (hs->ridge - hs->eave) / hs->hw;
        const double sgn = across >= 0 ? 1 : -1;
        const double ax = -hs->sa * sgn, ay = hs->ca * sgn;   // away from the ridge
        const double l = std::sqrt(1 + slope * slope);
        nrm[0] = ax * slope / l; nrm[1] = ay * slope / l; nrm[2] = 1 / l;
        alb = snow ? 0.82f : hs->roof + 0.03f * fbm(e, n, 0.5, 2, foot, 80);
        break;
    }
    case Hit::CROWN: {
        const Crown* cr = hit.cr;
        const double dx = e - cr->e, dy = n - cr->n;
        if (cr->conifer) {
            const double r = std::hypot(dx, dy) + 1e-6, cd = 0.7 * cr->h;
            const double gx = dx / r, gy = dy / r, gz = cr->r / cd;
            const double l = std::sqrt(gx * gx + gy * gy + gz * gz);
            nrm[0] = gx / l; nrm[1] = gy / l; nrm[2] = gz / l;
            alb = (snow ? 0.22f : 0.11f) + 0.04f * fbm(e, n, 0.7, 2, foot, 81);
        } else {
            const double cd = 0.55 * cr->h, zc = cr->h - 0.5 * cd;
            const double gx = dx / (cr->r * cr->r), gy = dy / (cr->r * cr->r), gz = (z - zc) / (0.25 * cd * cd);
            const double l = std::sqrt(gx * gx + gy * gy + gz * gz) + 1e-12;
            nrm[0] = gx / l; nrm[1] = gy / l; nrm[2] = gz / l;
            alb = 0.17f + (c.season == AUTUMN ? 0.08f : 0.f) + 0.04f * fbm(e, n, 0.7, 2, foot, 81);
        }
        break;
    }
    case Hit::HEDGE:
        alb = snow ? 0.8f : 0.16f + 0.03f * fbm(e, n, 0.6, 2, foot, 83);
        break;
    default:
        break;
    }
    float strength = 0;
    const bool sh = shadowed(e, n, z + 0.05, c, strength);
    const double cosI = std::max(0.0, nrm[0] * s3[0] + nrm[1] * s3[1] + nrm[2] * s3[2]);
    return alb * (sky * float(0.6 + 0.4 * nrm[2]) + sun * float(cosI) * (sh ? 1.f - strength : 1.f));
}

float Landscape::trace(const double o[3], const double d[3], double tMax, float foot, const Condition& c) const {
    const double t0 = std::max(0.0, (o[2] - kHmax) / -d[2]);
    // Steps of ~0.3 m along the ray: a crown or a roof edge is not skipped.
    const double dt = std::max(1e-3, std::min(0.3, (tMax - t0) * 0.5));
    double prev = t0;
    for (double t = t0 + dt; t <= tMax + 1e-9; t += dt) {
        const double e = o[0] + t * d[0], n = o[1] + t * d[1], z = o[2] + t * d[2];
        if (z > 0.02 && occupied(e, n, z, c, nullptr, false)) {
            double a = prev, b = t;
            for (int k = 0; k < 6; ++k) {
                const double m = 0.5 * (a + b);
                if (occupied(o[0] + m * d[0], o[1] + m * d[1], o[2] + m * d[2], c, nullptr, false)) b = m;
                else a = m;
            }
            const double he = o[0] + b * d[0], hn = o[1] + b * d[1], hz = o[2] + b * d[2];
            Hit h;
            occupied(he, hn, hz, c, &h, false);
            return shade(he, hn, hz, h, d, foot, c);
        }
        prev = t;
    }
    return shade(o[0] + tMax * d[0], o[1] + tMax * d[1], 0.0, Hit{}, d, foot, c);
}

// ---------------------------------------------------------------------------
// RENDER
// ---------------------------------------------------------------------------
cv::Mat Landscape::renderSatellite(double e0, double n0, int w, int h, float gsd, const Condition& c,
                                   float leanDeg, float leanAzDeg) const {
    cv::Mat out(h, w, CV_32F);
    const double ln = leanDeg * kPi / 180, az = leanAzDeg * kPi / 180;
    // From the satellite (at azimuth az, leaning ln) towards the ground.
    const double d[3] = {-std::sin(ln) * std::sin(az), -std::sin(ln) * std::cos(az), -std::cos(ln)};
    const double el = c.sunElevDeg * kPi / 180;
    const float norm = 1.f / (0.35f + 0.75f * float(std::sin(el)));
    parallelRows(h, [&](int i) {
        float* row = out.ptr<float>(i);
        for (int j = 0; j < w; ++j) {
            const double ge = e0 + j * gsd, gn = n0 - i * gsd;
            const double tG = 30.0 / -d[2];
            const double o[3] = {ge - d[0] * tG, gn - d[1] * tG, 30.0};
            row[j] = trace(o, d, tG, gsd, c) * norm;
        }
    });
    cv::GaussianBlur(out, out, cv::Size(0, 0), 0.6);
    cv::Mat nz(out.size(), CV_32F);
    cv::theRNG().state = 0x5a7e111e ^ seed_;
    cv::randn(nz, 0, 0.008);
    out += nz;
    out.convertTo(out, CV_8U, 255.0);   // delivered imagery is 8-bit
    out.convertTo(out, CV_32F, 1.0 / 255.0);
    return out;
}

cv::Mat Landscape::renderCamera(const geo::Pinhole& cam, const geo::CamPose& p, const Condition& c,
                                unsigned noiseSeed) const {
    cv::Mat rad(cam.h, cam.w, CV_32F);
    const float* R = p.R;
    parallelRows(cam.h, [&](int v) {
        float* row = rad.ptr<float>(v);
        for (int u = 0; u < cam.w; ++u) {
            const double x = (u - cam.cx) / cam.fx, y = (v - cam.cy) / cam.fy;
            double d[3] = {R[0] * x + R[1] * y + R[2], R[3] * x + R[4] * y + R[5], R[6] * x + R[7] * y + R[8]};
            const double l = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            for (double& q : d) q /= l;
            if (d[2] > -0.05) { row[u] = 0.5f; continue; }   // the horizon: sky, not ground
            const double tG = p.agl / -d[2];
            const double o[3] = {p.e, p.n, p.agl};
            const float foot = float(tG / cam.fx);
            row[u] = trace(o, d, tG, foot, c);
        }
    });
    return exposeFrame(rad, cam, noiseSeed);
}

cv::Mat exposeFrame(const cv::Mat& rad, const geo::Pinhole& cam, unsigned noiseSeed) {
    const double mean = cv::mean(rad)[0];
    const float gain = float(0.45 / std::max(1e-4, mean)) * 255.f;
    std::mt19937 rng(noiseSeed);
    std::normal_distribution<float> N(0.f, 1.f);
    cv::Mat out(cam.h, cam.w, CV_8U);
    const float r2max = cam.cx * cam.cx + cam.cy * cam.cy;
    for (int v = 0; v < cam.h; ++v)
        for (int u = 0; u < cam.w; ++u) {
            const float r2 = ((u - cam.cx) * (u - cam.cx) + (v - cam.cy) * (v - cam.cy)) / r2max;
            const float dn = rad.at<float>(v, u) * gain * (1.f - 0.35f * r2);
            const float sd = std::sqrt(0.35f * std::max(dn, 0.f) + 1.5f * 1.5f);
            out.at<uint8_t>(v, u) = uint8_t(std::clamp(std::lround(dn + sd * N(rng)), 0L, 255L));
        }
    return out;
}

}  // namespace kgeo
