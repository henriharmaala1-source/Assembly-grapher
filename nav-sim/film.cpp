#include "fiducial.hpp"
#include "film.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <opencv2/core/utility.hpp>
#include <opencv2/imgproc.hpp>

namespace kfilm {
namespace {

using sim::VoxelWorld;
constexpr float kPi = 3.14159265358979f;
// The tone table's size, and the square root of its brightest entry. Out here
// because MSVC will not let a lambda without captures use a local constexpr.
constexpr int kCurveN = 4096;
constexpr float kCurveTop = 4.f;

struct V3 {
    float x = 0, y = 0, z = 0;
    V3() = default;
    V3(float a, float b, float c) : x(a), y(b), z(c) {}
};
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, float k) { return {a.x * k, a.y * k, a.z * k}; }
inline V3 operator*(V3 a, V3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
inline float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float len(V3 a) { return std::sqrt(dot(a, a)); }
inline V3 norm(V3 a) { const float l = len(a); return l > 1e-9f ? a * (1.f / l) : V3(0, 0, 1); }
inline V3 mix(V3 a, V3 b, float t) { return a * (1.f - t) + b * t; }
inline float mix(float a, float b, float t) { return a + (b - a) * t; }
inline float clamp01(float v) { return v < 0.f ? 0.f : v > 1.f ? 1.f : v; }
inline float smooth(float a, float b, float x) { const float t = clamp01((x - a) / (b - a)); return t * t * (3.f - 2.f * t); }
// std::floor is a library call on plain x86-64; the noise and the fields live on it.
inline int ifloor(float x) { const int i = int(x); return i - int(x < float(i)); }
inline float fract(float x) { return x - float(ifloor(x)); }
inline float lum(V3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }

// ---- hashes and noise, all tied to the world so nothing shimmers -----------
inline uint32_t hashU(int x, int y, int z, uint32_t s = 0) {
    uint32_t h = uint32_t(x) * 0x8da6b343u ^ uint32_t(y) * 0xd8163841u ^ uint32_t(z) * 0xcb1ab31fu ^ (s * 0x9e3779b9u);
    h ^= h >> 15; h *= 0x2c1b3c6du; h ^= h >> 12; h *= 0x297a2d39u; h ^= h >> 15;
    return h;
}
inline float u01(uint32_t h) { return float(h >> 8) * (1.f / 16777216.f); }
inline uint32_t next(uint32_t& s) { s = s * 747796405u + 2891336453u; uint32_t w = ((s >> ((s >> 28) + 4)) ^ s) * 277803737u; return (w >> 22) ^ w; }
inline float rnd(uint32_t& s) { return u01(next(s)); }

float noise2(float x, float y, uint32_t seed) {
    const int ix = ifloor(x), iy = ifloor(y);
    float a = x - float(ix), b = y - float(iy);
    a = a * a * (3 - 2 * a); b = b * b * (3 - 2 * b);
    const float v00 = u01(hashU(ix, iy, 0, seed)), v10 = u01(hashU(ix + 1, iy, 0, seed));
    const float v01 = u01(hashU(ix, iy + 1, 0, seed)), v11 = u01(hashU(ix + 1, iy + 1, 0, seed));
    return mix(mix(v00, v10, a), mix(v01, v11, a), b);
}
float noise3(V3 p, uint32_t seed) {
    const int iz = ifloor(p.z);
    float c = p.z - float(iz);
    c = c * c * (3 - 2 * c);
    const uint32_t k = seed + uint32_t(iz) * 7919u;
    return mix(noise2(p.x, p.y, k), noise2(p.x, p.y, k + 7919u), c);
}
float fbm2(float x, float y, uint32_t s, int oct) {
    float v = 0, a = 0.5f, n = 0;
    for (int i = 0; i < oct; ++i) { v += a * noise2(x, y, s + uint32_t(i) * 31u); n += a; x = x * 2.03f + 17.1f; y = y * 2.03f - 9.7f; a *= 0.5f; }
    return v / n;
}
float fbm3(V3 p, uint32_t s, int oct) {
    float v = 0, a = 0.5f, n = 0;
    for (int i = 0; i < oct; ++i) { v += a * noise3(p, s + uint32_t(i) * 31u); n += a; p = p * 2.03f + V3(3.1f, 7.7f, 5.3f); a *= 0.5f; }
    return v / n;
}

// sRGB as one picks colours -> linear light.
inline float lin(float s) { return s <= 0.04045f ? s / 12.92f : std::pow((s + 0.055f) / 1.055f, 2.4f); }
inline V3 srgb(float r, float g, float b) { return {lin(r), lin(g), lin(b)}; }

// ---- what a material is to this renderer ------------------------------------
inline bool isLeaf(uint8_t m) { return m == sim::M_LEAF || m == sim::M_LEAF2 || m == sim::M_CONIFER || m == sim::M_HEDGE; }
inline bool isSoil(uint8_t m) { return m == sim::M_GRASS || m == sim::M_DIRT || m == sim::M_LITTER || m == sim::M_MOSS || m == sim::M_GRAVEL; }

V3 baseColour(uint8_t m) {
    static const V3 T[] = {
        srgb(.55f, .55f, .55f),
        srgb(.27f, .34f, .15f), srgb(.37f, .30f, .23f), srgb(.31f, .25f, .18f), srgb(.25f, .31f, .14f), srgb(.51f, .49f, .45f),
        srgb(.35f, .34f, .32f), srgb(.10f, .17f, .18f),
        srgb(.29f, .29f, .30f), srgb(.86f, .86f, .83f), srgb(.62f, .61f, .58f), srgb(.70f, .69f, .66f),
        srgb(.52f, .30f, .23f), srgb(.79f, .74f, .65f), srgb(.70f, .73f, .73f), srgb(.47f, .26f, .20f), srgb(.27f, .28f, .30f),
        srgb(.04f, .05f, .06f), srgb(.90f, .90f, .87f), srgb(.33f, .20f, .13f), srgb(.55f, .42f, .30f),
        srgb(.55f, .56f, .58f), srgb(.10f, .10f, .11f), srgb(.62f, .07f, .06f), srgb(.08f, .18f, .46f), srgb(.86f, .87f, .88f),
        srgb(.09f, .10f, .12f), srgb(.07f, .07f, .07f),
        srgb(.29f, .25f, .21f), srgb(.78f, .77f, .73f), srgb(.23f, .31f, .13f), srgb(.25f, .32f, .14f), srgb(.15f, .22f, .13f),
        srgb(.19f, .27f, .13f), srgb(.50f, .46f, .40f), srgb(.89f, .88f, .85f)};
    return T[m < sizeof(T) / sizeof(T[0]) ? m : 0];
}

struct Hit {
    float t = 0;
    V3 p, n;                       // the shading normal
    uint8_t mat = 0;
    enum Kind : uint8_t { SOLID, SOIL, LEAF, WIRE, BLADE, FAR, DRONE } kind = SOLID;
    V3 tint{1, 1, 1};              // leaf-to-leaf colour; the blade's; the drone's own colour
    float depthK = 1.f;            // leaf / blade: how open to the sky it is, 0..1
};

}  // namespace

// ---------------------------------------------------------------------------
struct Film::Impl {
    const VoxelWorld* w = nullptr;
    float c = 0.125f, ox = 0, oy = 0, oz = 0;
    int nx = 0, ny = 0, nz = 0;
    float farZ = 0;                       // the ground past the edge
    float expo = 0;                       // the exposure in use (eased)
    Params par;
    V3 sun, sunCol, skyAmb[2];            // towards it; its light; the sky's on a face looking up / down

    // ---- where there is anything at all, in bricks: rays jump the rest --------
    // `full`: 0 nothing; in a dense world, 1 + which of `masks` holds the
    // brick's 512 cells as bits -- the walk's own copy, in the order it reads.
    std::vector<uint32_t> full;
    std::vector<std::array<uint64_t, 8>> masks;
    bool masked = false;
    bool solidIn(uint32_t f, int x, int y, int z) const {
        if (!masked) return w->solid(x, y, z);
        return (masks[f - 1][size_t(z & 7)] >> ((y & 7) * 8 + (x & 7))) & 1u;
    }
    int bl = 3, bnx = 0, bny = 0, bnz = 0;            // brick = 1 << bl cells
    void bricks() {
        // A sparse world knows its empty bricks; a dense one is counted.
        const bool sparse = w->sparse();
        bl = sparse ? VoxelWorld::BRICK_LOG : 3;
        const int B = 1 << bl;
        bnx = (nx + B - 1) >> bl; bny = (ny + B - 1) >> bl; bnz = (nz + B - 1) >> bl;
        full.assign(size_t(bnx) * size_t(bny) * size_t(bnz), 0);
        masks.clear();
        masked = !sparse;
        if (sparse) {
            cv::parallel_for_(cv::Range(0, bnz), [&](const cv::Range& zs) {
                for (int z = zs.start; z < zs.end; ++z)
                    for (int y = 0; y < bny; ++y)
                        for (int x = 0; x < bnx; ++x)
                            full[(size_t(z) * size_t(bny) + size_t(y)) * size_t(bnx) + size_t(x)] = !w->brickEmpty(x << bl, y << bl, z << bl);
            });
            return;
        }
        std::vector<std::vector<std::array<uint64_t, 8>>> layer(static_cast<size_t>(bnz));
        cv::parallel_for_(cv::Range(0, bnz), [&](const cv::Range& zs) {
            for (int z = zs.start; z < zs.end; ++z)
                for (int y = 0; y < bny; ++y)
                    for (int x = 0; x < bnx; ++x) {
                        std::array<uint64_t, 8> m{};
                        uint64_t any = 0;
                        for (int k = 0; k < 8; ++k)
                            for (int b = 0; b < 8; ++b)
                                for (int a = 0; a < 8; ++a)
                                    if (w->solid((x << 3) + a, (y << 3) + b, (z << 3) + k)) { m[size_t(k)] |= uint64_t(1) << (b * 8 + a); any = 1; }
                        if (!any) continue;
                        layer[size_t(z)].push_back(m);
                        full[(size_t(z) * size_t(bny) + size_t(y)) * size_t(bnx) + size_t(x)] = uint32_t(layer[size_t(z)].size());
                    }
        });
        for (int z = 0; z < bnz; ++z) {
            const uint32_t off = uint32_t(masks.size());
            masks.insert(masks.end(), layer[size_t(z)].begin(), layer[size_t(z)].end());
            for (size_t q = size_t(z) * size_t(bny) * size_t(bnx), e = q + size_t(bny) * size_t(bnx); q < e; ++q)
                if (full[q]) full[q] += off;
        }
    }

    // THE WALK from solid cell to solid cell. The cell is found by rounding
    // once, where the ray enters, and STEPPED from then on: a ray running along
    // a cell boundary, rounded again at every stop, went back to the cell it
    // had just left and never moved -- a dashed white line of sky down the
    // middle column of the picture.
    struct Walk {
        const Impl& I;
        V3 o, d, inv;
        float t = 0, end;                 // where it is; where it leaves the world (or its range)
        float p0[3];                      // the origin, in cells
        int   i[3] = {0, 0, 0}, s[3], n[3];
        float next[3], step[3];           // where each axis' next boundary is, and how far apart they are
        bool  live = true;
        int   came = -1;                  // the axis last stepped along: the face looked at

        Walk(const Impl& im, V3 o_, V3 d_, float tmax) : I(im), o(o_), d(d_), end(tmax) {
            const float dd[3] = {d.x, d.y, d.z}, oo[3] = {o.x - I.ox, o.y - I.oy, o.z - I.oz};
            n[0] = I.nx; n[1] = I.ny; n[2] = I.nz;
            float iv[3];
            for (int a = 0; a < 3; ++a) {
                p0[a] = oo[a] / I.c;
                s[a] = dd[a] > 0 ? 1 : -1;
                const bool flat = std::fabs(dd[a]) < 1e-7f;
                iv[a] = flat ? 0.f : 1.f / dd[a];
                step[a] = flat ? 1e30f : std::fabs(I.c * iv[a]);
                if (flat) { if (p0[a] < 0.f || p0[a] >= float(n[a])) live = false; continue; }
                float lo = -oo[a] * iv[a], hi = (float(n[a]) * I.c - oo[a]) * iv[a];
                if (lo > hi) std::swap(lo, hi);
                t = std::max(t, lo); end = std::min(end, hi);
            }
            inv = V3(iv[0], iv[1], iv[2]);
            if (t >= end) live = false;
            if (!live) return;
            for (int a = 0; a < 3; ++a) i[a] = std::min(n[a] - 1, std::max(0, ifloor(p0[a] + dd[a] * (t + 1e-5f) / I.c)));
            bounds();
        }
        void bounds() {
            const float iv[3] = {inv.x, inv.y, inv.z};
            for (int a = 0; a < 3; ++a) next[a] = iv[a] == 0.f ? 1e30f : (float(i[a] + (s[a] > 0)) - p0[a]) * I.c * iv[a];
        }
        int axis() const { return next[0] < next[1] ? (next[0] < next[2] ? 0 : 2) : (next[1] < next[2] ? 1 : 2); }
        // Out of this cell, into the next.
        void leave() {
            const int a = axis();
            t = std::max(t, next[a]);
            i[a] += s[a];
            came = a;
            next[a] += step[a];
            if (i[a] < 0 || i[a] >= n[a] || t >= end) live = false;
        }
        float exit() const { return next[axis()]; }
        // On to the first solid cell from here, this one included.
        bool seek() {
            const int B = 1 << I.bl;
            while (live) {
                const int bx = i[0] >> I.bl, by = i[1] >> I.bl, bz = i[2] >> I.bl;
                const uint32_t f = I.full[(size_t(bz) * size_t(I.bny) + size_t(by)) * size_t(I.bnx) + size_t(bx)];
                if (f) {
                    while (live && (i[0] >> I.bl) == bx && (i[1] >> I.bl) == by && (i[2] >> I.bl) == bz) {
                        if (I.solidIn(f, i[0], i[1], i[2])) return true;
                        leave();
                    }
                    continue;
                }
                // Nothing in this brick: to its far side in one go.
                const int b[3] = {bx, by, bz};
                const float iv[3] = {inv.x, inv.y, inv.z}, dd[3] = {d.x, d.y, d.z};
                int a = 0;
                float best = 1e30f;
                for (int k = 0; k < 3; ++k) {
                    if (iv[k] == 0.f) continue;
                    const float q = (float((b[k] + (s[k] > 0)) * B) - p0[k]) * I.c * iv[k];
                    if (q < best) { best = q; a = k; }
                }
                t = std::max(t, best);
                came = a;
                for (int k = 0; k < 3; ++k) {
                    if (k == a) i[k] = s[k] > 0 ? (b[k] + 1) * B : b[k] * B - 1;
                    else i[k] = std::min((b[k] + 1) * B - 1, std::max(b[k] * B, ifloor(p0[k] + dd[k] * t / I.c)));
                }
                if (i[a] < 0 || i[a] >= n[a] || t >= end) { live = false; break; }
                for (int k = 0; k < 3; ++k) i[k] = std::min(n[k] - 1, i[k]);
                bounds();
            }
            return false;
        }
    };

    // ---- the smoothed ground, by tiles ---------------------------------------
    static constexpr int T = 64, R = 6;
    struct Tile { float h[T * T]; };
    std::vector<std::atomic<Tile*>> tiles;
    int tnx = 0, tny = 0;

    ~Impl() { drop(); }
    void drop() {
        for (auto& t : tiles) delete t.exchange(nullptr);
        tiles.clear();
        w = nullptr;
        expo = 0;
    }

    void attach(const VoxelWorld& world) {
        if (w == &world && nx == world.nx() && ny == world.ny() && nz == world.nz()) return;
        drop();
        w = &world;
        c = world.cell(); ox = world.ox(); oy = world.oy(); oz = world.oz();
        nx = world.nx(); ny = world.ny(); nz = world.nz();
        tnx = (nx + T - 1) / T; tny = (ny + T - 1) / T;
        tiles = std::vector<std::atomic<Tile*>>(size_t(tnx) * size_t(tny));
        bricks();
        // The ground along the edge, for what lies past it.
        std::vector<float> e;
        for (int i = 0; i < 64; ++i) {
            const int a = 2 + (nx - 5) * i / 63, b = 2 + (ny - 5) * i / 63;
            for (const auto& q : {std::pair<int, int>{a, 2}, {a, ny - 3}, {2, b}, {nx - 3, b}}) {
                int k = 0;
                while (k < nz && w->solid(q.first, q.second, k) && w->matAt(q.first, q.second, k) <= sim::M_KERB) ++k;
                e.push_back(oz + float(k) * c);
            }
        }
        std::nth_element(e.begin(), e.begin() + long(e.size() / 2), e.end());
        farZ = e[e.size() / 2] - 0.05f;
    }

    static float nanf() { return std::numeric_limits<float>::quiet_NaN(); }

    // The top of the natural ground in a column: NaN where something was built
    // on it (a road, a floor). `k` carries the last answer: neighbours are near.
    float columnTop(int x, int y, int& k) const {
        if (x < 0 || y < 0 || x >= nx || y >= ny) return nanf();
        auto soil = [&](int z) { return z >= 0 && z < nz && w->solid(x, y, z) && isSoil(w->matAt(x, y, z)); };
        int z = -1;
        if (k >= 0) {
            for (int d = 0; d <= 10 && z < 0; ++d) {
                if (soil(k + d) && !soil(k + d + 1)) z = k + d;
                else if (d && soil(k - d) && !soil(k - d + 1)) z = k - d;
            }
        }
        if (z < 0) {
            for (int q = nz - 1; q >= 0; --q) if (soil(q)) { z = q; break; }
            if (z < 0) return nanf();
        }
        k = z;
        if (z + 1 < nz && w->solid(x, y, z + 1)) {
            const uint8_t m = w->matAt(x, y, z + 1);
            if (!isLeaf(m) && m != sim::M_BARK && m != sim::M_BIRCH && m != sim::M_DEADWOOD) return nanf();
        }
        return oz + float(z + 1) * c;
    }

    const Tile* tile(int tx, int ty) {
        std::atomic<Tile*>& slot = tiles[size_t(ty) * size_t(tnx) + size_t(tx)];
        Tile* t = slot.load(std::memory_order_acquire);
        if (t) return t;
        // Raw tops with a margin, then a Gaussian that does not blend across a
        // bank or a step taller than 0.4 m, nor from under a road.
        constexpr int S = T + 2 * R;
        std::vector<float> raw(size_t(S) * S), tmp(size_t(S) * S), tw(size_t(S) * S);
        int guess = -1;
        for (int y = 0; y < S; ++y) {
            int k = guess;
            for (int x = 0; x < S; ++x) {
                raw[size_t(y) * S + x] = columnTop(tx * T + x - R, ty * T + y - R, k);
                if (x == 0) guess = k;
            }
        }
        float g[R + 1];
        for (int i = 0; i <= R; ++i) g[i] = std::exp(-0.5f * float(i * i) / (2.6f * 2.6f));
        Tile* n = new Tile;
        // Two passes against the raw centre height (separable bar the gate).
        for (int y = 0; y < S; ++y)
            for (int x = R; x < S - R; ++x) {
                const float h0 = raw[size_t(y) * S + x];
                float s = 0, q = 0;
                if (h0 == h0)
                    for (int i = -R; i <= R; ++i) {
                        const float h = raw[size_t(y) * S + x + i];
                        if (h == h && std::fabs(h - h0) < 0.4f) { const float k = g[std::abs(i)]; s += k * h; q += k; }
                    }
                tmp[size_t(y) * S + x] = q > 0 ? s / q : nanf();
            }
        for (int y = 0; y < T; ++y)
            for (int x = 0; x < T; ++x) {
                const float h0 = tmp[size_t(y + R) * S + x + R];
                float s = 0, q = 0;
                if (h0 == h0)
                    for (int i = -R; i <= R; ++i) {
                        const float h = tmp[size_t(y + R + i) * S + x + R];
                        if (h == h && std::fabs(h - h0) < 0.4f) { const float k = g[std::abs(i)]; s += k * h; q += k; }
                    }
                n->h[y * T + x] = q > 0 ? s / q : nanf();
            }
        Tile* expect = nullptr;
        if (!slot.compare_exchange_strong(expect, n, std::memory_order_acq_rel)) { delete n; return expect; }
        return n;
    }
    float hCell(int x, int y) {
        if (x < 0 || y < 0 || x >= nx || y >= ny) return nanf();
        return tile(x / T, y / T)->h[(y % T) * T + (x % T)];
    }
    // The smoothed ground at (x, y); NaN near what is not natural ground.
    float ground(float x, float y) {
        const float u = (x - ox) / c - 0.5f, v = (y - oy) / c - 0.5f;
        const int i = (ifloor(u)), j = (ifloor(v));
        const float a = u - float(i), b = v - float(j);
        return mix(mix(hCell(i, j), hCell(i + 1, j), a), mix(hCell(i, j + 1), hCell(i + 1, j + 1), a), b);
    }

    // ---- occupancy as a field ------------------------------------------------
    bool occ(int x, int y, int z) const {               // what the smooth surface is made of
        if (!w->solid(x, y, z)) return false;
        const uint8_t m = w->matAt(x, y, z);
        return !isLeaf(m) && m != sim::M_WIRE;
    }
    float tri(V3 p) const {
        const float u = (p.x - ox) / c - 0.5f, v = (p.y - oy) / c - 0.5f, s = (p.z - oz) / c - 0.5f;
        const int i = (ifloor(u)), j = (ifloor(v)), k = (ifloor(s));
        const float a = u - float(i), b = v - float(j), g = s - float(k);
        const float x00 = mix(float(occ(i, j, k)), float(occ(i + 1, j, k)), a);
        const float x10 = mix(float(occ(i, j + 1, k)), float(occ(i + 1, j + 1, k)), a);
        const float x01 = mix(float(occ(i, j, k + 1)), float(occ(i + 1, j, k + 1)), a);
        const float x11 = mix(float(occ(i, j + 1, k + 1)), float(occ(i + 1, j + 1, k + 1)), a);
        return mix(mix(x00, x10, b), mix(x01, x11, b), g);
    }
    static bool grown(uint8_t m) { return m == sim::M_BARK || m == sim::M_BIRCH || m == sim::M_ROCK || m == sim::M_DEADWOOD; }
    // What grew is rounder than its cells: the field averaged a cell across.
    float field(V3 p, bool round) const {
        const float a = tri(p);
        if (!round) return a;
        const float e = 0.62f * c;
        return 0.36f * a + 0.16f * (tri(p + V3(e, 0, 0)) + tri(p - V3(e, 0, 0)) + tri(p + V3(0, e, 0)) + tri(p - V3(0, e, 0)));
    }
    V3 slope(V3 p, float e) const {
        return {tri(p - V3(e, 0, 0)) - tri(p + V3(e, 0, 0)), tri(p - V3(0, e, 0)) - tri(p + V3(0, e, 0)), tri(p - V3(0, 0, e)) - tri(p + V3(0, 0, e))};
    }
    // Which way is out, from the cells around: `leafy` asks the foliage instead.
    V3 outward(int x, int y, int z, int r, bool leafy) const {
        V3 s;
        for (int a = -1; a <= 1; ++a)
            for (int b = -1; b <= 1; ++b)
                for (int g = -1; g <= 1; ++g) {
                    if (!a && !b && !g) continue;
                    const float k = 1.f / std::sqrt(float(a * a + b * b + g * g));
                    for (int q = 1; q <= r; ++q) {
                        const int X = x + a * q, Y = y + b * q, Z = z + g * q;
                        const bool o = leafy ? (w->solid(X, Y, Z) && isLeaf(w->matAt(X, Y, Z))) : occ(X, Y, Z);
                        if (!o) s = s + V3(float(a), float(b), float(g)) * k;
                    }
                }
        return norm(s);
    }

    // ---- the cell the ray is in ----------------------------------------------
    static float exitT(V3 o, V3 d, float x0, float y0, float z0, float s) {
        float t = 1e30f;
        if (d.x > 1e-9f) t = std::min(t, (x0 + s - o.x) / d.x); else if (d.x < -1e-9f) t = std::min(t, (x0 - o.x) / d.x);
        if (d.y > 1e-9f) t = std::min(t, (y0 + s - o.y) / d.y); else if (d.y < -1e-9f) t = std::min(t, (y0 - o.y) / d.y);
        if (d.z > 1e-9f) t = std::min(t, (z0 + s - o.z) / d.z); else if (d.z < -1e-9f) t = std::min(t, (z0 - o.z) / d.z);
        return t;
    }

    // LEAVES. The voxel is cut into k^3 smaller ones (more, nearer), each with
    // one leaf at a hashed place and angle. A leaf stands only if a point near
    // it is foliage too, so a crown frays at its edge instead of ending in a cube.
    bool leaves(V3 o, V3 d, float tin, float tout, int cx, int cy, int cz, uint8_t mat, float foot, Hit& h) const {
        const float want = std::min(3.f, std::max(1.f, c / (2.6f * std::max(1e-4f, foot))));
        const int k = std::min(3, int(want + u01(hashU(cx, cy, cz, 91)) * 0.999f));
        const float s = c / float(k);
        const bool needle = mat == sim::M_CONIFER;
        // A spray one voxel thick -- a spruce's leader, a twig, a tuft -- is all
        // edge: frayed like a crown it would be gone, and the trunk end bare.
        int near = 0;
        for (const auto& q : {std::array<int, 3>{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}})
            near += w->solid(cx + q[0], cy + q[1], cz + q[2]) && isLeaf(w->matAt(cx + q[0], cy + q[1], cz + q[2]));
        const bool thin = near <= 3;
        float t = tin + 1e-5f;
        for (int guard = 0; guard < 3 * k + 2 && t < tout; ++guard) {
            const V3 p = o + d * t;
            const int i = (ifloor((p.x - ox) / s)), j = (ifloor((p.y - oy) / s)), q = (ifloor((p.z - oz) / s));
            const float x0 = ox + float(i) * s, y0 = oy + float(j) * s, z0 = oz + float(q) * s;
            const float te = std::max(t + 1e-5f, exitT(o, d, x0, y0, z0, s));
            uint32_t r = hashU(i, j, q, uint32_t(k) * 101u + 3u);
            const float r0 = rnd(r), r1 = rnd(r), r2 = rnd(r), r3 = rnd(r), r4 = rnd(r), r5 = rnd(r);
            int jx, jy, jz;
            w->worldToCell(x0 + 0.5f * s + (r0 - 0.5f) * 2.2f * c, y0 + 0.5f * s + (r1 - 0.5f) * 2.2f * c,
                           z0 + 0.5f * s + (r2 - 0.5f) * 1.8f * c, jx, jy, jz);
            // Crowns are clumps of shoots with gaps between, not solid balls.
            const V3 at(x0, y0, z0);
            const float dense = needle ? 0.30f : 0.37f;
            if (thin || (w->solid(jx, jy, jz) && noise3(at * 1.9f, 61u) * 0.6f + noise3(at * 4.7f, 62u) * 0.4f > dense - 0.14f * r0)) {
                const V3 ctr(x0 + s * (0.5f + 0.35f * (r3 - 0.5f)), y0 + s * (0.5f + 0.35f * (r4 - 0.5f)), z0 + s * (0.5f + 0.7f * (r1 - 0.5f)));
                const float az = 2.f * kPi * r5;
                V3 n = norm(V3(std::cos(az) * 0.9f, std::sin(az) * 0.9f, needle ? 0.75f : 0.35f + 1.1f * r3));
                const float dn = dot(d, n);
                if (std::fabs(dn) > 0.03f) {
                    const float tl = dot(ctr - o, n) / dn;
                    if (tl > t - 0.4f * s && tl < te + 0.4f * s && tl > 0.01f) {
                        const V3 q3 = o + d * tl - ctr;
                        const V3 ax = norm(cross(n, V3(0.3f * r4, 0.2f, 1.f)));
                        const V3 ay = cross(n, ax);
                        const float a = dot(q3, ax) / (s * 0.80f), b = dot(q3, ay) / (s * (needle ? 0.62f : 0.50f));
                        bool in = std::fabs(a) < 1.f && std::fabs(b) < 1.f - a * a;
                        // A spray of needles, where one can be seen.
                        if (in && needle && foot < 0.008f) in = fract(dot(q3, ax) / 0.011f + std::fabs(dot(q3, ay)) / 0.013f) < 0.62f;
                        if (in) {
                            h.t = tl; h.p = o + d * tl; h.mat = mat; h.kind = Hit::LEAF;
                            h.n = dn > 0 ? n * -1.f : n;
                            const float v = 0.75f + 0.5f * r2;
                            h.tint = V3(v * (0.92f + 0.22f * r1), v, v * (0.85f + 0.3f * r0));
                            // the midrib, close to
                            if (!needle && foot < 0.004f && std::fabs(b) < 0.06f) h.tint = h.tint * 1.25f;
                            return true;
                        }
                    }
                }
            }
            t = te + 1e-5f;
        }
        return false;
    }

    // A CABLE: the line through the wire cells joined to this one, 12 mm thick
    // (or as thin as a pixel can show).
    bool cable(V3 o, V3 d, float tin, int cx, int cy, int cz, float foot, Hit& h) const {
        int q[160][3];
        int n = 0;
        q[n][0] = cx; q[n][1] = cy; q[n][2] = cz; ++n;
        for (int i = 0; i < n; ++i)
            for (int a = -1; a <= 1; ++a)
                for (int b = -1; b <= 1; ++b)
                    for (int g = -1; g <= 1; ++g) {
                        const int X = q[i][0] + a, Y = q[i][1] + b, Z = q[i][2] + g;
                        if (std::abs(X - cx) > 7 || std::abs(Y - cy) > 7 || std::abs(Z - cz) > 7 || n >= 150) continue;
                        if (!w->solid(X, Y, Z) || w->matAt(X, Y, Z) != sim::M_WIRE) continue;
                        bool seen = false;
                        for (int j = 0; j < n && !seen; ++j) seen = q[j][0] == X && q[j][1] == Y && q[j][2] == Z;
                        if (!seen) { q[n][0] = X; q[n][1] = Y; q[n][2] = Z; ++n; }
                    }
        V3 m;
        for (int i = 0; i < n; ++i) m = m + V3(float(q[i][0]), float(q[i][1]), float(q[i][2]));
        m = m * (1.f / float(n));
        V3 far(1, 0, 0);
        float best = 0;
        for (int i = 0; i < n; ++i) {
            const V3 v = V3(float(q[i][0]), float(q[i][1]), float(q[i][2])) - m;
            if (dot(v, v) > best) { best = dot(v, v); far = v; }
        }
        V3 dir = norm(far);                          // two power steps on the scatter: its long axis
        for (int it = 0; it < 3; ++it) {
            V3 s;
            for (int i = 0; i < n; ++i) {
                const V3 v = V3(float(q[i][0]), float(q[i][1]), float(q[i][2])) - m;
                s = s + v * dot(v, dir);
            }
            if (dot(s, s) > 0) dir = norm(s);
        }
        const V3 a(ox + (m.x + 0.5f) * c, oy + (m.y + 0.5f) * c, oz + (m.z + 0.5f) * c);
        const V3 r = o - a;
        const float bd = dot(d, dir), e = dot(d, r), f = dot(dir, r), den = 1.f - bd * bd;
        if (den < 1e-5f) return false;
        const float t = (bd * f - e) / den;
        const V3 p = o + d * t, on = a + dir * (f + bd * t);
        const V3 off = p - on;
        if (std::fabs(t - tin) > 3.f * c || t < 0.05f || len(off) > std::max(0.006f, 0.45f * foot)) return false;
        h.t = t; h.p = p; h.n = norm(d * -1.f - dir * dot(d * -1.f, dir)); h.mat = sim::M_WIRE; h.kind = Hit::WIRE;
        h.tint = V3(1, 1, 1);
        return true;
    }

    // THE SMOOTH SURFACE in, or just before, the solid cell the ray entered.
    bool surface(V3 o, V3 d, float tin, float tout, uint8_t mat, Hit& h) const {
        const bool rd = grown(mat);
        const float iso = rd ? 0.44f : 0.499f;
        float lo, hi;
        if (field(o + d * tin, rd) >= iso) {               // already in: it began a little earlier
            hi = tin; lo = tin;
            for (int i = 0; i < 7; ++i) {
                lo -= 0.25f * c;
                if (lo <= 0.f) { lo = 0.f; break; }
                if (field(o + d * lo, rd) < iso) break;
                hi = lo;
            }
        } else {                                     // a corner: it may begin later, or not at all
            lo = hi = tin;
            bool in = false;
            for (float t = tin; t < tout && !in; ) {
                t = std::min(tout, t + 0.2f * c);
                if (field(o + d * t, rd) >= iso) { hi = t; in = true; } else lo = t;
            }
            if (!in) return false;
        }
        for (int i = 0; i < 6; ++i) { const float m = 0.5f * (lo + hi); (field(o + d * m, rd) >= iso ? hi : lo) = m; }
        h.t = 0.5f * (lo + hi); h.p = o + d * h.t; h.mat = mat; h.kind = Hit::SOLID;
        if (mat == sim::M_ROCK || isSoil(mat)) {         // moss on a rock spreads, it is not tiled
            const V3 q = h.p * 5.f;
            const V3 j = h.p + d * (0.4f * c) + V3(noise3(q, 311u) - 0.5f, noise3(q, 312u) - 0.5f, noise3(q, 313u) - 0.5f) * (3.4f * c);
            int a, b, g;
            w->worldToCell(j.x, j.y, j.z, a, b, g);
            const uint8_t m2 = w->solid(a, b, g) ? w->matAt(a, b, g) : 0;
            if (m2 == sim::M_ROCK || isSoil(m2)) h.mat = m2;
        }
        return true;
    }

    // THE GROUND under a natural-ground cell the ray entered.
    int soil(V3 o, V3 d, float tin, float tout, int cz, uint8_t mat, Hit& h) {   // 1 hit, 0 passes over, -1 no field here
        V3 p = o + d * tin;
        float g = ground(p.x, p.y);
        if (!(g == g) || std::fabs(g - (oz + float(cz + 1) * c)) > 2.6f * c) return -1;
        float lo, hi;
        if (p.z > g) {
            lo = hi = tin;
            bool in = false;
            for (int i = 1; i <= 3 && !in; ++i) {
                const float t = tin + (tout - tin) * float(i) / 3.f;
                p = o + d * t;
                g = ground(p.x, p.y);
                if (!(g == g)) return -1;
                if (p.z <= g) { hi = t; in = true; } else lo = t;
            }
            if (!in) return 0;
        } else {
            hi = lo = tin;
            float st = 0.4f * c;
            for (int i = 0; i < 14; ++i) {
                lo -= st;
                if (lo <= 0.f) { lo = 0.f; break; }
                p = o + d * lo;
                g = ground(p.x, p.y);
                if (!(g == g)) { lo = hi; break; }
                if (p.z > g) break;
                hi = lo; st *= 1.35f;
            }
        }
        for (int i = 0; i < 7; ++i) {
            const float m = 0.5f * (lo + hi);
            p = o + d * m; g = ground(p.x, p.y);
            (g == g && p.z > g ? lo : hi) = m;
        }
        h.t = hi; h.p = o + d * hi; h.kind = Hit::SOIL;
        // Where grass meets path the edge wanders: ask a point a little off.
        {
            const float k = 2.6f;
            const float jx = h.p.x + 2.4f * c * (fbm2(h.p.x * k, h.p.y * k, 301u, 4) - 0.5f) + 0.8f * c * (noise2(h.p.x * 31.f, h.p.y * 31.f, 303u) - 0.5f);
            const float jy = h.p.y + 2.4f * c * (fbm2(h.p.x * k, h.p.y * k, 302u, 4) - 0.5f) + 0.8f * c * (noise2(h.p.x * 31.f, h.p.y * 31.f, 304u) - 0.5f);
            const float hg = ground(jx, jy);
            int a, b, q;
            w->worldToCell(jx, jy, hg == hg ? hg - 0.3f * c : h.p.z - 0.3f * c, a, b, q);
            uint8_t m2 = 0;
            for (int i = 1; i >= -2 && !m2; --i) if (w->solid(a, b, q + i) && isSoil(w->matAt(a, b, q + i))) m2 = w->matAt(a, b, q + i);
            h.mat = m2 ? m2 : mat;
        }
        return 1;
    }

    // How much of the blades is left where a pixel covers `foot` metres.
    static float bladeFade(float foot) { return smooth(0.022f, 0.007f, foot); }
    // GRAIN at the size a pixel can show, at any distance: noise about three
    // pixels across, blended from octave to octave. What grass past the blades
    // still looks like: not smooth, and not a pattern that grows as it nears.
    static float grain(V3 p, float foot, uint32_t sd) {
        const float l = std::log2(1.f / (3.f * std::max(foot, 0.002f))), f = std::floor(l), k = l - f;
        const float a = std::exp2(f);
        return mix(noise2(p.x * a, p.y * a, sd + uint32_t(int(f) + 32)), noise2(p.x * 2.f * a, p.y * 2.f * a, sd + uint32_t(int(f) + 33)), k);
    }
    // BLADES over the ground hit `h`, for the metre or two of ray above it.
    bool blades(V3 o, V3 d, V3 gn, float foot, Hit& h) const {
        // They get SHORTER with distance, down to nothing: cut off at a range
        // they ended in a hard circle round the camera.
        const float hb = (h.mat == sim::M_MOSS ? 0.035f : 0.075f) * bladeFade(foot);
        const float a = -dot(d, gn);
        const float run = std::min(2.2f, hb / std::max(0.02f, a));
        const float cellW = std::max(0.018f, 3.f * foot);
        const float ds = std::max(0.35f * cellW, run / 90.f);
        uint32_t js = hashU(int(h.p.x * 997.f), int(h.p.y * 991.f), int(h.t * 983.f));
        for (float t = h.t - run + ds * rnd(js); t < h.t; t += ds) {
            if (t < 0.05f) continue;
            const V3 p = o + d * t;
            const float up = (h.t - t) * a;
            const int i = (ifloor(p.x / cellW)), j = (ifloor(p.y / cellW));
            uint32_t r = hashU(i, j, 0, 777u);
            const float r0 = rnd(r), h0 = hb * (0.35f + 0.65f * r0);
            if (up >= 1.2f * h0) continue;                  // over the tallest it could be: most samples
            const float r1 = rnd(r), r2 = rnd(r), r3 = rnd(r), r4 = rnd(r);
            const float reach = 0.9f * cellW + 0.17f * cellW + 0.35f * foot;   // ... or nowhere near it across
            if (std::fabs(p.x - (float(i) + 0.25f + 0.5f * r1) * cellW) > reach || std::fabs(p.y - (float(j) + 0.25f + 0.5f * r2) * cellW) > reach) continue;
            const float hh = h0 * (0.45f + 0.75f * noise2(p.x * 1.7f, p.y * 1.7f, 55u));
            if (up >= hh) continue;
            const float f = up / hh;
            const float lean = 0.9f * cellW * f * f;
            const float bx = (float(i) + 0.25f + 0.5f * r1) * cellW + lean * std::cos(6.283f * r3);
            const float by = (float(j) + 0.25f + 0.5f * r2) * cellW + lean * std::sin(6.283f * r3);
            const float wd = (0.17f * cellW + 0.35f * foot) * (1.f - f * f);
            const float dx = p.x - bx, dy = p.y - by;
            if (dx * dx + dy * dy > wd * wd) continue;
            h.t = t; h.p = p; h.kind = Hit::BLADE;
            h.n = norm(gn + V3(std::cos(6.283f * r3), std::sin(6.283f * r3), 0.f) * 0.45f);
            h.depthK = 0.25f + 0.75f * f;
            const float dry = r4 > 0.86f ? 1.f : 0.f;
            h.tint = mix(V3(1.f, 1.f, 1.f), V3(1.9f, 1.45f, 1.5f), dry) * (0.7f + 0.6f * r1) * (0.55f + 0.7f * f);
            return true;
        }
        return false;
    }

    // ---- the aircraft: distances to a real one's parts, in its own axes --------
    static float capsule(V3 p, V3 a, V3 b, float r) {
        const V3 pa = p - a, ba = b - a;
        return len(pa - ba * clamp01(dot(pa, ba) / dot(ba, ba))) - r;
    }
    static float box(V3 p, V3 b, float r) {
        const V3 q(std::fabs(p.x) - b.x + r, std::fabs(p.y) - b.y + r, std::fabs(p.z) - b.z + r);
        return len(V3(std::max(q.x, 0.f), std::max(q.y, 0.f), std::max(q.z, 0.f))) +
               std::min(std::max(q.x, std::max(q.y, q.z)), 0.f) - r;
    }
    static float disc(V3 p, float r, float hh) {      // an upright cylinder
        const float a = std::sqrt(p.x * p.x + p.y * p.y) - r, b = std::fabs(p.z) - hh;
        return std::min(std::max(a, b), 0.f) + std::sqrt(std::max(a, 0.f) * std::max(a, 0.f) + std::max(b, 0.f) * std::max(b, 0.f));
    }
    // x right, y forward, z up, metres. `part` tells what it is.
    static float droneDist(V3 p, int& part) {
        const V3 s(std::fabs(p.x), std::fabs(p.y), p.z);
        float d = box(p - V3(0, 0, 0.015f), V3(0.052f, 0.105f, 0.026f), 0.014f);
        part = 0;
        auto add = [&](float q, int k) { if (q < d) { d = q; part = k; } };
        add(box(p - V3(0, -0.01f, 0.054f), V3(0.034f, 0.066f, 0.016f), 0.006f), 1);           // the battery
        add(capsule(s, V3(0.03f, 0.05f, 0.012f), V3(0.22f, 0.22f, 0.012f), 0.0105f), 2);      // the arms
        add(disc(s - V3(0.22f, 0.22f, 0.028f), 0.0165f, 0.017f), 3);                          // the motors
        add(capsule(s, V3(0.055f, 0.075f, 0.f), V3(0.085f, 0.095f, -0.10f), 0.005f), 2);      // the legs
        add(box(p - V3(0, 0.112f, 0.004f), V3(0.045f, 0.011f, 0.0115f), 0.005f), 4);          // the depth camera
        add(disc(p - V3(0, 0.02f, -0.02f), 0.013f, 0.012f), 4);                               // the downward one
        add(capsule(p, V3(0, -0.075f, 0.03f), V3(0, -0.085f, 0.10f), 0.0035f), 3);            // the antenna
        return d;
    }
    V3 dR, dF, dU, dC;
    bool droneOn = false;
    V3 toDrone(V3 p) const { const V3 q = p - dC; return {dot(q, dR), dot(q, dF), dot(q, dU)}; }
    bool droneHit(V3 o, V3 d, float tmax, Hit& h) const {
        if (!droneOn) return false;
        const V3 m = o - dC;
        const float b = dot(m, d), q = dot(m, m) - 0.45f * 0.45f;
        const float disc2 = b * b - q;
        if (disc2 < 0 || (q > 0 && b > 0)) return false;
        const V3 lo = toDrone(o), ld(dot(d, dR), dot(d, dF), dot(d, dU));
        float t = std::max(0.f, -b - std::sqrt(disc2));
        const float end = std::min(tmax, -b + std::sqrt(disc2));
        int part = 0;
        for (int i = 0; i < 90 && t < end; ++i) {
            const float e = droneDist(lo + ld * t, part);
            if (e < 0.0006f) {
                const V3 p = lo + ld * t;
                int k;
                constexpr float E = 0.0012f;
                const V3 n = norm(V3(droneDist(p + V3(E, 0, 0), k) - droneDist(p - V3(E, 0, 0), k),
                                     droneDist(p + V3(0, E, 0), k) - droneDist(p - V3(0, E, 0), k),
                                     droneDist(p + V3(0, 0, E), k) - droneDist(p - V3(0, 0, E), k)));
                static const V3 col[] = {srgb(.20f, .21f, .23f), srgb(.85f, .47f, .10f), srgb(.09f, .09f, .10f), srgb(.45f, .46f, .48f), srgb(.05f, .05f, .06f)};
                h.t = t; h.p = o + d * t; h.n = dR * n.x + dF * n.y + dU * n.z;
                h.kind = Hit::DRONE; h.mat = part == 3 ? sim::M_METAL : sim::M_CAR_DARK; h.tint = col[part];
                return true;
            }
            t += std::max(0.0008f, e);
        }
        return false;
    }
    // The turning rotors: how much of the light they stop, and where.
    float rotors(V3 o, V3 d, float tmax) const {
        if (!droneOn) return 0.f;
        const V3 lo = toDrone(o), ld(dot(d, dR), dot(d, dF), dot(d, dU));
        if (std::fabs(ld.z) < 1e-4f) return 0.f;
        const float t = (0.05f - lo.z) / ld.z;
        if (t < 0.01f || t > tmax) return 0.f;
        const float x = std::fabs(lo.x + ld.x * t) - 0.22f, y = std::fabs(lo.y + ld.y * t) - 0.22f;
        const float r = std::sqrt(x * x + y * y);
        if (r > 0.127f) return 0.f;
        return 0.20f + 0.25f * smooth(0.f, 0.03f, 0.05f - r) + 0.22f * smooth(0.112f, 0.122f, r);
    }

    // ---- one ray -------------------------------------------------------------
    // `cone`: the width a pixel covers per metre. `shade`: a shadow ray --
    // the first thing in the way will do, and no grass.
    bool trace(V3 o, V3 d, float tmax, float cone, bool shade, Hit& h) {
        Hit dr;
        if (droneHit(o, d, tmax, dr)) { if (shade) { h = dr; return true; } tmax = dr.t; }
        bool found = false;
        Walk wk(*this, o, d, tmax);
        for (; wk.seek(); wk.leave()) {
            const int x = wk.i[0], y = wk.i[1], z = wk.i[2];
            const float tin = wk.t, tout = std::max(tin + 1e-5f, wk.exit());
            const uint8_t m = w->matAt(x, y, z);
            const float foot = shade ? 0.03f : cone * tin;
            bool hit;
            // A 12 mm cable 8 m up is narrower than the sun: no shadow to speak of.
            if (m == sim::M_WIRE && shade) continue;
            if (isLeaf(m)) hit = leaves(o, d, tin, tout, x, y, z, m, foot, h);
            else if (m == sim::M_WIRE) hit = cable(o, d, tin, x, y, z, foot, h);
            else {
                int g = isSoil(m) ? soil(o, d, tin, tout, z, m, h) : -1;
                hit = g < 0 ? surface(o, d, tin, tout, m, h) : g > 0;
            }
            if (hit && h.t < tmax && !(shade && h.t < 0.03f)) {
                if (shade) return true;
                finish(o, d, x, y, z, cone, h);
                found = true;
                break;
            }
        }
        if (!found) {
            if (dr.t > 0) { h = dr; return true; }
            // PAST THE EDGE: the country goes on, as scenery.
            if (!shade && d.z < -1e-4f) {
                const float tp = (farZ - o.z) / d.z;
                const V3 p = o + d * tp;
                if (tp > 0 && tp < 30000.f && (p.x < ox || p.y < oy || p.x > ox + float(nx) * c || p.y > oy + float(ny) * c)) {
                    h.t = tp; h.p = p; h.n = V3(0, 0, 1); h.kind = Hit::FAR; h.mat = sim::M_GRASS;
                    return true;
                }
            }
            return false;
        }
        return true;
    }

    // ---- the dock's pad: its marker, finer than any voxel ---------------------
    fid::PadLayout pad = fid::defaultPad();
    bool padHit(V3 p) const {
        const float h = 0.5f * pad.padM;
        return par.pad && std::fabs(p.z - par.padU) < 0.15f && std::fabs(p.x - par.padE) < h && std::fabs(p.y - par.padN) < h;
    }
    V3 padShade(V3 p) const {
        const float q = std::max(0.03f, fid::padAlbedo(pad, p.x - par.padE, p.y - par.padN));
        return V3(q, q, q) * 0.9f;
    }

    // ---- the cubes -----------------------------------------------------------
    // One pixel of the cube look, in linear light.
    V3 cube(V3 o, V3 d, float cone, float tmax) {
        Hit dr;
        const bool dh = droneHit(o, d, tmax, dr);
        Walk wk(*this, o, d, dh ? dr.t : tmax);
        Hit cb;
        bool wire = false;
        while (wk.seek()) {
            if (w->matAt(wk.i[0], wk.i[1], wk.i[2]) != sim::M_WIRE) break;
            if (cable(o, d, wk.t, wk.i[0], wk.i[1], wk.i[2], cone * wk.t, cb)) { wire = true; break; }
            wk.leave();
        }
        V3 col;
        float t;
        if (wire) {
            t = cb.t;
            col = baseColour(sim::M_WIRE) * (skyAmb[0] + sunCol * 0.3f);
        } else if (wk.live) {
            const int x = wk.i[0], y = wk.i[1], z = wk.i[2], a = wk.came < 0 ? 2 : wk.came;
            t = wk.t;
            const uint8_t m = w->matAt(x, y, z);
            const V3 p = o + d * t;
            int nn[3] = {0, 0, 0};
            nn[a] = -wk.s[a];
            const V3 n{float(nn[0]), float(nn[1]), float(nn[2])};
            // The colour: the material's, this cell's shade of it, and a slow
            // drift over metres, so a field is not one flat green.
            const float near = clamp01(1.f - t / 45.f);
            V3 alb = baseColour(m);
            const float vary = isLeaf(m) ? 0.50f : m == sim::M_PAINT || m == sim::M_GLASS ? 0.f : isSoil(m) || m == sim::M_ROCK || m == sim::M_BARK ? 0.30f : 0.12f;
            alb = alb * (1.f + vary * mix(0.45f, 1.f, near) * (u01(hashU(x, y, z, 7u)) - 0.5f));
            if (isLeaf(m) || isSoil(m)) alb = alb * (0.78f + 0.44f * noise2(p.x * 0.35f + p.z * 0.2f, p.y * 0.35f, 401u));
            if (m == sim::M_PAINT && n.z > 0.5f && padHit(p)) alb = padShade(p);
            if (m == sim::M_BRICK && std::fabs(n.z) < 0.5f && t < 30.f) {
                const float cy = (p.z - oz) / 0.125f, al = (a == 0 ? p.y : p.x) / 0.25f + 0.5f * float(ifloor(cy) & 1);
                const float e = std::min(std::min(fract(cy), 1.f - fract(cy)) * 0.125f, std::min(fract(al), 1.f - fract(al)) * 0.25f);
                alb = mix(alb * (0.86f + 0.28f * u01(hashU(ifloor(al), ifloor(cy), a, 8u))), srgb(.68f, .65f, .60f), 0.8f * near * smooth(0.010f, 0.004f, e));
            }
            if ((m == sim::M_ROOF || m == sim::M_ROOF2) && t < 60.f) alb = alb * (0.80f + 0.4f * u01(hashU(x >> 1, y >> 1, z, 9u)));
            // CORNERS: how shut in each corner of this face is, by the three
            // cells round it in front of the face; blended across it.
            const int b = (a + 1) % 3, g = (a + 2) % 3;
            const int fc[3] = {x + nn[0], y + nn[1], z + nn[2]};
            auto shut = [&](int i, int j) {
                int q[3] = {fc[0], fc[1], fc[2]};
                q[b] += i; q[g] += j;
                return w->solid(q[0], q[1], q[2]);
            };
            bool r[3][3];
            for (int i = -1; i <= 1; ++i)
                for (int j = -1; j <= 1; ++j) r[i + 1][j + 1] = (i || j) && shut(i, j);
            auto corner = [&](int i, int j) {
                const bool s1 = r[i + 1][1], s2 = r[1][j + 1], s3 = r[i + 1][j + 1];
                return s1 && s2 ? 0.46f : 1.f - 0.18f * float(int(s1) + int(s2) + int(s3));
            };
            const float pc[3] = {(p.x - ox) / c, (p.y - oy) / c, (p.z - oz) / c};
            const int cell[3] = {x, y, z};
            const float fb = clamp01(pc[b] - float(cell[b])), fg = clamp01(pc[g] - float(cell[g]));
            const float ao = mix(mix(corner(-1, -1), corner(1, -1), fb), mix(corner(-1, 1), corner(1, 1), fb), fg);
            // How much sky a cell under trees has left: a few steps up.
            float open = 1.f;
            for (int k = 1; k <= 4; ++k) open -= 0.13f * float(w->solid(fc[0], fc[1], fc[2] + (k * k * k + 6) * 1));
            if (m == sim::M_GLASS || m == sim::M_WATER) {
                const V3 rf(d.x - 2.f * n.x * dot(d, n), d.y - 2.f * n.y * dot(d, n), d.z - 2.f * n.z * dot(d, n));
                const float q = 1.f - std::fabs(dot(d, n));
                col = mix(V3(0.03f, 0.045f, 0.05f), skyDome(V3(rf.x, rf.y, std::fabs(rf.z))), 0.12f + 0.75f * q * q * q);
            } else {
                // A tuft of grass is not a block of it: its sides are lit nearly
                // as its top is, or they were black boxes scattered on a lawn.
                const bool tuft = m == sim::M_GRASS && std::fabs(n.z) < 0.5f && !w->solid(x, y, z + 1);
                const float nl = tuft ? 0.8f * sun.z : dot(n, sun);
                float lit = 0.f;
                if (nl > 0.f) {
                    // (A tuft's from just above it: its own cube is not in its way.)
                    Walk sh(*this, tuft ? V3(p.x, p.y, oz + (float(z) + 1.f) * c + 0.012f) : p + n * 0.012f, sun, 90.f);
                    lit = 1.f;
                    while (sh.seek()) {
                        const uint8_t by = w->matAt(sh.i[0], sh.i[1], sh.i[2]);
                        // A tuft of grass one cube high lets most of the sun by:
                        // as a solid block its shadow was a black speck on the
                        // meadow, darker than anything standing there.
                        if (by == sim::M_GRASS && isSoil(m) && !w->solid(sh.i[0], sh.i[1], sh.i[2] + 1)) lit = 0.72f;
                        else if (by != sim::M_WIRE) { lit = 0.f; break; }
                        sh.leave();
                    }
                    if (lit > 0.f) {
                        Hit q;
                        if (droneHit(p + n * 0.012f, sun, 30.f, q)) lit = 0.f;
                        else lit *= 1.f - 0.8f * rotors(p, sun, 30.f);
                    }
                }
                const V3 amb = mix(skyAmb[1], skyAmb[0], 0.5f + 0.5f * (tuft ? 0.7f : n.z)) * ((tuft ? 0.5f + 0.5f * ao : ao) * open);
                col = alb * (sunCol * (nl > 0.f ? nl * lit : 0.f) + amb);
                if (isLeaf(m)) col = col + alb * sunCol * (0.10f * open);                  // light that came through
            }
            // An edge just lighter than the face, close to: cubes that look made.
            if (t < 9.f && m != sim::M_GLASS) {
                const float e = std::min(std::min(fb, 1.f - fb), std::min(fg, 1.f - fg));
                col = col * (1.f + 0.10f * clamp01(1.f - t / 9.f) * smooth(0.10f, 0.02f, e));
            }
        } else if (dh) {
            t = dr.t;
            col = dr.tint * (mix(skyAmb[1], skyAmb[0], 0.5f + 0.5f * dr.n.z) + sunCol * std::max(0.f, dot(dr.n, sun)));
            const V3 hv = norm(sun - d);
            col = col + sunCol * (0.10f * std::pow(clamp01(dot(dr.n, hv)), 40.f));
        } else {
            const float tp = d.z < -1e-4f ? (farZ - o.z) / d.z : -1.f;
            if (tp <= 0.f || tp > 30000.f) return rotorOver(o, d, 1e9f, skyDome(d));
            t = tp;
            const V3 p = o + d * tp;
            col = mix(baseColour(sim::M_GRASS), srgb(.40f, .43f, .24f), 0.6f * noise2(p.x * 0.008f, p.y * 0.008f, 402u)) * (sunCol * sun.z + skyAmb[0]);
        }
        return rotorOver(o, d, t, haze(col, d, t));
    }
    V3 rotorOver(V3 o, V3 d, float t, V3 col) const {
        const float r = rotors(o, d, t);
        return r > 0.f ? mix(col, V3(0.30f, 0.31f, 0.33f), r) : col;
    }

    cv::Mat develop(const cv::Mat& linear);

    // The normal, and the grass on the ground.
    void finish(V3 o, V3 d, int x, int y, int z, float cone, Hit& h) {
        const float foot = cone * h.t;
        if (h.kind == Hit::SOIL) {
            const float e = 1.5f * c;
            const float gx = ground(h.p.x + e, h.p.y) - ground(h.p.x - e, h.p.y), gy = ground(h.p.x, h.p.y + e) - ground(h.p.x, h.p.y - e);
            const V3 gn = gx == gx && gy == gy ? norm(V3(-gx, -gy, 2.f * e)) : V3(0, 0, 1);
            h.n = gn;
            if (par.grass && foot < 0.0215f && (h.mat == sim::M_GRASS || h.mat == sim::M_MOSS) && blades(o, d, gn, foot, h)) return;
        } else if (h.kind == Hit::SOLID) {
            // Built things keep their faces; what grew, roof slopes and car
            // bodies made of steps, take the direction of a wider neighbourhood.
            const uint8_t m = h.mat;
            const V3 g = slope(h.p, 0.5f * c);
            V3 n = dot(g, g) > 1e-8f ? norm(g) : d * -1.f;
            if (grown(m) || isSoil(m)) {
                const V3 v = slope(h.p, 0.9f * c) + slope(h.p, 1.7f * c) * 1.2f;
                if (dot(v, v) > 1e-6f) n = norm(v);
            } else if (m == sim::M_ROOF || m == sim::M_ROOF2 || (m >= sim::M_CAR_RED && m <= sim::M_TYRE)) {
                const V3 v = slope(h.p, 1.5f * c) + slope(h.p, 2.6f * c) + slope(h.p, 3.7f * c);
                if (dot(v, v) > 1e-6f) n = norm(v);
            }
            if (dot(n, d) > 0.f) n = norm(n - d * (1.02f * dot(n, d)));
            h.n = n;
        } else if (h.kind == Hit::LEAF) {
            // A crown is lit as a crown: each leaf's own angle on top of which
            // way out of the foliage is, and darker the deeper it sits.
            const V3 v = outward(x, y, z, 4, true);
            h.n = norm(v * 0.62f + h.n * 0.38f);
            int in = 0;
            for (int i = 1; i <= 7; ++i) {
                const V3 q = h.p + (v * 0.6f + V3(0, 0, 0.5f)) * (float(i) * 1.4f * c);
                int a, b, g;
                w->worldToCell(q.x, q.y, q.z, a, b, g);
                in += w->solid(a, b, g);
            }
            h.depthK = std::exp(-0.30f * float(in));
        }
    }

    // ---- the sky -------------------------------------------------------------
    V3 skyClear(V3 d) const {
        const float up = std::max(0.f, d.z);
        const V3 zen(0.10f, 0.22f, 0.52f), hor(0.56f, 0.68f, 0.82f);
        const float q = 1.f - std::min(1.f, up);
        V3 k = mix(hor, zen, 1.f - q * q * q);
        const float m = std::max(0.f, dot(d, sun)), m2 = m * m, m6 = m2 * m2 * m2;
        k = k + V3(1.f, 0.86f, 0.62f) * (0.22f * m6 + (m > 0.9f ? 0.55f * std::pow(m, 60.f) : 0.f));
        return k;
    }
    V3 sky(V3 d, bool full) const {
        V3 k = skyClear(d);
        if (!full) return k;
        const float m = dot(d, sun);
        if (d.z > 0.01f) {
            // Fair-weather cumulus on a sheet at 1.4 km, lit from the sun's side.
            const float s = 1.4f / (d.z + 0.06f);
            const float x = d.x * s, y = d.y * s;
            const float n = fbm2(x * 1.5f + 3.f, y * 1.5f + 8.f, 11u, 6);
            const float cov = smooth(0.52f, 0.72f, n);
            if (cov > 0.f) {
                const float n2 = fbm2((x + sun.x * 0.10f) * 1.5f + 3.f, (y + sun.y * 0.10f) * 1.5f + 8.f, 11u, 4);
                const float lit = clamp01(0.62f + 2.6f * (n - n2));
                const V3 col = mix(V3(0.62f, 0.68f, 0.78f), V3(1.45f, 1.40f, 1.30f), lit);
                k = mix(k, col, cov * 0.92f * smooth(0.01f, 0.14f, d.z));
            }
        }
        if (m > 0.99996f) k = k + V3(28.f, 25.f, 20.f);
        // The tree line round the horizon.
        const float az = std::atan2(d.x, d.y);
        for (int i = 0; i < 2; ++i) {
            const float f = i ? 26.f : 9.f;
            const float top = (i ? 0.004f : 0.011f) + (i ? 0.010f : 0.014f) * fbm2(az * f, 3.f + float(i), 71u + uint32_t(i), 3) +
                              (i ? 0.0035f : 0.f) * noise2(az * 420.f, 0.f, 5u);
            const float cover = smooth(top + 0.0007f, top - 0.0007f, d.z);
            if (cover > 0) k = mix(k, mix(V3(0.035f, 0.055f, 0.035f), skyClear(V3(d.x, d.y, 0.f)), i ? 0.45f : 0.72f), cover);
        }
        return k;
    }

    // The same sky, painted once (it does not change while the sun does not):
    // for the cube look, whose budget the clouds alone were a third of.
    cv::Mat dome;
    V3 domeSun{0, 0, 0};
    void paintDome() {
        if (!dome.empty() && dot(domeSun - sun, domeSun - sun) < 1e-10f) return;
        domeSun = sun;
        dome.create(640, 2048, CV_32FC3);
        cv::parallel_for_(cv::Range(0, dome.rows), [&](const cv::Range& rows) {
            for (int v = rows.start; v < rows.end; ++v)
                for (int u = 0; u < dome.cols; ++u) {
                    // Rows closer together towards the horizon, where the tree line is.
                    const float e = float(v) / float(dome.rows - 1), el = e * e * 0.5f * kPi, az = 2.f * kPi * float(u) / float(dome.cols);
                    const V3 k = sky(V3(std::sin(az) * std::cos(el), std::cos(az) * std::cos(el), std::sin(el)), true);
                    dome.at<cv::Vec3f>(v, u) = cv::Vec3f(k.x, k.y, k.z);
                }
        });
    }
    V3 skyDome(V3 d) const {
        const float el = std::asin(clamp01(d.z)), v = std::sqrt(el / (0.5f * kPi)) * float(dome.rows - 1);
        float u = std::atan2(d.x, d.y) / (2.f * kPi);
        u = (u < 0.f ? u + 1.f : u) * float(dome.cols);
        const int a = int(u), b = std::min(dome.rows - 2, int(v)), a0 = a % dome.cols, a1 = (a + 1) % dome.cols;
        const float fu = u - float(a), fv = v - float(b);
        const cv::Vec3f q = (dome.at<cv::Vec3f>(b, a0) * (1 - fu) + dome.at<cv::Vec3f>(b, a1) * fu) * (1 - fv) +
                            (dome.at<cv::Vec3f>(b + 1, a0) * (1 - fu) + dome.at<cv::Vec3f>(b + 1, a1) * fu) * fv;
        return {q[0], q[1], q[2]};
    }

    // ---- what a surface is made of ---------------------------------------------
    struct Surf { V3 alb; V3 n; float gloss = 0; float f0 = 0.04f; float mirror = 0; V3 trans; };
    Surf material(const Hit& h, V3 d, float foot) const {
        Surf s;
        s.n = h.n;
        const V3 p = h.p;
        V3 a = baseColour(h.mat);
        const float fine = clamp01(1.f - foot / 0.012f);       // detail a pixel can still show
        const float mid = clamp01(1.f - foot / 0.10f);
        auto bump = [&](float freq, float amp, uint32_t sd) {
            const float e = 0.35f / freq;
            const float v = noise3(p * freq, sd);
            const V3 g(noise3((p + V3(e, 0, 0)) * freq, sd) - v, noise3((p + V3(0, e, 0)) * freq, sd) - v, noise3((p + V3(0, 0, e)) * freq, sd) - v);
            s.n = norm(s.n - (g - s.n * dot(g, s.n)) * amp);
            return v;
        };
        const bool wall = std::fabs(h.n.z) < 0.6f;
        const float along = std::fabs(h.n.x) > std::fabs(h.n.y) ? p.y : p.x;
        switch (h.mat) {
        case sim::M_GRASS: case sim::M_MOSS: {
            const float big = fbm2(p.x * 0.16f, p.y * 0.16f, 21u, 3), sm = fbm2(p.x * 2.3f, p.y * 2.3f, 22u, 3);
            a = mix(a, srgb(.42f, .42f, .22f), 0.65f * smooth(0.52f, 0.78f, big));       // dry patches
            a = a * (0.72f + 0.55f * sm);
            if (h.kind == Hit::BLADE) { a = a * h.tint; s.trans = a * V3(0.55f, 0.75f, 0.2f); }
            else {
                a = a * (0.62f + 0.5f * noise2(p.x * 26.f, p.y * 26.f, 23u) * fine);
                a = a * mix(1.f, 0.72f + 0.56f * noise2(p.x * 7.f, p.y * 7.f, 25u), mid);           // tussocks
                const float far = par.grass ? 1.f - bladeFade(foot) : 0.f;
                if (far > 0.f) {
                    const float gr = grain(p, foot, 640u);
                    a = a * mix(1.f, 0.45f + 1.1f * gr, far * clamp01(1.4f - foot * 4.f));
                    s.trans = a * V3(0.55f, 0.75f, 0.2f) * (0.5f * far);
                }
                bump(6.f, 0.55f * mid, 26u); bump(22.f, 0.5f * fine, 24u);
            }
            break;
        }
        case sim::M_DIRT: case sim::M_LITTER: case sim::M_GRAVEL: {
            const float big = fbm2(p.x * 0.5f, p.y * 0.5f, 31u, 3);
            a = a * (0.65f + 0.7f * big);
            a = a * mix(1.f, 0.55f + 0.9f * fbm2(p.x * 5.f, p.y * 5.f, 33u, 3), mid);
            bump(4.5f, 0.7f * mid, 34u);
            if (h.mat != sim::M_GRAVEL) {        // moss and low green creeping in
                const float g = fbm2(p.x * 0.9f, p.y * 0.9f, 35u, 4);
                a = mix(a, srgb(.24f, .29f, .13f) * (0.7f + 0.6f * noise2(p.x * 9.f, p.y * 9.f, 36u)), (h.mat == sim::M_LITTER ? 0.75f : 0.35f) * smooth(0.52f, 0.66f, g));
            }
            const float v = bump(h.mat == sim::M_GRAVEL ? 34.f : 14.f, 0.9f * fine, 32u);
            a = a * mix(1.f, 0.55f + 0.9f * v, fine);
            if (h.mat == sim::M_LITTER) {                     // fallen leaves, one by one
                const int i = (ifloor(p.x / 0.045f)), j = (ifloor(p.y / 0.045f));
                const uint32_t r = hashU(i, j, 3, 9u);
                a = mix(a, mix(srgb(.52f, .36f, .17f), srgb(.30f, .22f, .15f), u01(r)), 0.65f * fine * float((r & 7) < 5));
            }
            break;
        }
        case sim::M_ROCK: {
            const float v = fbm3(p * 3.f, 41u, 4);
            a = a * (0.40f + 0.95f * v) * mix(1.f, 0.8f + 0.4f * noise3(p * 40.f, 44u), fine);
            bump(3.5f, 0.8f, 45u); bump(11.f, 0.8f * mid, 42u);
            a = mix(a, srgb(.25f, .31f, .14f), 0.8f * smooth(0.45f, 0.8f, h.n.z) * smooth(0.45f, 0.6f, fbm3(p * 1.3f, 43u, 3)));   // moss on top
            break;
        }
        case sim::M_ASPHALT: {
            const float big = fbm2(p.x * 0.35f, p.y * 0.35f, 51u, 4);
            a = a * (0.72f + 0.56f * big);
            const float v = noise2(p.x * 130.f, p.y * 130.f, 52u);
            a = a * mix(1.f, 0.72f + 0.56f * v, fine);
            // Cracks: where two noises agree; tar-dark.
            // Hairlines, that come and go: a crack is not a contour line.
            const float cr = std::fabs(fbm2(p.x * 0.9f, p.y * 0.9f, 53u, 5) - 0.5f);
            const float here = smooth(0.50f, 0.62f, noise2(p.x * 0.55f, p.y * 0.55f, 56u)) * (0.4f + 0.6f * noise2(p.x * 9.f, p.y * 9.f, 57u));
            a = a * mix(1.f, 0.45f, mid * here * smooth(0.0028f, 0.0006f, cr));
            bump(70.f, 0.35f * fine, 54u);
            s.gloss = 0.22f;
            break;
        }
        case sim::M_PAINT: {
            // Worn by tyres: only what is painted ON a road (a dock's floor is not).
            int x, y, z;
            w->worldToCell(p.x, p.y, p.z - 0.5f * c, x, y, z);
            bool road = false;
            for (const auto& q : {std::array<int, 2>{1, 0}, {-1, 0}, {0, 1}, {0, -1}})
                for (int k = 1; k <= 5 && !road; ++k) {
                    const int X = x + k * q[0], Y = y + k * q[1];
                    if (w->matAt(X, Y, z) == sim::M_PAINT) continue;
                    road = w->matAt(X, Y, z) == sim::M_ASPHALT && !w->solid(X, Y, z + 1);
                    break;
                }
            if (padHit(p)) { a = padShade(p); break; }
            const float worn = road ? fbm2(p.x * 7.f, p.y * 7.f, 55u, 4) : 0.f;
            a = mix(a, baseColour(sim::M_ASPHALT) * 1.3f, 0.85f * smooth(0.66f, 0.80f, worn));
            break;
        }
        case sim::M_CONCRETE: case sim::M_KERB: {
            a = a * (0.74f + 0.5f * fbm2(p.x * 1.1f, p.y * 1.1f, 61u, 4)) * mix(1.f, 0.88f + 0.24f * noise2(p.x * 60, p.y * 60, 62u), fine);
            const float g = 0.6f, jx = std::fabs(fract(p.x / g + 0.5f) - 0.5f) * g, jy = std::fabs(fract(p.y / g + 0.5f) - 0.5f) * g;
            if (!wall) {
                a = a * (0.90f + 0.20f * u01(hashU((ifloor(p.x / g + 0.5f)), (ifloor(p.y / g + 0.5f)), 0, 63u)));
                a = a * mix(1.f, 0.5f, mid * smooth(0.010f, 0.003f, std::min(jx, jy)));
            }
            break;
        }
        case sim::M_BRICK: {
            const float cy = p.z / 0.075f;
            const int row = (ifloor(cy));
            const float bu = (along + float(row & 1) * 0.1125f) / 0.225f;
            const int col = (ifloor(bu));
            const float ez = std::min(cy - float(row), 1.f - (cy - float(row))) * 0.075f, eu = std::min(fract(bu), 1.f - fract(bu)) * 0.225f;
            const float mortar = smooth(0.0075f, 0.0035f, std::min(ez, eu));
            const float r = u01(hashU(col, row, int(std::fabs(h.n.x) > 0.5f), 71u));
            a = mix(a, mix(srgb(.45f, .22f, .17f), srgb(.68f, .41f, .29f), r), 0.55f) * (0.85f + 0.3f * noise3(p * 45.f, 72u) * fine);
            a = mix(a, srgb(.72f, .69f, .64f), mortar * mix(0.25f, 0.9f, fine));
            break;
        }
        case sim::M_PLASTER: case sim::M_PLASTER2: {
            a = a * (0.90f + 0.18f * fbm3(p * 0.9f, 81u, 3));
            a = a * (1.f - 0.045f * smooth(0.55f, 0.9f, noise2(along * 2.2f, p.z * 0.25f, 82u)));      // rain streaks
            bump(55.f, 0.25f * fine, 83u);
            break;
        }
        case sim::M_ROOF: case sim::M_ROOF2: {
            // Tiles: courses down the slope, columns across, each a little
            // proud of the next and a shade of its own.
            const V3 hz = norm(V3(-h.n.y, h.n.x, 0.f) + V3(1e-5f, 0, 0));
            const V3 dn = cross(h.n, hz);
            const float v = dot(p, dn) / 0.32f, u = dot(p, hz) / 0.24f;
            const int row = (ifloor(v));
            const float uu = u + 0.5f * float(row & 1), fu = fract(uu), fv = fract(v);
            const float r = u01(hashU((ifloor(uu)), row, 1, 91u));
            a = a * (0.72f + 0.5f * r) * (0.8f + 0.4f * fbm3(p * 0.8f, 92u, 3));
            a = a * mix(1.f, 0.45f, mid * smooth(0.10f, 0.02f, std::min(fv, 1.f - fv)));
            if (h.mat == sim::M_ROOF) s.n = norm(s.n + hz * (0.85f * mid * std::sin(2.f * kPi * fu)));
            else a = a * mix(1.f, 0.6f, mid * smooth(0.05f, 0.01f, std::min(fu, 1.f - fu)));
            s.gloss = 0.15f;
            break;
        }
        case sim::M_GLASS: s.mirror = 1.f; break;
        case sim::M_WATER: {
            const float e = 0.05f;
            auto wv = [&](float x, float y) { return fbm2(x * 1.6f, y * 1.6f, 101u, 3) + 0.25f * noise2(x * 11.f, y * 11.f, 102u) * mid; };
            const float v = wv(p.x, p.y);
            s.n = norm(V3((v - wv(p.x + e, p.y)) * 1.1f, (v - wv(p.x, p.y + e)) * 1.1f, 1.f));
            s.mirror = 1.f; s.f0 = 0.02f;
            break;
        }
        case sim::M_WOOD: case sim::M_DOOR: case sim::M_FENCE: {
            const float pl = along / 0.12f;
            const int k = (ifloor(pl));
            a = a * (0.8f + 0.4f * u01(hashU(k, 0, 0, 111u))) * (0.78f + 0.44f * noise2(along * 60.f, p.z * 3.f, 112u) * mix(0.6f, 1.f, fine));
            a = a * mix(1.f, 0.5f, mid * smooth(0.05f, 0.015f, std::min(fract(pl), 1.f - fract(pl))) * float(h.mat != sim::M_DOOR));
            break;
        }
        case sim::M_BARK: case sim::M_DEADWOOD: {
            const float ang = std::atan2(h.n.y, h.n.x);
            const float r = fbm2(ang * 5.f + 0.6f * noise2(p.z * 3.f, 0.f, 121u), p.z * 1.6f, 122u, 4);
            a = a * (0.30f + 1.15f * r);
            const V3 tg(-std::sin(ang), std::cos(ang), 0.f);
            const float r2 = fbm2((ang + 0.05f) * 5.f + 0.6f * noise2(p.z * 3.f, 0.f, 121u), p.z * 1.6f, 122u, 4);
            s.n = norm(s.n + tg * ((r - r2) * 6.f * mid));
            a = mix(a, srgb(.40f, .43f, .24f), 0.5f * smooth(0.5f, 0.75f, fbm3(p * 1.8f, 123u, 3)) * smooth(-0.2f, 0.8f, h.n.y));  // north-side algae
            break;
        }
        case sim::M_BIRCH: {
            const float ang = std::atan2(h.n.y, h.n.x);
            const float m = noise2(ang * 2.2f + 3.f, p.z * 9.f, 131u), m2 = noise2(ang * 6.f, p.z * 38.f, 132u);
            a = a * (0.8f + 0.3f * fbm3(p * 2.f, 133u, 2));
            a = mix(a, srgb(.13f, .12f, .11f), clamp01(smooth(0.72f, 0.80f, m) + 0.7f * smooth(0.80f, 0.86f, m2) * fine));
            break;
        }
        case sim::M_LEAF: case sim::M_LEAF2: case sim::M_CONIFER: case sim::M_HEDGE: {
            const float tree = noise3(p * 0.22f, 141u);
            a = mix(a, a * V3(1.22f, 1.06f, 0.85f), smooth(0.35f, 0.75f, tree)) * h.tint;
            s.trans = h.mat == sim::M_CONIFER ? a * V3(0.22f, 0.27f, 0.12f) : a * V3(0.45f, 0.55f, 0.24f);
            s.gloss = h.mat == sim::M_CONIFER ? 0.05f : 0.18f;
            break;
        }
        case sim::M_CAR_RED: case sim::M_CAR_BLUE: case sim::M_CAR_WHITE: case sim::M_CAR_DARK:
            if (h.kind == Hit::DRONE) { a = h.tint; s.gloss = 0.35f; }
            else { s.mirror = 0.35f; s.gloss = 0.9f; }
            break;
        case sim::M_METAL:
            if (h.kind == Hit::DRONE) a = h.tint;
            a = a * (0.85f + 0.3f * fbm3(p * 3.f, 151u, 3)); s.gloss = 0.5f; s.f0 = 0.3f;
            break;
        case sim::M_TYRE: s.gloss = 0.1f; break;
        default: break;
        }
        // Splashed and mossy where a wall meets the ground.
        if (wall && h.kind == Hit::SOLID && (h.mat == sim::M_BRICK || h.mat == sim::M_PLASTER || h.mat == sim::M_PLASTER2 || h.mat == sim::M_WOOD)) {
            int x, y, z;
            w->worldToCell(p.x + h.n.x * 0.2f, p.y + h.n.y * 0.2f, p.z, x, y, z);
            int k = 0;
            while (k < 6 && !w->solid(x, y, z - k)) ++k;
            a = a * (0.72f + 0.28f * smooth(0.f, 5.f, float(k) + fract((p.z - oz) / c) + 1.5f * (noise2(along * 3.f, 0.f, 161u) - 0.5f)));
        }
        if (dot(s.n, d) > 0.f && s.mirror == 0.f) s.n = norm(s.n - d * (1.02f * dot(s.n, d)));
        s.alb = V3(std::min(a.x, 0.92f), std::min(a.y, 0.92f), std::min(a.z, 0.92f));
        return s;
    }

    float sunSeen(V3 p, V3 n, uint32_t& r, bool leaf) {
        const float a = 2 * kPi * rnd(r), q = 0.011f * std::sqrt(rnd(r));     // a sun ~1.3 deg across: a touch of haze round it
        const V3 u = norm(cross(sun, V3(0, 0, 1))), v = cross(sun, u);
        const V3 d = norm(sun + u * (q * std::cos(a)) + v * (q * std::sin(a)));
        Hit h;
        const V3 o = leaf ? p + d * 0.03f : p + n * (0.55f * c) + d * 0.01f;
        if (trace(o, d, 140.f, 0.f, true, h)) return 0.f;
        return 1.f - 0.8f * rotors(o, d, 140.f);
    }

    // The sky's light on (p, n), one ray: what is in the way hands on a little
    // of its own colour.
    V3 skyLight(V3 p, V3 n, uint32_t& r) {
        const float a = 2 * kPi * rnd(r), q = std::sqrt(rnd(r));
        const V3 u = norm(cross(std::fabs(n.z) < 0.9f ? V3(0, 0, 1) : V3(1, 0, 0), n)), v = cross(n, u);
        const V3 d = norm(u * (q * std::cos(a)) + v * (q * std::sin(a)) + n * std::sqrt(std::max(0.f, 1.f - q * q)));
        const V3 o = p + n * (1.25f * c);
        constexpr float reach = 7.f;
        Walk wk(*this, o, d, reach);
        if (wk.seek()) {
            const int x = wk.i[0], y = wk.i[1], z = wk.i[2];
            const float t = wk.t;
            const uint8_t m = w->matAt(x, y, z);
            const V3 b = baseColour(m) * skyAmb[0] * (isLeaf(m) ? 1.3f : 0.95f);
            return mix(b, skyClear(V3(d.x, d.y, std::fabs(d.z))) * 0.9f, 0.55f * smooth(1.f, reach, t));
        }
        if (d.z < 0.f) return V3(0.16f, 0.17f, 0.11f) * lum(sunCol) * 0.55f;
        return skyClear(d) * 1.05f;
    }

    V3 haze(V3 col, V3 d, float t) const {
        const float f = 1.f - std::exp(-t / 1500.f);
        const float m = std::max(0.f, dot(d, sun));
        const V3 in = mix(skyClear(norm(V3(d.x, d.y, 0.02f))), V3(1.1f, 0.95f, 0.75f), 0.35f * std::pow(m, 8.f));
        return mix(col, in, f);
    }

    // Light coming back along a reflection: enough of the scene to look right.
    V3 reflect(V3 p, V3 n, V3 d) {
        const V3 r = norm(d - n * (2.f * dot(d, n)));
        Hit h;
        if (r.z > -0.3f && !trace(p + n * (0.8f * c), r, 120.f, 0.02f, false, h)) return sky(r, true);
        if (h.t <= 0) return V3(0.12f, 0.14f, 0.12f);
        const V3 b = h.kind == Hit::FAR ? V3(0.12f, 0.16f, 0.07f) : baseColour(h.mat);
        return haze(b * (skyAmb[h.n.z < -0.2f] * 0.8f + sunCol * (0.6f * std::max(0.f, dot(h.n, sun)))), r, h.t);
    }
};

// Linear light -> a picture: exposure, glow, the film curve.
cv::Mat Film::Impl::develop(const cv::Mat& pic) {
    const int H = pic.rows, W = pic.cols;
    // Metered on the log mean (every third pixel each way will do), held to a
    // range -- a shadowed wood stays darker than a street -- and eased, so a
    // film does not pump.
    float ex = par.exposure;
    if (ex <= 0.f) {
        double sum = 0;
        long n = 0;
        for (int v = 1; v < H; v += 3)
            for (int u = 1; u < W; u += 3, ++n) {
                const cv::Vec3f& c = pic.at<cv::Vec3f>(v, u);
                sum += std::log(1e-3f + 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2]);
            }
        const float want = std::min(par.cubes ? 1.55f : 2.6f, std::max(0.55f, 0.170f / float(std::exp(sum / double(std::max(1L, n))))));
        expo = expo <= 0.f ? want : mix(expo, want, 0.08f);
        ex = expo;
    }
    // Glow round what is brighter than white, at a quarter of the size.
    cv::Mat hot, glow;
    cv::resize(pic, hot, {std::max(1, W / 4), std::max(1, H / 4)}, 0, 0, cv::INTER_AREA);
    for (int v = 0; v < hot.rows; ++v)
        for (int u = 0; u < hot.cols; ++u) {
            cv::Vec3f& c = hot.at<cv::Vec3f>(v, u);
            c *= ex;
            const float l = 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2];
            c *= std::max(0.f, l - 1.1f) / std::max(1e-4f, l);
        }
    cv::GaussianBlur(hot, hot, cv::Size(0, 0), std::max(0.6, W / 440.0));
    cv::resize(hot, glow, {W, H}, 0, 0, cv::INTER_LINEAR);

    // The ACES curve (Narkowicz's fit) and the display's, tabled on the square
    // root: fine where it is dark.
    constexpr int N = kCurveN;
    constexpr float TOP = kCurveTop;
    static const std::vector<uchar> curve = [] {
        std::vector<uchar> t(kCurveN + 1);
        for (int i = 0; i <= kCurveN; ++i) {
            const float r = kCurveTop * float(i) / float(kCurveN), q = r * r;
            const float a = clamp01((q * (2.51f * q + 0.03f)) / (q * (2.43f * q + 0.59f) + 0.14f));
            t[size_t(i)] = cv::saturate_cast<uchar>(255.f * (a <= 0.0031308f ? 12.92f * a : 1.055f * std::pow(a, 1.f / 2.4f) - 0.055f));
        }
        return t;
    }();
    cv::Mat out(H, W, CV_8UC3);
    cv::parallel_for_(cv::Range(0, H), [&](const cv::Range& rows) {
        for (int v = rows.start; v < rows.end; ++v) {
            const cv::Vec3f* pr = pic.ptr<cv::Vec3f>(v);
            const cv::Vec3f* gr = glow.ptr<cv::Vec3f>(v);
            cv::Vec3b* o = out.ptr<cv::Vec3b>(v);
            const float y = (float(v) / float(H) - 0.5f) * 2.f;
            for (int u = 0; u < W; ++u) {
                const float x = (float(u) / float(W) - 0.5f) * 2.f, dim = 1.f - 0.07f * (x * x + y * y);
                float c[3];
                for (int i = 0; i < 3; ++i) c[i] = (pr[u][i] * ex + gr[u][i] * 0.35f) * dim;
                // A film's colour: the curve pushes saturation, so take a little out first.
                const float gy = 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2];
                for (int i = 0; i < 3; ++i) {
                    const float q = std::max(0.f, (c[i] * 0.86f + gy * 0.14f) * 0.80f);
                    o[u][2 - i] = curve[size_t(std::min(float(N), std::sqrt(q) * (float(N) / TOP)))];
                }
            }
        }
    });
    return out;
}

Film::Film() : d_(new Impl) {}
Film::~Film() = default;
void Film::reset() { d_->drop(); }

cv::Mat Film::render(const sim::VoxelWorld& world, const sim::CamPose& cam, int W, int H, float hfovDeg, const Params& p, cv::Mat* range) {
    Impl& I = *d_;
    I.attach(world);
    I.par = p;
    const float az = p.sunAzDeg * kPi / 180.f, el = p.sunElDeg * kPi / 180.f;
    I.sun = V3(std::sin(az) * std::cos(el), std::cos(az) * std::cos(el), std::sin(el));
    I.sunCol = V3(1.f, 0.90f, 0.74f) * 3.1f;
    I.skyAmb[0] = V3(0.36f, 0.48f, 0.66f) * 1.05f;
    I.skyAmb[1] = V3(0.20f, 0.21f, 0.17f);
    I.droneOn = p.drone;
    if (p.drone) {
        const sim::CamPose& a = p.dronePose;
        // The camera frame's axes in the world: forward z, right x, down y.
        float x, y, z;
        sim::DepthCamera::camToWorld(a, 1, 0, 0, x, y, z); I.dR = V3(x, y, z);
        sim::DepthCamera::camToWorld(a, 0, 0, 1, x, y, z); I.dF = V3(x, y, z);
        sim::DepthCamera::camToWorld(a, 0, -1, 0, x, y, z); I.dU = V3(x, y, z);
        I.dC = V3(a.e, a.n, a.u);
    }
    V3 ax, ay, az3;
    {
        float x, y, z;
        sim::DepthCamera::camToWorld(cam, 1, 0, 0, x, y, z); ax = V3(x, y, z);
        sim::DepthCamera::camToWorld(cam, 0, 1, 0, x, y, z); ay = V3(x, y, z);
        sim::DepthCamera::camToWorld(cam, 0, 0, 1, x, y, z); az3 = V3(x, y, z);
    }
    const V3 eye(cam.e, cam.n, cam.u);
    const float f = 0.5f * float(W) / std::tan(0.5f * hfovDeg * kPi / 180.f);
    const float cone = 1.f / f;
    const int spp = std::max(1, p.spp), sr = std::max(1, p.skyRays);

    if (p.cubes) {
        I.paintDome();
        cv::Mat pic(H, W, CV_32FC3);
        cv::parallel_for_(cv::Range(0, H), [&](const cv::Range& rows) {
            for (int v = rows.start; v < rows.end; ++v)
                for (int u = 0; u < W; ++u) {
                    const V3 d = norm(ax * ((float(u) + 0.5f - 0.5f * float(W)) / f) + ay * ((float(v) + 0.5f - 0.5f * float(H)) / f) + az3);
                    V3 c = I.cube(eye, d, cone, p.maxRangeM);
                    const float l = lum(c);
                    if (l > 6.f) c = c * (6.f / l);
                    pic.at<cv::Vec3f>(v, u) = cv::Vec3f(c.x, c.y, c.z);
                }
        });
        return I.develop(pic);
    }

    // Kept apart so the sky's light can be smoothed without the textures:
    // the picture = direct + albedo * sky light.
    cv::Mat direct(H, W, CV_32FC3), lit(H, W, CV_32FC3), seen(H, W, CV_32F), alb(H, W, CV_32FC3), amb(H, W, CV_32FC3), guide(H, W, CV_32FC4);
    if (range) *range = cv::Mat::zeros(H, W, CV_32F);
    cv::parallel_for_(cv::Range(0, H), [&](const cv::Range& rows) {
        for (int v = rows.start; v < rows.end; ++v)
            for (int u = 0; u < W; ++u) {
                V3 D, L, A, S, N;               // the rest; the sun as if nothing were in its way
                float Z = 0, Q = 0, Qn = 0;
                uint32_t r = hashU(u, v, 5, 17u);
                for (int k = 0; k < spp; ++k) {
                    // One sample per cell of an n-rooks pattern.
                    const float jx = (float(k) + rnd(r)) / float(spp), jy = fract(float(k) * 0.618034f + rnd(r) / float(spp) + 0.5f);
                    const V3 d = norm(ax * ((float(u) + jx - 0.5f * float(W)) / f) + ay * ((float(v) + jy - 0.5f * float(H)) / f) + az3);
                    Hit h;
                    const bool hit = I.trace(eye, d, p.maxRangeM, cone, false, h);
                    if (range && k == 0 && hit && h.kind != Hit::FAR && h.kind != Hit::DRONE) range->at<float>(v, u) = h.t;
                    V3 col, sl, a, s, n = d * -1.f;
                    float z = 4000.f;
                    if (!hit) {
                        col = I.sky(d, true);
                    } else if (h.kind == Hit::FAR) {
                        // Fields and woods, in patches the size of fields.
                        const float x = h.p.x, y = h.p.y;
                        const float fl = u01(hashU((ifloor((x + 40.f * noise2(x * 0.004f, y * 0.004f, 3u)) / 170.f)),
                                                   (ifloor((y + 40.f * noise2(x * 0.004f, y * 0.004f, 4u)) / 130.f)), 0, 7u));
                        const float off = std::max(std::max(I.ox - x, x - I.ox - float(I.nx) * I.c), std::max(I.oy - y, y - I.oy - float(I.ny) * I.c));
                        V3 g = fl < 0.4f ? srgb(.40f, .47f, .24f) : fl < 0.65f ? srgb(.62f, .57f, .36f) : srgb(.33f, .42f, .20f);
                        g = mix(g, srgb(.14f, .22f, .12f), smooth(0.54f, 0.58f, fbm2(x * 0.006f, y * 0.006f, 9u, 4)) * smooth(60.f, 180.f, off));
                        g = mix(baseColour(sim::M_GRASS), g, smooth(5.f, 90.f, off));
                        g = g * (0.8f + 0.4f * fbm2(x * 0.3f, y * 0.3f, 8u, 3));
                        col = I.haze(g * (I.sunCol * I.sun.z + I.skyAmb[0]), d, h.t);
                        z = h.t;
                    } else {
                        const float foot = cone * h.t;
                        const Impl::Surf m = I.material(h, d, foot);
                        const bool leafy = h.kind == Hit::LEAF || h.kind == Hit::BLADE;
                        const float nl = dot(m.n, I.sun);
                        const V3 vw = d * -1.f;
                        z = h.t; n = h.n;
                        const float fr = m.f0 + (1.f - m.f0) * std::pow(1.f - clamp01(dot(vw, m.n)), 5.f);
                        if (m.mirror >= 1.f) {
                            // Glass and water: what they reflect, over the dark behind.
                            const float k2 = h.mat == sim::M_GLASS ? std::min(1.f, 0.10f + 1.6f * fr) : std::min(1.f, 0.04f + fr);
                            V3 nn = m.n;
                            if (h.mat == sim::M_GLASS) nn = norm(nn + V3(noise2(h.p.z * 1.3f, h.p.x + h.p.y, 201u) - 0.5f, noise2(h.p.z * 1.3f, h.p.x - h.p.y, 202u) - 0.5f, noise2(h.p.x * 1.1f, h.p.y * 1.1f, 203u) - 0.5f) * 0.03f);
                            const V3 under = h.mat == sim::M_GLASS ? V3(0.035f, 0.04f, 0.045f) : V3(0.03f, 0.05f, 0.04f);
                            col = mix(under, I.reflect(h.p, nn, d), k2);
                        } else {
                            float vis = 0.f;
                            const bool through = leafy;
                            if (nl > 0.f || through) vis = I.sunSeen(h.p, h.n, r, leafy);
                            if (nl > 0.f || through) { Q += vis; Qn += 1.f; }
                            const float keep = std::exp(-h.t / 1500.f);
                            sl = m.alb * I.sunCol * ((leafy ? 0.25f + 0.75f * clamp01(nl) : std::max(0.f, nl)));
                            if (through) {
                                // Light through the leaf, strongest looking towards the sun.
                                const float back = clamp01(-dot(vw, I.sun) * 0.5f + 0.5f);
                                sl = sl + m.trans * I.sunCol * (0.18f + 0.75f * back * back);
                            }
                            if (m.gloss > 0.f && nl > 0.f) {
                                const V3 hv = norm(vw + I.sun);
                                const float e = 8.f + 240.f * m.gloss * m.gloss;
                                sl = sl + I.sunCol * ((fr + 0.04f) * m.gloss * (e + 2.f) * 0.05f * std::pow(clamp01(dot(m.n, hv)), e));
                            }
                            if (m.mirror > 0.f) col = col + I.reflect(h.p, h.n, d) * (m.mirror * (0.12f + fr));
                            if (h.kind == Hit::LEAF) {
                                s = mix(I.skyAmb[1], I.skyAmb[0], 0.5f + 0.5f * m.n.z) * (0.16f + 0.84f * h.depthK);
                                a = m.alb + m.trans * 0.35f;
                            } else {
                                for (int q = 0; q < sr; ++q) s = s + I.skyLight(h.p, h.kind == Hit::BLADE ? V3(0, 0, 1) : m.n, r);
                                s = s * (1.f / float(sr));
                                a = m.alb;
                                if (h.kind == Hit::BLADE) a = a * h.depthK;
                            }
                            sl = sl * keep;
                            col = I.haze(col, d, h.t);
                            a = a * keep;
                        }
                    }
                    const float lim = lum(col);                  // one sparkle must not own a pixel
                    if (lim > 6.f) col = col * (6.f / lim);
                    if (p.drone) {
                        const float ro = I.rotors(eye, d, hit ? h.t : 1e9f);
                        if (ro > 0) { col = mix(col, V3(0.30f, 0.31f, 0.33f), ro); a = a * (1.f - ro); sl = sl * (1.f - ro); }
                    }
                    const float l2 = lum(sl);
                    if (l2 > 6.f) sl = sl * (6.f / l2);
                    D = D + col; L = L + sl; A = A + a; S = S + s; N = N + n; Z += std::min(z, 4000.f);
                }
                const float q = 1.f / float(spp);
                direct.at<cv::Vec3f>(v, u) = cv::Vec3f(D.x * q, D.y * q, D.z * q);
                lit.at<cv::Vec3f>(v, u) = cv::Vec3f(L.x * q, L.y * q, L.z * q);
                seen.at<float>(v, u) = Qn > 0 ? Q / Qn : 1.f;
                alb.at<cv::Vec3f>(v, u) = cv::Vec3f(A.x * q, A.y * q, A.z * q);
                amb.at<cv::Vec3f>(v, u) = cv::Vec3f(S.x * q, S.y * q, S.z * q);
                N = norm(N);
                guide.at<cv::Vec4f>(v, u) = cv::Vec4f(N.x, N.y, N.z, Z * q);
            }
    });

    // SMOOTHED: a few rays a pixel is noise; neighbours on the same surface
    // (same depth, same facing) share theirs. The sky's light in three widening
    // passes, the sun's edge in two small ones -- neither touches a texture.
    auto share = [&](cv::Mat& m, int ch, int step, float power) {
        cv::Mat out(m.size(), m.type());
        cv::parallel_for_(cv::Range(0, H), [&](const cv::Range& rows) {
            static const float K[3] = {0.375f, 0.25f, 0.0625f};
            for (int v = rows.start; v < rows.end; ++v)
                for (int u = 0; u < W; ++u) {
                    const cv::Vec4f g = guide.at<cv::Vec4f>(v, u);
                    float s[3] = {0, 0, 0}, q = 0;
                    const float iz = 1.f / (0.02f * g[3] + 0.05f);
                    for (int j = -2; j <= 2; ++j)
                        for (int i = -2; i <= 2; ++i) {
                            const int y = v + j * step, x = u + i * step;
                            if (x < 0 || y < 0 || x >= W || y >= H) continue;
                            const cv::Vec4f& o = guide.at<cv::Vec4f>(y, x);
                            float nd = std::max(0.f, g[0] * o[0] + g[1] * o[1] + g[2] * o[2]);
                            nd *= nd; nd *= nd;
                            const float dz = std::fabs(o[3] - g[3]) * iz * power;
                            const float k = K[std::abs(i)] * K[std::abs(j)] * nd / (1.f + dz * dz * dz * dz);
                            const float* f = m.ptr<float>(y) + x * ch;
                            for (int e = 0; e < ch; ++e) s[e] += k * f[e];
                            q += k;
                        }
                    float* r = out.ptr<float>(v) + u * ch;
                    const float* own = m.ptr<float>(v) + u * ch;
                    for (int e = 0; e < ch; ++e) r[e] = q > 1e-6f ? s[e] / q : own[e];
                }
        });
        m = out;
    };
    for (int step = 1; step <= 4; step *= 2) share(amb, 3, step, 1.f);
    for (int step = 1; step <= 2; step *= 2) share(seen, 1, step, 1.f);
    cv::Mat pic(H, W, CV_32FC3);
    for (int v = 0; v < H; ++v)
        for (int u = 0; u < W; ++u)
            pic.at<cv::Vec3f>(v, u) = direct.at<cv::Vec3f>(v, u) + lit.at<cv::Vec3f>(v, u) * seen.at<float>(v, u) +
                                      alb.at<cv::Vec3f>(v, u).mul(amb.at<cv::Vec3f>(v, u));
    return I.develop(pic);
}

}  // namespace kfilm
