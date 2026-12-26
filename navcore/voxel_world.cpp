#include "voxel_world.hpp"

#include <chrono>
#include <climits>
#include <functional>
#include <cstdint>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <thread>
#include <utility>   // std::move -- transitive on libstdc++, not guaranteed

namespace sim {

static int g_layout = -1;     // VoxelWorld::forceLayout
void VoxelWorld::forceLayout(int mode) { g_layout = mode; }

static inline int popcount8(uint8_t b) {
    static const uint8_t T[16] = {0,1,1,2,1,2,2,3,1,2,2,3,2,3,3,4};
    return T[b & 0x0F] + T[b >> 4];
}

void VoxelWorld::init(float cell, float ox, float oy, float oz,
                      int nx, int ny, int nz) {
    cell_ = cell; ox_ = ox; oy_ = oy; oz_ = oz;
    nx_ = nx; ny_ = ny; nz_ = nz;
    const size_t n = size_t(nx) * ny * nz;
    sparse_ = g_layout == 1 || (g_layout != 0 && n > DENSE_MAX);
    matsOn_ = false;
    mat_.clear();
    if (!sparse_) {
        bits_.assign((n + 7) / 8, 0);
        tex_.assign(n, 0);
        table_.clear(); bricks_.clear();
        nbx_ = nby_ = nbz_ = 0;
        return;
    }
    bits_.clear(); bits_.shrink_to_fit(); tex_.clear(); tex_.shrink_to_fit();
    nbx_ = (nx + BRICK - 1) >> BRICK_LOG;
    nby_ = (ny + BRICK - 1) >> BRICK_LOG;
    nbz_ = (nz + BRICK - 1) >> BRICK_LOG;
    table_.assign(size_t(nbx_) * nby_ * nbz_, -1);   // all air
    bricks_.clear();
    bricks_.shrink_to_fit();
    matsOn_ = false;
}

void VoxelWorld::enableMaterials() {
    matsOn_ = true;
    if (!sparse_) { mat_.assign(tex_.size(), 0); return; }
    // As the dense layout did: every cell's material starts at none.
    const uint32_t keep = ~(0xFFu << 9);
    for (int32_t& v : table_)
        if (v < -1) v = -int32_t(uint32_t(-(v + 1)) & keep) - 1;
    for (Brick& b : bricks_)
        for (uint32_t& e : b.pal) e &= keep;
}

void VoxelWorld::write(int x, int y, int z, uint32_t e) {
    int32_t& slot = table_[bidx(x >> BRICK_LOG, y >> BRICK_LOG, z >> BRICK_LOG)];
    if (slot < 0) {
        const uint32_t u = uint32_t(-(slot + 1));
        if (u == e) return;                       // the brick is already all this
        Brick nb;
        nb.pal.push_back(u);
        nb.refresh();
        slot = int32_t(bricks_.size());
        bricks_.push_back(std::move(nb));
    }
    Brick& b = bricks_[size_t(slot)];
    unsigned i = 0;
    while (i < b.pal.size() && b.pal[i] != e) ++i;
    if (i == b.pal.size() && b.pal.size() >= size_t(BRICK_CELLS)) {
        // A palette as long as the brick has cells holds states no cell uses
        // any more (cells rewritten many times): drop them before adding one.
        std::vector<char> used(b.pal.size(), 0);
        for (unsigned c = 0; c < unsigned(BRICK_CELLS); ++c) {
            const unsigned pos = c * b.bits;
            used[size_t((b.data[pos >> 6] >> (pos & 63)) & ((uint64_t(1) << b.bits) - 1))] = 1;
        }
        std::vector<uint32_t> remap(b.pal.size(), 0), pal;
        for (size_t k = 0; k < b.pal.size(); ++k)
            if (used[k]) { remap[k] = uint32_t(pal.size()); pal.push_back(b.pal[k]); }
        for (unsigned c = 0; c < unsigned(BRICK_CELLS); ++c) {
            const unsigned pos = c * b.bits;
            const uint64_t m = ((uint64_t(1) << b.bits) - 1) << (pos & 63);
            const uint64_t old = (b.data[pos >> 6] & m) >> (pos & 63);
            b.data[pos >> 6] = (b.data[pos >> 6] & ~m) | (uint64_t(remap[size_t(old)]) << (pos & 63));
        }
        b.pal.swap(pal);
        b.refresh();
        i = 0;
        while (i < b.pal.size() && b.pal[i] != e) ++i;
    }
    if (i == b.pal.size()) {
        b.pal.push_back(e);
        // Wider indices when the palette outgrows them: 0, 1, 2, 4, 8, 16 bits.
        if (b.pal.size() > (size_t(1) << b.bits)) {
            uint8_t nbits = b.bits == 0 ? 1 : uint8_t(b.bits * 2);
            while (b.pal.size() > (size_t(1) << nbits)) nbits = uint8_t(nbits * 2);
            std::vector<uint64_t> nd(size_t(BRICK_CELLS) * nbits / 64, 0);
            for (unsigned c = 0; c < unsigned(BRICK_CELLS); ++c) {
                uint64_t idx = 0;
                if (b.bits) {
                    const unsigned pos = c * b.bits;
                    idx = (b.data[pos >> 6] >> (pos & 63)) & ((uint64_t(1) << b.bits) - 1);
                }
                const unsigned np = c * nbits;
                nd[np >> 6] |= idx << (np & 63);
            }
            b.data.swap(nd);
            b.bits = nbits;
        }
        b.refresh();
    }
    if (b.bits == 0) return;                      // one entry, and it is this one
    const unsigned pos = local(x, y, z) << b.lb;
    const uint64_t mask = ((uint64_t(1) << b.bits) - 1) << (pos & 63);
    b.data[pos >> 6] = (b.data[pos >> 6] & ~mask) | (uint64_t(i) << (pos & 63));
}

// One brick, in place: the palette cut to the entries its cells use, the
// indices as narrow as that allows. True if it is then all one entry.
static bool compactBrick(std::vector<uint32_t>& palIn, std::vector<uint64_t>& dataIn, uint8_t& bitsIn, int cells) {
    std::vector<uint32_t> count(palIn.size(), 0);
    if (bitsIn == 0) count[0] = uint32_t(cells);
    else
        for (unsigned c = 0; c < unsigned(cells); ++c) {
            const unsigned pos = c * bitsIn;
            ++count[size_t((dataIn[pos >> 6] >> (pos & 63)) & ((uint64_t(1) << bitsIn) - 1))];
        }
    std::vector<uint32_t> remap(palIn.size(), 0), pal;
    for (size_t k = 0; k < palIn.size(); ++k)
        if (count[k]) { remap[k] = uint32_t(pal.size()); pal.push_back(palIn[k]); }
    if (pal.size() == 1) { palIn.assign(1, pal[0]); std::vector<uint64_t>().swap(dataIn); bitsIn = 0; return true; }
    uint8_t nbits = 1;
    while (pal.size() > (size_t(1) << nbits)) nbits = uint8_t(nbits * 2);
    if (nbits == bitsIn && pal.size() == palIn.size()) return false;      // already as small as it gets
    std::vector<uint64_t> nd(size_t(cells) * nbits / 64, 0);
    for (unsigned c = 0; c < unsigned(cells); ++c) {
        uint64_t old = 0;
        if (bitsIn) {
            const unsigned pos = c * bitsIn;
            old = (dataIn[pos >> 6] >> (pos & 63)) & ((uint64_t(1) << bitsIn) - 1);
        }
        const unsigned np = c * nbits;
        nd[np >> 6] |= uint64_t(remap[size_t(old)]) << (np & 63);
    }
    palIn.swap(pal);
    dataIn.swap(nd);
    bitsIn = nbits;
    return false;
}

void VoxelWorld::compact() {
    if (!sparse_) return;
    // Which bricks the table still uses (a brick a whole-brick fill replaced is not).
    std::vector<char> used(bricks_.size(), 0);
    for (int32_t v : table_) if (v >= 0) used[size_t(v)] = 1;
    // Every brick in place, on every core: no second copy of the world.
    std::vector<char> uniform(bricks_.size(), 0);
    const size_t nb = bricks_.size();
    const unsigned nt = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
    std::vector<std::thread> th;
    for (unsigned t = 0; t < nt; ++t)
        th.emplace_back([&, t]() {
            for (size_t k = t; k < nb; k += nt) {
                Brick& b = bricks_[k];
                if (!used[k]) {           // unreferenced: its memory back
                    std::vector<uint32_t>().swap(b.pal);
                    std::vector<uint64_t>().swap(b.data);
                    b.bits = 0;
                    continue;
                }
                uniform[k] = compactBrick(b.pal, b.data, b.bits, BRICK_CELLS) ? 1 : 0;
                b.refresh();
            }
        });
    for (auto& x : th) x.join();
    for (int32_t& v : table_) {
        if (v < 0 || !uniform[size_t(v)]) continue;
        Brick& b = bricks_[size_t(v)];
        const uint32_t e = b.pal[0];
        std::vector<uint32_t>().swap(b.pal);
        b.refresh();
        v = -int32_t(e) - 1;
    }
}

void VoxelWorld::fillBox(int x0, int y0, int z0, int x1, int y1, int z1, bool v, float t, uint8_t m) {
    x0 = std::max(x0, 0); y0 = std::max(y0, 0); z0 = std::max(z0, 0);
    x1 = std::min(x1, nx_ - 1); y1 = std::min(y1, ny_ - 1); z1 = std::min(z1, nz_ - 1);
    if (x1 < x0 || y1 < y0 || z1 < z0) return;
    if (!sparse_) {
        for (int z = z0; z <= z1; ++z)
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x) setCell(x, y, z, v, t, m);
        return;
    }
    const uint32_t e = (v ? 1u : 0u) | (uint32_t(uint8_t(t * 255.f + 0.5f)) << 1) | (uint32_t(matsOn_ ? m : 0) << 9);
    for (int bz = z0 >> BRICK_LOG; bz <= z1 >> BRICK_LOG; ++bz)
        for (int by = y0 >> BRICK_LOG; by <= y1 >> BRICK_LOG; ++by)
            for (int bx = x0 >> BRICK_LOG; bx <= x1 >> BRICK_LOG; ++bx) {
                const int cx0 = std::max(x0, bx * BRICK), cx1 = std::min(x1, bx * BRICK + BRICK - 1);
                const int cy0 = std::max(y0, by * BRICK), cy1 = std::min(y1, by * BRICK + BRICK - 1);
                const int cz0 = std::max(z0, bz * BRICK), cz1 = std::min(z1, bz * BRICK + BRICK - 1);
                if (cx0 == bx * BRICK && cx1 == bx * BRICK + BRICK - 1 && cy0 == by * BRICK &&
                    cy1 == by * BRICK + BRICK - 1 && cz0 == bz * BRICK && cz1 == bz * BRICK + BRICK - 1) {
                    // The whole brick: one entry (its old cells, if any, are gone).
                    table_[bidx(bx, by, bz)] = -int32_t(e) - 1;
                    continue;
                }
                for (int z = cz0; z <= cz1; ++z)
                    for (int y = cy0; y <= cy1; ++y)
                        for (int x = cx0; x <= cx1; ++x) write(x, y, z, e);
            }
}

bool VoxelWorld::copyBrickFrom(const VoxelWorld& src, int sbx, int sby, int sbz, int dbx, int dby, int dbz) {
    if (!sparse_ || !src.sparse_ || matsOn_ != src.matsOn_ || cell_ != src.cell_) return false;
    if (sbx < 0 || sby < 0 || sbz < 0 || sbx >= src.nbx_ || sby >= src.nby_ || sbz >= src.nbz_) return false;
    if (dbx < 0 || dby < 0 || dbz < 0 || dbx >= nbx_ || dby >= nby_ || dbz >= nbz_) return false;
    // A partial brick at either grid's far edge would carry cells past it.
    if ((sbx + 1) * BRICK > src.nx_ || (sby + 1) * BRICK > src.ny_ || (sbz + 1) * BRICK > src.nz_ ||
        (dbx + 1) * BRICK > nx_ || (dby + 1) * BRICK > ny_ || (dbz + 1) * BRICK > nz_)
        return false;
    const int32_t v = src.table_[src.bidx(sbx, sby, sbz)];
    int32_t& slot = table_[bidx(dbx, dby, dbz)];
    if (v < 0) { slot = v; return true; }
    slot = int32_t(bricks_.size());
    bricks_.push_back(src.bricks_[size_t(v)]);
    return true;
}

size_t VoxelWorld::memoryBytes() const {
    if (!sparse_) return bits_.size() + tex_.size() + mat_.size();
    size_t n = table_.size() * sizeof(int32_t) + bricks_.size() * sizeof(Brick);
    for (const Brick& b : bricks_) n += b.pal.capacity() * sizeof(uint32_t) + b.data.capacity() * sizeof(uint64_t);
    return n;
}

namespace {
const char kWorldMagic[8] = {'K', 'V', 'W', 'O', 'R', 'L', 'D', '1'};
template <class T> void put(std::ofstream& f, const T& v) { f.write(reinterpret_cast<const char*>(&v), sizeof v); }
template <class T> bool get(std::ifstream& f, T& v) { return bool(f.read(reinterpret_cast<char*>(&v), sizeof v)); }
template <class T> void putVec(std::ofstream& f, const std::vector<T>& v) {
    const uint64_t n = v.size();
    put(f, n);
    if (n) f.write(reinterpret_cast<const char*>(v.data()), std::streamsize(n * sizeof(T)));
}
template <class T> bool getVec(std::ifstream& f, std::vector<T>& v, uint64_t cap) {
    uint64_t n = 0;
    if (!get(f, n) || n > cap) return false;
    v.resize(size_t(n));
    return n == 0 || bool(f.read(reinterpret_cast<char*>(v.data()), std::streamsize(n * sizeof(T))));
}
}  // namespace

bool VoxelWorld::save(const std::string& path, const std::string& stamp) const {
    // Unique per writer: two runs building the same world at once each write
    // their own, and the last rename wins whole.
    const std::string tmp = path + ".part" +
                            std::to_string(std::hash<std::thread::id>()(std::this_thread::get_id()) ^
                                           uint64_t(std::chrono::steady_clock::now().time_since_epoch().count()));
    {
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        f.write(kWorldMagic, 8);
        putVec(f, std::vector<char>(stamp.begin(), stamp.end()));
        put(f, cell_); put(f, ox_); put(f, oy_); put(f, oz_);
        put(f, nx_); put(f, ny_); put(f, nz_); put(f, nbx_); put(f, nby_); put(f, nbz_);
        const uint8_t flags = uint8_t((matsOn_ ? 1 : 0) | (sparse_ ? 2 : 0));
        put(f, flags);
        putVec(f, table_);
        const uint64_t nb = bricks_.size();
        put(f, nb);
        for (const Brick& b : bricks_) {
            put(f, b.bits);
            putVec(f, b.pal);
            putVec(f, b.data);
        }
        putVec(f, bits_); putVec(f, tex_); putVec(f, mat_);
        if (!f) return false;
    }
    // Into place only when whole: a run killed mid-write leaves no half world.
    std::remove(path.c_str());
    return std::rename(tmp.c_str(), path.c_str()) == 0;
}

bool VoxelWorld::load(const std::string& path, const std::string& stamp) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    char mg[8];
    if (!f.read(mg, 8) || std::string(mg, 8) != std::string(kWorldMagic, 8)) return false;
    std::vector<char> st;
    if (!getVec(f, st, 1 << 16) || std::string(st.begin(), st.end()) != stamp) return false;
    VoxelWorld w;
    uint8_t flags = 0;
    if (!get(f, w.cell_) || !get(f, w.ox_) || !get(f, w.oy_) || !get(f, w.oz_) || !get(f, w.nx_) || !get(f, w.ny_) ||
        !get(f, w.nz_) || !get(f, w.nbx_) || !get(f, w.nby_) || !get(f, w.nbz_) || !get(f, flags))
        return false;
    w.matsOn_ = flags & 1;
    w.sparse_ = (flags & 2) != 0;
    const uint64_t big = uint64_t(1) << 34;
    if (!getVec(f, w.table_, big)) return false;
    uint64_t nb = 0;
    if (!get(f, nb) || nb > big) return false;
    w.bricks_.resize(size_t(nb));
    for (Brick& b : w.bricks_) {
        if (!get(f, b.bits) || !getVec(f, b.pal, 1 << 16) || !getVec(f, b.data, 1 << 16)) return false;
        b.refresh();
    }
    if (!getVec(f, w.bits_, big) || !getVec(f, w.tex_, big) || !getVec(f, w.mat_, big)) return false;
    *this = std::move(w);
    return true;
}

size_t VoxelWorld::solidCount() const {
    size_t c = 0;
    if (!sparse_) {
        for (uint8_t b : bits_) c += size_t(popcount8(b));
        return c;
    }
    for (int bz = 0; bz < nbz_; ++bz)
        for (int by = 0; by < nby_; ++by)
            for (int bx = 0; bx < nbx_; ++bx) {
                const int32_t v = table_[bidx(bx, by, bz)];
                if (v == -1) continue;
                const int x1 = std::min(nx_, (bx + 1) * BRICK), y1 = std::min(ny_, (by + 1) * BRICK),
                          z1 = std::min(nz_, (bz + 1) * BRICK);
                for (int z = bz * BRICK; z < z1; ++z)
                    for (int y = by * BRICK; y < y1; ++y)
                        for (int x = bx * BRICK; x < x1; ++x) c += entry(x, y, z) & 1u;
            }
    return c;
}

void VoxelWorld::exportDense(std::vector<uint8_t>& bits, std::vector<uint8_t>& tex) const {
    if (!sparse_) { bits = bits_; tex = tex_; return; }
    const size_t n = size_t(nx_) * ny_ * nz_;
    bits.assign((n + 7) / 8, 0);
    tex.assign(n, 0);
    for (int z = 0; z < nz_; ++z)
        for (int y = 0; y < ny_; ++y)
            for (int x = 0; x < nx_; ++x) {
                const uint32_t e = entry(x, y, z);
                if (!e) continue;
                const size_t i = (size_t(z) * ny_ + y) * nx_ + x;
                if (e & 1u) bits[i >> 3] |= uint8_t(1u << (i & 7));
                tex[i] = uint8_t((e >> 1) & 0xFFu);
            }
}

bool VoxelWorld::sameAs(const VoxelWorld& o) const {
    if (nx_ != o.nx_ || ny_ != o.ny_ || nz_ != o.nz_ || cell_ != o.cell_ || ox_ != o.ox_ || oy_ != o.oy_ ||
        oz_ != o.oz_ || matsOn_ != o.matsOn_)
        return false;
    for (int z = 0; z < nz_; ++z)
        for (int y = 0; y < ny_; ++y)
            for (int x = 0; x < nx_; ++x)
                if (anyEntry(x, y, z) != o.anyEntry(x, y, z)) return false;
    return true;
}

// THE DENSE WALK, unchanged: solid() and texAt() on the dense layout.
float VoxelWorld::raycast(float px, float py, float pz,
                          float dx, float dy, float dz,
                          float maxRange, float* hitTex) const {
    if (sparse_) return raycastSparse(px, py, pz, dx, dy, dz, maxRange, hitTex);
    float len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-9f) return maxRange;
    dx /= len; dy /= len; dz /= len;

    int x, y, z;
    worldToCell(px, py, pz, x, y, z);

    const int sx = dx > 0 ? 1 : (dx < 0 ? -1 : 0);
    const int sy = dy > 0 ? 1 : (dy < 0 ? -1 : 0);
    const int sz = dz > 0 ? 1 : (dz < 0 ? -1 : 0);

    const float INF = 1e30f;
    // Distance along the ray to the next boundary crossing on each axis.
    auto firstT = [&](float p, float o, int c, int s, float d) -> float {
        if (s == 0) return INF;
        float bound = o + (c + (s > 0 ? 1 : 0)) * cell_;
        return (bound - p) / d;
    };
    float tMaxX = firstT(px, ox_, x, sx, dx);
    float tMaxY = firstT(py, oy_, y, sy, dy);
    float tMaxZ = firstT(pz, oz_, z, sz, dz);
    const float tDeltaX = sx ? cell_ / std::fabs(dx) : INF;
    const float tDeltaY = sy ? cell_ / std::fabs(dy) : INF;
    const float tDeltaZ = sz ? cell_ / std::fabs(dz) : INF;

    float t = 0.f;
    // A ray that starts outside the grid still has to be able to enter it, so
    // we march regardless of inBounds and only bail when we can no longer
    // re-enter (i.e. we have passed the far side on some axis).
    for (int guard = 0; guard < 100000; ++guard) {
        if (inBounds(x, y, z)) {
            const size_t i = idx(x, y, z);
            if ((bits_[i >> 3] >> (i & 7)) & 1u) {
                if (hitTex) *hitTex = tex_[i] / 255.f;
                return t;
            }
        }
        if (t > maxRange) break;
        // Cheap escape: once outside and moving further out on that axis, done.
        if ((x < 0 && sx <= 0) || (x >= nx_ && sx >= 0) ||
            (y < 0 && sy <= 0) || (y >= ny_ && sy >= 0) ||
            (z < 0 && sz <= 0) || (z >= nz_ && sz >= 0)) break;

        if (tMaxX < tMaxY && tMaxX < tMaxZ)      { t = tMaxX; x += sx; tMaxX += tDeltaX; }
        else if (tMaxY < tMaxZ)                  { t = tMaxY; y += sy; tMaxY += tDeltaY; }
        else                                     { t = tMaxZ; z += sz; tMaxZ += tDeltaZ; }
    }
    return maxRange;
}

bool VoxelWorld::fastRays() {
    static const bool on = [] { const char* e = std::getenv("KESTREL_FAST_RAYS"); return e && e[0] == '1'; }();
    return on;
}

float VoxelWorld::raycastSparse(float px, float py, float pz,
                          float dx, float dy, float dz,
                          float maxRange, float* hitTex) const {
    float len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-9f) return maxRange;
    dx /= len; dy /= len; dz /= len;

    int x, y, z;
    worldToCell(px, py, pz, x, y, z);

    const int sx = dx > 0 ? 1 : (dx < 0 ? -1 : 0);
    const int sy = dy > 0 ? 1 : (dy < 0 ? -1 : 0);
    const int sz = dz > 0 ? 1 : (dz < 0 ? -1 : 0);

    const float INF = 1e30f;
    // Distance along the ray to the next boundary crossing on each axis.
    auto firstT = [&](float p, float o, int c, int s, float d) -> float {
        if (s == 0) return INF;
        float bound = o + (c + (s > 0 ? 1 : 0)) * cell_;
        return (bound - p) / d;
    };
    float tMaxX = firstT(px, ox_, x, sx, dx);
    float tMaxY = firstT(py, oy_, y, sy, dy);
    float tMaxZ = firstT(pz, oz_, z, sz, dz);
    const float tDeltaX = sx ? cell_ / std::fabs(dx) : INF;
    const float tDeltaY = sy ? cell_ / std::fabs(dy) : INF;
    const float tDeltaZ = sz ? cell_ / std::fabs(dz) : INF;

    float t = 0.f;
    // A ray that starts outside the grid still has to be able to enter it, so
    // we march regardless of inBounds and only bail when we can no longer
    // re-enter (i.e. we have passed the far side on some axis).
    // THE BRICK THE RAY IS IN, looked up once per brick rather than per cell:
    // an all-air brick costs nothing, a whole brick of one thing costs one
    // compare, a mixed one an index read. The steps and their arithmetic are
    // exactly the dense walk's, so the answer is too.
    const bool fast = fastRays();
    int cbx = INT32_MIN, cby = INT32_MIN, cbz = INT32_MIN;
    int32_t cv = -1;
    const Brick* cb = nullptr;
    for (int guard = 0; guard < 100000; ++guard) {
        if (inBounds(x, y, z)) {
            const int bx = x >> BRICK_LOG, by = y >> BRICK_LOG, bz = z >> BRICK_LOG;
            if (bx != cbx || by != cby || bz != cbz) {
                cbx = bx; cby = by; cbz = bz;
                cv = table_[bidx(bx, by, bz)];
                cb = cv >= 0 ? &bricks_[size_t(cv)] : nullptr;
            }
            if (cv == -1) {
                // AN ALL-AIR BRICK: the same steps, the same arithmetic in the
                // same order -- so the same t to the bit -- in a loop that only
                // asks whether the ray has left the brick (or passed
                // maxRange), not the bounds, the brick and the table each step.
                const int x0 = bx << BRICK_LOG, y0 = by << BRICK_LOG, z0 = bz << BRICK_LOG;
                const int x1 = x0 + BRICK - 1, y1 = y0 + BRICK - 1, z1 = z0 + BRICK - 1;
                if (fast) {
                    // ACROSS IT IN ONE STEP (fastRays): the crossing worked out, not
                    // walked. The same cells; t off in its last bits.
                    const int nx = sx > 0 ? x1 - x + 1 : sx < 0 ? x - x0 + 1 : 0;
                    const int ny = sy > 0 ? y1 - y + 1 : sy < 0 ? y - y0 + 1 : 0;
                    const int nz = sz > 0 ? z1 - z + 1 : sz < 0 ? z - z0 + 1 : 0;
                    const float ex = sx ? tMaxX + float(nx - 1) * tDeltaX : INF;
                    const float ey = sy ? tMaxY + float(ny - 1) * tDeltaY : INF;
                    const float ez = sz ? tMaxZ + float(nz - 1) * tDeltaZ : INF;
                    const auto on = [](float te, float& tm, float td, int& c, int s, int n) {
                        if (!s || tm >= te) return;
                        const int k = std::min(n - 1, int((te - tm) / td) + 1);
                        c += s * k; tm += float(k) * td;
                    };
                    if (ex < ey && ex < ez) {
                        t = ex; x += sx * nx; tMaxX += float(nx) * tDeltaX;
                        on(ex, tMaxY, tDeltaY, y, sy, ny); on(ex, tMaxZ, tDeltaZ, z, sz, nz);
                    } else if (ey < ez) {
                        t = ey; y += sy * ny; tMaxY += float(ny) * tDeltaY;
                        on(ey, tMaxX, tDeltaX, x, sx, nx); on(ey, tMaxZ, tDeltaZ, z, sz, nz);
                    } else {
                        t = ez; z += sz * nz; tMaxZ += float(nz) * tDeltaZ;
                        on(ez, tMaxX, tDeltaX, x, sx, nx); on(ez, tMaxY, tDeltaY, y, sy, ny);
                    }
                    if (t > maxRange) return maxRange;
                    continue;
                }
                for (;;) {
                    if (t > maxRange) return maxRange;
                    if (tMaxX < tMaxY && tMaxX < tMaxZ)      { t = tMaxX; x += sx; tMaxX += tDeltaX; }
                    else if (tMaxY < tMaxZ)                  { t = tMaxY; y += sy; tMaxY += tDeltaY; }
                    else                                     { t = tMaxZ; z += sz; tMaxZ += tDeltaZ; }
                    if (x < x0 || x > x1 || y < y0 || y > y1 || z < z0 || z > z1) break;
                }
                continue;
            }
            {
                uint32_t e = 0;
                if (!cb) e = uint32_t(-(cv + 1));
                else if (cb->bits == 0) e = cb->pal[0];
                else {
                    const unsigned pos = local(x, y, z) << cb->lb;
                    const unsigned k = unsigned((cb->data[pos >> 6] >> (pos & 63)) & ((uint64_t(1) << cb->bits) - 1));
                    // The palette is read only on a hit (or past 64 entries).
                    if (k < 64 ? ((cb->solidPal >> k) & 1u) : (cb->pal[k] & 1u)) e = cb->pal[k];
                }
                if (e & 1u) {
                    if (hitTex) *hitTex = float((e >> 1) & 0xFFu) / 255.f;
                    return t;
                }
            }
        }
        if (t > maxRange) break;
        // Cheap escape: once outside and moving further out on that axis, done.
        if ((x < 0 && sx <= 0) || (x >= nx_ && sx >= 0) ||
            (y < 0 && sy <= 0) || (y >= ny_ && sy >= 0) ||
            (z < 0 && sz <= 0) || (z >= nz_ && sz >= 0)) break;

        if (tMaxX < tMaxY && tMaxX < tMaxZ)      { t = tMaxX; x += sx; tMaxX += tDeltaX; }
        else if (tMaxY < tMaxZ)                  { t = tMaxY; y += sy; tMaxY += tDeltaY; }
        else                                     { t = tMaxZ; z += sz; tMaxZ += tDeltaZ; }
    }
    return maxRange;
}

// --- helpers ---------------------------------------------------------------

static void fillBox(VoxelWorld& w, float x0, float y0, float z0,
                    float x1, float y1, float z1, float tex) {
    int a0, b0, c0, a1, b1, c1;
    w.worldToCell(x0, y0, z0, a0, b0, c0);
    w.worldToCell(x1, y1, z1, a1, b1, c1);
    for (int z = c0; z <= c1; ++z)
        for (int y = b0; y <= b1; ++y)
            for (int x = a0; x <= a1; ++x) {
                w.set(x, y, z, true);
                w.setTex(x, y, z, tex);
            }
}

static void fillCylinder(VoxelWorld& w, float cx, float cy, float z0, float z1,
                         float radius, float tex) {
    int a0, b0, c0, a1, b1, c1;
    w.worldToCell(cx - radius, cy - radius, z0, a0, b0, c0);
    w.worldToCell(cx + radius, cy + radius, z1, a1, b1, c1);
    for (int z = c0; z <= c1; ++z)
        for (int y = b0; y <= b1; ++y)
            for (int x = a0; x <= a1; ++x) {
                float wx, wy, wz;
                w.cellCentre(x, y, z, wx, wy, wz);
                float dx = wx - cx, dy = wy - cy;
                if (dx * dx + dy * dy <= radius * radius) {
                    w.set(x, y, z, true);
                    w.setTex(x, y, z, tex);
                }
            }
}

// --- city ------------------------------------------------------------------

void genCity(VoxelWorld& w, const CityParams& p) {
    const int n = int(p.sizeM / p.cell);
    const int nz = int((p.hMax + 6.f) / p.cell);
    w.init(p.cell, 0, 0, 0, n, n, nz);
    std::mt19937 rng(p.seed);
    std::uniform_real_distribution<float> u01(0.f, 1.f);

    // Ground. Asphalt and pavement are moderately textured -- not the failure
    // case, but not rich either.
    fillBox(w, 0, 0, 0, p.sizeM, p.sizeM, p.cell * 0.99f, 0.45f);

    const float pitch = p.blockM + p.streetM;
    for (float by = p.streetM; by + p.blockM < p.sizeM; by += pitch) {
        for (float bx = p.streetM; bx + p.blockM < p.sizeM; bx += pitch) {
            // Split a block into 1-4 buildings with setbacks, so facades are not
            // one continuous plane -- corners and re-entrant angles are where a
            // planner actually has to make decisions.
            int split = 1 + int(u01(rng) * 3.99f);
            float sub = p.blockM / split;
            for (int j = 0; j < split; ++j) {
                for (int i = 0; i < split; ++i) {
                    if (u01(rng) < 0.15f) continue;          // courtyard / gap
                    float inset = 1.f + u01(rng) * 3.f;
                    float h = p.hMin + u01(rng) * (p.hMax - p.hMin);
                    // Glass curtain walls are the stereo killer: a large, flat,
                    // specular, essentially untextured facade. Give a fraction
                    // of buildings near-zero texture so the mapper has to cope.
                    float tex = (u01(rng) < p.glassFrac) ? 0.04f
                                                         : 0.55f + u01(rng) * 0.4f;
                    float x0 = bx + i * sub + inset, y0 = by + j * sub + inset;
                    float x1 = bx + (i + 1) * sub - inset, y1 = by + (j + 1) * sub - inset;
                    if (x1 - x0 < 2.f || y1 - y0 < 2.f) continue;
                    fillBox(w, x0, y0, 0, x1, y1, h, tex);
                }
            }
        }
    }
    // Street furniture: lamp posts. Thin vertical obstacles are the documented
    // hard case for stereo avoidance (sub-pixel at range), so the world must
    // contain them or the test is too easy.
    int posts = int(p.sizeM * p.sizeM / 900.f);
    for (int i = 0; i < posts; ++i) {
        float x = u01(rng) * p.sizeM, y = u01(rng) * p.sizeM;
        fillCylinder(w, x, y, 0, 5.f + u01(rng) * 3.f, 0.09f, 0.6f);
    }
}

// --- forest ----------------------------------------------------------------

// Distance from a point to a polyline, in the horizontal plane. Used to keep
// stems off a trail; a per-segment test rather than a per-vertex one, because
// with 24 vertices over 200 m the vertices are 8 m apart and a vertex-only test
// would leave trees standing in the middle of every straight section.
static float distToPolyline(const Trail& t, float x, float y) {
    float best = 1e30f;
    for (size_t i = 0; i + 1 < t.size(); ++i) {
        float ax = t[i][0], ay = t[i][1], bx = t[i + 1][0], by = t[i + 1][1];
        float vx = bx - ax, vy = by - ay;
        float len2 = vx * vx + vy * vy;
        float s = len2 > 1e-9f ? ((x - ax) * vx + (y - ay) * vy) / len2 : 0.f;
        s = std::max(0.f, std::min(1.f, s));
        float dx = x - (ax + s * vx), dy = y - (ay + s * vy);
        best = std::min(best, std::sqrt(dx * dx + dy * dy));
    }
    return best;
}

void genForest(VoxelWorld& w, const ForestParams& p, std::vector<Trail>* trailsOut) {
    const int n = int(p.sizeM / p.cell);
    const int nz = int((p.topM + 4.f) / p.cell);
    w.init(p.cell, 0, 0, 0, n, n, nz);
    std::mt19937 rng(p.seed);
    std::uniform_real_distribution<float> u01(0.f, 1.f);
    std::normal_distribution<float> gauss(0.f, 1.f);

    // Undulating ground rather than a plane: a flat floor lets a planner cheat
    // by holding one altitude, and hides the "is the ground carved as free
    // space" failure entirely.
    const int gn = n;
    std::vector<float> gz(size_t(gn) * gn);
    for (int y = 0; y < gn; ++y)
        for (int x = 0; x < gn; ++x) {
            float fx = x * p.cell / p.sizeM, fy = y * p.cell / p.sizeM;
            gz[size_t(y) * gn + x] =
                1.2f * std::sin(fx * 6.28f * 1.5f) * std::cos(fy * 6.28f * 1.1f)
              + 0.5f * std::sin(fx * 6.28f * 4.3f + 1.7f);
        }
    for (int y = 0; y < gn; ++y)
        for (int x = 0; x < gn; ++x) {
            float wx, wy, wz;
            w.cellCentre(x, y, 0, wx, wy, wz);
            float top = gz[size_t(y) * gn + x] + 2.0f;
            int zt; int dx, dy;
            w.worldToCell(wx, wy, top, dx, dy, zt);
            // Forest floor: litter, moss, roots. Genuinely well textured.
            for (int z = 0; z <= zt; ++z) { w.set(x, y, z, true); w.setTex(x, y, z, 0.7f); }
        }

    // --- trails -------------------------------------------------------------
    // Generated BEFORE the stems, because a trail is a place where trees were
    // never allowed to grow, not a place where they were cut down afterwards --
    // and doing it by rejection keeps the stem count honest per hectare in the
    // parts of the plot that actually have stems.
    //
    // Each trail runs corner-ish to corner-ish with a two-harmonic lateral
    // meander. Two harmonics rather than one because a single sine is a shape
    // no planner has to think about: it is locally straight everywhere. The
    // second harmonic puts in the short-radius bends where a committed heading
    // genuinely has to be abandoned, which is the case worth testing.
    std::vector<Trail> trails;
    for (int k = 0; k < p.trails && p.trailWidthM > 0.f; ++k) {
        const float m = 8.f;                       // keep ends inside the plot
        bool ns = (k % 2) == 0;                    // alternate the through-axis
        float a0 = m + u01(rng) * (p.sizeM - 2 * m);
        float a1 = m + u01(rng) * (p.sizeM - 2 * m);
        float amp1 = (6.f + u01(rng) * 14.f), ph1 = u01(rng) * 6.28f;
        float amp2 = (2.f + u01(rng) *  6.f), ph2 = u01(rng) * 6.28f;
        float k1 = 1.f + u01(rng) * 1.5f, k2 = 3.f + u01(rng) * 2.5f;
        Trail tr;
        const int NV = 33;
        for (int i = 0; i < NV; ++i) {
            float s = float(i) / (NV - 1);
            float along = m + s * (p.sizeM - 2 * m);
            float across = a0 + s * (a1 - a0)
                         + amp1 * std::sin(s * 6.28f * k1 + ph1)
                         + amp2 * std::sin(s * 6.28f * k2 + ph2);
            // Taper the meander to zero at the ends so the trail actually meets
            // the plot edge instead of curling back inside it.
            float taper = std::sin(s * 3.14159f);
            across = a0 + s * (a1 - a0) + (across - (a0 + s * (a1 - a0))) * taper;
            across = std::max(m, std::min(p.sizeM - m, across));
            if (ns) tr.push_back({across, along});
            else    tr.push_back({along, across});
        }
        trails.push_back(std::move(tr));
    }
    if (trailsOut) *trailsOut = trails;

    // Half-width a stem centre must clear. The trunk radius is added per-tree
    // below; this is the clear channel the aircraft flies down.
    const float trailHalf = p.trailWidthM * 0.5f;

    const float areaHa = (p.sizeM * p.sizeM) / 10000.f;
    const int nTrees = int(areaHa * p.stemsPerHa);
    // Oversample when bands are in use: a band with multiplier < 1 rejects
    // candidates, so generate against the LARGEST multiplier and reject down to
    // each band's share. Without this the dense bands would be thinned too.
    float mulMax = 1.f;
    for (float m : p.bandMul) mulMax = std::max(mulMax, m);
    const int nGen = p.bandMul.empty() ? nTrees : int(nTrees * mulMax);
    for (int i = 0; i < nGen; ++i) {
        float x = u01(rng) * p.sizeM, y = u01(rng) * p.sizeM;
        if (!p.bandMul.empty()) {
            const int nb = int(p.bandMul.size());
            const float axis = p.bandAlongX ? x : y;
            int b = int(axis / (p.sizeM / nb));
            b = std::min(std::max(b, 0), nb - 1);
            if (u01(rng) > p.bandMul[b] / mulMax) continue;   // thin this band
        }
        int cx, cy, cz;
        w.worldToCell(x, y, 0, cx, cy, cz);
        float base = 0.f;
        if (cx >= 0 && cy >= 0 && cx < gn && cy < gn) base = gz[size_t(cy) * gn + cx] + 2.0f;

        float dbh = p.dbhMinM + u01(rng) * (p.dbhMaxM - p.dbhMinM);

        // Off the trail, or there is no trail. Rejecting on trunk radius as
        // well as the channel half-width means the CLEAR width is trailWidthM
        // regardless of how thick the nearest stem happens to be.
        bool onTrail = false;
        for (const auto& tr : trails)
            if (distToPolyline(tr, x, y) < trailHalf + dbh * 0.5f) { onTrail = true; break; }
        if (onTrail) continue;

        // Height-diameter allometry: taller trees are thicker. Roughly h ~ dbh^0.6
        // scaled into the plot's height range, plus scatter.
        float hf = std::pow((dbh - p.dbhMinM) / (p.dbhMaxM - p.dbhMinM + 1e-6f), 0.6f);
        float h = (0.45f + 0.55f * hf) * p.topM * (0.85f + 0.3f * u01(rng));

        // Trunk. NOT reliably textured -- see trunkTexMin/Max. Each trunk draws
        // its own value, so the plot contains a mix of trunks that resolve,
        // trunks that resolve in patches, and trunks that are simply invisible
        // to stereo. Which is what the real depth images show.
        fillCylinder(w, x, y, base, base + h, dbh * 0.5f,
                     p.trunkTexMin + u01(rng) * (p.trunkTexMax - p.trunkTexMin));

        // Crown: a cluster of foliage blobs from canopyBase upward. Foliage is
        // texture-rich but geometrically thin and porous, which is exactly the
        // regime where a stereo matcher returns confident nonsense. Modelled as
        // sparse occupancy so rays sometimes pass through.
        float cb = base + h * p.canopyBase;
        int blobs = 6 + int(u01(rng) * 8);
        for (int b = 0; b < blobs; ++b) {
            float bz = cb + u01(rng) * (base + h - cb);
            float spread = 0.8f + 2.2f * (1.f - (bz - cb) / std::max(0.1f, base + h - cb));
            float bx = x + gauss(rng) * spread * 0.5f;
            float by = y + gauss(rng) * spread * 0.5f;
            float r = 0.5f + u01(rng) * 1.1f;
            // Keep the canopy off the trail as well as the stems. Rejecting
            // trunks alone leaves a tunnel, not a corridor: measured on seed 3,
            // clearance over the centreline was 1.00 m at 4.5 m, 0.19 m at
            // 6.5 m and ZERO from 7.5 m up -- the crowns of the trees flanking
            // the trail simply closed over it. A skid road or forest track has
            // a canopy gap; that gap is why they are visible from the air at
            // all, and it is what makes the corridor a three-dimensional lane
            // instead of a slot you cannot climb out of.
            bool overTrail = false;
            for (const auto& tr : trails)
                if (distToPolyline(tr, bx, by) < trailHalf + r) { overTrail = true; break; }
            if (overTrail) continue;
            int a0, b0, c0, a1, b1, c1;
            w.worldToCell(bx - r, by - r, bz - r, a0, b0, c0);
            w.worldToCell(bx + r, by + r, bz + r, a1, b1, c1);
            for (int z = c0; z <= c1; ++z)
                for (int yy = b0; yy <= b1; ++yy)
                    for (int xx = a0; xx <= a1; ++xx) {
                        float wx, wy, wz;
                        w.cellCentre(xx, yy, z, wx, wy, wz);
                        float ddx = wx - bx, ddy = wy - by, ddz = wz - bz;
                        if (ddx * ddx + ddy * ddy + ddz * ddz > r * r) continue;
                        if (u01(rng) > 0.55f) continue;   // porous: 55% fill
                        w.set(xx, yy, z, true);
                        w.setTex(xx, yy, z, 0.8f);
                    }
        }
    }

    // Undergrowth: low scrub. Cheap, and it is what makes "fly low" unsafe.
    int scrub = int(p.sizeM * p.sizeM * p.undergrowth / 4.f);
    for (int i = 0; i < scrub; ++i) {
        float x = u01(rng) * p.sizeM, y = u01(rng) * p.sizeM;
        bool onTrail = false;
        for (const auto& tr : trails)
            if (distToPolyline(tr, x, y) < trailHalf + 0.8f) { onTrail = true; break; }
        if (onTrail) continue;      // a trail with scrub on it is not a trail
        int cx, cy, cz; w.worldToCell(x, y, 0, cx, cy, cz);
        float base = 0.f;
        if (cx >= 0 && cy >= 0 && cx < gn && cy < gn) base = gz[size_t(cy) * gn + cx] + 2.0f;
        fillCylinder(w, x, y, base, base + 0.4f + u01(rng) * 1.2f,
                     0.3f + u01(rng) * 0.5f, 0.75f);
    }

    // Retexture the trail surface. Packed earth and gravel are less textured
    // than litter and moss, so this is not decoration: it makes the trail floor
    // marginally harder for stereo than the forest around it, and a planner
    // that hugs the trail is therefore not being handed easier perception.
    for (const auto& tr : trails) {
        for (size_t i = 0; i + 1 < tr.size(); ++i) {
            float ax = tr[i][0], ay = tr[i][1];
            float bx = tr[i + 1][0], by = tr[i + 1][1];
            float seg = std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
            int steps = std::max(1, int(seg / (p.cell * 0.5f)));
            for (int s = 0; s <= steps; ++s) {
                float t = float(s) / steps;
                float cxw = ax + (bx - ax) * t, cyw = ay + (by - ay) * t;
                int a0, b0, c0, a1, b1, c1;
                w.worldToCell(cxw - trailHalf, cyw - trailHalf, 0, a0, b0, c0);
                w.worldToCell(cxw + trailHalf, cyw + trailHalf, 0, a1, b1, c1);
                for (int yy = b0; yy <= b1; ++yy)
                    for (int xx = a0; xx <= a1; ++xx) {
                        float wx, wy, wz; w.cellCentre(xx, yy, 0, wx, wy, wz);
                        float dx = wx - cxw, dy = wy - cyw;
                        if (dx * dx + dy * dy > trailHalf * trailHalf) continue;
                        if (xx < 0 || yy < 0 || xx >= gn || yy >= gn) continue;
                        int zt, ddx, ddy;
                        w.worldToCell(wx, wy, gz[size_t(yy) * gn + xx] + 2.0f, ddx, ddy, zt);
                        if (w.solid(xx, yy, zt))
                            w.setTex(xx, yy, zt, 0.5f);
                    }
            }
        }
    }
}

// --- cul-de-sac ------------------------------------------------------------

void genCorridor(VoxelWorld& w, const CorridorParams& p,
                 float* startE, float* startN, float* goalE, float* goalN) {
    const int n  = int(p.sizeM / p.cell);
    const int nz = int((p.wallH + 3.f) / p.cell);
    w.init(p.cell, 0, 0, 0, n, n, nz);
    std::mt19937 rng(p.seed);
    std::uniform_real_distribution<float> u01(0.f, 1.f);

    // SOLID FIRST, THEN CARVE. Building corridors by placing walls means every
    // gap between two walls is also a corridor, and the result is a room with
    // partitions rather than a corridor network.
    fillBox(w, 0, 0, 0, p.sizeM, p.sizeM, p.wallH, p.tex);

    auto clearDisc = [&](float cx, float cy, float r) {
        int a0, b0, c0, a1, b1, c1;
        w.worldToCell(cx - r, cy - r, 0.f, a0, b0, c0);
        w.worldToCell(cx + r, cy + r, p.wallH, a1, b1, c1);
        for (int z = c0; z <= c1; ++z)
            for (int y = b0; y <= b1; ++y)
                for (int x = a0; x <= a1; ++x) {
                    float wx, wy, wz;
                    w.cellCentre(x, y, z, wx, wy, wz);
                    if ((wx-cx)*(wx-cx) + (wy-cy)*(wy-cy) <= r*r) w.set(x, y, z, false);
                }
    };

    // A path is a random walk in heading, clipped to the box. Each step clears
    // a disc, so the corridor is a swept circle: width varies smoothly and
    // corners are rounded rather than mitred.
    struct Pt { float x, y; };
    std::vector<Pt> trunk;
    auto walk = [&](float x, float y, float hdg, int steps, std::vector<Pt>* rec) {
        float wdt = p.widthMin + u01(rng) * (p.widthMax - p.widthMin);
        for (int i = 0; i < steps; ++i) {
            hdg += (u01(rng) * 2.f - 1.f) * p.turnDeg * PI_F / 180.f;
            // Steer back inside before the walk leaves the box, rather than
            // clamping after the fact -- a clamped walk hugs the wall and
            // produces a corridor around the rim.
            const float m = p.sizeM * 0.12f;
            if (x < m || x > p.sizeM - m || y < m || y > p.sizeM - m)
                hdg = std::atan2(p.sizeM * 0.5f - y, p.sizeM * 0.5f - x);
            const float nx = x + std::cos(hdg) * p.stepM;
            const float ny = y + std::sin(hdg) * p.stepM;
            // Width drifts along the length, so no single value describes it.
            wdt = std::max(p.widthMin,
                           std::min(p.widthMax, wdt + (u01(rng) * 2.f - 1.f) * 0.6f));
            const int sub = std::max(2, int(p.stepM / (p.cell * 3.f)));
            for (int k = 0; k <= sub; ++k) {
                const float t = float(k) / float(sub);
                clearDisc(x + (nx - x) * t, y + (ny - y) * t, wdt * 0.5f);
            }
            x = nx; y = ny;
            if (rec) rec->push_back({x, y});
        }
        return Pt{x, y};
    };

    const float sx = p.sizeM * (0.12f + u01(rng) * 0.15f);
    const float sy = p.sizeM * (0.12f + u01(rng) * 0.15f);
    trunk.push_back({sx, sy});
    const Pt end = walk(sx, sy, u01(rng) * 2.f * PI_F, 22, &trunk);

    // Branches leave the trunk at an arbitrary point and angle. Some reach
    // other parts of the network, some stop in rock -- both are corridors a
    // planner has to deal with, and only one of them goes anywhere.
    for (int b = 1; b < p.nPaths && trunk.size() > 2; ++b) {
        const Pt& from = trunk[size_t(u01(rng) * float(trunk.size() - 1))];
        walk(from.x, from.y, u01(rng) * 2.f * PI_F, 8 + int(u01(rng) * 8.f), nullptr);
    }

    if (startE) *startE = sx;
    if (startN) *startN = sy;
    if (goalE)  *goalE  = end.x;
    if (goalN)  *goalN  = end.y;
}

// GALLERY. See the header for why every number below is rounded to a lattice.
void genGallery(VoxelWorld& w, const GalleryParams& p,
                float* startX, float* startY, float* goalX, float* goalY) {
    const float L = p.latticeM;
    auto q = [&](float v) { return std::round(v / L) * L; };          // to lattice
    auto qUp = [&](float v) { return std::ceil(v / L) * L; };

    const float size = q(p.sizeM);
    const int n  = int(size / p.cell);
    const float topM = q(p.maxHM) + 4.f * L;
    const int nz = int(topM / p.cell);
    w.init(p.cell, 0, 0, 0, n, n, nz);

    std::mt19937 rng(p.seed);
    std::uniform_real_distribution<float> u01(0.f, 1.f);
    // ONE LATTICE CELL SHORT on the far face of every block. fillBox walks an
    // INCLUSIVE cell range, so a box asked for [0, 2] fills nine 0.25 m cells
    // and is 2.25 m wide -- which is off-lattice, and off-lattice is the one
    // thing this world exists not to be.
    const float e = p.cell * 0.5f;
    auto block = [&](float x0, float y0, float z0, float x1, float y1, float z1,
                     float tex) {
        fillBox(w, q(x0), q(y0), q(z0),
                   q(x1) - e, q(y1) - e, q(z1) - e, tex);
    };

    // GROUND, THE FIRST LATTICE LAYER, z in [0, L). It cannot sit BELOW z = 0:
    // the world's own origin is 0 and VoxelWorld::set bounds-checks, so a slab
    // asked for at [-L, 0) is silently dropped and the scene has no floor at
    // all -- which renders as an FPV of pure fog and reads as a broken map
    // rather than as a missing box.
    block(0, 0, 0, size, size, L, 0.5f);
    // Everything else stands ON it, so a height here is a height above the
    // floor and the floor is a lattice boundary like every other surface.
    const float floorZ = L;

    const float pitch = std::max(2.f * L, q(p.pitchM));
    const float clear = std::max(L, q(p.clearM));
    const int   cells = std::max(2, int(size / pitch));

    // ROOMS AND DOORWAYS, not a field of posts.
    //
    // TWO EARLIER TRIES FAILED THE SAME WAY. Blocks at the centre of every plan
    // cell gave wallpaper; jittered blocks with varied footprints gave a
    // scattered field. Both left about half the ground open, and they could not
    // do otherwise: a free-standing obstacle must be smaller than its cell or
    // there is no lane, so a lane is exactly what is always there. An aircraft
    // crossing that flies more or less straight and the demo shows nothing.
    //
    // Putting the walls on the CELL EDGES inverts it. The open space becomes a
    // room -- bounded on four sides by construction -- and the only way out is
    // a doorway. There is then no open ground anywhere, the first-person view
    // always has a wall in it, and getting anywhere means finding and lining up
    // on a gap, which is the behaviour worth watching.
    //
    // NOT EVERY EDGE IS OPEN, and that is where the decisions come from. A room
    // with four doorways is a crossroads; with one it is a dead end that has to
    // be backed out of. pSolid sets the mix.
    const int rooms = std::max(2, int(size / pitch));
    const float wallT = L;                       // walls are one lattice thick
    const float doorW = std::max(2 * L, q(clear));   // and doorways this wide
    auto wallH = [&]() {
        return floorZ + q(p.minHM + u01(rng) * std::max(0.f, p.maxHM - p.minHM));
    };
    // A wall from (x0,y0) to (x1,y1) along one axis, with an optional gap.
    auto edge = [&](float x0, float y0, float x1, float y1, bool alongX) {
        const float h = wallH();
        const float len = alongX ? (x1 - x0) : (y1 - y0);
        if (len < doorW + 2 * L || u01(rng) < p.wallFrac) {   // solid
            if (alongX) block(x0, y0, floorZ, x1, y0 + wallT, h, p.tex);
            else        block(x0, y0, floorZ, x0 + wallT, y1, h, p.tex);
            return;
        }
        // THE GAP IS ON THE LATTICE like everything else, and it runs from the
        // floor up rather than being a window: an opening the aircraft has to
        // climb to is one it will not find, and a demo where it mills about in
        // a room is worse than one with fewer doors.
        const float off = q((len - doorW) * (0.25f + 0.5f * u01(rng)));
        if (alongX) {
            block(x0, y0, floorZ, x0 + off, y0 + wallT, h, p.tex);
            block(x0 + off + doorW, y0, floorZ, x1, y0 + wallT, h, p.tex);
            // A LINTEL over the gap, so the doorway is a HOLE and not a notch.
            // A notch can be represented by a 2-D occupancy grid; a hole with
            // solid above and below cannot, and showing the difference is most
            // of why the map is three-dimensional at all.
            block(x0 + off, y0, floorZ + 3 * L, x0 + off + doorW, y0 + wallT, h, p.tex);
        } else {
            block(x0, y0, floorZ, x0 + wallT, y0 + off, h, p.tex);
            block(x0, y0 + off + doorW, floorZ, x0 + wallT, y1, h, p.tex);
            block(x0, y0 + off, floorZ + 3 * L, x0 + wallT, y0 + off + doorW, h, p.tex);
        }
    };

    for (int j = 0; j < rooms; ++j) {
        for (int i = 0; i < rooms; ++i) {
            const float x0 = q(i * pitch), y0 = q(j * pitch);
            const float x1 = q((i + 1) * pitch), y1 = q((j + 1) * pitch);
            if (x1 > size - L || y1 > size - L) continue;
            edge(x0, y0, x1, y1, true);     // the room's south wall
            edge(x0, y0, x1, y1, false);    // and its west wall
            // SOMETHING IN THE ROOM TOO, in about half of them. A bare room is
            // a short open space, and the whole argument above is that open
            // space is what the demo must not contain.
            if (u01(rng) < 0.55f) {
                const int maxCells = std::max(1, int((pitch - 2 * doorW) / L));
                const float wide = L * float(1 + int(u01(rng) * float(maxCells)));
                const float deep = L * float(1 + int(u01(rng) * float(maxCells)));
                const int sx = std::max(0, int((pitch - wide - 2 * wallT) / L));
                const float bx = x0 + wallT + float(int(u01(rng) * float(sx + 1))) * L;
                const float by = y0 + wallT + float(int(u01(rng) * float(sx + 1))) * L;
                block(bx, by, floorZ, bx + wide, by + deep, wallH(), p.tex);
            }
        }
    }
    // THE OUTER WALL, so the world is a building and not a slab with things on
    // it. Without it the edge of the map is the one place with nothing in the
    // way, and that is exactly where a planner that likes open space will go.
    const float hOut = floorZ + q(p.maxHM);
    block(0, 0, floorZ, size, wallT, hOut, p.tex);
    block(0, q(size - wallT), floorZ, size, size, hOut, p.tex);
    block(0, 0, floorZ, wallT, size, hOut, p.tex);
    block(q(size - wallT), 0, floorZ, size, size, hOut, p.tex);

    // A CLEAR BERTH AT BOTH ENDS, and it is the GEOMETRY that moves, not the
    // spawn. Everywhere else a generator picks a start by finding somewhere
    // empty; here the start is fixed by the lattice -- it sets the phase of all
    // three map rungs -- so a block that lands on it has to be taken out
    // instead. A spawn inside a wall makes every primitive inadmissible and the
    // aircraft sits still, which looks exactly like a policy that has failed.
    const float berth = std::max(3.f * L, q(p.clearM));
    const float sxM = qUp(2.f * pitch), syM = sxM;
    const float gxM = q(size - sxM),    gyM = gxM;
    auto clearAround = [&](float cx, float cy) {
        int a0, b0, c0, a1, b1, c1;
        // THE SAME HALF-CELL SHORT fillBox needs, and for the same reason:
        // worldToCell + an inclusive loop would erase one extra row on the far
        // face, leaving a 2 m lattice cell partly cleared. A partly-filled
        // lattice cell is precisely what the three rungs cannot agree about.
        w.worldToCell(cx - berth, cy - berth, floorZ, a0, b0, c0);
        w.worldToCell(cx + berth - e, cy + berth - e, topM - e, a1, b1, c1);
        for (int z = c0; z <= c1; ++z)
            for (int y = b0; y <= b1; ++y)
                for (int x = a0; x <= a1; ++x) w.set(x, y, z, false);
    };
    clearAround(sxM, syM);
    clearAround(gxM, gyM);

    // A ROOF, for the indoor variant. It closes the map overhead, which is what
    // makes the first-person view read as a room rather than as a field of
    // posts -- and it is the case where UNKNOWN above you matters.
    if (p.ceiling) {
        const float roof = q(p.maxHM) + 2.f * L;
        block(0, 0, roof, size, size, roof + L, p.tex * 0.9f);
    }

    // START AND GOAL, ON THE LATTICE. This is the part a caller must not be
    // allowed to get wrong: the spawn sets the phase of all three map rungs,
    // so an off-lattice spawn silently undoes every alignment above.
    if (startX) *startX = sxM;
    if (startY) *startY = syM;
    if (goalX)  *goalX  = gxM;
    if (goalY)  *goalY  = gyM;
}

void genCulDeSac(VoxelWorld& w, const CulDeSacParams& p) {
    const int n  = int(p.sizeM / p.cell);
    const int nz = int((p.wallH + 6.f) / p.cell);
    w.init(p.cell, 0, 0, 0, n, n, nz);
    std::mt19937 rng(p.seed);
    std::uniform_real_distribution<float> u01(0.f, 1.f);

    fillBox(w, 0, 0, 0, p.sizeM, p.sizeM, p.cell * 0.99f, 0.55f);   // ground

    const float cx = p.sizeM * 0.5f;
    const float x0 = cx - p.widthM * 0.5f, x1 = cx + p.widthM * 0.5f;
    const float y0 = p.mouthY,             y1 = p.mouthY + p.depthM;

    // Three walls: two sides and a closed end. The fourth side is the mouth,
    // and it faces the spawn -- so the straight line to the goal leads in.
    fillBox(w, x0 - p.wallT, y0, 0, x0, y1, p.wallH, p.tex);            // left
    fillBox(w, x1, y0, 0, x1 + p.wallT, y1, p.wallH, p.tex);            // right
    fillBox(w, x0 - p.wallT, y1, 0, x1 + p.wallT, y1 + p.wallT, p.wallH, p.tex);  // closed end

    // Clutter outside the pocket. Without it the surround is a bare plane and
    // the reactive layer would sail around trivially for reasons that have
    // nothing to do with routing.
    int posts = int(p.sizeM * p.sizeM * p.clutter / 900.f);
    for (int i = 0; i < posts; ++i) {
        float x = u01(rng) * p.sizeM, y = u01(rng) * p.sizeM;
        // Keep the pocket interior and its mouth clear, so the trap is the
        // geometry under test rather than an obstacle course.
        if (x > x0 - p.wallT - 3.f && x < x1 + p.wallT + 3.f &&
            y > y0 - 12.f && y < y1 + p.wallT + 3.f) continue;
        fillCylinder(w, x, y, 0, 3.f + u01(rng) * 9.f, 0.5f + u01(rng) * 0.8f,
                     0.55f + u01(rng) * 0.3f);
    }
}


void genHedgeRow(VoxelWorld& w, const HedgeParams& p) {
    const int n  = int(p.sizeM / p.cell);
    const int nz = int(p.topM / p.cell);
    // Centred on the spawn in x, with most of the depth AHEAD of it, because
    // that is where everything in this scene lives.
    w.init(p.cell, p.spawnE - p.sizeM * 0.5f, p.spawnN - p.sizeM * 0.25f, 0,
           n, n, nz);
    std::mt19937 rng(p.seed);
    std::uniform_real_distribution<float> u01(0.f, 1.f);

    // Ground, one cell thick at the top of a filled slab -- filled rather than a
    // shell so rays cannot slip underneath it, which is the same reason
    // loadLidarXyz fills down.
    const float X0 = p.spawnE - p.sizeM * 0.5f, X1 = X0 + p.sizeM;
    const float Y0 = p.spawnN - p.sizeM * 0.25f, Y1 = Y0 + p.sizeM;
    fillBox(w, X0, Y0, 0.f, X1, Y1, 0.06f, p.groundTex);

    const float y = p.spawnN + p.standoffM;

    // Posts and rails. Thin on purpose: at 4 m a 0.12 m post spans 13 px and
    // the 1.2 m gap between them spans 134, so nine rays in ten go past.
    for (float x = X0; x < X1; x += p.postEveryM)
        fillBox(w, x, y, 0.f, x + p.postW, y + p.postW, p.hedgeH, 0.55f);
    for (float h : {0.45f, 1.05f, 1.55f})
        fillBox(w, X0, y + 0.02f, h, X1, y + 0.08f, h + 0.05f, 0.55f);

    // The hedge itself: a band of cells switched on at random. `fill` is the
    // knob that matters -- at 1.0 it is a wall and every mapper passes; at 0.2
    // it is twigs, most rays see straight through, and one hit at +0.85 has to
    // survive the carves of everything that missed.
    {
        int a0, b0, c0, a1, b1, c1;
        w.worldToCell(X0, y - p.hedgeT * 0.5f, 0.08f, a0, b0, c0);
        w.worldToCell(X1, y + p.hedgeT * 0.5f, p.hedgeH, a1, b1, c1);
        for (int z = c0; z <= c1; ++z)
            for (int yy = b0; yy <= b1; ++yy)
                for (int x = a0; x <= a1; ++x) {
                    // Denser low down and thinning toward the top, like a hedge
                    // and unlike a slab of noise.
                    float wx, wy, wz; w.cellCentre(x, yy, z, wx, wy, wz);
                    const float f = p.fill * (1.35f - 0.5f * wz / p.hedgeH);
                    if (u01(rng) > f) continue;
                    w.set(x, yy, z, true);
                    w.setTex(x, yy, z, p.hedgeTex);
                }
    }

    // BACKDROP. Without it the rays through the gaps return nothing, carve
    // nothing, and the failure this scene exists for cannot happen.
    const float yb = p.spawnN + p.backdropM;
    fillBox(w, X0, yb, 0.f, X1, yb + 0.5f, 7.f, 0.62f);
    // A few trunks in front of the backdrop so the far field is not a flat card.
    for (int i = 0; i < 14; ++i) {
        const float x = X0 + u01(rng) * p.sizeM;
        const float yy = yb - 1.f - u01(rng) * 4.f;
        fillCylinder(w, x, yy, 0.f, 3.f + u01(rng) * 4.f,
                     0.09f + u01(rng) * 0.10f, 0.30f);
    }
}

// --- importers -------------------------------------------------------------

bool loadOsmBuildings(VoxelWorld& w, const std::string& path,
                      float cell, float pad) {
    std::ifstream f(path);
    if (!f) { std::fprintf(stderr, "loadOsmBuildings: cannot open %s\n", path.c_str()); return false; }

    struct Bld { float h; std::vector<float> xs, ys; };
    std::vector<Bld> blds;
    float minx = 1e30f, miny = 1e30f, maxx = -1e30f, maxy = -1e30f, maxh = 0;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        Bld b; if (!(ss >> b.h)) continue;
        float x, y;
        while (ss >> x >> y) {
            b.xs.push_back(x); b.ys.push_back(y);
            minx = std::min(minx, x); maxx = std::max(maxx, x);
            miny = std::min(miny, y); maxy = std::max(maxy, y);
        }
        if (b.xs.size() >= 3) { maxh = std::max(maxh, b.h); blds.push_back(std::move(b)); }
    }
    if (blds.empty()) { std::fprintf(stderr, "loadOsmBuildings: no polygons in %s\n", path.c_str()); return false; }

    const float ox = minx - pad, oy = miny - pad;
    const int nx = int((maxx - minx + 2 * pad) / cell) + 1;
    const int ny = int((maxy - miny + 2 * pad) / cell) + 1;
    const int nz = int((maxh + 6.f) / cell) + 1;
    w.init(cell, ox, oy, 0, nx, ny, nz);
    fillBox(w, ox, oy, 0, ox + nx * cell, oy + ny * cell, cell * 0.99f, 0.45f);

    // Even-odd point-in-polygon per column. O(cells x edges) and entirely fast
    // enough offline; this runs once at load, not per frame.
    for (const Bld& b : blds) {
        float bx0 = *std::min_element(b.xs.begin(), b.xs.end());
        float bx1 = *std::max_element(b.xs.begin(), b.xs.end());
        float by0 = *std::min_element(b.ys.begin(), b.ys.end());
        float by1 = *std::max_element(b.ys.begin(), b.ys.end());
        int a0, c0, d0, a1, c1, d1;
        w.worldToCell(bx0, by0, 0, a0, c0, d0);
        w.worldToCell(bx1, by1, b.h, a1, c1, d1);
        for (int y = c0; y <= c1; ++y) {
            for (int x = a0; x <= a1; ++x) {
                float wx, wy, wz; w.cellCentre(x, y, 0, wx, wy, wz);
                bool in = false;
                for (size_t i = 0, j = b.xs.size() - 1; i < b.xs.size(); j = i++) {
                    if (((b.ys[i] > wy) != (b.ys[j] > wy)) &&
                        (wx < (b.xs[j] - b.xs[i]) * (wy - b.ys[i]) /
                                  (b.ys[j] - b.ys[i] + 1e-12f) + b.xs[i]))
                        in = !in;
                }
                if (!in) continue;
                for (int z = 0; z <= d1; ++z) { w.set(x, y, z, true); w.setTex(x, y, z, 0.5f); }
            }
        }
    }
    std::fprintf(stderr, "loadOsmBuildings: %zu buildings, grid %dx%dx%d @ %.2f m\n",
                 blds.size(), nx, ny, nz, cell);
    return true;
}

bool loadLidarXyz(VoxelWorld& w, const std::string& path, float cell, bool fillGround) {
    std::ifstream f(path);
    if (!f) { std::fprintf(stderr, "loadLidarXyz: cannot open %s\n", path.c_str()); return false; }
    std::vector<float> xs, ys, zs;
    float minx = 1e30f, miny = 1e30f, minz = 1e30f;
    float maxx = -1e30f, maxy = -1e30f, maxz = -1e30f;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        float x, y, z;
        if (!(ss >> x >> y >> z)) continue;
        xs.push_back(x); ys.push_back(y); zs.push_back(z);
        minx = std::min(minx, x); maxx = std::max(maxx, x);
        miny = std::min(miny, y); maxy = std::max(maxy, y);
        minz = std::min(minz, z); maxz = std::max(maxz, z);
    }
    if (xs.empty()) { std::fprintf(stderr, "loadLidarXyz: no points in %s\n", path.c_str()); return false; }

    const int nx = int((maxx - minx) / cell) + 2;
    const int ny = int((maxy - miny) / cell) + 2;
    const int nz = int((maxz - minz) / cell) + 2;
    w.init(cell, minx, miny, minz, nx, ny, nz);
    // Lowest return per column, used to close the ground.
    std::vector<int> lowest(size_t(nx) * ny, INT32_MAX);
    for (size_t i = 0; i < xs.size(); ++i) {
        int x, y, z; w.worldToCell(xs[i], ys[i], zs[i], x, y, z);
        w.set(x, y, z, true);
        w.setTex(x, y, z, 0.75f);
        if (x >= 0 && y >= 0 && x < nx && y < ny)
            lowest[size_t(y) * nx + x] = std::min(lowest[size_t(y) * nx + x], z);
    }
    if (fillGround) {
        // A one-voxel LiDAR shell is not a surface -- rays slip between returns
        // and the map carves free space through the ground. Close every column
        // from its lowest return down.
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) {
                int lo = lowest[size_t(y) * nx + x];
                if (lo == INT32_MAX) continue;
                for (int z = 0; z < lo; ++z) { w.set(x, y, z, true); w.setTex(x, y, z, 0.7f); }
            }
    }
    std::fprintf(stderr, "loadLidarXyz: %zu points, grid %dx%dx%d @ %.2f m\n",
                 xs.size(), nx, ny, nz, cell);
    return true;
}


// ---------------------------------------------------------------------------
void genIndoor(VoxelWorld& w, const IndoorParams& p) {
    const int n  = int(p.sizeM / p.cell);
    const int nz = int((p.ceilM + 0.6f) / p.cell);
    w.init(p.cell, 0, 0, 0, n, n, nz);
    std::mt19937 rng(p.seed);
    std::uniform_real_distribution<float> u01(0.f, 1.f);

    const float S = p.sizeM;
    // Floor and ceiling. The ceiling is the whole point: a forest has sky
    // above, a house has a surface 2.4 m up, and any openness measure that
    // treats "no return" as open will read a ceiling as a doorway.
    fillBox(w, 0, 0, 0, S, S, p.cell * 0.99f, 0.35f);
    fillBox(w, 0, 0, p.ceilM, S, S, p.ceilM + p.cell * 0.99f, p.wallTex);

    // Exterior shell.
    fillBox(w, 0, 0, 0, p.wallM, S, p.ceilM, p.wallTex);
    fillBox(w, S - p.wallM, 0, 0, S, S, p.ceilM, p.wallTex);
    fillBox(w, 0, 0, 0, S, p.wallM, p.ceilM, p.wallTex);
    fillBox(w, 0, S - p.wallM, 0, S, S, p.ceilM, p.wallTex);

    // A wall with a doorway punched through it. The doorway is cut by REMOVING
    // cells rather than by leaving a gap, so the frame, lintel and reveals all
    // exist as real geometry -- which is what makes a door hard.
    auto wallWithDoor = [&](bool alongX, float at, float from, float to, float doorAt) {
        const float wt = (u01(rng) < p.blankFrac) ? p.blankTex : p.wallTex;
        if (alongX) fillBox(w, from, at, 0, to, at + p.wallM, p.ceilM, wt);
        else        fillBox(w, at, from, 0, at + p.wallM, to, p.ceilM, wt);
        const float h0 = doorAt - p.doorW * 0.5f, h1 = doorAt + p.doorW * 0.5f;
        int a0, b0, c0, a1, b1, c1;
        if (alongX) { w.worldToCell(h0, at, 0, a0, b0, c0);
                      w.worldToCell(h1, at + p.wallM, p.doorH, a1, b1, c1); }
        else        { w.worldToCell(at, h0, 0, a0, b0, c0);
                      w.worldToCell(at + p.wallM, h1, p.doorH, a1, b1, c1); }
        for (int z = c0; z <= c1; ++z)
            for (int y = b0; y <= b1; ++y)
                for (int x = a0; x <= a1; ++x) w.set(x, y, z, false);
    };

    // Room grid. Doorways are offset per wall so the route through the house is
    // a dog-leg rather than a straight shot down an aligned corridor.
    const int rooms = std::max(2, int(S / p.roomM));
    const float pitch = S / float(rooms);
    for (int i = 1; i < rooms; ++i) {
        const float at = i * pitch;
        for (int j = 0; j < rooms; ++j) {
            const float f = j * pitch, t = (j + 1) * pitch;
            const float door = f + pitch * (0.3f + 0.4f * u01(rng));
            wallWithDoor(true,  at, f, t, door);
            const float door2 = f + pitch * (0.3f + 0.4f * u01(rng));
            wallWithDoor(false, at, f, t, door2);
        }
    }

    // Furniture. Tables and chair legs are thin, near, and at exactly the
    // height a low-flying aircraft occupies -- the near-field equivalent of the
    // thin-trunk case, and the reason cell is 5 cm here.
    for (int ry = 0; ry < rooms; ++ry)
        for (int rx = 0; rx < rooms; ++rx) {
            if (u01(rng) > p.furnishFrac) continue;
            const float cx = (rx + 0.5f) * pitch, cy = (ry + 0.5f) * pitch;
            const float tw = 0.7f + u01(rng) * 0.6f, td = 0.5f + u01(rng) * 0.4f;
            const float th = 0.72f;
            fillBox(w, cx - tw*0.5f, cy - td*0.5f, th - 0.04f,
                       cx + tw*0.5f, cy + td*0.5f, th, p.clutterTex);
            for (int s = 0; s < 4; ++s) {
                const float lx = cx + ((s & 1) ? tw : -tw) * 0.45f;
                const float ly = cy + ((s & 2) ? td : -td) * 0.45f;
                fillCylinder(w, lx, ly, 0, th, 0.025f, p.clutterTex);
            }
            if (u01(rng) < 0.5f)   // a tall cupboard against a wall
                fillBox(w, cx - 1.2f, cy + pitch*0.32f, 0,
                           cx - 0.4f, cy + pitch*0.32f + 0.55f, 1.9f, p.clutterTex);
        }
}

// ---------------------------------------------------------------------------
void genRoad(VoxelWorld& w, const RoadParams& p) {
    const int nx = int(p.widthM  / p.cell);
    const int ny = int(p.lengthM / p.cell);
    const int nz = int((p.poleH + 3.f) / p.cell);
    w.init(p.cell, 0, 0, 0, nx, ny, nz);
    std::mt19937 rng(p.seed);
    std::uniform_real_distribution<float> u01(0.f, 1.f);

    const float W = p.widthM, L = p.lengthM, mid = W * 0.5f;
    fillBox(w, 0, 0, 0, W, L, p.cell * 0.99f, 0.30f);          // asphalt/verge
    // Kerbs bound the carriageway: low, continuous, and a good test of whether
    // a 0.25 m voxel can represent a 0.12 m step at all.
    fillBox(w, mid - p.laneM*0.5f - 0.15f, 0, 0, mid - p.laneM*0.5f, L, 0.12f, 0.5f);
    fillBox(w, mid + p.laneM*0.5f, 0, 0, mid + p.laneM*0.5f + 0.15f, L, 0.12f, 0.5f);

    // Lamp posts, alternating sides, with a cantilever arm over the road.
    int side = 0;
    for (float y = p.poleEveryM; y < L - 2.f; y += p.poleEveryM, ++side) {
        const float x = (side & 1) ? mid + p.laneM*0.5f + 0.6f
                                   : mid - p.laneM*0.5f - 0.6f;
        fillCylinder(w, x, y, 0, p.poleH, p.poleR, 0.45f);
        const float ax0 = std::min(x, mid), ax1 = std::max(x, mid);
        fillBox(w, ax0, y - 0.05f, p.poleH - 0.25f, ax1, y + 0.05f, p.poleH, 0.45f);
    }

    // Overhead wires. 8 cm of catenary against open sky is the thinnest thing
    // in any of these worlds, and it is directly overhead -- so it is also the
    // only world where a climb is unambiguously the wrong move.
    if (p.wires) {
        for (int k = -1; k <= 1; k += 2) {
            const float x = mid + k * (p.laneM * 0.5f + 0.6f);
            for (float y = 0; y < L; y += p.cell * 0.5f) {
                const float sag = 0.6f * std::sin(sim::PI_F *
                                   std::fmod(y, p.poleEveryM) / p.poleEveryM);
                fillCylinder(w, x, y, p.wireH - sag,
                                p.wireH - sag + p.cell, p.wireR, 0.35f);
            }
        }
    }

    // Signs: flat plates on thin posts. Low texture on the back face is the
    // point -- a sign seen from behind is a featureless rectangle.
    for (int i = 0; i < p.nSigns; ++i) {
        const float y = 5.f + u01(rng) * (L - 10.f);
        const float x = (u01(rng) < 0.5f) ? mid - p.laneM*0.5f - 1.0f
                                          : mid + p.laneM*0.5f + 1.0f;
        fillCylinder(w, x, y, 0, 2.2f, 0.04f, 0.4f);
        fillBox(w, x - 0.35f, y - 0.03f, 1.6f, x + 0.35f, y + 0.03f, 2.3f, 0.12f);
    }

    // Parked and stopped vehicles -- large, boxy, and often glassy.
    for (int i = 0; i < p.nVehicles; ++i) {
        const float y = 8.f + u01(rng) * (L - 16.f);
        const float x = (u01(rng) < 0.5f) ? mid - p.laneM*0.35f : mid + p.laneM*0.35f;
        const float len = 4.0f + u01(rng) * 1.4f;
        fillBox(w, x - 0.9f, y - len*0.5f, 0.25f, x + 0.9f, y + len*0.5f, 1.45f,
                (u01(rng) < 0.3f) ? 0.08f : 0.5f);
    }
}

// ---------------------------------------------------------------------------
void genMaze(VoxelWorld& w, const MazeParams& p,
             float* startX, float* startY, float* goalX, float* goalY) {
    const int   cx = std::max(2, p.cellsX), cy = std::max(2, p.cellsY);
    // One maze cell is a corridor plus the wall on its low side, so the world is
    // cells*(corridor+wall) with one closing wall on each far edge.
    const float pitch = p.corridorM + p.wallT;
    const float sizeX = cx * pitch + p.wallT;
    const float sizeY = cy * pitch + p.wallT;
    const int nx = int(sizeX / p.cell) + 1;
    const int ny = int(sizeY / p.cell) + 1;
    const int nz = int((p.wallH + (p.ceiling ? p.wallT : 0.f) + 1.f) / p.cell) + 1;
    w.init(p.cell, 0, 0, 0, nx, ny, nz);

    fillBox(w, 0, 0, 0, sizeX, sizeY, p.cell * 0.99f, 0.55f);          // floor

    // RANDOMISED DFS. Start from a full grid of walls and carve: the classic
    // construction, and the reason it yields a PERFECT maze is that a cell is
    // only ever entered once, so no second path to it can exist.
    std::vector<uint8_t> visited(size_t(cx) * cy, 0);
    // wallV[x][y] = wall on the LOW-x side of cell (x,y); wallH likewise low-y.
    std::vector<uint8_t> wallV(size_t(cx + 1) * cy, 1), wallH(size_t(cx) * (cy + 1), 1);
    auto vIdx = [&](int x, int y) { return size_t(x) * cy + y; };
    auto hIdx = [&](int x, int y) { return size_t(x) * (cy + 1) + y; };

    std::mt19937 rng(p.seed);
    std::vector<std::pair<int,int>> stack;
    stack.push_back({0, 0});
    visited[vIdx(0, 0)] = 1;
    while (!stack.empty()) {
        auto [x, y] = stack.back();
        int dirs[4] = {0, 1, 2, 3};
        std::shuffle(dirs, dirs + 4, rng);
        bool moved = false;
        for (int k = 0; k < 4 && !moved; ++k) {
            const int dx = (dirs[k] == 0) - (dirs[k] == 1);
            const int dy = (dirs[k] == 2) - (dirs[k] == 3);
            const int nxc = x + dx, nyc = y + dy;
            if (nxc < 0 || nyc < 0 || nxc >= cx || nyc >= cy) continue;
            if (visited[vIdx(nxc, nyc)]) continue;
            // Knock out the wall BETWEEN the two cells.
            if (dx == 1)       wallV[vIdx(x + 1, y)] = 0;
            else if (dx == -1) wallV[vIdx(x,     y)] = 0;
            else if (dy == 1)  wallH[hIdx(x, y + 1)] = 0;
            else               wallH[hIdx(x, y    )] = 0;
            visited[vIdx(nxc, nyc)] = 1;
            stack.push_back({nxc, nyc});
            moved = true;
        }
        if (!moved) stack.pop_back();
    }

    // Entry and exit: open the outer wall at opposite corners, so the route is
    // forced through the whole maze rather than along one edge.
    wallH[hIdx(0, 0)]           = 0;    // south face of (0,0)
    wallH[hIdx(cx - 1, cy)]     = 0;    // north face of (cx-1, cy-1)

    // --- realise the walls as geometry --------------------------------------
    for (int x = 0; x <= cx; ++x)
        for (int y = 0; y < cy; ++y)
            if (wallV[vIdx(x, y)])
                fillBox(w, x * pitch, y * pitch, 0,
                        x * pitch + p.wallT, (y + 1) * pitch + p.wallT, p.wallH, p.tex);
    for (int x = 0; x < cx; ++x)
        for (int y = 0; y <= cy; ++y)
            if (wallH[hIdx(x, y)])
                fillBox(w, x * pitch, y * pitch, 0,
                        (x + 1) * pitch + p.wallT, y * pitch + p.wallT, p.wallH, p.tex);

    if (p.ceiling)
        fillBox(w, 0, 0, p.wallH, sizeX, sizeY, p.wallH + p.wallT, p.tex * 0.8f);

    // Centres of the entry and exit CORRIDORS, not of the maze cells' walls.
    const float half = p.wallT + p.corridorM * 0.5f;
    if (startX) *startX = half;
    if (startY) *startY = half;
    if (goalX)  *goalX  = (cx - 1) * pitch + half;
    if (goalY)  *goalY  = (cy - 1) * pitch + half;
}

// ------------------------------------------------------------- clearance
float VoxelWorld::clearance(float px, float py, float pz, float maxR, Nearest* n) const {
    int x0, y0, z0, x1, y1, z1;
    worldToCell(px - maxR, py - maxR, pz - maxR, x0, y0, z0);
    worldToCell(px + maxR, py + maxR, pz + maxR, x1, y1, z1);
    x0 = std::max(x0, 0); y0 = std::max(y0, 0); z0 = std::max(z0, 0);
    x1 = std::min(x1, nx_ - 1); y1 = std::min(y1, ny_ - 1); z1 = std::min(z1, nz_ - 1);
    // Along one axis, from a point to a cell: 0 within it.
    const auto gap = [this](int i, float o, float p) {
        const float lo = o + float(i) * cell_;
        return std::max(std::max(lo - p, p - (lo + cell_)), 0.f);
    };
    float best2 = maxR * maxR;
    bool found = false;
    int mx = 0, my = 0, mz = 0;
    for (int z = z0; z <= z1; ++z) {
        const float dz = gap(z, oz_, pz), dz2 = dz * dz;
        if (dz2 >= best2) continue;
        for (int y = y0; y <= y1; ++y) {
            const float dy = gap(y, oy_, py), dyz2 = dz2 + dy * dy;
            if (dyz2 >= best2) continue;
            for (int x = x0; x <= x1; ++x) {
                const float dx = gap(x, ox_, px), d2 = dyz2 + dx * dx;
                if (d2 >= best2 || !solid(x, y, z)) continue;
                best2 = d2; found = true; mx = x; my = y; mz = z;
            }
        }
    }
    if (n) {
        *n = Nearest();
        if (found) { n->any = true; cellCentre(mx, my, mz, n->x, n->y, n->z); n->mat = matAt(mx, my, mz); }
    }
    return found ? std::sqrt(best2) : maxR;
}

float VoxelWorld::clearanceAlong(const float a[3], const float b[3], float maxR, Nearest* n) const {
    const float d[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const float len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    // Moving by s changes the clearance by s at most: so skip as far as it
    // could not have dropped below the least found so far.
    float best = maxR, t = 0.f;
    if (n) *n = Nearest();
    for (;;) {
        const float k = len > 0.f ? t / len : 1.f;
        Nearest m;
        const float c = clearance(a[0] + d[0] * k, a[1] + d[1] * k, a[2] + d[2] * k, maxR, n ? &m : nullptr);
        if (c < best) { best = c; if (n) *n = m; }
        if (t >= len) return best;
        t = std::min(len, t + std::max(0.02f, c - best));
    }
}

}  // namespace sim