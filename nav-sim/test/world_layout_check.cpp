// THE TWO STORAGE LAYOUTS OF VoxelWorld ANSWER ALIKE (navcore/voxel_world.hpp):
// the same world built dense and built sparse (2 m bricks, palettes) must have
// every cell's solid / texture / material equal, and every ray must stop at
// the same distance on the same texture, bit for bit -- before compact() and
// after it. And the sparse one must be much smaller, which is its point.
//
//   world_layout_check
#include "voxel_world.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

using namespace sim;

namespace {

int fails = 0;
void check(bool ok, const char* what) {
    std::printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++fails;
}

// Rays from all over the world, and fans from 2 m above its ground, as a
// camera casts them: distance and texture compared bit for bit.
int raysDiffer(const VoxelWorld& a, const VoxelWorld& b, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> U(0.f, 1.f);
    const float sx = a.nx() * a.cell(), sy = a.ny() * a.cell(), sz = a.nz() * a.cell();
    int bad = 0;
    auto one = [&](float px, float py, float pz, float dx, float dy, float dz) {
        float ta = -1, tb = -1;
        const float ra = a.raycast(px, py, pz, dx, dy, dz, 30.f, &ta);
        const float rb = b.raycast(px, py, pz, dx, dy, dz, 30.f, &tb);
        if (std::memcmp(&ra, &rb, 4) || std::memcmp(&ta, &tb, 4)) ++bad;
    };
    for (int i = 0; i < 60000; ++i)
        one(a.ox() + U(rng) * sx, a.oy() + U(rng) * sy, a.oz() + U(rng) * sz, U(rng) * 2 - 1, U(rng) * 2 - 1,
            U(rng) * 2 - 1);
    for (int k = 0; k < 6; ++k) {
        const float px = a.ox() + (0.2f + 0.6f * U(rng)) * sx, py = a.oy() + (0.2f + 0.6f * U(rng)) * sy;
        const float top = a.oz() + sz - 0.01f;
        const float pz = top - a.raycast(px, py, top, 0, 0, -1, sz + 1.f) + 2.f;
        const float yaw = U(rng) * 6.283f;
        for (int v = 0; v < 90; ++v)
            for (int u = 0; u < 160; ++u) {
                const float az = yaw + (u / 160.f - 0.5f) * 1.2f, el = (v / 90.f - 0.5f) * 0.7f;
                one(px, py, pz, std::cos(az) * std::cos(el), std::sin(az) * std::cos(el), -std::sin(el));
            }
    }
    return bad;
}

template <class Gen>
void both(const char* name, Gen gen) {
    std::printf("%s\n", name);
    VoxelWorld d, s;
    VoxelWorld::forceLayout(0);
    gen(d);
    VoxelWorld::forceLayout(1);
    gen(s);
    VoxelWorld::forceLayout(-1);
    check(!d.sparse() && s.sparse(), "one dense, one sparse");
    check(d.sameAs(s), "every cell equal");
    check(d.solidCount() == s.solidCount(), "the same number of solid cells");
    check(raysDiffer(d, s, 7) == 0, "every ray equal, bit for bit");
    s.compact();
    check(d.sameAs(s), "every cell equal after compact()");
    check(raysDiffer(d, s, 8) == 0, "every ray equal after compact()");
    std::printf("  dense %.1f MB, sparse %.1f MB\n", d.memoryBytes() / 1e6, s.memoryBytes() / 1e6);
    check(s.memoryBytes() * 3 < d.memoryBytes(), "sparse at least 3x smaller");
    // Writes after compact(): a uniform brick split again, a cell cleared.
    VoxelWorld d2 = d, s2 = s;
    for (int i = 0; i < 2000; ++i) {
        const int x = (i * 37) % d.nx(), y = (i * 101) % d.ny(), z = (i * 13) % d.nz();
        const bool v = (i % 3) != 0;
        d2.setCell(x, y, z, v, (i % 7) / 7.f, uint8_t(i % M_COUNT));
        s2.setCell(x, y, z, v, (i % 7) / 7.f, uint8_t(i % M_COUNT));
    }
    check(d2.sameAs(s2), "equal again after scattered writes");
}

}  // namespace

int main() {
    both("town (seed 101)", [](VoxelWorld& w) { TownParams p; p.seed = 101; genTown(w, p); });
    both("woodland (seed 3)", [](VoxelWorld& w) { WoodlandParams p; p.seed = 3; p.sizeM = 48.f; genWoodland(w, p); });
    both("indoor", [](VoxelWorld& w) { IndoorParams p; genIndoor(w, p); });
    std::printf("\n%s\n", fails ? "world_layout_check: FAILED" : "world_layout_check: all passed");
    return fails ? 1 : 0;
}
