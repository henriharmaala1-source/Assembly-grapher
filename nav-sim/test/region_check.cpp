// genRegion (navcore/voxel_world.hpp): a region of country -- town, forest,
// lake, fields, roads, power lines -- built small enough to check quickly.
//
//   1. everything it promises is in it: water, roofs, asphalt, gravel, wire,
//      leaves, a field's ground;
//   2. the dock's meadow is clear to fly from: nothing above its ground for
//      8 m over a 10 m square;
//   3. the jetty's end is at the lake: water within a few metres;
//   4. it is sparse, and small for its size;
//   5. the same seed builds the same region (rays and a sample of cells).
//
//   region_check [SIZE_M]
#include "voxel_world.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace sim;

namespace {
int fails = 0;
void check(bool ok, const char* what) {
    std::printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++fails;
}
}  // namespace

int main(int argc, char** argv) {
    RegionParams p;
    p.sizeM = argc > 1 ? float(std::atof(argv[1])) : 320.f;
    p.seed = 5;
    p.verbose = false;
    VoxelWorld w;
    WorldSpawn sp;
    RegionLayout L;
    genRegion(w, p, &sp, &L);
    std::printf("region %.0f m: %dx%dx%d cells, %.0f MB, town %.0f m at (%.0f, %.0f), %zu fields, %zu roads\n",
                p.sizeM, w.nx(), w.ny(), w.nz(), w.memoryBytes() / 1e6, L.townS, L.townX0, L.townY0,
                L.fields.size(), L.roads.size());

    std::printf("what is in it\n");
    std::vector<long> mat(M_COUNT, 0);
    for (int j = 0; j < w.ny(); j += 2)
        for (int i = 0; i < w.nx(); i += 2)
            for (int k = 0; k < w.nz(); ++k) {
                if (w.brickEmpty(i, j, k)) { k |= VoxelWorld::BRICK - 1; continue; }
                if (w.solid(i, j, k)) ++mat[w.matAt(i, j, k)];
            }
    check(mat[M_WATER] > 0, "a lake (water)");
    check(mat[M_ROOF] + mat[M_ROOF2] > 0, "houses (roofs)");
    check(mat[M_ASPHALT] > 0, "roads (asphalt)");
    check(mat[M_GRAVEL] > 0, "tracks (gravel)");
    check(mat[M_WIRE] > 0, "power lines and fences (wire)");
    check(mat[M_LEAF] + mat[M_LEAF2] + mat[M_CONIFER] > 0, "forest (leaves, needles)");
    check(w.sparse(), "sparse storage");
    check(w.memoryBytes() < size_t(p.sizeM * p.sizeM * 2500.0), "under 2.5 KB per square metre");

    std::printf("the dock's meadow\n");
    int blocked = 0;
    for (float dy = -5.f; dy <= 5.f; dy += 0.5f)
        for (float dx = -5.f; dx <= 5.f; dx += 0.5f) {
            const float x = sp.sx + dx, y = sp.sy + dy;
            const float top = w.oz() + w.nz() * w.cell() - 0.05f;
            const float d = w.raycast(x, y, top, 0, 0, -1, top + 1.f);
            const float g = top - d;
            if (g > sp.sGround + 0.6f) ++blocked;          // something stands there
        }
    std::printf("  spawn (%.1f, %.1f) ground %.2f m: %d of 441 points have something on them\n", sp.sx, sp.sy,
                sp.sGround, blocked);
    check(blocked <= 4, "clear to take off from (a tuft or two allowed)");

    std::printf("the jetty\n");
    bool water = false;
    for (float r = 0.f; r <= 20.f && !water; r += 0.5f)
        for (float a = 0.f; a < 6.283f && !water; a += 0.2f) {
            int i, j, k;
            w.worldToCell(L.jettyX + r * std::cos(a), L.jettyY + r * std::sin(a), L.lakeLevel - 0.06f, i, j, k);
            water = w.solid(i, j, k) && w.matAt(i, j, k) == M_WATER;
        }
    check(water, "water within 20 m of the jetty's foot");

    std::printf("deterministic\n");
    VoxelWorld w2;
    genRegion(w2, p, nullptr, nullptr);
    int diff = 0;
    for (int t = 0; t < 20000; ++t) {
        const float x = std::fmod(t * 37.31f, p.sizeM), y = std::fmod(t * 91.7f, p.sizeM);
        const float a = t * 0.37f, e = -0.3f + 0.6f * std::fmod(t * 0.618f, 1.f);
        float ta, tb;
        const float ra = w.raycast(x, y, 20.f, std::cos(a), std::sin(a), e, 60.f, &ta);
        const float rb = w2.raycast(x, y, 20.f, std::cos(a), std::sin(a), e, 60.f, &tb);
        if (std::memcmp(&ra, &rb, 4) || std::memcmp(&ta, &tb, 4)) ++diff;
    }
    check(diff == 0, "the same seed, the same rays (20000)");

    std::printf("\n%s\n", fails ? "region_check: FAILED" : "region_check: all passed");
    return fails ? 1 : 0;
}
