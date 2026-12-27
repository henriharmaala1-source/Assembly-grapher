// High-definition worlds: genTown and genWoodland (voxel_world.hpp).
//
// 0.125 m voxels with MATERIALS, so the footage reads as a street or a wood
// and not as blocks. The texture byte -- what the simulated stereo matches on
// -- follows what real stereo does: bark, leaves, litter and brick are rich;
// plaster walls and glossy car paint are poor; glass and water are almost
// featureless, so the depth camera loses them the way a D435i does.
#include "voxel_world.hpp"

#include <algorithm>
#include <string>
#include <iterator>
#include <fstream>
#include <filesystem>
#include <cstdlib>
#include <cstring>
#include <array>
#include <atomic>
#include <functional>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <thread>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace sim {

namespace {

// Texture richness per material: what the stereo model sees (voxel_world.hpp).
float texOf(uint8_t m) {
    switch (m) {
    case M_GRASS: return 0.60f;   case M_DIRT: return 0.65f;    case M_LITTER: return 0.75f;
    case M_MOSS: return 0.60f;    case M_GRAVEL: return 0.80f;  case M_ROCK: return 0.70f;
    case M_WATER: return 0.04f;   case M_ASPHALT: return 0.35f; case M_PAINT: return 0.20f;
    case M_CONCRETE: return 0.45f; case M_KERB: return 0.50f;   case M_BRICK: return 0.75f;
    case M_PLASTER: case M_PLASTER2: return 0.22f;               case M_ROOF: case M_ROOF2: return 0.60f;
    case M_GLASS: return 0.06f;   case M_FRAME: return 0.20f;   case M_DOOR: return 0.40f;
    case M_WOOD: return 0.45f;    case M_METAL: return 0.30f;   case M_WIRE: return 0.35f;
    case M_CAR_RED: case M_CAR_BLUE: case M_CAR_WHITE: case M_CAR_DARK: return 0.15f;
    case M_TYRE: return 0.30f;    case M_BARK: return 0.70f;    case M_BIRCH: return 0.50f;
    case M_LEAF: case M_LEAF2: return 0.80f;                     case M_CONIFER: return 0.75f;
    case M_HEDGE: return 0.75f;   case M_DEADWOOD: return 0.60f;
    // Painted slats: plain white, but a fence is edges against what is
    // behind it, and stereo matches those. Drawn first with the window
    // frames' 0.20, it matched 2.8% and the aircraft passed 0.38 m over a
    // fence it could barely see (flight_show_check, town 101 and 102).
    case M_FENCE: return 0.50f;
    default: return 0.5f;
    }
}

uint32_t hash3(int x, int y, int z, uint32_t s) {
    uint32_t h = uint32_t(x) * 73856093u ^ uint32_t(y) * 19349663u ^ uint32_t(z) * 83492791u ^ s * 2654435761u;
    h ^= h >> 13; h *= 0x5bd1e995u; h ^= h >> 15;
    return h;
}
float h01(int x, int y, int z, uint32_t s) { return float(hash3(x, y, z, s) & 0xffffffu) / 16777216.f; }

// Smooth value noise in [0,1], and fractal sums of it in about [-1,1].
float vnoise(float x, float y, uint32_t s) {
    const int xi = int(std::floor(x)), yi = int(std::floor(y));
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3.f - 2.f * fx); fy = fy * fy * (3.f - 2.f * fy);
    const float a = h01(xi, yi, 0, s), b = h01(xi + 1, yi, 0, s);
    const float c = h01(xi, yi + 1, 0, s), d = h01(xi + 1, yi + 1, 0, s);
    return (a + (b - a) * fx) + ((c + (d - c) * fx) - (a + (b - a) * fx)) * fy;
}
float fbm(float x, float y, uint32_t s, int oct = 4) {
    float sum = 0, amp = 1, norm = 0;
    for (int o = 0; o < oct; ++o) {
        sum += amp * (vnoise(x, y, s + uint32_t(o) * 977u) * 2.f - 1.f);
        norm += amp; amp *= 0.5f; x *= 2.03f; y *= 2.03f;
    }
    return sum / norm;
}

// Drawing in world metres, with a material on everything drawn.
struct Painter {
    VoxelWorld& w;
    float c;
    explicit Painter(VoxelWorld& world) : w(world), c(world.cell()) {}

    void put(int x, int y, int z, uint8_t m) {
        if (!w.inBounds(x, y, z)) return;
        w.setCell(x, y, z, true, texOf(m), m);
    }
    void clear(int x, int y, int z) {
        if (!w.inBounds(x, y, z)) return;
        w.setCell(x, y, z, false, 0.f, M_NONE);
    }
    // Cells whose CENTRES lie in [a, b] on one axis; at least the one nearest
    // the middle, so a thin part is never dropped.
    void range(float a, float b, float o, int& i0, int& i1) const {
        i0 = int(std::ceil((a - o) / c - 0.5f));
        i1 = int(std::floor((b - o) / c - 0.5f));
        if (i1 < i0) i0 = i1 = int(std::floor(((a + b) * 0.5f - o) / c));
    }
    void box(float x0, float y0, float z0, float x1, float y1, float z1, uint8_t m) {
        int i0, i1, j0, j1, k0, k1;
        range(std::min(x0, x1), std::max(x0, x1), w.ox(), i0, i1);
        range(std::min(y0, y1), std::max(y0, y1), w.oy(), j0, j1);
        range(std::min(z0, z1), std::max(z0, z1), w.oz(), k0, k1);
        for (int k = k0; k <= k1; ++k)
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i) put(i, j, k, m);
    }
    void cylZ(float cx, float cy, float z0, float z1, float r, uint8_t m) {
        const float rr = std::max(r, c * 0.5f);
        int i0, i1, j0, j1, k0, k1;
        range(cx - rr, cx + rr, w.ox(), i0, i1);
        range(cy - rr, cy + rr, w.oy(), j0, j1);
        range(z0, z1, w.oz(), k0, k1);
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                float x, y, z;
                w.cellCentre(i, j, 0, x, y, z);
                if ((x - cx) * (x - cx) + (y - cy) * (y - cy) > rr * rr) continue;
                for (int k = k0; k <= k1; ++k) put(i, j, k, m);
            }
    }
    // A rod from A to B of radius r: limbs, branches, logs, wires. Never
    // thinner than one cell, so a wire is a connected line of voxels.
    void capsule(float ax, float ay, float az, float bx, float by, float bz, float r, uint8_t m) {
        // THINNER THAN A CELL: a line of cells, stepped at a quarter cell so
        // no cell along it is missed. The ball test below, at its minimum
        // radius, dropped cells on a diagonal and left wires and twigs as
        // floating fragments (the generator sweep found 2-38 per world).
        if (r < c * 0.6f) {
            const float L = std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay) + (bz - az) * (bz - az));
            const int steps = std::max(1, int(std::ceil(L / (c * 0.25f))));
            for (int q = 0; q <= steps; ++q) {
                const float t = float(q) / float(steps);
                int i, j, k;
                w.worldToCell(ax + (bx - ax) * t, ay + (by - ay) * t, az + (bz - az) * t, i, j, k);
                put(i, j, k, m);
            }
            return;
        }
        const float rr = std::max(r, c * 0.55f);
        int i0, i1, j0, j1, k0, k1;
        range(std::min(ax, bx) - rr, std::max(ax, bx) + rr, w.ox(), i0, i1);
        range(std::min(ay, by) - rr, std::max(ay, by) + rr, w.oy(), j0, j1);
        range(std::min(az, bz) - rr, std::max(az, bz) + rr, w.oz(), k0, k1);
        const float vx = bx - ax, vy = by - ay, vz = bz - az;
        const float vv = std::max(1e-9f, vx * vx + vy * vy + vz * vz);
        for (int k = k0; k <= k1; ++k)
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i) {
                    float x, y, z;
                    w.cellCentre(i, j, k, x, y, z);
                    float t = ((x - ax) * vx + (y - ay) * vy + (z - az) * vz) / vv;
                    t = std::max(0.f, std::min(1.f, t));
                    const float ex = ax + t * vx - x, ey = ay + t * vy - y, ez = az + t * vz - z;
                    if (ex * ex + ey * ey + ez * ez <= rr * rr) put(i, j, k, m);
                }
    }
    // A noisy ellipsoid, `fill` of it solid: canopies, bushes, hedges, rocks.
    void blob(float cx, float cy, float cz, float rx, float ry, float rz, float fill, uint32_t s,
              uint8_t m, uint8_t m2 = M_NONE) {
        int i0, i1, j0, j1, k0, k1;
        range(cx - rx * 1.2f, cx + rx * 1.2f, w.ox(), i0, i1);
        range(cy - ry * 1.2f, cy + ry * 1.2f, w.oy(), j0, j1);
        range(cz - rz * 1.2f, cz + rz * 1.2f, w.oz(), k0, k1);
        for (int k = k0; k <= k1; ++k)
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i) {
                    float x, y, z;
                    w.cellCentre(i, j, k, x, y, z);
                    const float ex = (x - cx) / rx, ey = (y - cy) / ry, ez = (z - cz) / rz;
                    const float d = ex * ex + ey * ey + ez * ez;
                    // A lumpy surface at ~0.6 m, not a sphere.
                    const float lump = 0.30f * (vnoise(x * 1.7f + z * 0.9f, y * 1.7f - z * 0.7f, s) - 0.5f);
                    if (d > 1.f + lump) continue;
                    if (fill < 1.f && h01(i, j, k, s) > fill) continue;
                    put(i, j, k, (m2 != M_NONE && h01(i, j, k, s + 7u) < 0.35f) ? m2 : m);
                }
    }
};

}  // namespace

// ============================================================== the town
void carveDock(VoxelWorld& w, float sx, float sy, float floorZ, float a, float wallM) {
    const float c = w.cell(), t = std::max(c, 0.12f);
    int x0, y0, z0, x1, y1, z1;
    w.worldToCell(sx - 2.5f, sy - 2.5f, floorZ - c, x0, y0, z0);
    w.worldToCell(sx + 2.5f, sy + 2.5f, floorZ + 5.f, x1, y1, z1);
    for (int z = z0; z <= z1; ++z)
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) {
                float wx, wy, wz;
                w.cellCentre(x, y, z, wx, wy, wz);
                const float m = std::max(std::fabs(wx - sx), std::fabs(wy - sy));
                if (wz > floorZ) {
                    const bool wall = m >= a && m < a + t && wz < floorZ + wallM;
                    w.set(x, y, z, wall);
                    if (wall) { w.setMat(x, y, z, M_METAL); w.setTex(x, y, z, 0.5f); }
                } else if (m < a + t && wz > floorZ - c) {
                    // THE FLOOR: one whole layer, its top at floorZ, under the
                    // walls too. Painting only what was solid there left the
                    // ground's own tufts standing on the pad, white, wherever
                    // floorZ is a cell over the ground (the region's is), and a
                    // gap under the walls.
                    w.set(x, y, z, true);
                    w.setMat(x, y, z, m < a ? M_PAINT : M_METAL);
                    w.setTex(x, y, z, m < a ? texOf(M_PAINT) : 0.5f);
                }
            }
}

void genTown(VoxelWorld& w, const TownParams& p, WorldSpawn* spawn) {
    const float c = p.cell, S = p.sizeM;
    const int n = int(S / c), nz = int(p.heightM / c);
    w.init(c, 0, 0, 0, n, n, nz);
    w.enableMaterials();
    Painter P(w);
    std::mt19937 rng(p.seed * 7919u + 13u);
    std::uniform_real_distribution<float> U(0.f, 1.f);
    auto u = [&](float a, float b) { return a + (b - a) * U(rng); };
    const float g = c;                         // the ground's top (one-cell slab)

    // --- the street grid, centred in the plot -----------------------------
    // Centre lines: stX are the streets running north-south (constant x),
    // stY east-west. Spacing and offset drawn per seed and per axis: with one
    // fixed grid every seed had the same streets, the same junction to start
    // at and the same 79 m route to the goal (the generator sweep).
    std::vector<float> stX, stY;
    auto layout = [&](std::vector<float>& v) {
        const float bm = p.blockM * u(0.88f, 1.12f);
        const int k = std::max(1, int((S - 20.f) / bm) + 1);
        const float first = (S - float(k - 1) * bm) * 0.5f + u(-4.f, 4.f);
        for (int i = 0; i < k; ++i) v.push_back(first + float(i) * bm + (i ? u(-3.f, 3.f) : 0.f));
    };
    layout(stX); layout(stY);
    const float half = p.roadM * 0.5f, outer = half + p.pavementM;
    auto nearIn = [&](const std::vector<float>& v, float q, float& d) {
        d = 1e9f; float best = 0;
        for (float s : v) if (std::fabs(q - s) < d) { d = std::fabs(q - s); best = s; }
        return best;
    };

    // Ground: lawn, carriageway, raised pavement with a kerb, and the paint.
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            float x, y, z;
            w.cellCentre(i, j, 0, x, y, z);
            float dxv, dyh;
            const float sxv = nearIn(stX, x, dxv), syh = nearIn(stY, y, dyh);
            (void)sxv; (void)syh;
            const bool roadV = dxv < half, roadH = dyh < half;
            const bool pavV = dxv < outer, pavH = dyh < outer;
            if (roadV || roadH) {
                uint8_t m = M_ASPHALT;
                const bool inter = roadV && roadH;
                // dashed centre lines, 3 m on, 3 m off
                if (!inter && roadV && dxv < c * 0.6f && !pavH && std::fmod(y + 100.f, 6.f) < 3.f) m = M_PAINT;
                if (!inter && roadH && dyh < c * 0.6f && !pavV && std::fmod(x + 100.f, 6.f) < 3.f) m = M_PAINT;
                // zebra crossings just outside each junction: bars along the traffic
                if (roadV && !roadH && dyh > outer + 0.4f && dyh < outer + 3.4f &&
                    dxv < half - 0.3f && (int(std::floor((x + 100.f) / 0.5f)) & 1) == 0) m = M_PAINT;
                if (roadH && !roadV && dxv > outer + 0.4f && dxv < outer + 3.4f &&
                    dyh < half - 0.3f && (int(std::floor((y + 100.f) / 0.5f)) & 1) == 0) m = M_PAINT;
                P.put(i, j, 0, m);
            } else if (pavV || pavH) {
                P.put(i, j, 0, M_CONCRETE);
                const bool kerb = (pavV && dxv < half + c * 1.5f) || (pavH && dyh < half + c * 1.5f);
                P.put(i, j, 1, kerb ? M_KERB : M_CONCRETE);
            } else {
                P.put(i, j, 0, M_GRASS);
            }
        }

    // --- lots and houses ----------------------------------------------------
    // A 1 m reservation grid, so no two lots overlap and nothing is built on
    // a street.
    const int rn = int(S) + 1;
    std::vector<uint8_t> taken(size_t(rn) * rn, 0);
    for (int y = 0; y < rn; ++y)
        for (int x = 0; x < rn; ++x) {
            float dv, dh;
            nearIn(stX, float(x) + 0.5f, dv); nearIn(stY, float(y) + 0.5f, dh);
            if (dv < outer + 0.4f || dh < outer + 0.4f) taken[size_t(y) * rn + x] = 1;
        }
    // Cells whose CENTRES are inside the rectangle. Rounding the edges
    // outward took the pavement's margin cell into every lot once the
    // streets stopped sitting on whole metres, and refused nearly all of
    // them (2 houses in a 96 m town).
    auto isFree = [&](float x0, float y0, float x1, float y1) {
        if (x0 < 1.f || y0 < 1.f || x1 > S - 1.f || y1 > S - 1.f) return false;
        for (int y = int(std::ceil(y0 - 0.5f)); y <= int(std::floor(y1 - 0.5f)); ++y)
            for (int x = int(std::ceil(x0 - 0.5f)); x <= int(std::floor(x1 - 0.5f)); ++x)
                if (taken[size_t(y) * rn + x]) return false;
        return true;
    };
    auto reserve = [&](float x0, float y0, float x1, float y1) {
        for (int y = std::max(0, int(y0)); y <= std::min(rn - 1, int(y1)); ++y)
            for (int x = std::max(0, int(x0)); x <= std::min(rn - 1, int(x1)); ++x)
                taken[size_t(y) * rn + x] = 1;
    };

    struct House { float x0, y0, x1, y1, eave; int front; };   // front: 0 -x, 1 +x, 2 -y, 3 +y
    std::vector<House> houses;

    // One house: walls, gable roof, framed windows, a door, a chimney.
    auto buildHouse = [&](float x0, float y0, float x1, float y1, int front) {
        const int storeys = U(rng) < 0.6f ? 2 : 1;
        const float wallH = 2.7f * float(storeys) + 0.3f;
        const uint8_t wallM = U(rng) < 0.45f ? M_BRICK : (U(rng) < 0.6f ? M_PLASTER : M_PLASTER2);
        const uint8_t roofM = U(rng) < 0.6f ? M_ROOF : M_ROOF2;
        const float pitch = u(0.55f, 0.85f), o = 0.35f;
        const bool ridgeX = (x1 - x0) >= (y1 - y0);
        P.box(x0, y0, g, x1, y1, g + wallH, wallM);
        // Roof: the ridge along the long side; overhangs are a thin shell.
        const float halfD = (ridgeX ? (y1 - y0) : (x1 - x0)) * 0.5f + o;
        const float mid = ridgeX ? (y0 + y1) * 0.5f : (x0 + x1) * 0.5f;
        int i0, i1, j0, j1;
        P.range(x0 - o, x1 + o, w.ox(), i0, i1);
        P.range(y0 - o, y1 + o, w.oy(), j0, j1);
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                float x, y, z;
                w.cellCentre(i, j, 0, x, y, z);
                const float d = std::fabs((ridgeX ? y : x) - mid);
                const float top = g + wallH + (halfD - d) * pitch;
                const bool inside = x >= x0 && x <= x1 && y >= y0 && y <= y1;
                int kt, kb, tmp;
                w.worldToCell(x, y, top, tmp, tmp, kt);
                w.worldToCell(x, y, inside ? g + wallH : top - 0.26f, tmp, tmp, kb);
                for (int k = kb; k <= kt; ++k) P.put(i, j, k, (k >= kt - 1) ? roofM : wallM);
            }
        // Windows on every facade, a door on the front one.
        int fi0, fi1, fj0, fj1, fk0, fk1;
        P.range(x0, x1, w.ox(), fi0, fi1);
        P.range(y0, y1, w.oy(), fj0, fj1);
        P.range(g, g + wallH, w.oz(), fk0, fk1);
        for (int face = 0; face < 4; ++face) {
            const bool alongY = face < 2;          // the facade runs along y
            const float a0 = alongY ? y0 : x0, a1 = alongY ? y1 : x1;
            const float len = a1 - a0;
            const int nw = std::max(1, int((len - 1.2f) / 2.6f));
            const float step = len / float(nw);
            const int doorAt = (face == front) ? nw / 2 : -1;
            for (int s = 0; s < storeys; ++s)
                for (int q = 0; q < nw; ++q) {
                    const float ac = a0 + step * (float(q) + 0.5f);
                    const bool door = s == 0 && q == doorAt;
                    const float hw = door ? 0.5f : 0.55f;
                    const float zb = door ? g : g + 0.9f + 2.7f * float(s);
                    const float zt = door ? g + 2.1f : zb + (s == 0 ? 1.3f : 1.2f);
                    int la, lb, ka, kb2, tmp;
                    if (alongY) { w.worldToCell(0, ac - hw, zb, tmp, la, ka); w.worldToCell(0, ac + hw, zt, tmp, lb, kb2); }
                    else        { w.worldToCell(ac - hw, 0, zb, la, tmp, ka); w.worldToCell(ac + hw, 0, zt, lb, tmp, kb2); }
                    for (int l = la - 1; l <= lb + 1; ++l)
                        for (int k = ka - 1; k <= kb2 + 1; ++k) {
                            int oi, oj, ii, ij;
                            if (face == 0)      { oi = fi0; ii = fi0 + 1; oj = ij = l; }
                            else if (face == 1) { oi = fi1; ii = fi1 - 1; oj = ij = l; }
                            else if (face == 2) { oj = fj0; ij = fj0 + 1; oi = ii = l; }
                            else                { oj = fj1; ij = fj1 - 1; oi = ii = l; }
                            if (k < fk0 || k > fk1) continue;
                            const bool in = l >= la && l <= lb && k >= ka && k <= kb2;
                            if (in) {                          // recessed one cell
                                P.clear(oi, oj, k);
                                P.put(ii, ij, k, door ? M_DOOR : M_GLASS);
                            } else if (!(door && k < ka)) {
                                w.setMat(oi, oj, k, M_FRAME);
                                w.setTex(oi, oj, k, texOf(M_FRAME));
                            }
                        }
                }
        }
        // Chimney near one gable end, through the roof.
        {
            const float ridgeTop = g + wallH + halfD * pitch;
            const float t = u(0.15f, 0.3f);
            const float cx = ridgeX ? x0 + (x1 - x0) * t : mid + u(-0.8f, 0.8f);
            const float cy = ridgeX ? mid + u(-0.8f, 0.8f) : y0 + (y1 - y0) * t;
            P.box(cx - 0.3f, cy - 0.3f, g + wallH, cx + 0.3f, cy + 0.3f, ridgeTop + 0.9f, M_BRICK);
        }
        houses.push_back({x0, y0, x1, y1, g + wallH, front});
    };

    // Fence along a line: posts, two rails, pickets every second cell.
    auto fence = [&](float ax, float ay, float bx, float by) {
        const float L = std::hypot(bx - ax, by - ay);
        if (L < 0.5f) return;
        const float ux = (bx - ax) / L, uy = (by - ay) / L;
        for (float s = 0.f; s <= L; s += 2.f)
            P.box(ax + ux * s - 0.06f, ay + uy * s - 0.06f, g, ax + ux * s + 0.06f, ay + uy * s + 0.06f, g + 1.15f, M_FENCE);
        for (float z : {0.35f, 0.85f})
            P.capsule(ax, ay, g + z, bx, by, g + z, 0.03f, M_FENCE);
        for (float s = 0.f; s <= L; s += 2.f * c)
            P.capsule(ax + ux * s, ay + uy * s, g, ax + ux * s, ay + uy * s, g + 1.0f, 0.02f, M_FENCE);
    };
    auto hedge = [&](float ax, float ay, float bx, float by) {
        const float L = std::hypot(bx - ax, by - ay);
        const float hh = u(1.0f, 1.7f);
        for (float s = 0.f; s <= L; s += 0.5f) {
            const float x = ax + (bx - ax) * s / std::max(L, 1e-3f), y = ay + (by - ay) * s / std::max(L, 1e-3f);
            P.blob(x, y, g + hh * 0.5f, 0.45f, 0.45f, hh * 0.55f, 0.9f, hash3(int(x * 8), int(y * 8), 1, p.seed), M_HEDGE);
        }
    };
    // Street trees are lifted clear of traffic, as real ones are: their
    // canopies hung to ~2 m over the carriageway, at flight height.
    auto tree = [&](float x, float y, float scale, bool street = false) {
        const float th = street ? u(3.8f, 4.6f) : u(2.4f, 3.4f) * scale;
        P.cylZ(x, y, g, g + th, 0.14f * scale, M_BARK);
        const uint32_t s = hash3(int(x * 10), int(y * 10), 3, p.seed);
        const uint8_t leaf = (s & 1) ? M_LEAF : M_LEAF2;
        P.blob(x, y, g + th + 1.3f * scale, u(1.7f, 2.4f) * scale, u(1.7f, 2.4f) * scale,
               u(1.4f, 1.9f) * scale, 0.82f, s, leaf, leaf == M_LEAF ? M_LEAF2 : M_LEAF);
        // a few limbs into the canopy
        for (int b = 0; b < 3; ++b) {
            const float a = u(0.f, 6.283f);
            P.capsule(x, y, g + th * 0.85f, x + std::cos(a) * 1.1f * scale, y + std::sin(a) * 1.1f * scale,
                      g + th + 0.8f * scale, 0.06f * scale, M_BARK);
        }
    };

    // Lots along both sides of every street, both directions.
    for (int dir = 0; dir < 2; ++dir)                       // 0: street along y, 1: along x
        for (float sc : (dir == 0 ? stX : stY))
            for (int side = -1; side <= 1; side += 2) {
                // As deep as fits: half the block to the next street that way
                // (so the block takes a row of lots from each side), or to
                // the edge of the plot. Lots deeper than half a block let one
                // side take the whole block: ~10 houses in a 96 m town.
                const std::vector<float>& L = dir == 0 ? stX : stY;
                float lim = 1e9f;
                for (float o : L) if ((o - sc) * float(side) > 0.f) lim = std::min(lim, std::fabs(o - sc));
                const float room = lim < 1e8f ? (lim - 2.f * outer - 1.0f) * 0.5f
                                              : (side > 0 ? S - sc : sc) - outer - 1.5f;
                if (room < 9.f) continue;
                // THE BLOCK SIDES, SPLIT EVENLY: the free spans along this
                // street between the cross streets' pavements, each cut into
                // lots of ~12.5 m. Stepping 3 m at a time past anything taken
                // fitted one lot where a block side had room for 1.7.
                std::vector<std::pair<float, float>> lotsAt;
                {
                    std::vector<float> cross = dir == 0 ? stY : stX;
                    std::sort(cross.begin(), cross.end());
                    float a0 = 1.5f;
                    cross.push_back(S + outer + 1.0f);
                    for (float cs : cross) {
                        const float a1 = std::min(S - 1.5f, cs - outer - 0.7f);
                        const float len = a1 - a0;
                        if (len >= 10.f) {
                            const int nl = std::max(1, int(len / 12.5f));
                            const float fr = len / float(nl);
                            for (int q = 0; q < nl; ++q) lotsAt.push_back({a0 + fr * float(q), fr - 0.4f});
                        }
                        a0 = cs + outer + 0.7f;
                    }
                }
                for (const auto& lot : lotsAt) {
                    const float a = lot.first;
                    const float frontage = lot.second, depth = std::min(u(13.f, 15.f), room);
                    // the lot rectangle: across from the pavement, along the street
                    const float n0 = sc + float(side) * (outer + 0.5f);
                    const float n1 = n0 + float(side) * depth;
                    float x0, y0, x1, y1;
                    if (dir == 0) { x0 = std::min(n0, n1); x1 = std::max(n0, n1); y0 = a; y1 = a + frontage; }
                    else          { y0 = std::min(n0, n1); y1 = std::max(n0, n1); x0 = a; x1 = a + frontage; }
                    if (!isFree(x0, y0, x1, y1)) continue;
                    reserve(x0 - 0.2f, y0 - 0.2f, x1 + 0.2f, y1 + 0.2f);
                    // The house, set back from the street.
                    const float back = u(3.2f, 4.8f);
                    const float hw = u(7.0f, 9.0f) * 0.5f, hd = std::min(u(7.5f, 9.5f), depth - back - 1.6f);
                    const float am = (dir == 0 ? (y0 + y1) : (x0 + x1)) * 0.5f + u(-1.f, 1.f);
                    const float f0 = n0 + float(side) * back, f1 = f0 + float(side) * hd;
                    int front;
                    float hx0, hy0, hx1, hy1;
                    if (dir == 0) {
                        hx0 = std::min(f0, f1); hx1 = std::max(f0, f1); hy0 = am - hw; hy1 = am + hw;
                        front = side < 0 ? 1 : 0;
                    } else {
                        hy0 = std::min(f0, f1); hy1 = std::max(f0, f1); hx0 = am - hw; hx1 = am + hw;
                        front = side < 0 ? 3 : 2;
                    }
                    buildHouse(hx0, hy0, hx1, hy1, front);
                    // A driveway beside the house where it fits in the lot,
                    // otherwise a path to the front door; a gap in the
                    // boundary for either.
                    const float lo = dir == 0 ? y0 : x0, hi = dir == 0 ? y1 : x1;
                    float dw0 = am + hw + 0.6f, dw1 = dw0 + 3.f;
                    float to = f0;                               // to the house front
                    if (dw1 > hi - 0.3f) { dw0 = am - 0.6f; dw1 = am + 0.6f; }
                    if (dir == 0) P.box(std::min(n0, to), dw0, 0.f, std::max(n0, to), dw1, 0.01f, M_CONCRETE);
                    else          P.box(dw0, std::min(n0, to), 0.f, dw1, std::max(n0, to), 0.01f, M_CONCRETE);
                    const float fl = n0 + float(side) * 0.3f;
                    const bool useHedge = U(rng) < 0.45f;
                    auto edge = [&](float s0, float s1) {
                        if (s1 - s0 < 0.6f) return;
                        if (dir == 0) { if (useHedge) hedge(fl, s0, fl, s1); else fence(fl, s0, fl, s1); }
                        else          { if (useHedge) hedge(s0, fl, s1, fl); else fence(s0, fl, s1, fl); }
                    };
                    edge(lo + 0.3f, dw0 - 0.2f);
                    edge(dw1 + 0.2f, hi - 0.3f);
                    // Side boundary: a hedge, sometimes.
                    if (U(rng) < 0.5f) {
                        if (dir == 0) hedge(std::min(n0, n1), lo + 0.3f, std::max(n0, n1), lo + 0.3f);
                        else          hedge(lo + 0.3f, std::min(n0, n1), lo + 0.3f, std::max(n0, n1));
                    }
                    // A garden tree behind the house, or in front.
                    if (U(rng) < 0.75f) {
                        const float tn = U(rng) < 0.6f ? f1 + float(side) * u(1.5f, 2.5f)
                                                       : n0 + float(side) * u(1.5f, back - 1.f);
                        const float ta = am + u(-hw, hw);
                        if (dir == 0) tree(tn, ta, u(0.8f, 1.15f)); else tree(ta, tn, u(0.8f, 1.15f));
                    }
                }
            }

    // --- street furniture -------------------------------------------------
    auto carAt = [&](float x, float y, bool alongY) {
        static const uint8_t cols[] = {M_CAR_RED, M_CAR_BLUE, M_CAR_WHITE, M_CAR_DARK, M_CAR_DARK, M_CAR_WHITE};
        const uint8_t col = cols[std::uniform_int_distribution<int>(0, 5)(rng)];
        const float L = u(4.0f, 4.6f) * 0.5f, W = 0.9f;
        auto bx = [&](float a0, float b0, float z0, float a1, float b1, float z1, uint8_t m) {
            if (alongY) P.box(x + a0, y + b0, z0, x + a1, y + b1, z1, m);
            else        P.box(x + b0, y + a0, z0, x + b1, y + a1, z1, m);
        };
        bx(-W, -L, g + 0.3f, W, L, g + 1.0f, col);                         // body
        bx(-W + 0.12f, -L * 0.55f, g + 1.0f, W - 0.12f, L * 0.45f, g + 1.45f, M_GLASS);  // cabin
        bx(-W + 0.12f, -L * 0.5f, g + 1.42f, W - 0.12f, L * 0.4f, g + 1.5f, col);       // roof
        for (int a = -1; a <= 1; a += 2)
            for (int b = -1; b <= 1; b += 2)
                bx(float(a) * W - 0.05f, float(b) * (L - 0.8f) - 0.32f, g, float(a) * W + 0.05f,
                   float(b) * (L - 0.8f) + 0.32f, g + 0.6f, M_TYRE);
    };
    struct Pole { float x, y; };
    for (int dir = 0; dir < 2; ++dir)
        for (float sc : (dir == 0 ? stX : stY)) {
            auto at = [&](float across, float along, float& x, float& y) {
                if (dir == 0) { x = sc + across; y = along; } else { x = along; y = sc + across; }
            };
            auto inJunction = [&](float along, float pad) {
                float d; nearIn(dir == 0 ? stY : stX, along, d); return d < outer + pad;
            };
            // street trees and lamps on one side, poles on the other
            for (float a = 4.f; a < S - 2.f; a += u(9.f, 12.f)) {
                if (inJunction(a, 2.f)) continue;
                float x, y; at(-(outer - 0.7f), a, x, y);
                tree(x, y, u(0.9f, 1.2f), true);
            }
            for (float a = 8.f; a < S - 2.f; a += 22.f) {
                if (inJunction(a, 1.f)) continue;
                float x, y, ax, ay; at(outer - 0.5f, a, x, y); at(half - 0.4f, a, ax, ay);
                P.cylZ(x, y, g, g + 5.8f, 0.07f, M_METAL);
                P.capsule(x, y, g + 5.7f, ax, ay, g + 5.6f, 0.04f, M_METAL);
                P.box(ax - 0.2f, ay - 0.2f, g + 5.42f, ax + 0.2f, ay + 0.2f, g + 5.58f, M_METAL);
            }
            // parked cars in the kerb lane
            for (int k = 0; k < p.carsPerStreet; ++k) {
                const float a = u(4.f, S - 4.f);
                if (inJunction(a, 3.f)) continue;
                float x, y; at((U(rng) < 0.5f ? -1.f : 1.f) * (half - 1.3f), a, x, y);
                carAt(x, y, dir == 0);
            }
            if (!p.powerLines) continue;
            // Wooden poles and three wires, sagging between them.
            std::vector<Pole> poles;
            for (float a = 3.f; a < S - 1.f; a += u(24.f, 30.f)) {
                if (inJunction(a, 1.f)) a += outer * 2.f + 2.f;
                if (a >= S - 1.f) break;
                float x, y; at(-(outer - 0.3f), a, x, y);
                P.cylZ(x, y, g, g + 8.2f, 0.13f, M_WOOD);
                float ex0, ey0, ex1, ey1;
                at(-(outer - 0.3f) - 0.8f, a, ex0, ey0); at(-(outer - 0.3f) + 0.8f, a, ex1, ey1);
                P.capsule(ex0, ey0, g + 7.7f, ex1, ey1, g + 7.7f, 0.05f, M_WOOD);
                poles.push_back({x, y});
            }
            for (size_t q = 0; q + 1 < poles.size(); ++q)
                for (int k = -1; k <= 1; ++k) {
                    float ox = 0, oy = 0;
                    if (dir == 0) ox = 0.75f * float(k); else oy = 0.75f * float(k);
                    const Pole& A = poles[q]; const Pole& B = poles[q + 1];
                    const int segs = 24;
                    for (int sgi = 0; sgi < segs; ++sgi) {
                        const float t0 = float(sgi) / segs, t1 = float(sgi + 1) / segs;
                        const float sag0 = 0.45f * 4.f * t0 * (1.f - t0), sag1 = 0.45f * 4.f * t1 * (1.f - t1);
                        P.capsule(A.x + ox + (B.x - A.x) * t0, A.y + oy + (B.y - A.y) * t0, g + 7.75f - sag0,
                                  A.x + ox + (B.x - A.x) * t1, A.y + oy + (B.y - A.y) * t1, g + 7.75f - sag1,
                                  0.02f, M_WIRE);
                    }
                }
            // Service drops: pole to the nearest house's eave, across a garden.
            for (const Pole& pl : poles) {
                const House* best = nullptr; float bd = 1e9f;
                for (const House& h : houses) {
                    const float hx = (h.x0 + h.x1) * 0.5f, hy = (h.y0 + h.y1) * 0.5f;
                    const float d = std::hypot(hx - pl.x, hy - pl.y);
                    if (d < bd) { bd = d; best = &h; }
                }
                if (!best || bd > 22.f) continue;
                const float tx = std::max(best->x0, std::min(best->x1, pl.x));
                const float ty = std::max(best->y0, std::min(best->y1, pl.y));
                const float L = std::hypot(tx - pl.x, ty - pl.y);
                const int segs = std::max(4, int(L / 0.5f));
                for (int sgi = 0; sgi < segs; ++sgi) {
                    const float t0 = float(sgi) / segs, t1 = float(sgi + 1) / segs;
                    const float z0 = g + 7.4f + (best->eave - g - 7.4f) * t0 - 0.5f * 4.f * t0 * (1.f - t0);
                    const float z1 = g + 7.4f + (best->eave - g - 7.4f) * t1 - 0.5f * 4.f * t1 * (1.f - t1);
                    P.capsule(pl.x + (tx - pl.x) * t0, pl.y + (ty - pl.y) * t0, z0,
                              pl.x + (tx - pl.x) * t1, pl.y + (ty - pl.y) * t1, z1, 0.02f, M_WIRE);
                }
            }
        }

    if (spawn) {
        spawn->sx = stX.front(); spawn->sy = stY.front(); spawn->sGround = g;
        spawn->gx = stX.back(); spawn->gy = stY.back(); spawn->gGround = g;
        if (stX.size() == 1 && stY.size() == 1) { spawn->gx = stX.front(); spawn->gy = S - 6.f; }
    }
}

// ============================================================ the woodland
void genWoodland(VoxelWorld& w, const WoodlandParams& p, WorldSpawn* spawn) {
    const float c = p.cell, S = p.sizeM;
    const int n = int(S / c), nz = int((p.heightM - p.zBase) / c);
    w.init(c, 0, 0, p.zBase, n, n, nz);
    w.enableMaterials();
    Painter P(w);
    const uint32_t sd = p.seed * 2654435761u + 17u;
    std::mt19937 rng(p.seed * 104729u + 3u);
    std::uniform_real_distribution<float> U(0.f, 1.f);
    auto u = [&](float a, float b) { return a + (b - a) * U(rng); };

    // --- features that shape the ground -----------------------------------
    const float ph1 = u(0.f, 6.283f), ph2 = u(0.f, 6.283f), ph3 = u(0.f, 6.283f);
    const float streamX0 = S * u(0.58f, 0.70f), streamHalf = u(0.8f, 1.3f);
    auto streamX = [&](float y) { return streamX0 + 7.f * std::sin(y / 13.f + ph1) + 2.5f * std::sin(y / 5.3f + ph2); };
    const float trailX0 = S * u(0.22f, 0.34f);
    auto trailX = [&](float y) { return trailX0 + 5.f * std::sin(y / 17.f + ph3) + 1.5f * std::sin(y / 6.1f + ph1); };
    struct Clearing { float x, y, r; };
    std::vector<Clearing> clear;
    for (int k = 0; k < 3; ++k) clear.push_back({u(10.f, S - 10.f), u(10.f, S - 10.f), u(5.f, 8.5f)});
    if (p.trail) clear.push_back({trailX(6.f), 6.f, 5.5f});      // where the trail starts

    // A tile of a larger world: its ground, and where it may be wooded.
    const bool tile = bool(p.groundAt);
    const float X0 = p.x0, Y0 = p.y0;
    auto mayGrow = [&](float x, float y) { return !p.wooded || p.wooded(X0 + x, Y0 + y); };
    auto streamD = [&](float x, float y) { return (p.stream && !tile) ? std::fabs(x - streamX(y)) : 1e9f; };
    auto trailD = [&](float x, float y) { return p.trail ? std::fabs(x - trailX(y)) : 1e9f; };
    auto inClearing = [&](float x, float y, float pad) {
        for (const Clearing& k : clear) if (std::hypot(x - k.x, y - k.y) < k.r + pad) return true;
        return false;
    };
    // Ground height: rolling relief, fine bumps, the stream's valley.
    auto ground = [&](float x, float y) {
        if (tile) return p.groundAt(X0 + x, Y0 + y);
        float h = 1.2f + p.hillM * fbm(x / 26.f, y / 26.f, sd, 4) + 0.12f * fbm(x / 3.f, y / 3.f, sd + 5u, 2);
        const float d = streamD(x, y), bank = streamHalf + 2.2f;
        if (d < bank) { const float k = 1.f - d / bank; h -= 0.9f * k * k * (3.f - 2.f * k); }
        return std::max(0.3f, h);
    };
    const float waterOffset = 0.3f;   // the water's surface above the deepest bed

    // --- the ground --------------------------------------------------------
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            float x, y, z;
            w.cellCentre(i, j, 0, x, y, z);
            const float h = ground(x, y);
            int kt, tmp;
            w.worldToCell(x, y, h, tmp, tmp, kt);
            const float sdist = streamD(x, y), tdist = trailD(x, y);
            // Two fields decide the floor: how damp, and where rock shows.
            const float damp = fbm((X0 + x) / 7.f, (Y0 + y) / 7.f, sd + 11u, 3);
            const float rock = fbm((X0 + x) / 5.f, (Y0 + y) / 5.f, sd + 23u, 3);
            const bool open = inClearing(x, y, 0.f);
            uint8_t top;
            if (sdist < streamHalf + 0.6f)          top = (damp > 0.f) ? M_GRAVEL : M_DIRT;
            else if (tdist < 0.75f)                 top = M_DIRT;
            else if (rock > 0.48f)                  top = M_ROCK;
            else if (open || sdist < streamHalf + 2.f || damp > 0.38f) top = M_GRASS;
            else if (damp > -0.12f)                 top = M_MOSS;
            else                                    top = M_LITTER;
            // Three cells deep, so the side of a step in the relief is the
            // same ground as its top, not a band of bare dirt.
            for (int k = 0; k <= kt; ++k) P.put(i, j, k, k >= kt - 2 ? top : M_DIRT);
            // Low cover: bilberry and fern in the wood, tufts in the open --
            // detail at the 12.5 cm scale, under the flight height.
            if (tdist > 1.0f && sdist > streamHalf + 0.4f && top != M_ROCK && mayGrow(x, y)) {
                const float r = h01(i + int(std::lround(X0 / c)), j + int(std::lround(Y0 / c)), 1, sd + 31u);
                if (!open && r < 0.07f) {
                    const int hgt = r < 0.03f ? 2 : 1;
                    for (int k = 1; k <= hgt; ++k) P.put(i, j, kt + k, r < 0.035f ? M_LEAF2 : M_HEDGE);
                } else if (open && r < 0.10f) {
                    P.put(i, j, kt + 1, M_GRASS);
                }
            }
            // The stream: water up to a level surface over its bed.
            if (sdist < streamHalf) {
                // LEVEL across the width: the surface over the deepest bed,
                // on the centre line. Following the bed's curve put a step
                // in the middle of the stream that caught the sky as a line.
                const float surf = ground(streamX(y), y) + waterOffset;
                int ks; w.worldToCell(x, y, surf, tmp, tmp, ks);
                for (int k = kt + 1; k <= ks; ++k) P.put(i, j, k, M_WATER);
            }
        }

    // --- trees ---------------------------------------------------------------
    auto conifer = [&](float x, float y) {
        const float g = ground(x, y);
        const float H = u(10.f, 19.f), r = 0.09f + 0.011f * H;
        // The trunk TAPERS to a cell's width at the tip. At full width to the
        // top, with the leader inside it, every spruce ended in a bare stump
        // above its crown (seen from the air: a wood of sawn-off poles). The
        // lowest third keeps its width: what flies through the wood at 1.5-3 m
        // meets the trunks it always did. No draws are taken here, so every
        // other tree, twig and stone stays where it was.
        const float straight = 0.35f * H;
        P.cylZ(x, y, g - 0.2f, g + straight, r, M_BARK);
        for (float z = straight; z < H; z += w.cell())
            P.cylZ(x, y, g + z - 0.5f * w.cell(), g + std::min(H, z + w.cell()), r * (H - z) / (H - straight), M_BARK);
        const float cb = u(1.6f, 3.6f), rmax = u(1.6f, 2.5f);
        // Dead twigs on the bare lower trunk: thin, grey, hard to see.
        for (int k = 0; k < 6; ++k) {
            const float z = g + u(0.9f, cb), a = u(0.f, 6.283f), L = u(0.4f, 1.0f);
            P.capsule(x, y, z, x + std::cos(a) * L, y + std::sin(a) * L, z - 0.15f * L, 0.02f, M_DEADWOOD);
        }
        // Whorls: branches drooping out, needles on their outer part.
        for (float z = g + cb; z < g + H - 0.6f; z += u(0.42f, 0.6f)) {
            const float frac = (z - g - cb) / std::max(0.5f, H - cb);
            const float R = rmax * std::pow(std::max(0.f, 1.f - frac), 0.9f) + 0.25f;
            const int nb = 5 + int(U(rng) * 3.f);
            const float a0 = u(0.f, 6.283f);
            for (int b = 0; b < nb; ++b) {
                const float a = a0 + 6.283f * float(b) / float(nb) + u(-0.25f, 0.25f);
                const float L = R * u(0.8f, 1.1f);
                const float ex = x + std::cos(a) * L, ey = y + std::sin(a) * L, ez = z - 0.32f * L;
                P.capsule(x, y, z, ex, ey, ez, 0.03f, M_BARK);
                P.capsule(x + std::cos(a) * L * 0.3f, y + std::sin(a) * L * 0.3f, z - 0.1f * L,
                          ex, ey, ez, 0.15f + 0.05f * (1.f - frac), M_CONIFER);
            }
        }
        P.capsule(x, y, g + H - 0.8f, x, y, g + H + 0.4f, 0.12f, M_CONIFER);   // the leader
    };
    auto broadleaf = [&](float x, float y) {
        const float g = ground(x, y);
        const float H = u(11.f, 17.f), r = u(0.16f, 0.30f), fork = u(3.f, 5.5f);
        const float lean = u(-0.4f, 0.4f), la = u(0.f, 6.283f);
        const float fx = x + std::cos(la) * lean, fy = y + std::sin(la) * lean;
        P.capsule(x, y, g - 0.2f, fx, fy, g + fork, r, M_BARK);
        const uint32_t s0 = hash3(int(x * 10), int(y * 10), 7, sd);
        // A low limb reaching out at head height: the classic snag.
        if (U(rng) < 0.6f) {
            const float a = u(0.f, 6.283f), z = g + u(1.8f, 2.8f), L = u(1.8f, 3.2f);
            const float ex = x + std::cos(a) * L, ey = y + std::sin(a) * L;
            P.capsule(x, y, z, ex, ey, z + 0.5f, 0.06f, M_BARK);
            P.blob(ex, ey, z + 0.7f, 0.7f, 0.7f, 0.5f, 0.7f, s0 + 3u, M_LEAF);
        }
        const int limbs = 2 + int(U(rng) * 3.f);
        for (int l = 0; l < limbs; ++l) {
            const float a = la + 6.283f * float(l) / float(limbs) + u(-0.4f, 0.4f);
            const float tilt = u(0.45f, 0.8f), L = u(3.f, 5.5f);
            const float ex = fx + std::cos(a) * L * std::sin(tilt), ey = fy + std::sin(a) * L * std::sin(tilt);
            const float ez = g + fork + L * std::cos(tilt);
            P.capsule(fx, fy, g + fork, ex, ey, ez, r * 0.55f, M_BARK);
            for (int k = 0; k < 2; ++k) {                 // a second fork
                const float a2 = a + u(-0.7f, 0.7f), L2 = u(1.6f, 2.8f);
                const float tx = ex + std::cos(a2) * L2 * 0.7f, ty = ey + std::sin(a2) * L2 * 0.7f;
                const float tz = std::min(g + H - 1.f, ez + L2 * 0.6f);
                P.capsule(ex, ey, ez, tx, ty, tz, r * 0.28f, M_BARK);
                P.blob(tx, ty, tz + 0.3f, u(1.5f, 2.4f), u(1.5f, 2.4f), u(1.1f, 1.7f), 0.72f,
                       s0 + uint32_t(l * 5 + k), M_LEAF, M_LEAF2);
            }
        }
    };
    auto birch = [&](float x, float y) {
        const float g = ground(x, y);
        const float H = u(9.f, 15.f), r = u(0.07f, 0.13f);
        const float a = u(0.f, 6.283f), lean = u(0.2f, 0.9f);
        const float tx = x + std::cos(a) * lean, ty = y + std::sin(a) * lean;
        P.capsule(x, y, g - 0.2f, tx, ty, g + H, r, M_BIRCH);
        const uint32_t s0 = hash3(int(x * 10), int(y * 10), 9, sd);
        for (int k = 0; k < 5; ++k) {
            const float t = u(0.45f, 0.95f);
            const float bx = x + (tx - x) * t + u(-0.8f, 0.8f), by = y + (ty - y) * t + u(-0.8f, 0.8f);
            P.blob(bx, by, g + H * t, u(0.9f, 1.4f), u(0.9f, 1.4f), u(1.0f, 1.6f), 0.6f, s0 + uint32_t(k), M_LEAF2);
        }
    };

    const float spacing = std::sqrt(10000.f / std::max(50.f, p.stemsPerHa));
    for (float gy = spacing * 0.5f; gy < S; gy += spacing)
        for (float gx = spacing * 0.5f; gx < S; gx += spacing) {
            const float x = gx + u(-0.4f, 0.4f) * spacing, y = gy + u(-0.4f, 0.4f) * spacing;
            if (x < 1.5f || y < 1.5f || x > S - 1.5f || y > S - 1.5f) continue;
            if (inClearing(x, y, 0.5f) || trailD(x, y) < 1.8f || streamD(x, y) < streamHalf + 0.9f) continue;
            if (!mayGrow(x, y)) continue;
            const float r = U(rng);
            if (r < p.coniferFrac) conifer(x, y);
            else if (r < p.coniferFrac + (1.f - p.coniferFrac) * 0.65f) broadleaf(x, y);
            else birch(x, y);
        }

    // --- the understorey ------------------------------------------------------
    const float area = S * S / 10000.f;
    auto spot = [&](float pad, float& x, float& y) {
        for (int t = 0; t < 20; ++t) {
            x = u(1.f, S - 1.f); y = u(1.f, S - 1.f);
            if (trailD(x, y) > pad && streamD(x, y) > streamHalf + 0.3f && mayGrow(x, y)) return true;
        }
        return false;
    };
    for (int k = 0; k < int(160.f * area); ++k) {                // saplings
        float x, y; if (!spot(1.2f, x, y)) continue;
        const float g = ground(x, y), h = u(1.0f, 3.0f);
        P.capsule(x, y, g, x + u(-0.2f, 0.2f), y + u(-0.2f, 0.2f), g + h, 0.025f, M_BARK);
        P.blob(x, y, g + h, u(0.35f, 0.6f), u(0.35f, 0.6f), u(0.35f, 0.55f), 0.7f, uint32_t(k) + sd, M_LEAF2);
    }
    for (int k = 0; k < int(320.f * area); ++k) {                // bushes
        float x, y; if (!spot(1.0f, x, y)) continue;
        const float g = ground(x, y);
        const float rx = u(0.5f, 1.3f), rz = u(0.4f, 0.9f);
        P.blob(x, y, g + rz * 0.6f, rx, rx * u(0.7f, 1.3f), rz, 0.85f, uint32_t(k) * 3u + sd, M_HEDGE, M_LEAF);
    }
    for (int k = 0; k < int(18.f * area); ++k) {                 // fallen logs
        float x, y; if (!spot(1.5f, x, y)) continue;
        const float a = u(0.f, 6.283f), L = u(4.f, 10.f), r = u(0.18f, 0.35f);
        const float ex = std::min(S - 1.f, std::max(1.f, x + std::cos(a) * L));
        const float ey = std::min(S - 1.f, std::max(1.f, y + std::sin(a) * L));
        P.capsule(x, y, ground(x, y) + r * 0.8f, ex, ey, ground(ex, ey) + r * 0.8f, r,
                  U(rng) < 0.5f ? M_DEADWOOD : M_BARK);
        // a broken branch stub sticking up
        const float t = u(0.3f, 0.8f), sx = x + (ex - x) * t, sy = y + (ey - y) * t;
        P.capsule(sx, sy, ground(sx, sy) + r, sx + u(-0.3f, 0.3f), sy + u(-0.3f, 0.3f),
                  ground(sx, sy) + r + u(0.6f, 1.2f), 0.04f, M_DEADWOOD);
    }
    for (int k = 0; k < int(16.f * area); ++k) {                 // stumps
        float x, y; if (!spot(1.2f, x, y)) continue;
        const float g = ground(x, y);
        P.cylZ(x, y, g - 0.2f, g + u(0.35f, 0.8f), u(0.18f, 0.32f), M_DEADWOOD);
    }
    for (int k = 0; k < int(26.f * area); ++k) {                 // boulders
        float x, y; if (!spot(1.5f, x, y)) continue;
        const float r = u(0.5f, 1.4f);
        P.blob(x, y, ground(x, y) + r * 0.25f, r, r * u(0.7f, 1.2f), r * u(0.5f, 0.8f), 1.f,
               uint32_t(k) * 11u + sd, M_ROCK, M_MOSS);
    }

    // A MAINTAINED TRAIL: cut back to 2.6 m over a 2.1 m width, as walking
    // trails are. Without it spruce whorls (up to 2.75 m out, from 1.6 m up)
    // roofed the trail at flight height, and on one seed in forty the goal
    // itself sat inside a spruce (the generator sweep). Ground and water are
    // never cut; a log across the trail is left with a gap sawn through it.
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            float x, y, z;
            w.cellCentre(i, j, 0, x, y, z);
            if (trailD(x, y) >= 1.05f) continue;
            const float g = ground(x, y);
            int k0, k1, tmp;
            w.worldToCell(x, y, g + 0.2f, tmp, tmp, k0);
            w.worldToCell(x, y, g + 2.6f, tmp, tmp, k1);
            for (int k = k0; k <= k1; ++k) {
                if (!w.solid(i, j, k)) continue;
                const uint8_t m = w.matAt(i, j, k);
                if (m == M_WATER || m == M_DIRT || m == M_GRAVEL) continue;
                P.clear(i, j, k);
            }
        }

    if (spawn) {
        spawn->sy = 6.f; spawn->sx = trailX(6.f); spawn->sGround = ground(spawn->sx, spawn->sy);
        spawn->gy = S - 8.f; spawn->gx = trailX(S - 8.f); spawn->gGround = ground(spawn->gx, spawn->gy);
    }
}


// ============================================================== the region
namespace {

float smooth01(float e0, float e1, float x) {
    const float t = std::min(1.f, std::max(0.f, (x - e0) / (e1 - e0)));
    return t * t * (3.f - 2.f * t);
}

// A 2D field over the region on a coarse grid, read bilinearly.
struct Grid2 {
    int n = 0;
    float step = 0.5f;
    std::vector<float> v;
    void init(float S, float st, float fill) { step = st; n = int(S / st) + 2; v.assign(size_t(n) * n, fill); }
    float& at(int i, int j) { return v[size_t(j) * n + i]; }
    float at(int i, int j) const { return v[size_t(j) * n + i]; }
    float sample(float x, float y) const {
        const float fx = std::max(0.f, std::min(float(n - 1.001f), x / step));
        const float fy = std::max(0.f, std::min(float(n - 1.001f), y / step));
        const int i = int(fx), j = int(fy);
        const float a = fx - i, b = fy - j;
        return (at(i, j) * (1 - a) + at(i + 1, j) * a) * (1 - b) + (at(i, j + 1) * (1 - a) + at(i + 1, j + 1) * a) * b;
    }
};

// A smooth line through control points (Catmull-Rom), every `step` m.
std::vector<std::array<float, 2>> spline(const std::vector<std::array<float, 2>>& c, float step) {
    std::vector<std::array<float, 2>> out;
    if (c.size() < 2) return c;
    for (size_t k = 0; k + 1 < c.size(); ++k) {
        const auto& p0 = c[k ? k - 1 : 0];
        const auto& p1 = c[k];
        const auto& p2 = c[k + 1];
        const auto& p3 = c[k + 2 < c.size() ? k + 2 : k + 1];
        const float len = std::hypot(p2[0] - p1[0], p2[1] - p1[1]);
        const int m = std::max(1, int(len / step));
        for (int i = 0; i < m; ++i) {
            const float t = float(i) / float(m), t2 = t * t, t3 = t2 * t;
            std::array<float, 2> q;
            for (int d = 0; d < 2; ++d)
                q[d] = 0.5f * ((2 * p1[d]) + (-p0[d] + p2[d]) * t + (2 * p0[d] - 5 * p1[d] + 4 * p2[d] - p3[d]) * t2 +
                               (-p0[d] + 3 * p1[d] - 3 * p2[d] + p3[d]) * t3);
            out.push_back(q);
        }
    }
    out.push_back(c.back());
    return out;
}

bool isVegetation(uint8_t m) {
    return m == M_LEAF || m == M_LEAF2 || m == M_CONIFER || m == M_BARK || m == M_BIRCH || m == M_DEADWOOD;
}

// THE FOREST: woodland tiles (genWoodland) on the world's own ground H, planted
// only where isForest says, 128 m at a time with an 8 m margin for crowns to
// overhang, in parallel; each tile's core copied in whole, its margin only
// above head height. genRegion's forest, and genPlace's.
void plantForest(VoxelWorld& w, float c, int n, float S, float heightM, float stemsPerHa, unsigned seed, int threads,
                 bool verbose, const std::function<float(float, float)>& H,
                 const std::function<bool(float, float)>& isForest, const char* tag,
                 std::chrono::steady_clock::time_point T0, bool floorToo = true) {
    using clk = std::chrono::steady_clock;
    {
    const float T = 128.f, M = 8.f;
    struct Tile { float x0, y0; int idx; };
    std::vector<Tile> tiles;
    for (int tj = 0; tj * T < S; ++tj)
        for (int ti = 0; ti * T < S; ++ti) {
            bool any = false;
            for (float y = tj * T + 2.f; y < (tj + 1) * T && !any; y += 4.f)
                for (float x = ti * T + 2.f; x < (ti + 1) * T && !any; x += 4.f)
                    if (isForest(x, y)) any = true;
            if (any) tiles.push_back({ti * T, tj * T, tj * 64 + ti});
        }
    unsigned nt = threads > 0 ? unsigned(threads) : std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
    nt = std::max(1u, std::min(nt, unsigned(tiles.size())));
    std::atomic<size_t> next{0};
    std::atomic<int> done{0};
    std::mutex mu;
    const int B = VoxelWorld::BRICK;
    auto work = [&]() {
        for (size_t t; (t = next++) < tiles.size();) {
            const Tile& tl = tiles[t];
            float hmax = 0, hmin = 1e9f;
            for (float y = tl.y0 - M; y <= tl.y0 + T + M; y += 2.f)
                for (float x = tl.x0 - M; x <= tl.x0 + T + M; x += 2.f) {
                    hmax = std::max(hmax, H(x, y));
                    hmin = std::min(hmin, H(x, y));
                }
            WoodlandParams wp;
            wp.cell = c; wp.sizeM = T + 2 * M; wp.heightM = std::min(heightM, hmax + 24.f);
            // Its floor a brick below its lowest ground, on the brick grid.
            const float brickM = VoxelWorld::BRICK * c;
            wp.zBase = std::max(0.f, std::floor((hmin - 1.5f) / brickM) * brickM);
            wp.stemsPerHa = stemsPerHa; wp.seed = seed * 131u + uint32_t(tl.idx);
            wp.x0 = tl.x0 - M; wp.y0 = tl.y0 - M;
            wp.groundAt = H;
            wp.stream = false; wp.trail = false;
            const float cx0 = tl.x0, cy0 = tl.y0, cx1 = tl.x0 + T, cy1 = tl.y0 + T;
            wp.wooded = [&, cx0, cy0, cx1, cy1](float x, float y) {
                return x >= cx0 && x < cx1 && y >= cy0 && y < cy1 && isForest(x, y);
            };
            VoxelWorld tw;
            const auto tg0 = clk::now();
            genWoodland(tw, wp, nullptr);
            tw.compact();            // in this thread: what is copied is already small
            const double tGen = std::chrono::duration<double>(clk::now() - tg0).count();
            // Copy in: the tile's core forest whole (ground and all); and,
            // from the core's open ground and the margin, only what grows
            // above head height -- crowns overhanging a field or the next tile.
            const int oi = int(std::lround(wp.x0 / c)), oj = int(std::lround(wp.y0 / c));
            const int ok = int(std::lround(wp.zBase / c));
            std::vector<int> cls(size_t(tw.nx()) * tw.ny());
            std::vector<float> gnd(cls.size());
            for (int j = 0; j < tw.ny(); ++j)
                for (int i = 0; i < tw.nx(); ++i) {
                    float x, y, z;
                    tw.cellCentre(i, j, 0, x, y, z);
                    x += wp.x0; y += wp.y0;
                    const bool core = x >= cx0 && x < cx1 && y >= cy0 && y < cy1;
                    const bool in = oi + i >= 0 && oj + j >= 0 && oi + i < n && oj + j < n;
                    cls[size_t(j) * tw.nx() + i] = !in ? 0 : (core && isForest(x, y)) ? (floorToo ? 2 : 3) : 1;
                    gnd[size_t(j) * tw.nx() + i] = H(x, y);
                }
            const auto tw0 = clk::now();
            std::lock_guard<std::mutex> lk(mu);
            const auto tc0 = clk::now();
            // Under the tile's floor, its core forest's buried dirt, in whole bricks.
            if (ok > 0)
                for (int bj = 0; bj * B < tw.ny(); ++bj)
                    for (int bi = 0; bi * B < tw.nx(); ++bi) {
                        bool all = true;
                        for (int j = 0; j < B && all; ++j)
                            for (int i = 0; i < B && all; ++i) {
                                const int I = bi * B + i, J = bj * B + j;
                                if (I >= tw.nx() || J >= tw.ny() || cls[size_t(J) * tw.nx() + I] != 2) all = false;
                            }
                        if (all) {
                            w.fillBox(oi + bi * B, oj + bj * B, 0, oi + bi * B + B - 1, oj + bj * B + B - 1, ok - 1,
                                      true, texOf(M_DIRT), M_DIRT);
                        } else {
                            for (int j = bj * B; j < std::min(tw.ny(), bj * B + B); ++j)
                                for (int i = bi * B; i < std::min(tw.nx(), bi * B + B); ++i)
                                    if (cls[size_t(j) * tw.nx() + i] == 2)
                                        w.fillBox(oi + i, oj + j, 0, oi + i, oj + j, ok - 1, true, texOf(M_DIRT), M_DIRT);
                        }
                    }
            for (int bk = 0; bk * B < tw.nz(); ++bk)
                for (int bj = 0; bj * B < tw.ny(); ++bj)
                    for (int bi = 0; bi * B < tw.nx(); ++bi) {
                        bool v; float tx; uint8_t mm;
                        const int st = tw.brickState(bi, bj, bk, v, tx, mm);
                        if (st == 0) continue;
                        if (st == 1 && v) {
                            // A uniform solid brick (the ground): whole, if every
                            // column under it is core forest.
                            bool all = true;
                            for (int j = 0; j < B && all; ++j)
                                for (int i = 0; i < B && all; ++i) {
                                    const int I = bi * B + i, J = bj * B + j;
                                    if (I >= tw.nx() || J >= tw.ny() || cls[size_t(J) * tw.nx() + I] != 2) all = false;
                                }
                            if (all) {
                                w.fillBox(oi + bi * B, oj + bj * B, ok + bk * B, oi + bi * B + B - 1,
                                          oj + bj * B + B - 1, ok + bk * B + B - 1, true, tx, mm);
                                continue;
                            }
                        }
                        // A brick wholly in the tile's core forest, over air here:
                        // handed over whole.
                        if (st == 2) {
                            bool all = true;
                            for (int j = 0; j < B && all; ++j)
                                for (int i = 0; i < B && all; ++i) {
                                    const int I = bi * B + i, J = bj * B + j;
                                    if (I >= tw.nx() || J >= tw.ny() || cls[size_t(J) * tw.nx() + I] != 2) all = false;
                                }
                            bool v2; float t2; uint8_t m2;
                            const int dbx = (oi >> 4) + bi, dby = (oj >> 4) + bj, dbz = (ok >> 4) + bk;
                            if (all && (oi & (B - 1)) == 0 && (oj & (B - 1)) == 0 && (ok & (B - 1)) == 0 &&
                                w.brickState(dbx, dby, dbz, v2, t2, m2) == 0 &&
                                w.copyBrickFrom(tw, bi, bj, bk, dbx, dby, dbz))
                                continue;
                        }
                        for (int k = bk * B; k < std::min(tw.nz(), bk * B + B); ++k)
                            for (int j = bj * B; j < std::min(tw.ny(), bj * B + B); ++j)
                                for (int i = bi * B; i < std::min(tw.nx(), bi * B + B); ++i) {
                                    const int cl = cls[size_t(j) * tw.nx() + i];
                                    if (!cl || !tw.solid(i, j, k)) continue;
                                    const uint8_t m = tw.matAt(i, j, k);
                                    if (cl == 1) {
                                        float x, y, z;
                                        tw.cellCentre(i, j, k, x, y, z);
                                        if (z < gnd[size_t(j) * tw.nx() + i] + 1.0f || !isVegetation(m)) continue;
                                        if (w.solid(oi + i, oj + j, ok + k)) continue;
                                    } else if (cl == 3) {     // a garden: the trees, not the wood's floor
                                        float x, y, z;
                                        tw.cellCentre(i, j, k, x, y, z);
                                        if (z < gnd[size_t(j) * tw.nx() + i] - 0.25f || !isVegetation(m)) continue;
                                        if (w.solid(oi + i, oj + j, ok + k)) continue;
                                    }
                                    w.setCell(oi + i, oj + j, ok + k, true, tw.texAt(i, j, k), m);
                                }
                    }
            const int dn = ++done;
            if (verbose) {
                std::printf("[%s] %5.1f s  forest tile %d of %zu (built %.1f s, waited %.1f s, copied %.1f s)\n",
                            tag, std::chrono::duration<double>(clk::now() - T0).count(), dn, tiles.size(), tGen,
                            std::chrono::duration<double>(tc0 - tw0).count(),
                            std::chrono::duration<double>(clk::now() - tc0).count());
                std::fflush(stdout);
            }
        }
    };
    std::vector<std::thread> th;
    for (unsigned k = 0; k < nt; ++k) th.emplace_back(work);
    for (auto& t : th) t.join();
}
}

}  // namespace

void genRegion(VoxelWorld& w, const RegionParams& p, WorldSpawn* spawn, RegionLayout* layoutOut) {
    using clk = std::chrono::steady_clock;
    const auto T0 = clk::now();
    auto said = [&](const char* what) {
        if (p.verbose)
            std::printf("[region] %5.1f s  %s\n", std::chrono::duration<double>(clk::now() - T0).count(), what);
        std::fflush(stdout);
    };
    const float c = p.cell, S = p.sizeM;
    const int n = int(S / c), nz = int(p.heightM / c);
    w.init(c, 0, 0, 0, n, n, nz);
    w.enableMaterials();
    Painter P(w);
    const uint32_t sd = p.seed * 2246822519u + 7u;
    std::mt19937 rng(p.seed * 15485863u + 11u);
    std::uniform_real_distribution<float> U(0.f, 1.f);
    auto u = [&](float a, float b) { return a + (b - a) * U(rng); };
    RegionLayout L;

    // --- where things go ---------------------------------------------------
    auto base = [&](float x, float y) {
        return 5.f + 3.5f * fbm(x / 240.f, y / 240.f, sd, 4) + 0.9f * fbm(x / 55.f, y / 55.f, sd + 1u, 3) +
               0.10f * fbm(x / 3.f, y / 3.f, sd + 5u, 2);
    };
    L.townS = std::min(p.townM, S * 0.4f);
    L.townX0 = std::round(S * u(0.16f, 0.26f) / 2.f) * 2.f;      // on the 2 m brick grid
    L.townY0 = std::round(S * u(0.40f, 0.50f) / 2.f) * 2.f;
    L.townZ = std::round(base(L.townX0 + L.townS * 0.5f, L.townY0 + L.townS * 0.5f) / c) * c;
    L.lakeX = S * u(0.68f, 0.76f); L.lakeY = S * u(0.22f, 0.30f);
    L.lakeRx = S * u(0.09f, 0.12f); L.lakeRy = S * u(0.055f, 0.075f); L.lakeA = u(0.f, 3.1416f);
    auto lakeQ = [&](float x, float y) {          // < 1 inside the lake's ellipse
        const float dx = x - L.lakeX, dy = y - L.lakeY;
        const float ca = std::cos(L.lakeA), sa = std::sin(L.lakeA);
        const float a = (dx * ca + dy * sa) / L.lakeRx, b = (-dx * sa + dy * ca) / L.lakeRy;
        return std::sqrt(a * a + b * b);
    };
    {
        float lo = 1e9f;
        for (int k = 0; k < 72; ++k) {
            const float t = 6.2832f * k / 72.f, ca = std::cos(L.lakeA), sa = std::sin(L.lakeA);
            const float ex = std::cos(t) * L.lakeRx * 1.15f, ey = std::sin(t) * L.lakeRy * 1.15f;
            lo = std::min(lo, base(L.lakeX + ex * ca - ey * sa, L.lakeY + ex * sa + ey * ca));
        }
        L.lakeLevel = std::round((lo - 0.6f) / c) * c;
    }
    auto townDist = [&](float x, float y) {      // 0 inside the town's square
        const float dx = std::max({L.townX0 - x, 0.f, x - (L.townX0 + L.townS)});
        const float dy = std::max({L.townY0 - y, 0.f, y - (L.townY0 + L.townS)});
        return std::hypot(dx, dy);
    };
    // Fields: clear of the town, the lake and each other.
    for (int tries = 0; tries < 200 && L.fields.size() < 5; ++tries) {
        const float fw = u(70.f, 150.f), fh = u(50.f, 110.f);
        const float x0 = u(20.f, S - 20.f - fw), y0 = u(20.f, S - 20.f - fh);
        RegionLayout::Field f{x0, y0, x0 + fw, y0 + fh, int(L.fields.size() % 2)};
        bool ok = true;
        for (float yy = f.y0; yy <= f.y1 && ok; yy += 10.f)
            for (float xx = f.x0; xx <= f.x1 && ok; xx += 10.f)
                if (townDist(xx, yy) < 60.f || lakeQ(xx, yy) < 1.5f) ok = false;
        for (const auto& g : L.fields)
            if (f.x0 < g.x1 + 25.f && g.x0 < f.x1 + 25.f && f.y0 < g.y1 + 25.f && g.y0 < f.y1 + 25.f) ok = false;
        if (ok) L.fields.push_back(f);
    }
    auto inField = [&](float x, float y) -> int {
        for (size_t k = 0; k < L.fields.size(); ++k) {
            const auto& f = L.fields[k];
            if (x >= f.x0 && x <= f.x1 && y >= f.y0 && y <= f.y1) return int(k);
        }
        return -1;
    };

    // --- the town, built on its own and set in ----------------------------
    VoxelWorld town;
    {
        TownParams tp;
        tp.cell = c; tp.sizeM = L.townS; tp.seed = p.seed * 7u + 1u;
        genTown(town, tp, nullptr);
    }
    said("town built");
    // Where its streets leave it: asphalt runs along each edge.
    auto streetEnds = [&](bool alongX, int fixed) {
        std::vector<float> mids;
        int run0 = -1;
        const int N = alongX ? town.nx() : town.ny();
        for (int i = 0; i <= N; ++i) {
            const bool a = i < N && (alongX ? town.matAt(i, fixed, 0) : town.matAt(fixed, i, 0)) == M_ASPHALT;
            if (a && run0 < 0) run0 = i;
            if (!a && run0 >= 0) { if (i - run0 > int(4.f / c)) mids.push_back((run0 + i) * 0.5f * c); run0 = -1; }
        }
        return mids;
    };
    const std::vector<float> eastY = streetEnds(false, town.nx() - 2), southX = streetEnds(true, 1),
                             northX = streetEnds(true, town.ny() - 2);
    const float tX1 = L.townX0 + L.townS, tY1 = L.townY0 + L.townS;
    const float kTown = L.townZ;

    // --- the dock's meadow, beside the road out of town ----------------------
    const float roadY0 = L.townY0 + (eastY.empty() ? L.townS * 0.5f : eastY[eastY.size() / 2]);
    L.dockX = tX1 + 55.f; L.dockY = roadY0 + 22.f;

    // --- roads: centre lines -------------------------------------------------
    auto addRoad = [&](std::vector<std::array<float, 2>> ctrl, float halfW, bool asphalt) {
        RegionLayout::Road r;
        r.pts = spline(ctrl, 1.f);
        r.halfW = halfW;
        r.asphalt = asphalt;
        L.roads.push_back(r);
    };
    {   // East: out of the town, past the dock, round the lake's north side, to the edge.
        const float yEdge = S * u(0.55f, 0.75f);
        addRoad({{tX1 - 1.f, roadY0}, {tX1 + 40.f, roadY0}, {S * 0.55f, roadY0 + u(-30.f, 30.f)},
                 {S * 0.80f, std::max(roadY0, L.lakeY + L.lakeRx * 1.8f)}, {S + 2.f, yEdge}}, 3.3f, true);
        // South: out of the town to the region's south edge.
        const float sx = L.townX0 + (southX.empty() ? L.townS * 0.5f : southX[southX.size() / 2]);
        addRoad({{sx, L.townY0 + 1.f}, {sx, L.townY0 - 40.f}, {sx + u(-60.f, 60.f), S * 0.18f}, {sx + u(-40.f, 40.f), -2.f}},
                3.3f, true);
        // A gravel track off the east road to the lake's shore, ending at the jetty.
        const auto& er = L.roads[0].pts;
        const auto from = er[er.size() * 6 / 10];
        const float ang = std::atan2(from[1] - L.lakeY, from[0] - L.lakeX);
        const float ca = std::cos(L.lakeA), sa = std::sin(L.lakeA);
        // The shore along that bearing, a little outside the ellipse.
        float qx = from[0], qy = from[1];
        for (float t = 0.f; t < 1.f; t += 0.002f) {
            const float x = from[0] + (L.lakeX - from[0]) * t, y = from[1] + (L.lakeY - from[1]) * t;
            if (lakeQ(x, y) < 1.12f) break;
            qx = x; qy = y;
        }
        (void)ang; (void)ca; (void)sa;
        L.jettyX = qx; L.jettyY = qy;
        addRoad({from, {(from[0] + qx) * 0.5f + u(-20.f, 20.f), (from[1] + qy) * 0.5f}, {qx, qy}}, 1.6f, false);
        // A track north out of the town into the forest.
        const float nx2 = L.townX0 + (northX.empty() ? L.townS * 0.3f : northX.front());
        addRoad({{nx2, tY1 - 1.f}, {nx2, tY1 + 30.f}, {nx2 + u(-80.f, 80.f), S * 0.85f}, {nx2 + u(-40.f, 120.f), S + 2.f}},
                1.6f, false);
    }

    // A field a road or track would cross is not a field: gone.
    {
        std::vector<RegionLayout::Field> kept;
        for (const auto& f : L.fields) {
            bool hit = false;
            for (const auto& R : L.roads)
                for (const auto& q : R.pts)
                    if (q[0] > f.x0 - R.halfW - 3.f && q[0] < f.x1 + R.halfW + 3.f && q[1] > f.y0 - R.halfW - 3.f &&
                        q[1] < f.y1 + R.halfW + 3.f)
                        hit = true;
            if (!hit) kept.push_back(f);
        }
        L.fields.swap(kept);
    }

    // --- the ground's height: base, flattened for the town, dished for the lake, levelled across roads.
    auto preRoad = [&](float x, float y) {
        float h = base(x, y);
        const float wt = 1.f - smooth01(0.f, 50.f, townDist(x, y));
        h += (kTown - h) * wt;
        const float q = lakeQ(x, y);
        if (q < 1.f) return L.lakeLevel - 0.5f - 2.0f * (1.f - q * q);
        if (q < 1.5f) {
            const float bank = std::max(h, L.lakeLevel + 0.3f);
            h = bank + (h - bank) * smooth01(1.2f, 1.5f, q);
        }
        return h;
    };
    Grid2 rd, rz, rid, Hg;
    const float gs = 0.5f;
    rd.init(S, gs, 1e9f); rz.init(S, gs, 0.f); rid.init(S, gs, -1.f);
    for (size_t r = 0; r < L.roads.size(); ++r) {
        const auto& R = L.roads[r];
        // Along the road, the ground smoothed over +-15 m: gentle grades.
        std::vector<float> zc(R.pts.size());
        for (size_t k = 0; k < R.pts.size(); ++k) zc[k] = preRoad(R.pts[k][0], R.pts[k][1]);
        std::vector<float> zs(zc.size());
        for (size_t k = 0; k < zc.size(); ++k) {
            float a = 0; int m = 0;
            for (int d = -15; d <= 15; ++d) {
                const long j = long(k) + d;
                if (j >= 0 && j < long(zc.size())) { a += zc[size_t(j)]; ++m; }
            }
            zs[k] = a / float(m);
        }
        const float reach = R.halfW + 5.f;
        for (size_t k = 0; k < R.pts.size(); ++k) {
            const float px = R.pts[k][0], py = R.pts[k][1];
            const int i0 = std::max(0, int((px - reach) / gs)), i1 = std::min(rd.n - 1, int((px + reach) / gs) + 1);
            const int j0 = std::max(0, int((py - reach) / gs)), j1 = std::min(rd.n - 1, int((py + reach) / gs) + 1);
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i) {
                    const float d = std::hypot(i * gs - px, j * gs - py);
                    if (d < rd.at(i, j)) { rd.at(i, j) = d; rz.at(i, j) = zs[k]; rid.at(i, j) = float(r); }
                }
        }
    }
    auto roadAt = [&](float x, float y, float& d, int& id) {
        d = rd.sample(x, y);
        const int i = std::min(rd.n - 1, std::max(0, int(std::lround(x / gs)))),
                  j = std::min(rd.n - 1, std::max(0, int(std::lround(y / gs))));
        id = int(rid.at(i, j));
    };
    Hg.init(S, gs, 0.f);
    for (int j = 0; j < Hg.n; ++j)
        for (int i = 0; i < Hg.n; ++i) {
            const float x = i * gs, y = j * gs;
            float h = preRoad(x, y);
            const float d = rd.at(i, j);
            const int id = int(rid.at(i, j));
            if (id >= 0 && lakeQ(x, y) >= 1.f) {
                const float hw = L.roads[size_t(id)].halfW;
                const float t = 1.f - smooth01(hw + 0.5f, hw + 4.f, d);
                h += (rz.at(i, j) - h) * t;
            }
            Hg.at(i, j) = h;
        }
    auto H = [&](float x, float y) { return Hg.sample(x, y); };
    said("terrain, roads and land use laid out");

    // --- land use, per point ---------------------------------------------------
    enum Use { FOREST, TOWN, LAKE, ROAD, TRACK, PLOUGHED, MEADOW, CLEARING, SHORE };
    L.dockZ = H(L.dockX, L.dockY);
    auto useAt = [&](float x, float y) -> int {
        if (x >= L.townX0 && x < tX1 && y >= L.townY0 && y < tY1) return TOWN;
        const float q = lakeQ(x, y);
        if (q < 1.f) return LAKE;
        float d; int id;
        roadAt(x, y, d, id);
        if (id >= 0 && d < L.roads[size_t(id)].halfW + 0.8f) return L.roads[size_t(id)].asphalt ? ROAD : TRACK;
        if (q < 1.08f) return SHORE;
        const int f = inField(x, y);
        if (f >= 0) return L.fields[size_t(f)].kind == 0 ? PLOUGHED : MEADOW;
        if (std::hypot(x - L.dockX, y - L.dockY) < 22.f) return CLEARING;
        if (townDist(x, y) < 14.f) return CLEARING;                          // the town's edge
        if (id >= 0 && d < L.roads[size_t(id)].halfW + (L.roads[size_t(id)].asphalt ? 9.f : 2.5f)) return CLEARING;
        if (fbm(x / 70.f, y / 70.f, sd + 41u, 3) > 0.42f) return CLEARING;   // glades
        return FOREST;
    };

    // --- the open ground: everything but the forest (the forest's tiles lay their own floor)
    {
        const int B = VoxelWorld::BRICK;
        std::vector<int> use(size_t(B) * B), kt(size_t(B) * B);
        for (int bj = 0; bj < n; bj += B)
            for (int bi = 0; bi < n; bi += B) {
                int kmin = nz, nOpen = 0;
                for (int j = 0; j < B; ++j)
                    for (int i = 0; i < B; ++i) {
                        float x, y, z;
                        w.cellCentre(bi + i, bj + j, 0, x, y, z);
                        const int us = useAt(x, y);
                        use[size_t(j) * B + i] = us;
                        int k, tmp;
                        w.worldToCell(x, y, us == TOWN ? kTown - c : H(x, y), tmp, tmp, k);
                        kt[size_t(j) * B + i] = k;
                        if (us != FOREST) { kmin = std::min(kmin, k); ++nOpen; }
                    }
                if (!nOpen) continue;
                // Deep ground in whole bricks, if the whole column block is open.
                int kfill = -1;
                if (nOpen == B * B && kmin > 4) {
                    kfill = kmin - 4;
                    w.fillBox(bi, bj, 0, bi + B - 1, bj + B - 1, kfill, true, texOf(M_DIRT), M_DIRT);
                }
                for (int j = 0; j < B; ++j)
                    for (int i = 0; i < B; ++i) {
                        const int us = use[size_t(j) * B + i];
                        if (us == FOREST) continue;
                        const int I = bi + i, J = bj + j, k1 = kt[size_t(j) * B + i];
                        float x, y, z;
                        w.cellCentre(I, J, 0, x, y, z);
                        if (us == TOWN) {          // dirt up to the town's own slab
                            for (int k = kfill + 1; k <= k1; ++k) P.put(I, J, k, M_DIRT);
                            continue;
                        }
                        float d; int id;
                        roadAt(x, y, d, id);
                        uint8_t top = M_GRASS;
                        if (us == ROAD) {
                            const float hw = L.roads[size_t(id)].halfW;
                            top = d < hw ? M_ASPHALT : M_GRAVEL;
                            if (d < c * 0.7f) {    // dashed centre line, 3 m on, 3 m off
                                float along = 0; (void)along;
                                if (std::fmod(x + y + 1000.f, 6.f) < 3.f) top = M_PAINT;
                            }
                        } else if (us == TRACK) {
                            top = d < 0.45f ? M_GRASS : M_GRAVEL;   // the grass strip down the middle
                        } else if (us == LAKE) {
                            top = lakeQ(x, y) > 0.8f ? M_GRAVEL : M_DIRT;
                        } else if (us == SHORE) {
                            top = h01(I, J, 2, sd) < 0.5f ? M_GRAVEL : M_GRASS;
                        } else if (us == PLOUGHED) {
                            top = M_DIRT;
                        }
                        for (int k = kfill + 1; k <= k1; ++k) P.put(I, J, k, k >= k1 - 2 ? top : M_DIRT);
                        if (us == LAKE) {
                            int kl, tmp;
                            w.worldToCell(x, y, L.lakeLevel, tmp, tmp, kl);
                            for (int k = k1 + 1; k <= kl; ++k) P.put(I, J, k, M_WATER);
                        } else if (us == PLOUGHED) {
                            // Furrows: a ridge every 0.8 m across the field's long side.
                            const auto& f = L.fields[size_t(inField(x, y))];
                            const bool alongX = (f.x1 - f.x0) > (f.y1 - f.y0);
                            const float a = alongX ? y : x;
                            if (std::fmod(a + 1000.f, 0.8f) < 0.4f) P.put(I, J, k1 + 1, M_DIRT);
                        } else if (us == MEADOW || us == CLEARING || us == SHORE) {
                            const float r = h01(I, J, 3, sd);
                            if (r < (us == SHORE ? 0.02f : 0.06f)) P.put(I, J, k1 + 1, M_GRASS);
                            if (us == SHORE && r > 0.97f && lakeQ(x, y) < 1.05f)       // reeds
                                for (int k = 1; k <= 8; ++k) P.put(I, J, k1 + k, M_GRASS);
                        }
                    }
            }
    }
    said("open ground laid");

    // --- the town, set in at its height ----------------------------------------
    {
        int oi, oj, ok;
        w.worldToCell(L.townX0 + c * 0.5f, L.townY0 + c * 0.5f, kTown + c * 0.5f, oi, oj, ok);
        for (int k = 0; k < town.nz(); ++k)
            for (int j = 0; j < town.ny(); ++j)
                for (int i = 0; i < town.nx(); ++i) {
                    if (town.brickEmpty(i, j, k)) { i |= VoxelWorld::BRICK - 1; continue; }
                    if (!town.solid(i, j, k)) continue;
                    w.setCell(oi + i, oj + j, ok + k, true, town.texAt(i, j, k), town.matAt(i, j, k));
                }
        town = VoxelWorld();
    }
    said("town set in");

    // --- the forest: woodland tiles on the region's own ground, in parallel ----
    plantForest(w, c, n, S, p.heightM, p.stemsPerHa, p.seed, p.threads, p.verbose, H,
                [&](float x, float y) { return useAt(x, y) == FOREST; }, "region", T0);
    said("forest planted");

    // --- what stands on the open ground -----------------------------------------
    // Power lines along the asphalt road out of town: poles every 35 m, 6 m
    // off the centre, three sagging wires -- the thinnest things in the region.
    {
        const auto& R = L.roads[0];
        std::vector<std::array<float, 3>> poles;
        for (size_t k = 30; k < R.pts.size(); k += 35) {
            const auto& a = R.pts[k];
            const auto& b = R.pts[std::min(R.pts.size() - 1, k + 1)];
            const float dx = b[0] - a[0], dy = b[1] - a[1], l = std::max(1e-3f, std::hypot(dx, dy));
            const float px = a[0] - dy / l * 6.f, py = a[1] + dx / l * 6.f;
            if (px < 1 || py < 1 || px > S - 1 || py > S - 1 || useAt(px, py) == LAKE) continue;
            const float g = H(px, py);
            P.cylZ(px, py, g - 0.3f, g + 8.f, 0.13f, M_WOOD);
            P.capsule(px - dx / l * 0.0f - dy / l * 0.9f, py + dx / l * 0.9f, g + 7.6f, px + dy / l * 0.9f,
                      py - dx / l * 0.9f, g + 7.6f, 0.06f, M_WOOD);
            poles.push_back({px, py, g});
        }
        for (size_t k = 0; k + 1 < poles.size(); ++k) {
            const auto& a = poles[k];
            const auto& b = poles[k + 1];
            const float dx = b[0] - a[0], dy = b[1] - a[1], l = std::max(1e-3f, std::hypot(dx, dy));
            for (int wv = -1; wv <= 1; ++wv) {
                const float ox = -dy / l * 0.8f * wv, oy = dx / l * 0.8f * wv;
                const int seg = 8;
                for (int s = 0; s < seg; ++s) {
                    const float t0 = float(s) / seg, t1 = float(s + 1) / seg;
                    auto pz = [&](float t) { return (a[2] + (b[2] - a[2]) * t) + 7.7f - 1.1f * 4.f * t * (1 - t); };
                    P.capsule(a[0] + dx * t0 + ox, a[1] + dy * t0 + oy, pz(t0), a[0] + dx * t1 + ox, a[1] + dy * t1 + oy,
                              pz(t1), 0.02f, M_WIRE);
                }
            }
        }
    }
    // Fences round the fields: posts every 3 m, two wires; a gate gap.
    for (const auto& f : L.fields) {
        const std::array<float, 4> xs{f.x0, f.x1, f.x1, f.x0}, ys{f.y0, f.y0, f.y1, f.y1};
        for (int e = 0; e < 4; ++e) {
            const float ax = xs[size_t(e)], ay = ys[size_t(e)], bx = xs[size_t((e + 1) % 4)], by = ys[size_t((e + 1) % 4)];
            const float l = std::hypot(bx - ax, by - ay);
            const int np = std::max(1, int(l / 3.f));
            for (int k = 0; k <= np; ++k) {
                const float t = float(k) / np, x = ax + (bx - ax) * t, y = ay + (by - ay) * t;
                if (e == 0 && t > 0.45f && t < 0.55f) continue;                // the gate
                if (useAt(x, y) == ROAD || useAt(x, y) == TRACK) continue;
                const float g = H(x, y);
                P.box(x - 0.06f, y - 0.06f, g - 0.2f, x + 0.06f, y + 0.06f, g + 1.2f, M_WOOD);
                if (k < np && !(e == 0 && t + 1.f / np > 0.45f && t < 0.55f)) {
                    const float x2 = ax + (bx - ax) * (float(k + 1) / np), y2 = ay + (by - ay) * (float(k + 1) / np);
                    const float g2 = H(x2, y2);
                    for (float hgt : {0.6f, 1.05f}) P.capsule(x, y, g + hgt, x2, y2, g2 + hgt, 0.02f, M_WIRE);
                }
            }
        }
        if (f.kind == 1)    // hay bales on the meadow
            for (int k = 0; k < 6; ++k) {
                const float x = u(f.x0 + 8.f, f.x1 - 8.f), y = u(f.y0 + 8.f, f.y1 - 8.f), g = H(x, y);
                const float a = u(0.f, 3.1416f), hl = 0.6f;
                P.capsule(x - std::cos(a) * hl, y - std::sin(a) * hl, g + 0.62f, x + std::cos(a) * hl,
                          y + std::sin(a) * hl, g + 0.62f, 0.62f, M_LITTER);
            }
    }
    // The jetty: planks on posts, 14 m out into the lake from the track's end.
    {
        const float a = std::atan2(L.lakeY - L.jettyY, L.lakeX - L.jettyX);
        const float ex = L.jettyX + std::cos(a) * 14.f, ey = L.jettyY + std::sin(a) * 14.f, z = L.lakeLevel + 0.6f;
        for (int k = 0; k <= 14; k += 2) {
            const float x = L.jettyX + std::cos(a) * k, y = L.jettyY + std::sin(a) * k;
            for (int s = -1; s <= 1; s += 2) {
                const float px = x - std::sin(a) * 0.9f * s, py = y + std::cos(a) * 0.9f * s;
                P.cylZ(px, py, L.lakeLevel - 1.5f, z, 0.1f, M_WOOD);
            }
        }
        for (int k = 0; k <= 56; ++k) {
            const float t = k / 56.f, x = L.jettyX + (ex - L.jettyX) * t, y = L.jettyY + (ey - L.jettyY) * t;
            P.capsule(x - std::sin(a) * 1.0f, y + std::cos(a) * 1.0f, z + 0.1f, x + std::sin(a) * 1.0f,
                      y - std::cos(a) * 1.0f, z + 0.1f, 0.07f, M_WOOD);
        }
    }
    said("power lines, fences, bales and the jetty");

    w.compact();
    if (p.verbose) {
        char b[160];
        std::snprintf(b, sizeof b, "done: %.0f x %.0f x %.0f m at %.3f m, %.0f MB", S, S, p.heightM, c,
                      w.memoryBytes() / 1e6);
        said(b);
    }
    if (spawn) {
        spawn->sx = L.dockX; spawn->sy = L.dockY; spawn->sGround = H(L.dockX, L.dockY) + c;
        spawn->gx = L.jettyX; spawn->gy = L.jettyY; spawn->gGround = H(L.jettyX, L.jettyY) + c;
    }
    if (layoutOut) *layoutOut = L;
}

// ============================================================== a real place
namespace {
// Is (x, y) inside the ring (even-odd)?
bool inRing(const std::vector<std::array<float, 2>>& r, float x, float y) {
    bool in = false;
    for (size_t a = 0, b = r.size() - 1; a < r.size(); b = a++) {
        const float xa = r[a][0], ya = r[a][1], xb = r[b][0], yb = r[b][1];
        if ((ya > y) != (yb > y) && x < (xb - xa) * (y - ya) / (yb - ya) + xa) in = !in;
    }
    return in;
}
// Distance from (x, y) to the ring's edges; `along` the distance along the
// nearest edge from its start, `edgeLen` that edge's length.
float ringDist(const std::vector<std::array<float, 2>>& r, float x, float y, float* along = nullptr,
               float* edgeLen = nullptr) {
    float best = 1e9f;
    for (size_t a = 0, b = r.size() - 1; a < r.size(); b = a++) {
        const float ax = r[b][0], ay = r[b][1], bx = r[a][0], by = r[a][1];
        const float vx = bx - ax, vy = by - ay, L2 = std::max(1e-6f, vx * vx + vy * vy);
        const float t = std::max(0.f, std::min(1.f, ((x - ax) * vx + (y - ay) * vy) / L2));
        const float d = std::hypot(ax + t * vx - x, ay + t * vy - y);
        if (d < best) {
            best = d;
            if (along) *along = t * std::sqrt(L2);
            if (edgeLen) *edgeLen = std::sqrt(L2);
        }
    }
    return best;
}
// A raster of 0.5 m cells over the place; rings filled by scanline.
struct Raster {
    int n = 0;
    float g = 0.5f;
    std::vector<int32_t> v;
    void init(float S, float gs, int32_t fill) { g = gs; n = int(std::ceil(S / gs)); v.assign(size_t(n) * n, fill); }
    int32_t at(float x, float y) const {
        const int i = int(std::floor(x / g)), j = int(std::floor(y / g));
        if (i < 0 || j < 0 || i >= n || j >= n) return v.empty() ? 0 : -1;
        return v[size_t(j) * n + i];
    }
    int32_t& cell(int i, int j) { return v[size_t(j) * n + i]; }
    template <class F> void fill(const std::vector<std::array<float, 2>>& r, F put) {
        if (r.size() < 3) return;
        float y0 = 1e9f, y1 = -1e9f;
        for (const auto& q : r) { y0 = std::min(y0, q[1]); y1 = std::max(y1, q[1]); }
        const int j0 = std::max(0, int(std::floor(y0 / g))), j1 = std::min(n - 1, int(std::floor(y1 / g)));
        std::vector<float> xs;
        for (int j = j0; j <= j1; ++j) {
            const float y = (j + 0.5f) * g;
            xs.clear();
            for (size_t a = 0, b = r.size() - 1; a < r.size(); b = a++) {
                const float xa = r[a][0], ya = r[a][1], xb = r[b][0], yb = r[b][1];
                if ((ya > y) != (yb > y)) xs.push_back(xa + (y - ya) * (xb - xa) / (yb - ya));
            }
            std::sort(xs.begin(), xs.end());
            for (size_t k = 0; k + 1 < xs.size(); k += 2) {
                const int i0 = std::max(0, int(std::ceil(xs[k] / g - 0.5f))), i1 = std::min(n - 1, int(std::floor(xs[k + 1] / g - 0.5f)));
                for (int i = i0; i <= i1; ++i) put(cell(i, j));
            }
        }
    }
};
}  // namespace

void genPlace(VoxelWorld& w, const PlaceData& d, const PlaceGenParams& p, WorldSpawn* spawn, RegionLayout* layoutOut) {
    using clk = std::chrono::steady_clock;
    const auto T0 = clk::now();
    auto said = [&](const char* what) {
        if (p.verbose)
            std::printf("[place] %5.1f s  %s\n", std::chrono::duration<double>(clk::now() - T0).count(), what);
        std::fflush(stdout);
    };
    const float c = p.cell, S = d.sizeM;
    const uint32_t sd = p.seed * 2246822519u + 7u;
    RegionLayout L;

    // --- the ground as given, and the world's height -------------------------
    auto raw = [&](float x, float y) -> float {
        if (d.groundN < 2 || d.ground.size() < size_t(d.groundN) * d.groundN) return 0.f;
        const float fx = std::max(0.f, std::min(float(d.groundN - 1.001f), x / d.groundStep));
        const float fy = std::max(0.f, std::min(float(d.groundN - 1.001f), y / d.groundStep));
        const int i = int(fx), j = int(fy);
        const float a = fx - i, b = fy - j;
        const int N = d.groundN;
        return (d.ground[size_t(j) * N + i] * (1 - a) + d.ground[size_t(j) * N + i + 1] * a) * (1 - b) +
               (d.ground[size_t(j + 1) * N + i] * (1 - a) + d.ground[size_t(j + 1) * N + i + 1] * a) * b;
    };
    float gmin = 1e9f, gmax = -1e9f;
    for (float y = 0; y <= S; y += 4.f)
        for (float x = 0; x <= S; x += 4.f) { gmin = std::min(gmin, raw(x, y)); gmax = std::max(gmax, raw(x, y)); }
    const float brickM = VoxelWorld::BRICK * c;
    const float zOff = 4.f - gmin;                   // the lowest ground 4 m up: room for a lake's bed
    const float heightM = std::ceil((gmax - gmin + 4.f + p.headroomM) / brickM) * brickM;
    const int n = int(S / c), nz = int(heightM / c);
    w.init(c, 0, 0, 0, n, n, nz);
    w.enableMaterials();
    Painter P(w);
    auto pre = [&](float x, float y) { return raw(x, y) + zOff; };

    // --- what is where, on 0.5 m cells --------------------------------------
    enum Use { U_OPEN = 0, U_FOREST, U_WATER, U_FIELD, U_MEADOW, U_GARDEN, U_BARE };
    const float gs = 0.5f;
    Raster use, bld;
    use.init(S, gs, U_OPEN);
    bld.init(S, gs, -1);
    if (d.coverN > 0 && d.cover.size() >= size_t(d.coverN) * d.coverN)
        for (int j = 0; j < use.n; ++j)
            for (int i = 0; i < use.n; ++i) {
                const int ci = int((i + 0.5f) * gs / d.coverStep), cj = int((j + 0.5f) * gs / d.coverStep);
                if (ci < d.coverN && cj < d.coverN) {
                    const int cv = d.cover[size_t(cj) * d.coverN + ci];
                    use.cell(i, j) = cv == PlaceData::FOREST ? U_FOREST : cv == PlaceData::WATER ? U_WATER
                                   : cv == PlaceData::FIELD  ? U_FIELD  : cv == PlaceData::MEADOW ? U_MEADOW
                                   : cv == PlaceData::GARDEN ? U_GARDEN : cv == PlaceData::BARE  ? U_BARE : U_OPEN;
                }
            }
    for (const auto& a : d.areas) {
        const int u = a.cover == PlaceData::FOREST ? U_FOREST : a.cover == PlaceData::WATER ? U_WATER
                    : a.cover == PlaceData::FIELD  ? U_FIELD  : a.cover == PlaceData::MEADOW ? U_MEADOW
                    : a.cover == PlaceData::GARDEN ? U_GARDEN : a.cover == PlaceData::BARE  ? U_BARE : U_OPEN;
        use.fill(a.ring, [&](int32_t& v) { v = u; });
    }
    for (size_t b = 0; b < d.buildings.size(); ++b)
        bld.fill(d.buildings[b].ring, [&](int32_t& v) { v = int32_t(b); });
    // Each water body's LEVEL: the low end of the ground round its edge (the
    // terrain's lakes are flat to its own resolution) -- per connected body.
    std::vector<float> lvl(use.v.size(), 0.f);
    {
        std::vector<int32_t> lab(use.v.size(), -1);
        int nb = 0;
        std::vector<int> stack;
        for (int j = 0; j < use.n; ++j)
            for (int i = 0; i < use.n; ++i) {
                const size_t k0 = size_t(j) * use.n + i;
                if (use.v[k0] != U_WATER || lab[k0] >= 0) continue;
                std::vector<float> rim;
                std::vector<size_t> cells;
                stack.assign(1, int(k0));
                lab[k0] = nb;
                while (!stack.empty()) {
                    const size_t k = size_t(stack.back());
                    stack.pop_back();
                    cells.push_back(k);
                    const int ci = int(k % size_t(use.n)), cj = int(k / size_t(use.n));
                    const int di[4] = {1, -1, 0, 0}, dj[4] = {0, 0, 1, -1};
                    for (int q = 0; q < 4; ++q) {
                        const int a = ci + di[q], b = cj + dj[q];
                        if (a < 0 || b < 0 || a >= use.n || b >= use.n) continue;
                        const size_t kk = size_t(b) * use.n + a;
                        if (use.v[kk] == U_WATER) {
                            if (lab[kk] < 0) { lab[kk] = nb; stack.push_back(int(kk)); }
                        } else if ((a + b) % 3 == 0) {
                            rim.push_back(pre((a + 0.5f) * gs, (b + 0.5f) * gs));
                        }
                    }
                }
                float level = pre((i + 0.5f) * gs, (j + 0.5f) * gs);
                if (!rim.empty()) {
                    std::sort(rim.begin(), rim.end());
                    level = rim[rim.size() / 10];
                }
                level = std::round((level - 0.4f) / c) * c;
                for (size_t k : cells) lvl[k] = level;
                ++nb;
            }
    }
    // Distance into the water from its shore, for the bed's slope.
    std::vector<float> wdist(use.v.size(), 0.f);
    {
        // Two-pass chamfer distance (cells).
        const float INF = 1e9f;
        for (size_t k = 0; k < use.v.size(); ++k) wdist[k] = use.v[k] == U_WATER ? INF : 0.f;
        const int N = use.n;
        for (int j = 0; j < N; ++j)
            for (int i = 0; i < N; ++i) {
                float& v = wdist[size_t(j) * N + i];
                if (v == 0.f) continue;
                if (i > 0) v = std::min(v, wdist[size_t(j) * N + i - 1] + 1.f);
                if (j > 0) v = std::min(v, wdist[size_t(j - 1) * N + i] + 1.f);
                if (i > 0 && j > 0) v = std::min(v, wdist[size_t(j - 1) * N + i - 1] + 1.414f);
                if (i + 1 < N && j > 0) v = std::min(v, wdist[size_t(j - 1) * N + i + 1] + 1.414f);
            }
        for (int j = N - 1; j >= 0; --j)
            for (int i = N - 1; i >= 0; --i) {
                float& v = wdist[size_t(j) * N + i];
                if (v == 0.f) continue;
                if (i + 1 < N) v = std::min(v, wdist[size_t(j) * N + i + 1] + 1.f);
                if (j + 1 < N) v = std::min(v, wdist[size_t(j + 1) * N + i] + 1.f);
                if (i + 1 < N && j + 1 < N) v = std::min(v, wdist[size_t(j + 1) * N + i + 1] + 1.414f);
                if (i > 0 && j + 1 < N) v = std::min(v, wdist[size_t(j + 1) * N + i - 1] + 1.414f);
            }
        for (float& v : wdist) v *= gs;
    }
    auto useAt = [&](float x, float y) { return use.at(x, y); };
    auto waterLevel = [&](float x, float y) {
        const int i = std::min(use.n - 1, std::max(0, int(x / gs))), j = std::min(use.n - 1, std::max(0, int(y / gs)));
        return lvl[size_t(j) * use.n + i];
    };
    auto shoreDist = [&](float x, float y) {
        const int i = std::min(use.n - 1, std::max(0, int(x / gs))), j = std::min(use.n - 1, std::max(0, int(y / gs)));
        return wdist[size_t(j) * use.n + i];
    };
    // Each building's base: the lowest ground under it.
    std::vector<float> bBase(d.buildings.size(), 0.f);
    for (size_t b = 0; b < d.buildings.size(); ++b) {
        float lo = 1e9f;
        for (const auto& q : d.buildings[b].ring) lo = std::min(lo, pre(q[0], q[1]));
        bBase[b] = std::round(lo / c) * c;
    }
    // Ground under and round a building: its base, eased back over 3 m.
    auto preB = [&](float x, float y) {
        float h = pre(x, y);
        if (useAt(x, y) == U_WATER) {
            const float lv = waterLevel(x, y);
            return lv - 0.5f - std::min(2.5f, 0.25f * shoreDist(x, y));
        }
        // A building within 3 m: the nearest one's base.
        const int i0 = int((x - 3.f) / gs), i1 = int((x + 3.f) / gs), j0 = int((y - 3.f) / gs), j1 = int((y + 3.f) / gs);
        float bestD = 1e9f; int bestB = -1;
        for (int j = std::max(0, j0); j <= std::min(bld.n - 1, j1); j += 2)
            for (int i = std::max(0, i0); i <= std::min(bld.n - 1, i1); i += 2) {
                const int b = bld.cell(i, j);
                if (b < 0) continue;
                const float dd = std::hypot((i + 0.5f) * gs - x, (j + 0.5f) * gs - y);
                if (dd < bestD) { bestD = dd; bestB = b; }
            }
        if (bestB >= 0) h += (bBase[size_t(bestB)] - h) * (1.f - smooth01(0.5f, 3.f, bestD));
        return h;
    };

    // --- roads: centre lines every metre, the ground levelled across them -----
    for (const auto& r : d.roads) {
        if (r.line.size() < 2) continue;
        RegionLayout::Road R;
        for (size_t k = 0; k + 1 < r.line.size(); ++k) {
            const auto& a = r.line[k];
            const auto& b = r.line[k + 1];
            const int m = std::max(1, int(std::hypot(b[0] - a[0], b[1] - a[1])));
            for (int s = 0; s < m; ++s) R.pts.push_back({a[0] + (b[0] - a[0]) * s / m, a[1] + (b[1] - a[1]) * s / m});
        }
        R.pts.push_back(r.line.back());
        R.halfW = r.halfW;
        R.asphalt = r.surface == PlaceData::ASPHALT;
        L.roads.push_back(R);
    }
    Grid2 rd, rz, rid, Hg;
    rd.init(S, gs, 1e9f); rz.init(S, gs, 0.f); rid.init(S, gs, -1.f);
    for (size_t r = 0; r < L.roads.size(); ++r) {
        const auto& R = L.roads[r];
        std::vector<float> zc(R.pts.size());
        for (size_t k = 0; k < R.pts.size(); ++k) zc[k] = pre(R.pts[k][0], R.pts[k][1]);
        std::vector<float> zs(zc.size());
        for (size_t k = 0; k < zc.size(); ++k) {
            float a = 0; int m = 0;
            for (int dd = -10; dd <= 10; ++dd) {
                const long j = long(k) + dd;
                if (j >= 0 && j < long(zc.size())) { a += zc[size_t(j)]; ++m; }
            }
            zs[k] = a / float(m);
        }
        const float reach = R.halfW + 4.f;
        for (size_t k = 0; k < R.pts.size(); ++k) {
            const float px = R.pts[k][0], py = R.pts[k][1];
            const int i0 = std::max(0, int((px - reach) / gs)), i1 = std::min(rd.n - 1, int((px + reach) / gs) + 1);
            const int j0 = std::max(0, int((py - reach) / gs)), j1 = std::min(rd.n - 1, int((py + reach) / gs) + 1);
            for (int j = j0; j <= j1; ++j)
                for (int i = i0; i <= i1; ++i) {
                    const float dd = std::hypot(i * gs - px, j * gs - py);
                    if (dd < rd.at(i, j)) { rd.at(i, j) = dd; rz.at(i, j) = zs[k]; rid.at(i, j) = float(r); }
                }
        }
    }
    auto roadAt = [&](float x, float y, float& dd, int& id) {
        dd = rd.sample(x, y);
        const int i = std::min(rd.n - 1, std::max(0, int(std::lround(x / gs)))),
                  j = std::min(rd.n - 1, std::max(0, int(std::lround(y / gs))));
        id = int(rid.at(i, j));
    };
    Hg.init(S, gs, 0.f);
    for (int j = 0; j < Hg.n; ++j)
        for (int i = 0; i < Hg.n; ++i) {
            const float x = i * gs, y = j * gs;
            float h = preB(x, y);
            const float dd = rd.at(i, j);
            const int id = int(rid.at(i, j));
            if (id >= 0 && useAt(x, y) != U_WATER) {
                const float hw = L.roads[size_t(id)].halfW;
                h += (rz.at(i, j) - h) * (1.f - smooth01(hw + 0.5f, hw + 3.f, dd));
            }
            Hg.at(i, j) = h;
        }
    auto H = [&](float x, float y) { return Hg.sample(x, y); };
    said("terrain, roads, water and land use laid out");

    // --- the dock: an open, level spot, nearest the middle --------------------
    if (d.dockX >= 0.f && d.dockY >= 0.f) {
        L.dockX = d.dockX; L.dockY = d.dockY;
    } else {
        float best = 1e9f;
        L.dockX = S * 0.5f; L.dockY = S * 0.5f;
        for (float y = 30.f; y < S - 30.f; y += 4.f)
            for (float x = 30.f; x < S - 30.f; x += 4.f) {
                const float dm = std::hypot(x - S * 0.5f, y - S * 0.5f);
                if (dm >= best) continue;
                bool ok = true;
                float hlo = 1e9f, hhi = -1e9f;
                for (float yy = y - 12.f; yy <= y + 12.f && ok; yy += 2.f)
                    for (float xx = x - 12.f; xx <= x + 12.f && ok; xx += 2.f) {
                        const int u = useAt(xx, yy);
                        if (u == U_WATER || u == U_FOREST || bld.at(xx, yy) >= 0) ok = false;
                        float rdd; int rid2;
                        roadAt(xx, yy, rdd, rid2);
                        if (rid2 >= 0 && rdd < L.roads[size_t(rid2)].halfW + 2.f) ok = false;
                        hlo = std::min(hlo, H(xx, yy)); hhi = std::max(hhi, H(xx, yy));
                    }
                if (ok && hhi - hlo < 1.5f) { best = dm; L.dockX = x; L.dockY = y; }
            }
        if (best > 1e8f && p.verbose) std::printf("[place] no open level spot for the dock: it goes in the middle\n");
    }
    L.dockZ = H(L.dockX, L.dockY);
    // What a point is, all told.
    enum Kind { K_OPEN, K_FOREST, K_WATER, K_ROAD, K_TRACK, K_PATH, K_FIELD, K_MEADOW, K_GARDEN, K_BARE, K_BUILDING, K_CLEARING };
    auto kindAt = [&](float x, float y) -> int {
        if (bld.at(x, y) >= 0) return K_BUILDING;
        float dd; int id;
        roadAt(x, y, dd, id);
        const int u = useAt(x, y);
        if (id >= 0 && dd < L.roads[size_t(id)].halfW + 0.4f) {
            if (u == U_WATER) return K_WATER;      // a bridge is drawn over it below
            return L.roads[size_t(id)].asphalt ? K_ROAD : (L.roads[size_t(id)].halfW > 1.2f ? K_TRACK : K_PATH);
        }
        if (u == U_WATER) return K_WATER;
        if (std::hypot(x - L.dockX, y - L.dockY) < 12.f) return K_CLEARING;
        if (u == U_FOREST) {
            // A forest stands back from a road and a house.
            if (id >= 0 && dd < L.roads[size_t(id)].halfW + 2.5f) return K_CLEARING;
            return K_FOREST;
        }
        if (u == U_FIELD) return K_FIELD;
        if (u == U_MEADOW) return K_MEADOW;
        if (u == U_GARDEN) return K_GARDEN;
        if (u == U_BARE) return K_BARE;
        return K_OPEN;
    };

    // --- the open ground: everything but the forest ---------------------------
    {
        const int B = VoxelWorld::BRICK;
        std::vector<int> kd(size_t(B) * B), kt(size_t(B) * B);
        for (int bj = 0; bj < n; bj += B)
            for (int bi = 0; bi < n; bi += B) {
                int kmin = nz, nOpen = 0;
                for (int j = 0; j < B; ++j)
                    for (int i = 0; i < B; ++i) {
                        float x, y, z;
                        w.cellCentre(bi + i, bj + j, 0, x, y, z);
                        const int k_ = kindAt(x, y);
                        kd[size_t(j) * B + i] = k_;
                        int k, tmp;
                        w.worldToCell(x, y, H(x, y), tmp, tmp, k);
                        kt[size_t(j) * B + i] = std::min(nz - 1, std::max(0, k));
                        if (k_ != K_FOREST) { kmin = std::min(kmin, kt[size_t(j) * B + i]); ++nOpen; }
                    }
                if (!nOpen) continue;
                int kfill = -1;
                if (nOpen == B * B && kmin > 4) {
                    kfill = kmin - 4;
                    w.fillBox(bi, bj, 0, bi + B - 1, bj + B - 1, kfill, true, texOf(M_DIRT), M_DIRT);
                }
                for (int j = 0; j < B; ++j)
                    for (int i = 0; i < B; ++i) {
                        const int k_ = kd[size_t(j) * B + i];
                        if (k_ == K_FOREST) continue;
                        const int I = bi + i, J = bj + j, k1 = kt[size_t(j) * B + i];
                        float x, y, z;
                        w.cellCentre(I, J, 0, x, y, z);
                        float dd; int id;
                        roadAt(x, y, dd, id);
                        uint8_t top = M_GRASS;
                        if (k_ == K_ROAD) {
                            top = dd < L.roads[size_t(id)].halfW ? M_ASPHALT : M_GRAVEL;
                            if (dd < c * 0.7f && L.roads[size_t(id)].halfW >= 2.5f && std::fmod(x + y + 1000.f, 6.f) < 3.f)
                                top = M_PAINT;
                        } else if (k_ == K_TRACK) {
                            top = dd < 0.45f ? M_GRASS : M_GRAVEL;
                        } else if (k_ == K_PATH) {
                            top = h01(I, J, 4, sd) < 0.3f ? M_DIRT : M_GRAVEL;
                        } else if (k_ == K_WATER) {
                            top = shoreDist(x, y) < 3.f ? M_GRAVEL : M_DIRT;
                        } else if (k_ == K_FIELD) {
                            top = M_DIRT;
                        } else if (k_ == K_BUILDING) {
                            top = M_CONCRETE;
                        } else if (k_ == K_BARE) {
                            top = h01(I, J, 5, sd) < 0.5f ? M_GRAVEL : M_DIRT;
                        }
                        for (int k = kfill + 1; k <= k1; ++k) P.put(I, J, k, k >= k1 - 2 ? top : M_DIRT);
                        if (k_ == K_WATER) {
                            int kl, tmp;
                            w.worldToCell(x, y, waterLevel(x, y), tmp, tmp, kl);
                            for (int k = k1 + 1; k <= kl; ++k) P.put(I, J, k, M_WATER);
                            if (id >= 0 && dd < L.roads[size_t(id)].halfW + 0.4f) {     // a bridge
                                int kb;
                                w.worldToCell(x, y, std::max(rz.sample(x, y), waterLevel(x, y) + 1.5f), tmp, tmp, kb);
                                for (int k = kb - 3; k <= kb; ++k) P.put(I, J, k, k == kb ? M_ASPHALT : M_CONCRETE);
                            }
                        } else if (k_ == K_FIELD) {
                            if (std::fmod(y + 1000.f, 0.8f) < 0.4f) P.put(I, J, k1 + 1, M_DIRT);    // furrows
                        } else if (k_ == K_MEADOW || k_ == K_CLEARING || k_ == K_OPEN || k_ == K_GARDEN) {
                            if (h01(I, J, 3, sd) < (k_ == K_GARDEN ? 0.02f : 0.06f)) P.put(I, J, k1 + 1, M_GRASS);
                        }
                    }
            }
    }
    said("open ground laid");

    // --- the buildings: footprints, walls with windows, gable or flat roofs ----
    for (size_t b = 0; b < d.buildings.size(); ++b) {
        const auto& B = d.buildings[b];
        if (B.ring.size() < 3) continue;
        float area = 0.f, x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
        for (size_t a = 0, q = B.ring.size() - 1; a < B.ring.size(); q = a++) {
            area += B.ring[q][0] * B.ring[a][1] - B.ring[a][0] * B.ring[q][1];
            x0 = std::min(x0, B.ring[a][0]); y0 = std::min(y0, B.ring[a][1]);
            x1 = std::max(x1, B.ring[a][0]); y1 = std::max(y1, B.ring[a][1]);
        }
        area = std::fabs(area) * 0.5f;
        if (area < 4.f) continue;
        const float g = bBase[b];
        const int levels = B.levels > 0 ? B.levels : (area < 30.f ? 0 : area < 260.f ? 1 : 2);
        const float wallH = B.heightM > 0.f ? B.heightM : levels == 0 ? 2.4f : 2.8f * levels + 0.3f;
        const bool flat = B.flatRoof || area > 700.f || levels >= 3;
        const uint32_t hb = hash3(int(b), 7, 11, sd);
        const uint8_t wallM = (hb & 3) == 0 ? M_BRICK : (hb & 3) == 1 ? M_PLASTER2 : (hb & 3) == 2 ? M_WOOD : M_PLASTER;
        const uint8_t roofM = flat ? M_CONCRETE : ((hb >> 3) & 1) ? M_ROOF : M_ROOF2;
        // The ridge along the footprint's long axis (its principal axis).
        float mx = 0, my = 0;
        for (const auto& q : B.ring) { mx += q[0]; my += q[1]; }
        mx /= float(B.ring.size()); my /= float(B.ring.size());
        float sxx = 0, syy = 0, sxy = 0;
        for (const auto& q : B.ring) { sxx += (q[0] - mx) * (q[0] - mx); syy += (q[1] - my) * (q[1] - my); sxy += (q[0] - mx) * (q[1] - my); }
        const float ang = 0.5f * std::atan2(2.f * sxy, sxx - syy);
        const float ux = std::cos(ang), uy = std::sin(ang);           // along the ridge
        float halfD = 0.f;
        for (const auto& q : B.ring) halfD = std::max(halfD, std::fabs(-(q[0] - mx) * uy + (q[1] - my) * ux));
        const float pitch = 0.55f + 0.25f * float((hb >> 5) & 7) / 7.f, o = 0.35f;
        int i0, i1, j0, j1;
        P.range(x0 - o, x1 + o, w.ox(), i0, i1);
        P.range(y0 - o, y1 + o, w.oy(), j0, j1);
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                float x, y, z;
                w.cellCentre(i, j, 0, x, y, z);
                const bool inside = inRing(B.ring, x, y);
                float along = 0.f, elen = 0.f;
                const float edge = ringDist(B.ring, x, y, &along, &elen);
                if (!inside && edge > o) continue;
                const float perp = std::fabs(-(x - mx) * uy + (y - my) * ux);
                const float top = flat ? g + wallH + 0.25f : g + wallH + std::max(0.f, halfD + o - perp) * pitch;
                int kt, kb, kg, tmp;
                w.worldToCell(x, y, top, tmp, tmp, kt);
                w.worldToCell(x, y, g - 0.3f, tmp, tmp, kg);
                if (!inside) {                                   // the eaves' overhang: a thin shell
                    if (flat) continue;
                    w.worldToCell(x, y, top - 0.26f, tmp, tmp, kb);
                    for (int k = kb; k <= kt; ++k) P.put(i, j, k, roofM);
                    continue;
                }
                int ke;
                w.worldToCell(x, y, g + wallH, tmp, tmp, ke);
                const bool facade = edge < c * 1.01f && elen > 2.2f;
                for (int k = kg; k <= kt; ++k) {
                    uint8_t m = k > ke ? ((k >= kt - 1) ? roofM : wallM) : wallM;
                    if (flat && k > ke && edge < 0.3f) m = wallM;    // the parapet
                    if (facade && k <= ke) {
                        // Windows: 1.1 m wide every 2.6 m along the wall, 0.9-2.2 m
                        // up each storey; a frame round them.
                        float zc2;
                        float cx_, cy_;
                        w.cellCentre(i, j, k, cx_, cy_, zc2);
                        const float zs = std::fmod(zc2 - g, 2.8f);
                        const float as = std::fmod(along + 0.75f, 2.6f);
                        if (zc2 - g > 0.5f && zs > 0.9f && zs < 2.2f && as > 0.75f && as < 1.85f && along > 0.6f &&
                            along < elen - 0.6f)
                            m = (zs < 0.97f || zs > 2.13f || as < 0.82f || as > 1.78f) ? M_FRAME : M_GLASS;
                    }
                    P.put(i, j, k, m);
                }
            }
    }
    said("buildings raised");

    // --- the forest, and the trees in gardens ---------------------------------
    plantForest(w, c, n, S, heightM, p.stemsPerHa, p.seed, p.threads, p.verbose, H,
                [&](float x, float y) { return kindAt(x, y) == K_FOREST; }, "place", T0);
    said("forest planted");
    plantForest(w, c, n, S, heightM, p.gardenStemsPerHa, p.seed + 977u, p.threads, p.verbose, H,
                [&](float x, float y) {
                    const int k = kindAt(x, y);
                    if (k != K_GARDEN) return false;
                    // not within 3 m of a house
                    for (int dj = -6; dj <= 6; dj += 3)
                        for (int di = -6; di <= 6; di += 3)
                            if (bld.at(x + di * 0.5f, y + dj * 0.5f) >= 0) return false;
                    return true;
                },
                "place", T0, false);
    said("garden trees planted");

    w.compact();
    if (p.verbose) {
        char b[200];
        std::snprintf(b, sizeof b, "done: %.0f x %.0f x %.0f m at %.3f m, %zu buildings, %zu roads, %.0f MB", S, S,
                      heightM, c, d.buildings.size(), d.roads.size(), w.memoryBytes() / 1e6);
        said(b);
    }
    // The goal: open ground ~200 m from the dock, the farthest such within reach.
    float gx = L.dockX, gy = L.dockY, gbest = -1.f;
    for (float y = 20.f; y < S - 20.f; y += 8.f)
        for (float x = 20.f; x < S - 20.f; x += 8.f) {
            const int k = kindAt(x, y);
            if (k == K_WATER || k == K_BUILDING || k == K_FOREST) continue;
            const float dd = std::hypot(x - L.dockX, y - L.dockY);
            const float score = -std::fabs(dd - 200.f);
            if (score > gbest || gbest < 0.f) { gbest = score; gx = x; gy = y; }
        }
    L.jettyX = gx; L.jettyY = gy;
    if (spawn) {
        spawn->sx = L.dockX; spawn->sy = L.dockY; spawn->sGround = H(L.dockX, L.dockY) + c;
        spawn->gx = gx; spawn->gy = gy; spawn->gGround = H(gx, gy) + c;
    }
    if (layoutOut) *layoutOut = L;
}

// One region per process (regionShared).
namespace {
std::mutex g_regionMu;
std::shared_ptr<VoxelWorld> g_region;
RegionParams g_regionP;
WorldSpawn g_regionSpawn;
RegionLayout g_regionLayout;
}  // namespace

// The spawn and the layout as bytes, for the cache.
std::string packRegion(const WorldSpawn& sp, const RegionLayout& L) {
    std::string b;
    auto put = [&](const void* p, size_t n) { b.append(static_cast<const char*>(p), n); };
    put(&sp, sizeof sp);
    put(&L.townX0, sizeof(float) * 4);
    put(&L.lakeX, sizeof(float) * 6);
    put(&L.dockX, sizeof(float) * 5);
    const uint32_t nf = uint32_t(L.fields.size()), nr = uint32_t(L.roads.size());
    put(&nf, 4);
    if (nf) put(L.fields.data(), sizeof(RegionLayout::Field) * nf);
    put(&nr, 4);
    for (const auto& r : L.roads) {
        const uint32_t np = uint32_t(r.pts.size());
        put(&np, 4);
        if (np) put(r.pts.data(), sizeof(float) * 2 * np);
        put(&r.halfW, sizeof(float));
        const uint8_t a = r.asphalt;
        put(&a, 1);
    }
    return b;
}
bool unpackRegion(const std::string& b, WorldSpawn& sp, RegionLayout& L) {
    size_t at = 0;
    auto get = [&](void* p, size_t n) {
        if (at + n > b.size()) return false;
        std::memcpy(p, b.data() + at, n);
        at += n;
        return true;
    };
    uint32_t nf = 0, nr = 0;
    if (!get(&sp, sizeof sp) || !get(&L.townX0, sizeof(float) * 4) || !get(&L.lakeX, sizeof(float) * 6) ||
        !get(&L.dockX, sizeof(float) * 5) || !get(&nf, 4) || nf > 100000)
        return false;
    L.fields.resize(nf);
    if (nf && !get(L.fields.data(), sizeof(RegionLayout::Field) * nf)) return false;
    if (!get(&nr, 4) || nr > 100000) return false;
    L.roads.resize(nr);
    for (auto& r : L.roads) {
        uint32_t np = 0;
        if (!get(&np, 4) || np > 10000000) return false;
        r.pts.resize(np);
        uint8_t a = 0;
        if ((np && !get(r.pts.data(), sizeof(float) * 2 * np)) || !get(&r.halfW, sizeof(float)) || !get(&a, 1))
            return false;
        r.asphalt = a != 0;
    }
    return at == b.size();
}

std::shared_ptr<VoxelWorld> regionShared(const RegionParams& p, WorldSpawn* spawn, RegionLayout* layout) {
    std::lock_guard<std::mutex> lk(g_regionMu);
    if (!g_region || g_regionP.seed != p.seed || g_regionP.sizeM != p.sizeM || g_regionP.cell != p.cell ||
        g_regionP.heightM != p.heightM || g_regionP.townM != p.townM || g_regionP.stemsPerHa != p.stemsPerHa) {
        g_region.reset();                         // the old one's memory first
        auto w = std::make_shared<VoxelWorld>();
        char key[160], st[320];
        std::snprintf(key, sizeof key, "region_s%u_%.0f", p.seed, double(p.sizeM));
        std::snprintf(st, sizeof st, "region seed=%u size=%.3f cell=%.4f height=%.3f town=%.3f stems=%.3f gen=%s",
                      p.seed, double(p.sizeM), double(p.cell), double(p.heightM), double(p.townM),
                      double(p.stemsPerHa), worldGenStamp());
        std::string meta;
        const auto t0 = std::chrono::steady_clock::now();
        if (worldCacheGet(key, st, *w, meta) && unpackRegion(meta, g_regionSpawn, g_regionLayout)) {
            if (p.verbose)
                std::printf("[region] loaded from the world cache (%s) in %.1f s\n", worldCacheDir().c_str(),
                            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        } else {
            genRegion(*w, p, &g_regionSpawn, &g_regionLayout);
            worldCachePut(key, st, *w, packRegion(g_regionSpawn, g_regionLayout));
        }
        g_region = w;
        g_regionP = p;
    }
    if (spawn) *spawn = g_regionSpawn;
    if (layout) *layout = g_regionLayout;
    return g_region;
}

void regionSharedRelease() {
    std::lock_guard<std::mutex> lk(g_regionMu);
    g_region.reset();
}

// ------------------------------------------------------------ the world cache
const char* worldGenStamp() {
    // The generators' own build: a rebuilt voxel_world_hd.cpp (where every
    // generator lives) is a different generator, and its worlds are rebuilt.
    return __DATE__ " " __TIME__;
}

std::string worldCacheDir() {
    const char* e = std::getenv("KESTREL_WORLD_CACHE");
    if (e && std::string(e) == "off") return "";
    return e && *e ? std::string(e) : std::string("kestrel_cache");
}

bool worldCacheGet(const std::string& name, const std::string& stamp, VoxelWorld& w, std::string& meta) {
    const std::string d = worldCacheDir();
    if (d.empty()) return false;
    std::error_code ec;
    const std::filesystem::path base = std::filesystem::path(d) / name;
    std::ifstream m(base.string() + ".meta", std::ios::binary);
    if (!m) return false;
    std::string st;
    if (!std::getline(m, st) || st != stamp) return false;
    meta.assign(std::istreambuf_iterator<char>(m), std::istreambuf_iterator<char>());
    if (!w.load(base.string() + ".kvw", stamp)) return false;
    std::filesystem::last_write_time(base.string() + ".kvw", std::filesystem::file_time_type::clock::now(), ec);
    return true;
}

void worldCachePut(const std::string& name, const std::string& stamp, const VoxelWorld& w, const std::string& meta) {
    const std::string d = worldCacheDir();
    if (d.empty()) return;
    std::error_code ec;
    std::filesystem::create_directories(d, ec);
    if (ec) return;
    const std::filesystem::path base = std::filesystem::path(d) / name;
    if (!w.save(base.string() + ".kvw", stamp)) return;
    {
        std::ofstream m(base.string() + ".meta", std::ios::binary | std::ios::trunc);
        m << stamp << "\n";
        m.write(meta.data(), std::streamsize(meta.size()));
    }
    // The newest few: a world is a few hundred MB.
    std::vector<std::pair<std::filesystem::file_time_type, std::filesystem::path>> all;
    for (std::filesystem::directory_iterator it(d, ec), end; !ec && it != end; it.increment(ec))
        if (it->path().extension() == ".kvw") all.push_back({std::filesystem::last_write_time(it->path(), ec), it->path()});
    std::sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    for (size_t k = 4; k < all.size(); ++k) {
        std::filesystem::remove(all[k].second, ec);
        std::filesystem::path mp = all[k].second;
        mp.replace_extension(".meta");
        std::filesystem::remove(mp, ec);
    }
}

}  // namespace sim
