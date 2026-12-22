// The high-definition worlds (navcore/voxel_world_hd.cpp): genTown and
// genWoodland. What is checked:
//
//   - the same seed builds the same world, bit for bit, and another seed a
//     different one;
//   - the spawn is in open air with room for the body;
//   - the materials that make each place what it is are all there -- houses,
//     glass, roofs, wires, cars, trees, water -- and glass and water are
//     nearly featureless to stereo, as they are for real;
//   - the power lines are real obstacles: thin, overhead, solid;
//   - the footage renders, and is not one colour.
//
//   world_hd_check [--shot PREFIX]   also writes PREFIX_<world>_<view>.png
#include "footage.hpp"
#include "voxel_world.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static double nowS() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

static std::vector<long> census(const sim::VoxelWorld& w, std::vector<double>& texSum) {
    std::vector<long> n(sim::M_COUNT, 0);
    texSum.assign(sim::M_COUNT, 0.0);
    for (int z = 0; z < w.nz(); ++z)
        for (int y = 0; y < w.ny(); ++y)
            for (int x = 0; x < w.nx(); ++x) {
                if (!w.solid(x, y, z)) continue;
                const uint8_t m = w.matAt(x, y, z);
                ++n[m];
                texSum[m] += w.texAt(x, y, z);
            }
    return n;
}

static bool sameWorld(const sim::VoxelWorld& a, const sim::VoxelWorld& b) {
    return a.sameAs(b);
}

// Free sphere of `r` around (x, y, z)?
static bool roomAt(const sim::VoxelWorld& w, float x, float y, float z, float r) {
    const float c = w.cell();
    for (float dz = -r; dz <= r; dz += c)
        for (float dy = -r; dy <= r; dy += c)
            for (float dx = -r; dx <= r; dx += c) {
                if (dx * dx + dy * dy + dz * dz > r * r) continue;
                int i, j, k;
                w.worldToCell(x + dx, y + dy, z + dz, i, j, k);
                if (w.solid(i, j, k)) return false;
            }
    return true;
}

static double colourSpread(const cv::Mat& im) {
    cv::Scalar mean, sd;
    cv::meanStdDev(im, mean, sd);
    return (sd[0] + sd[1] + sd[2]) / 3.0;
}

int main(int argc, char** argv) {
    std::string shot;
    for (int i = 1; i < argc; ++i)
        if (!std::strcmp(argv[i], "--shot") && i + 1 < argc) shot = argv[++i];
    const sim::FootageStyle style = sim::materialStyle();

    std::printf("town\n");
    {
        sim::TownParams p; p.seed = 3;
        sim::VoxelWorld w, w2, w3;
        sim::WorldSpawn sp;
        const double t0 = nowS();
        sim::genTown(w, p, &sp);
        std::printf("  built %dx%dx%d at %.3f m in %.1f s, %.0f MB\n", w.nx(), w.ny(), w.nz(), w.cell(),
                    nowS() - t0, double(w.nx()) * w.ny() * w.nz() * 2.125 / 1e6);
        sim::genTown(w2, p);
        p.seed = 4;
        sim::genTown(w3, p);
        CHECK(sameWorld(w, w2));
        CHECK(!sameWorld(w, w3));
        CHECK(w.hasMaterials());
        std::vector<double> tex;
        const std::vector<long> n = census(w, tex);
        for (uint8_t m : {sim::M_ASPHALT, sim::M_PAINT, sim::M_CONCRETE, sim::M_KERB, sim::M_GRASS, sim::M_GLASS,
                          sim::M_FRAME, sim::M_DOOR, sim::M_WIRE, sim::M_WOOD, sim::M_METAL, sim::M_BARK,
                          sim::M_HEDGE, sim::M_TYRE})
            CHECK(n[m] > 0);
        CHECK(n[sim::M_ROOF] + n[sim::M_ROOF2] > 5000);
        CHECK(n[sim::M_BRICK] + n[sim::M_PLASTER] + n[sim::M_PLASTER2] > 20000);
        CHECK(n[sim::M_LEAF] + n[sim::M_LEAF2] > 5000);
        CHECK(n[sim::M_CAR_RED] + n[sim::M_CAR_BLUE] + n[sim::M_CAR_WHITE] + n[sim::M_CAR_DARK] > 0);
        CHECK(n[sim::M_GLASS] && tex[sim::M_GLASS] / double(n[sim::M_GLASS]) < 0.1);   // stereo fails on glass
        std::printf("  houses' glass %ld cells, wires %ld, roofs %ld, leaves %ld\n", n[sim::M_GLASS],
                    n[sim::M_WIRE], n[sim::M_ROOF] + n[sim::M_ROOF2], n[sim::M_LEAF] + n[sim::M_LEAF2]);
        // The spawn: a street junction, room for the body at flight height.
        CHECK(roomAt(w, sp.sx, sp.sy, sp.sGround + 2.5f, 0.9f));
        CHECK(std::hypot(sp.gx - sp.sx, sp.gy - sp.sy) > 20.f);
        // Overhead wires: solid, above head height, below the roofs' ridges.
        long wireHigh = 0;
        for (int z = 0; z < w.nz(); ++z)
            for (int y = 0; y < w.ny(); y += 2)
                for (int x = 0; x < w.nx(); x += 2)
                    if (w.solid(x, y, z) && w.matAt(x, y, z) == sim::M_WIRE && z * w.cell() > 4.f) ++wireHigh;
        CHECK(wireHigh > 100);
        if (!shot.empty()) {
            struct V { const char* n; float e, nn, u, yaw, pitch; };
            const V views[] = {{"street", sp.sx, sp.sy - 1.f, 2.2f, 0.f, -4.f},
                               {"junction", sp.sx - 6.f, sp.sy - 6.f, 4.f, 45.f, -12.f},
                               {"over", sp.sx - 14.f, sp.sy - 14.f, 13.f, 45.f, -28.f},
                               {"garden", sp.sx + 9.f, sp.sy - 14.f, 1.8f, 90.f, 0.f}};
            for (const V& v : views) {
                sim::CamPose pose; pose.e = v.e; pose.n = v.nn; pose.u = v.u; pose.yawDeg = v.yaw; pose.pitchDeg = v.pitch;
                const double r0 = nowS();
                const cv::Mat im = sim::renderFootage(w, pose, 960, 540, 87.f, 70.f, 0.2f, style);
                std::printf("  %s: %.0f ms, colour spread %.1f\n", v.n, 1e3 * (nowS() - r0), colourSpread(im));
                CHECK(colourSpread(im) > 15.0);
                cv::imwrite(shot + "_town_" + v.n + ".png", im);
            }
        }
    }

    std::printf("woodland\n");
    {
        sim::WoodlandParams p; p.seed = 5;
        sim::VoxelWorld w, w2;
        sim::WorldSpawn sp;
        const double t0 = nowS();
        sim::genWoodland(w, p, &sp);
        std::printf("  built %dx%dx%d at %.3f m in %.1f s, %.0f MB\n", w.nx(), w.ny(), w.nz(), w.cell(),
                    nowS() - t0, double(w.nx()) * w.ny() * w.nz() * 2.125 / 1e6);
        sim::genWoodland(w2, p);
        CHECK(sameWorld(w, w2));
        std::vector<double> tex;
        const std::vector<long> n = census(w, tex);
        for (uint8_t m : {sim::M_BARK, sim::M_BIRCH, sim::M_CONIFER, sim::M_LEAF, sim::M_LEAF2, sim::M_HEDGE,
                          sim::M_DEADWOOD, sim::M_ROCK, sim::M_MOSS, sim::M_LITTER, sim::M_DIRT, sim::M_GRASS,
                          sim::M_WATER})
            CHECK(n[m] > 0);
        CHECK(n[sim::M_WATER] && tex[sim::M_WATER] / double(n[sim::M_WATER]) < 0.1);   // stereo fails on water
        std::printf("  conifer %ld, leaves %ld, bark %ld, water %ld cells\n", n[sim::M_CONIFER],
                    n[sim::M_LEAF] + n[sim::M_LEAF2], n[sim::M_BARK] + n[sim::M_BIRCH], n[sim::M_WATER]);
        CHECK(roomAt(w, sp.sx, sp.sy, sp.sGround + 1.8f, 0.8f));
        CHECK(sp.gy - sp.sy > 50.f);
        // NO SAWN-OFF TREES: a flat 2 x 2 of bare bark, open to the sky, 8 m up
        // or more, is the top of a trunk that does not taper.
        {
            const int up = int(8.f / w.cell()), nx = w.nx();
            std::vector<int> top(size_t(nx) * w.ny(), -1);
            for (int y = 0; y < w.ny(); ++y)
                for (int x = 0; x < nx; ++x) {
                    int k = w.nz() - 1;
                    while (k > up && !w.solid(x, y, k)) --k;
                    if (k > up && w.matAt(x, y, k) == sim::M_BARK) top[size_t(y) * nx + x] = k;
                }
            long flat = 0;
            for (int y = 0; y + 1 < w.ny(); ++y)
                for (int x = 0; x + 1 < nx; ++x) {
                    const int k = top[size_t(y) * nx + x];
                    flat += k > 0 && top[size_t(y) * nx + x + 1] == k && top[size_t(y + 1) * nx + x] == k &&
                            top[size_t(y + 1) * nx + x + 1] == k;
                }
            std::printf("  bare flat trunk tops: %ld\n", flat);
            CHECK(flat < 10);
        }
        // A DOCK ON ROUGH GROUND has a level floor: nothing standing on the
        // pad, no hole in it, and the walls down to it. Its floor is a cell
        // over the ground's top, as genRegion's and genWoodland's spawns are.
        for (const float lift : {0.f, w.cell()}) {
            sim::VoxelWorld d;
            sim::genWoodland(d, p);
            const float x = sp.sx + 6.f, y = sp.sy + 20.f, z = std::floor(sp.sGround / d.cell()) * d.cell() + lift;
            sim::carveDock(d, x, y, z);
            int k, i, j, holes = 0, bumps = 0, gaps = 0;
            for (float dx = -0.7f; dx <= 0.7f; dx += 0.1f)
                for (float dy = -0.7f; dy <= 0.7f; dy += 0.1f) {
                    d.worldToCell(x + dx, y + dy, z - 0.5f * d.cell(), i, j, k);
                    holes += !d.solid(i, j, k) || d.matAt(i, j, k) != sim::M_PAINT;
                    for (int q = 1; q <= 4; ++q) bumps += d.solid(i, j, k + q);
                }
            for (float dy = -0.7f; dy <= 0.7f; dy += 0.1f)
                for (const float side : {-0.86f, 0.86f})
                    for (int q = 0; q <= 3; ++q) {
                        d.worldToCell(x + side, y + dy, z + (float(q) - 0.5f) * d.cell(), i, j, k);
                        gaps += !d.solid(i, j, k);
                    }
            std::printf("  dock %.3f m over the grid: %d holes, %d bumps, %d gaps in the walls\n", lift, holes, bumps, gaps);
            CHECK(holes == 0 && bumps == 0 && gaps == 0);
        }
        // Rolling ground: the spawn and the goal are not at one height
        // everywhere -- sample the relief.
        float lo = 1e9f, hi = -1e9f;
        for (int y = 10; y < w.ny() - 10; y += 40)
            for (int x = 10; x < w.nx() - 10; x += 40) {
                int k = w.nz() - 1;
                while (k > 0 && !w.solid(x, y, k)) --k;
                if (w.matAt(x, y, k) == sim::M_LITTER || w.matAt(x, y, k) == sim::M_MOSS) {
                    lo = std::min(lo, k * w.cell()); hi = std::max(hi, k * w.cell());
                }
            }
        std::printf("  forest floor between %.1f and %.1f m\n", lo, hi);
        CHECK(hi - lo > 1.0f);
        if (!shot.empty()) {
            struct V { const char* n; float e, nn, du, yaw, pitch; };
            const V views[] = {{"trail", sp.sx, sp.sy, 1.7f, 0.f, -3.f},
                               {"stream", 0.f, 0.f, 2.5f, 0.f, -10.f},
                               {"canopy", sp.sx, sp.sy - 4.f, 9.f, 20.f, -18.f}};
            for (const V& v : views) {
                sim::CamPose pose;
                pose.e = v.e; pose.n = v.nn;
                pose.yawDeg = v.yaw;
                if (!std::strcmp(v.n, "stream")) {
                    // Fly up the stream: its channel is open by construction.
                    float best = 1e9f;
                    for (int y = 0; y < w.ny(); y += 4)
                        for (int x = 0; x < w.nx(); x += 4)
                            for (int z = 0; z < 40 && z < w.nz(); ++z)
                                if (w.matAt(x, y, z) == sim::M_WATER) {
                                    const float d = std::hypot(x * w.cell() - sp.sx, y * w.cell() - sp.sy - 20.f);
                                    if (d < best) { best = d; pose.e = (x + 0.5f) * w.cell(); pose.n = (y + 0.5f) * w.cell(); }
                                }
                    pose.yawDeg = 0.f;
                }
                // Above the GROUND here (the floor materials), not a canopy.
                int i, j, k;
                w.worldToCell(pose.e, pose.n, 0.f, i, j, k);
                k = 0;
                while (k + 1 < w.nz()) {
                    const uint8_t m = w.matAt(i, j, k + 1);
                    if (!w.solid(i, j, k + 1) || !(m == sim::M_DIRT || m == sim::M_LITTER || m == sim::M_MOSS ||
                                                    m == sim::M_GRASS || m == sim::M_ROCK || m == sim::M_GRAVEL)) break;
                    ++k;
                }
                pose.u = float(k + 1) * w.cell() + v.du;
                pose.pitchDeg = v.pitch;
                const double r0 = nowS();
                const cv::Mat im = sim::renderFootage(w, pose, 960, 540, 87.f, 70.f, 0.2f, style);
                std::printf("  %s: %.0f ms, colour spread %.1f\n", v.n, 1e3 * (nowS() - r0), colourSpread(im));
                CHECK(colourSpread(im) > 15.0);
                cv::imwrite(shot + "_woodland_" + v.n + ".png", im);
            }
        }
    }

    if (fails) { std::printf("world_hd_check: %d failure(s)\n", fails); return 1; }
    std::printf("world_hd_check: all passed\n");
    return 0;
}
