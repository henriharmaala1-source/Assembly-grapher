// The inflated layer (VoxelMap::blockCounts) must never change an answer.
//
// Through a randomised life of a map on both HD worlds -- stereo frames
// integrated serially and banded, recentres by a cell and by tens of metres,
// seedFree, the oracle's imprint -- after EVERY operation:
//   1. the counts kept incrementally equal a recount from the cells;
//   2. sphereClear (which answers from the counts when it can) equals the
//      cell-by-cell reference, sphereClearSlow, for thousands of balls --
//      radii 0.3-1.1 m, cores 0 / 0.5 / 1, centres anywhere including across
//      the window's edges.
// Then what it is for: the planner's time on a real map, layer on and off.
#include "depth_camera.hpp"
#include "nav_pipeline.hpp"
#include "voxel_map.hpp"
#include "voxel_traj.hpp"
#include "voxel_world.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace sim;

namespace {

int fails = 0;
unsigned rngState = 12345u;
float urand() { rngState = rngState * 1664525u + 1013904223u; return float(rngState >> 8) / 16777216.f; }

bool countsHold(const VoxelMap& m, const char* what) {
    std::vector<int32_t> o1, f1, o2, f2;
    m.blockCounts(o1, f1);
    m.recountBlocks(o2, f2);
    if (o1 != o2 || f1 != f2) {
        std::printf("FAIL %s: block counts drifted from a recount\n", what);
        ++fails;
        return false;
    }
    return true;
}

long queries = 0;
bool answersHold(const VoxelMap& m, float cx, float cy, float cz, float spread, const char* what) {
    static const float radii[] = {0.3f, 0.6f, 1.1f};
    static const float cores[] = {0.f, 0.5f, 1.f};
    for (int q = 0; q < 1500; ++q) {
        const float x = cx + (urand() * 2.f - 1.f) * spread, y = cy + (urand() * 2.f - 1.f) * spread;
        const float z = cz + (urand() * 2.f - 1.f) * spread * 0.4f;
        const float r = radii[q % 3], c = cores[(q / 3) % 3];
        ++queries;
        if (m.sphereClear(x, y, z, r, c) != m.sphereClearSlow(x, y, z, r, c)) {
            std::printf("FAIL %s: sphereClear(%.2f, %.2f, %.2f, r %.1f, core %.1f) disagrees with the cell scan\n", what,
                        x, y, z, r, c);
            ++fails;
            return false;
        }
    }
    return true;
}

}  // namespace

int main() {
    for (int world = 0; world < 2; ++world) {
        VoxelWorld w;
        WorldSpawn sp;
        if (world == 0) { TownParams p; p.seed = 11; genTown(w, p, &sp); }
        else { WoodlandParams p; p.seed = 11; genWoodland(w, p, &sp); }
        CamParams cp;
        cp.width = 424; cp.height = 240; cp.hfovDeg = 87.f; cp.baselineM = 0.05f; cp.irBandLimit = true;
        const DepthCamera cam(cp);
        for (int bands : {1, 8}) {
            VoxelMapParams mp = fineMapParams(cam, 0.10f, 1);
            mp.nx = 120; mp.ny = 120; mp.nz = 48;
            mp.integrateBands = bands;
            VoxelMap m;
            const float z0 = sp.sGround + 1.6f;
            float px = sp.sx, py = sp.sy;
            m.init(mp, px, py, z0);
            char what[96];
            std::snprintf(what, sizeof what, "%s, %s", world ? "woodland" : "town", bands > 1 ? "banded" : "serial");
            bool ok = countsHold(m, what) && answersHold(m, px, py, z0, 8.f, what);
            for (int f = 0; f < 30 && ok; ++f) {
                // Wander, sometimes far (a recentre of tens of metres).
                if (f % 10 == 9) { px += 25.f * (urand() - 0.5f); py += 25.f * (urand() - 0.5f); }
                else { px += 0.4f * (urand() - 0.5f); py += 0.4f * (urand() - 0.5f); }
                CamPose pose;
                pose.e = px; pose.n = py; pose.u = z0;
                pose.yawDeg = 360.f * urand();
                pose.pitchDeg = 6.f * (urand() - 0.5f);
                m.recentre(px, py, z0);
                ok = countsHold(m, what);
                const cv::Mat d = cam.renderStereo(w, pose);
                m.integrate(d, cam, pose);
                if (f % 7 == 3) m.seedFree(px, py, z0, 0.6f);
                if (f % 11 == 5) m.imprint(w, px, py, z0, 2.5f, 1.0f);
                ok = ok && countsHold(m, what) && answersHold(m, px, py, z0, 7.f, what);
            }
            std::printf("%-20s %s\n", what, ok ? "counts and answers held through 30 frames" : "BROKEN");
        }
    }
    std::printf("%ld balls asked, each both ways\n", queries);

    // WHAT IT IS FOR: the planner over a real map, the layer on and off.
    {
        VoxelWorld w;
        WorldSpawn sp;
        TownParams tp; tp.seed = 3; genTown(w, tp, &sp);
        CamParams cp;
        cp.width = 848; cp.height = 480; cp.hfovDeg = 87.f; cp.baselineM = 0.05f; cp.irBandLimit = true;
        const DepthCamera cam(cp);
        VoxelMap m;
        m.init(fineMapParams(cam, 0.10f, 1), sp.sx, sp.sy, sp.sGround + 1.6f);
        for (int k = 0; k < 12; ++k) {
            CamPose pose;
            pose.e = sp.sx; pose.n = sp.sy; pose.u = sp.sGround + 1.6f; pose.yawDeg = 30.f * k;
            m.integrate(cam.renderStereo(w, pose), cam, pose);
        }
        TrajectoryPlanner tr{TrajParams()};
        double ms[2] = {0, 0};
        bool same = true;
        std::vector<TrajectoryPlanner::PrimEval> first;
        for (int on = 1; on >= 0; --on) {
            m.useBlocks(on != 0);
            const auto t0 = std::chrono::steady_clock::now();
            for (int rep = 0; rep < 20; ++rep)
                tr.plan(m, sp.sx, sp.sy, sp.sGround + 1.6f, 30.f * rep, 0.f, 0.f, {});
            ms[on] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 20.0;
            if (on) first = tr.evals();
            else
                for (size_t i = 0; i < first.size(); ++i)
                    same = same && first[i].freeM == tr.evals()[i].freeM && first[i].why == tr.evals()[i].why;
        }
        std::printf("planner on a scanned town map: %.2f ms with the layer, %.2f ms without (x%.1f); %s\n", ms[1],
                    ms[0], ms[0] / std::max(1e-6, ms[1]), same ? "every primitive's evaluation identical" : "DIFFERENT");
        if (!same) ++fails;
    }
    std::printf(fails ? "inflated_layer_check: %d FAILED\n" : "inflated_layer_check: ok\n", fails);
    return fails ? 1 : 0;
}
