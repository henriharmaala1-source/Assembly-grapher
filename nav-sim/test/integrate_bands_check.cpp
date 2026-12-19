// The banded integrator (VoxelMapParams::integrateBands) must build THE SAME
// MAP as the serial loop, to the bit: every cell's log-odds, after every
// frame. Both HD worlds, stereo depth, a camera that turns, wobbles and moves
// (so the map recentres under it), several band counts, the fine map and a
// strided coarse one. Any difference names the first cell and frame.
#include "depth_camera.hpp"
#include "nav_pipeline.hpp"
#include "voxel_map.hpp"
#include "voxel_world.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace sim;

namespace {

bool same(const VoxelMap& a, const VoxelMap& b, const VoxelMapParams& p, const char* what, int frame) {
    for (int z = 0; z < p.nz; ++z)
        for (int y = 0; y < p.ny; ++y)
            for (int x = 0; x < p.nx; ++x) {
                const float la = a.logAt(x, y, z), lb = b.logAt(x, y, z);
                if (std::memcmp(&la, &lb, sizeof la) != 0) {
                    std::printf("FAIL %s frame %d: cell (%d,%d,%d) serial %.9g banded %.9g\n",
                                what, frame, x, y, z, la, lb);
                    return false;
                }
            }
    return true;
}

}  // namespace

int main() {
    int fails = 0;
    for (int world = 0; world < 2; ++world) {
        VoxelWorld w;
        WorldSpawn sp;
        if (world == 0) { TownParams p; p.seed = 7; genTown(w, p, &sp); }
        else { WoodlandParams p; p.seed = 7; genWoodland(w, p, &sp); }
        CamParams cp;
        cp.width = 424; cp.height = 240; cp.hfovDeg = 87.f; cp.baselineM = 0.05f; cp.irBandLimit = true;
        const DepthCamera cam(cp);

        struct Arm { const char* name; float cell; int stride; int bands; };
        const Arm arms[] = {{"fine/3 bands", 0.10f, 1, 3}, {"fine/8 bands", 0.10f, 1, 8},
                            {"fine/13 bands", 0.10f, 1, 13}, {"coarse 0.25 stride 2/8 bands", 0.25f, 2, 8}};
        for (const Arm& arm : arms) {
            VoxelMapParams mp = fineMapParams(cam, arm.cell, arm.stride);
            mp.nx = 120; mp.ny = 120; mp.nz = 48;
            mp.integrateStride = arm.stride;
            VoxelMapParams ms = mp; ms.integrateBands = 1;
            VoxelMapParams mb = mp; mb.integrateBands = arm.bands;
            const float z0 = sp.sGround + 1.6f;
            VoxelMap serial, banded;
            serial.init(ms, sp.sx, sp.sy, z0);
            banded.init(mb, sp.sx, sp.sy, z0);
            const float hd = std::atan2(sp.gx - sp.sx, sp.gy - sp.sy) * 180.f / 3.14159265f;
            bool ok = true;
            for (int f = 0; f < 24 && ok; ++f) {
                CamPose pose;
                const float t = 0.12f * float(f);         // drifts forward ~3 m
                pose.e = sp.sx + t * std::sin(hd * 3.14159265f / 180.f);
                pose.n = sp.sy + t * std::cos(hd * 3.14159265f / 180.f);
                pose.u = z0;
                pose.yawDeg = hd + 15.f * float(f % 8) - 50.f;
                pose.rollDeg = 0.4f * std::sin(0.7f * float(f));
                pose.pitchDeg = 0.4f * std::sin(0.5f * float(f) + 1.f);
                const cv::Mat d = cam.renderStereo(w, pose);
                serial.recentre(pose.e, pose.n, pose.u);
                banded.recentre(pose.e, pose.n, pose.u);
                serial.integrate(d, cam, pose);
                banded.integrate(d, cam, pose);
                char what[96];
                std::snprintf(what, sizeof what, "%s %s", world ? "woodland" : "town", arm.name);
                ok = same(serial, banded, mp, what, f);
            }
            std::printf("%-9s %-30s %s\n", world ? "woodland" : "town", arm.name, ok ? "identical, 24 frames" : "DIFFERENT");
            if (!ok) ++fails;
        }
    }
    std::printf(fails ? "integrate_bands_check: FAILED\n" : "integrate_bands_check: ok\n");
    return fails ? 1 : 0;
}
