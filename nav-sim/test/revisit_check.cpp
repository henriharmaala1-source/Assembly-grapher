// revisit_check -- FINDING THE SAME SPOT AGAIN BY CAMERA, the piece of
// `kestrel sitl --revisit` that is not ArduPilot's: the downward camera
// (kvid::DownCam, the film's) over a region's dock from 25 m, the ground
// LEARNED into a place memory (navcore/geo_memory.hpp) at the spot, and then,
// from a handful of places off it -- the drift a VIO brings back -- the frame
// matched against the memory with the PRIOR that it is at the spot. The fix
// must say how far off it really is: the correction the sortie flies.
//
//   revisit_check [SIZE_M] [ALT_M]
//
// Exit 0: no WRONG fix (every one within 1 m of the right correction), and at
// least 4 of the 6 offsets found. A refusal ("ambiguous: another place nearly
// as good") is the matcher being honest and is allowed; the sortie hovers and
// tries the next frame. Measured (seed 1, 25 m): 5 of 6, errors 0.28-0.78 m.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "dock_video.hpp"
#include "geo_memory.hpp"
#include "voxel_world.hpp"

// dock_video's Landmark is not used here; the ATR model is not compiled in.
namespace katr {
const unsigned char* atrModelBytes() { return nullptr; }
size_t atrModelSize() { return 0; }
const unsigned char* atrAerialModelBytes() { return nullptr; }
size_t atrAerialModelSize() { return 0; }
}  // namespace katr

int main(int argc, char** argv) {
    sim::RegionParams p;
    p.sizeM = argc > 1 ? float(std::atof(argv[1])) : 320.f;
    const float alt = argc > 2 ? float(std::atof(argv[2])) : 25.f;
    p.seed = 1;
    p.verbose = false;
    sim::VoxelWorld w;
    sim::WorldSpawn sp;
    sim::RegionLayout L;
    sim::genRegion(w, p, &sp, &L);
    const float floorZ = sp.sGround;
    std::printf("region %.0f m, the dock at (%.1f, %.1f), ground %.2f; the camera %.0f m up\n", double(p.sizeM),
                double(sp.sx), double(sp.sy), double(floorZ), double(alt));
    kvid::DownCam cam;
    auto pose = [&](double e, double n, float yaw) {
        sim::CamPose a;
        a.e = float(e); a.n = float(n); a.u = floorZ + alt; a.yawDeg = yaw;
        return a;
    };
    // LEARN over the spot: ten frames, hovering (a few decimetres of wander).
    geo::Memory mem;
    for (int k = 0; k < 10; ++k) {
        const double e = sp.sx + 0.3 * std::sin(k * 1.3), n = sp.sy + 0.3 * std::cos(k * 0.7);
        const float yaw = float(2.0 * std::sin(k * 0.5));
        cam.render(w, pose(e, n, yaw), floorZ, sp.sx, sp.sy, unsigned(k + 1));
        const geo::CamPose gp = geo::CamPose::fromAttitude(e, n, alt, 0.f, 0.f, yaw);
        const int l0 = geo::levelFor(alt / cam.cam().fx);
        for (int lv = l0; lv >= 0 && lv <= l0 + 1 && lv < geo::kLevels; ++lv)
            mem.learn(geo::orthorectify(cam.grey(), cam.cam(), gp, lv), 1, float(k));
    }
    std::printf("learned: %zu entries\n", mem.size());
    // FIND it from off the spot, believing it is on it.
    struct Off { double de, dn; float yaw; };
    const std::vector<Off> offs = {{3, 0, 0}, {0, -6, 5}, {-8, 4, -10}, {10, -10, 20}, {-5, -12, 90}, {14, 6, 180}};
    int found = 0, good = 0, fails = 0;
    for (size_t i = 0; i < offs.size(); ++i) {
        const Off& o = offs[i];
        const double e = sp.sx + o.de, n = sp.sy + o.dn;
        cam.render(w, pose(e, n, o.yaw), floorZ, sp.sx, sp.sy, unsigned(100 + i));
        const geo::CamPose prior = geo::CamPose::fromAttitude(sp.sx, sp.sy, alt, 0.f, 0.f, o.yaw);
        const geo::Fix f = geo::localise(cam.grey(), cam.cam(), prior, 40.0, mem);
        if (!f.ok) {
            std::printf("  off (%+5.1f, %+5.1f) yaw %4.0f: NO FIX (%s)\n", o.de, o.dn, double(o.yaw), f.why.c_str());
            continue;
        }
        ++found;
        // The correction it would fly, against the one that is right.
        const double cE = sp.sx - f.e, cN = sp.sy - f.n;
        const double err = std::hypot(cE + o.de, cN + o.dn);
        good += err < 1.0;
        if (err >= 1.0) ++fails;
        std::printf("  off (%+5.1f, %+5.1f) yaw %4.0f: fix says (%+5.1f, %+5.1f) off, %3d inliers, level %d: "
                    "error %.2f m %s\n", o.de, o.dn, double(o.yaw), -cE, -cN, f.inliers, f.level, err,
                    err < 1.0 ? "ok" : "FAIL");
    }
    std::printf("revisit_check: %d of %zu found, %d within 1 m\n", found, offs.size(), good);
    return fails || found < 4 ? 1 : 0;
}
