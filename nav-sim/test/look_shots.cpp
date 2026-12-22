// look_shots -- THE SAME VIEWPOINTS, one look against another, to judge the
// renderer by eye and by the clock. Not a test: world_hd_check is.
//
//   look_shots PREFIX [--look material|cubes|film] [--w 1280] [--h 720] [--only NAME]
//              [--spp N] [--region [--seed N]]     (region: ~1 km, slow unless cached)
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include "film.hpp"
#include "footage.hpp"
#include "voxel_world.hpp"

static double nowS() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The top of the ground's own materials at (e, n), under any canopy.
static float groundAt(const sim::VoxelWorld& w, float e, float n) {
    int i, j, k;
    w.worldToCell(e, n, 0.f, i, j, k);
    int top = 0;
    for (k = 0; k < w.nz(); ++k) {
        const uint8_t m = w.matAt(i, j, k);
        if (!w.solid(i, j, k)) { if (top) break; else continue; }
        if (m >= sim::M_GRASS && m <= sim::M_KERB) top = k + 1; else break;
    }
    return w.oz() + float(top) * w.cell();
}

int main(int argc, char** argv) {
    if (argc < 2) { std::printf("look_shots PREFIX [--look material|cubes|film] [--w W] [--h H] [--only NAME] [--region]\n"); return 2; }
    const std::string pre = argv[1];
    std::string look = "material", only;
    int W = 1280, H = 720, spp = 0, fly = 0;
    bool region = false, drone = false;
    unsigned regionSeed = 101;
    kfilm::Params dock;                     // its pad, when a view has one
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        const bool more = i + 1 < argc;
        if (a == "--look" && more) look = argv[++i];
        else if (a == "--w" && more) W = std::atoi(argv[++i]);
        else if (a == "--h" && more) H = std::atoi(argv[++i]);
        else if (a == "--only" && more) only = argv[++i];
        else if (a == "--spp" && more) spp = std::atoi(argv[++i]);
        else if (a == "--fly" && more) fly = std::atoi(argv[++i]);
        else if (a == "--region") region = true;
        else if (a == "--seed" && more) regionSeed = unsigned(std::atoi(argv[++i]));
        else if (a == "--drone") drone = true;
    }
    auto shot = [&](const sim::VoxelWorld& w, const std::string& name, float e, float n, float up, float yaw, float pitch,
                    float hfov) {
        if (!only.empty() && name.find(only) == std::string::npos) return;
        sim::CamPose p;
        p.e = e; p.n = n; p.u = groundAt(w, e, n) + up; p.yawDeg = yaw; p.pitchDeg = pitch;
        const double t0 = nowS();
        cv::Mat im;
        if (look != "material") {
            kfilm::Film film;
            kfilm::Params fp = dock;
            if (spp > 0) fp.spp = spp;
            fp.cubes = look == "cubes";
            if (drone) {
                fp.drone = true;
                fp.dronePose = p;
                const float y = yaw * 0.0174533f;
                fp.dronePose.e += 2.2f * std::sin(y); fp.dronePose.n += 2.2f * std::cos(y); fp.dronePose.u -= 0.55f;
                fp.dronePose.yawDeg = yaw + 25.f; fp.dronePose.pitchDeg = -6.f; fp.dronePose.rollDeg = 4.f;
            }
            im = film.render(w, p, W, H, hfov, fp);
            const double t1 = nowS();
            im = film.render(w, p, W, H, hfov, fp);      // warm: what each frame of a film costs
            std::printf("  warm %.0f ms; with the set-up ", 1e3 * (nowS() - t1));
        } else {
            im = sim::renderFootage(w, p, W, H, hfov, 160.f, 0.3f, sim::materialStyle());
        }
        std::printf("%-16s %6.0f ms\n", name.c_str(), 1e3 * (nowS() - t0));
        std::fflush(stdout);
        cv::imwrite(pre + "_" + name + ".png", im);
    };
    auto wants = [&](const char* g) { return only.empty() || only.find(g) == 0 || std::string(g).find(only) == 0; };
    if (wants("town")) {
        sim::TownParams p; p.seed = 3;
        sim::VoxelWorld w; sim::WorldSpawn s;
        sim::genTown(w, p, &s);
        if (only == "town_dock") {              // the dock from the chase view's height
            sim::carveDock(w, s.sx, s.sy, s.sGround);
            shot(w, "town_dock", s.sx, s.sy - 1.9f, 3.2f, 0.f, -58.f, 62.f);
            return 0;
        }
        shot(w, "town_street", s.sx, s.sy - 1.f, 2.2f, 0.f, -4.f, 80.f);
        shot(w, "town_over", s.sx - 14.f, s.sy - 14.f, 13.f, 45.f, -28.f, 80.f);
        shot(w, "town_garden", s.sx + 9.f, s.sy - 14.f, 1.8f, 90.f, 0.f, 80.f);
    }
    if (wants("wood")) {
        sim::WoodlandParams p; p.seed = 5;
        sim::VoxelWorld w; sim::WorldSpawn s;
        sim::genWoodland(w, p, &s);
        shot(w, "wood_trail", s.sx, s.sy, 1.7f, 0.f, -3.f, 80.f);
        shot(w, "wood_floor", s.sx + 3.f, s.sy + 2.f, 1.0f, -20.f, -14.f, 65.f);
        shot(w, "wood_canopy", s.sx, s.sy - 4.f, 9.f, 20.f, -18.f, 80.f);
    }
    // A SHORT FLIGHT, for what a still cannot show: that nothing crawls or
    // pumps from frame to frame. PREFIX_fly_NNN.png.
    if (fly > 0) {
        sim::WoodlandParams p; p.seed = 5;
        sim::VoxelWorld w; sim::WorldSpawn s;
        sim::genWoodland(w, p, &s);
        kfilm::Film film;
        kfilm::Params fp;
        fp.spp = spp > 0 ? spp : 2;
        fp.drone = true;
        const double t0 = nowS();
        for (int i = 0; i < fly; ++i) {
            const float t = float(i) * 0.1f, n = s.sy + 0.9f * t, e = s.sx + 0.5f * std::sin(0.35f * t);
            sim::CamPose d;
            d.e = e; d.n = n; d.u = groundAt(w, s.sx, s.sy) + 1.5f + 0.1f * std::sin(0.8f * t); d.yawDeg = 6.f * std::cos(0.35f * t);
            d.pitchDeg = -5.f; d.rollDeg = 5.f * std::cos(0.35f * t);
            sim::CamPose c = d;
            c.n -= 2.6f; c.u += 0.75f; c.yawDeg = 0; c.pitchDeg = -11.f; c.rollDeg = 0;
            fp.dronePose = d;
            char b[32];
            std::snprintf(b, sizeof b, "_fly_%03d.png", i);
            cv::imwrite(pre + b, film.render(w, c, W, H, 70.f, fp));
        }
        std::printf("fly: %d frames, %.0f ms each\n", fly, 1e3 * (nowS() - t0) / fly);
    }
    if (region) {
        sim::RegionParams p; p.seed = regionSeed;
        sim::WorldSpawn s; sim::RegionLayout L;
        const std::shared_ptr<sim::VoxelWorld> w = sim::regionShared(p, &s, &L);
        // The dock tour's own views: over the box, and in among the trees.
        sim::carveDock(*w, s.sx, s.sy, s.sGround);
        dock.pad = true; dock.padE = s.sx; dock.padN = s.sy; dock.padU = s.sGround;
        shot(*w, "region_pad", s.sx, s.sy - 1.6f, 3.6f, 0.f, -64.f, 60.f);
        shot(*w, "region_wood", s.sx - 38.f, s.sy - 28.f, 4.6f, 196.f, -8.f, 60.f);
        shot(*w, "region_street", s.sx - 58.f, s.sy - 76.f, 5.5f, 205.f, -14.f, 60.f);
        shot(*w, "region_dock", s.sx - 25.f, s.sy - 25.f, 22.f, 45.f, -25.f, 80.f);
        shot(*w, "region_town", L.townX0 - 30.f, L.townY0 - 30.f, 35.f, 45.f, -22.f, 80.f);
    }
    return 0;
}
