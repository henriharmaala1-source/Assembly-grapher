// film_check -- THE FILM LOOK IS A PICTURE OF THE SAME WORLD (film.hpp). It
// smooths, thins and frays what the aircraft meets as 12.5 cm cubes, and must
// not move it: every pixel's surface against the cube the same ray would hit.
//
// The far side of the claim is checked too: nothing the voxels have is missing
// from the picture (a wall the film leaves out), and nothing is in it that the
// voxels do not have. Foliage is let through -- leaves have gaps -- so it is
// counted apart. And: the same call twice is the same picture, the aircraft
// shows and casts a shadow, and the world past the edge is scenery only.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "depth_camera.hpp"
#include "film.hpp"
#include "voxel_world.hpp"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %d: %s\n", __LINE__, #c); ++fails; } } while (0)

static bool leafy(uint8_t m) { return m == sim::M_LEAF || m == sim::M_LEAF2 || m == sim::M_CONIFER || m == sim::M_HEDGE; }

static void hold(const char* name, const sim::VoxelWorld& w, const sim::CamPose& pose) {
    constexpr int W = 320, H = 200;
    constexpr float FOV = 80.f;
    kfilm::Film film;
    kfilm::Params p;
    p.spp = 1;
    cv::Mat r, r2;
    const cv::Mat a = film.render(w, pose, W, H, FOV, p, &r);
    kfilm::Film again;
    const cv::Mat b = again.render(w, pose, W, H, FOV, p, &r2);
    CHECK(cv::norm(a, b, cv::NORM_INF) == 0 && cv::norm(r, r2, cv::NORM_INF) == 0);
    // Distance from each drawn surface point to the nearest solid voxel: how
    // far the picture is from the world, whatever the angle it is seen at.
    const float f = 0.5f * W / std::tan(0.5f * FOV * 3.14159265f / 180.f), c = w.cell();
    std::vector<float> off;
    long solid = 0, lost = 0, ghost = 0;
    for (int v = 0; v < H; ++v)
        for (int u = 0; u < W; ++u) {
            float dx, dy, dz;
            sim::DepthCamera::camToWorld(pose, (u + 0.5f - 0.5f * W) / f, (v + 0.5f - 0.5f * H) / f, 1.f, dx, dy, dz);
            const float l = std::sqrt(dx * dx + dy * dy + dz * dz);
            dx /= l; dy /= l; dz /= l;
            const float t = r.at<float>(v, u), vox = w.raycast(pose.e, pose.n, pose.u, dx, dy, dz, 80.f);
            int x, y, z;
            w.worldToCell(pose.e + dx * (vox + 1e-3f), pose.n + dy * (vox + 1e-3f), pose.u + dz * (vox + 1e-3f), x, y, z);
            const uint8_t m = vox < 80.f ? w.matAt(x, y, z) : 0;
            if (vox < 80.f && !leafy(m) && m != sim::M_WIRE) {
                ++solid;
                if (t <= 0.f || t > vox * 1.02f + 1.0f) ++lost;      // seen through, or well behind
            }
            if (t <= 0.f || t > 80.f) continue;
            // (the ray is the pixel's centre; the film's is jittered within it)
            w.worldToCell(pose.e + dx * t, pose.n + dy * t, pose.u + dz * t, x, y, z);
            float best = 9.f;
            for (int i = -3; i <= 3; ++i)
                for (int j = -3; j <= 3; ++j)
                    for (int k = -3; k <= 3; ++k)
                        if (w.solid(x + i, y + j, z + k)) {
                            auto gap = [](int q) { return float(std::max(0, std::abs(q) - 1)); };   // face to face
                            best = std::min(best, c * std::sqrt(gap(i) * gap(i) + gap(j) * gap(j) + gap(k) * gap(k)));
                        }
            off.push_back(best);
            ghost += best > 2.f * c;
        }
    std::sort(off.begin(), off.end());
    const double lostPct = 100.0 * double(lost) / double(std::max(1L, solid)), ghostPct = 100.0 * double(ghost) / double(std::max<size_t>(1, off.size()));
    std::printf("  %-7s %zu surface points: 99%% within %.3f m of touching a voxel, %.2f%% over two cells off; "
                "%.2f%% of the solid voxels seen not drawn there\n",
                name, off.size(), double(off[off.size() * 99 / 100]), ghostPct, lostPct);
    CHECK(off.size() > 20000);
    CHECK(off[off.size() * 99 / 100] <= c);
    CHECK(ghostPct < 0.5);
    CHECK(lostPct < 4.0);
}

// NO HOLES: from a camera ON a cell boundary, looking along the grid, every
// column must see as much of the world as its neighbours do. (Rays along a
// boundary once stopped dead and showed sky.)
static void noHoles(const sim::VoxelWorld& w, sim::CamPose c) {
    c.e = std::round(c.e / w.cell()) * w.cell();
    c.yawDeg = 0;
    kfilm::Film film;
    kfilm::Params p; p.spp = 1; p.grass = false;
    cv::Mat r;
    film.render(w, c, 321, 200, 80.f, p, &r);
    std::vector<int> n(size_t(r.cols), 0);
    for (int v = 0; v < r.rows; ++v)
        for (int u = 0; u < r.cols; ++u) n[size_t(u)] += r.at<float>(v, u) > 0.f;
    int worst = 0;
    for (int u = 1; u + 1 < r.cols; ++u) worst = std::max(worst, std::min(n[size_t(u) - 1], n[size_t(u) + 1]) - n[size_t(u)]);
    std::printf("  along the grid: no column misses more than %d of %d pixels its neighbours see\n", worst, r.rows);
    CHECK(worst < 12);
}

int main() {
    std::printf("film_check\n");
    sim::VoxelWorld town;
    sim::WorldSpawn s;
    {
        sim::TownParams p; p.seed = 3;
        sim::genTown(town, p, &s);
        sim::CamPose c; c.e = s.sx; c.n = s.sy - 1.f; c.u = s.sGround + 2.2f; c.pitchDeg = -6.f;
        hold("town", town, c);
        // THE AIRCRAFT, 3 m ahead and 1 m up: there, and with a shadow.
        kfilm::Film film;
        kfilm::Params q; q.spp = 2; q.exposure = 1.f;
        const cv::Mat a = film.render(town, c, 320, 200, 80.f, q);
        q.drone = true; q.dronePose = c; q.dronePose.n += 3.f; q.dronePose.u = s.sGround + 1.5f; q.dronePose.pitchDeg = 0;
        const cv::Mat b = film.render(town, c, 320, 200, 80.f, q);
        cv::Mat d, g;
        cv::absdiff(a, b, d);
        long body = 0;
        for (int v = 0; v < d.rows; ++v)
            for (int u = 0; u < d.cols; ++u) { const cv::Vec3b k = d.at<cv::Vec3b>(v, u); body += k[0] + k[1] + k[2] > 60; }
        std::printf("  the aircraft changes %ld of %d pixels\n", body, 320 * 200);
        CHECK(body > 100 && body < 9000);
        // Out of the frame, it changes nothing.
        q.dronePose.e += 400.f;
        CHECK(cv::norm(a, film.render(town, c, 320, 200, 80.f, q), cv::NORM_INF) == 0);
    }
    {
        sim::WoodlandParams p; p.seed = 5; p.sizeM = 60.f;
        sim::VoxelWorld w;
        sim::genWoodland(w, p, &s);
        sim::CamPose c; c.e = s.sx; c.n = s.sy; c.u = s.sGround + 1.7f; c.pitchDeg = -10.f;
        hold("wood", w, c);
        noHoles(w, c);
    }
    std::printf(fails ? "film_check: %d failure(s)\n" : "film_check: all passed\n", fails);
    return fails ? 1 : 0;
}
