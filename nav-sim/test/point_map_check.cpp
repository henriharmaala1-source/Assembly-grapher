// point_map_check -- THE DOWNWARD CAMERA'S OWN 3D MAP (nav-sim/point_map.hpp):
// a straight pass over a region at ALT m from its dock, the frames kvid::DownCam
// renders, motion stereo on the TRUE poses (this checks the stereo, not the
// VIO), and every point's height against the true surface straight under it.
//
//   point_map_check [ALT_M] [PNG_PREFIX]
//
// PNG_PREFIX: also write PREFIX_overview.png and PREFIX_fpv.png (the views the
// revisit film draws) to look at.
//
// Exit 0: at least 20000 points, the median distance to the true surface
// under 0.8 m and three in four within 2 m. Measured (seed 1): see the line it prints.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "dock_video.hpp"
#include "geo_memory.hpp"
#include "point_map.hpp"
#include "voxel_world.hpp"

// dock_video's Landmark is not used here; the ATR model is not compiled in.
namespace katr {
const unsigned char* atrModelBytes() { return nullptr; }
size_t atrModelSize() { return 0; }
const unsigned char* atrAerialModelBytes() { return nullptr; }
size_t atrAerialModelSize() { return 0; }
}  // namespace katr

int main(int argc, char** argv) {
    const float alt = argc > 1 ? float(std::atof(argv[1])) : 40.f;
    const std::string png = argc > 2 ? argv[2] : "";
    sim::RegionParams p;
    p.sizeM = 320.f;
    p.seed = 1;
    p.verbose = false;
    sim::VoxelWorld w;
    sim::WorldSpawn sp;
    sim::RegionLayout L;
    sim::genRegion(w, p, &sp, &L);
    const float floorZ = sp.sGround;
    kvid::DownCam cam;
    kpm::PointMap map;
    // East from the dock at 5 m/s, 10 frames a second, a little sway.
    const int frames = 170;
    std::vector<cv::Point3f> path;
    for (int k = 0; k < frames; ++k) {
        const double e = sp.sx - 20.0 + 0.5 * k, n = sp.sy + 3.0 * std::sin(k * 0.02);
        const float roll = float(1.5 * std::sin(k * 0.21)), pitch = float(-2.0 + 1.0 * std::sin(k * 0.13));
        const float yaw = 90.f + float(3.0 * std::sin(k * 0.05));
        sim::CamPose a;
        a.e = float(e); a.n = float(n); a.u = floorZ + alt; a.yawDeg = yaw; a.rollDeg = roll; a.pitchDeg = pitch;
        cam.render(w, a, floorZ, sp.sx, sp.sy, unsigned(k + 1));
        kpm::View v;
        v.e = e; v.n = n; v.u = a.u - 0.08;
        const geo::CamPose gp = geo::CamPose::fromAttitude(e, n, 1.f, roll, pitch, yaw);
        std::copy(gp.R, gp.R + 9, v.R);
        v.cam = cam.cam();
        // the rangefinder: straight down from the airframe
        const float rf = w.raycast(a.e, a.n, a.u, 0.f, 0.f, -1.f, 200.f, nullptr);
        map.add(cam.grey(), v, rf, k * 0.1);
        path.push_back({float(e), float(n), float(a.u)});
    }
    const auto& pts = map.points();
    std::vector<double> err;
    // HOW FAR FROM ANY TRUE SURFACE: 0 inside a solid voxel, else the
    // shortest of six axis raycasts (a bound from above on the distance). The
    // surface straight UNDER a point is the wrong reference: a point on the
    // side of a crown has the crown's top above it.
    for (const kpm::MapPoint& q : pts) {
        int cx, cy, cz;
        w.worldToCell(q.e, q.n, q.u, cx, cy, cz);
        if (w.solid(cx, cy, cz)) { err.push_back(0.0); continue; }
        const float dirs[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
        float best = 50.f;
        for (const auto& d : dirs) best = std::min(best, w.raycast(q.e, q.n, q.u, d[0], d[1], d[2], 50.f, nullptr));
        err.push_back(double(best));
    }
    std::sort(err.begin(), err.end());
    const double med = err.empty() ? 99 : err[err.size() / 2];
    const double within2 = err.empty() ? 0 : double(std::lower_bound(err.begin(), err.end(), 2.0) - err.begin()) / double(err.size());
    const double p90 = err.empty() ? 99 : err[err.size() * 9 / 10];
    std::printf("%d pairs, %zu points from %d frames at %.0f m: distance to the true surface: median %.2f m, p90 %.2f m, %.0f%% within 2 m\n",
                map.pairs(), pts.size(), frames, double(alt), med, p90, 100.0 * within2);
    if (!png.empty()) {
        const cv::Point3f& last = path.back();
        const kpm::View ov = kpm::lookAt(last.x - 70.0, last.y - 35.0, last.z + 35.0, last.x + 10.0, last.y, floorZ, 1280, 720, 70.f);
        std::vector<kpm::Path> paths{{path, cv::Scalar(30, 30, 30), 3, false}};
        std::vector<cv::Point3f> ahead{{last.x, last.y, last.z}, {last.x + 60.f, last.y + 20.f, last.z}};
        paths.push_back({ahead, cv::Scalar(40, 140, 40), 2, true});
        cv::imwrite(png + "_overview.png", kpm::render(pts, ov, paths));
        kpm::View fv;
        fv.e = last.x; fv.n = last.y; fv.u = last.z - 0.08;
        const geo::CamPose gp = geo::CamPose::fromAttitude(last.x, last.y, 1.f, 0.f, -2.f, 90.f);
        std::copy(gp.R, gp.R + 9, fv.R);
        fv.cam = cam.cam();
        cv::imwrite(png + "_fpv.png", kpm::render(pts, fv, {}));
        cv::imwrite(png + "_live.png", cam.grey());
        if (!map.lastDisparity().empty()) cv::imwrite(png + "_disparity.png", map.lastDisparity());
        std::printf("wrote %s_overview.png, _fpv.png, _live.png, _disparity.png\n", png.c_str());
    }
    const bool ok = pts.size() >= 20000 && med < 0.8 && within2 >= 0.75;
    std::printf("%s\n", ok ? "OK" : "FAIL");
    return ok ? 0 : 1;
}
