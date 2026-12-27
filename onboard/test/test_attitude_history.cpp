// The attitude a depth frame is mapped with must be the attitude AT ITS OWN
// TIME (navcore/attitude_history.hpp). Two parts:
//
//   1. the interpolation: exact for a constant rate, the short way round
//      359 -> 0, never an extrapolation;
//   2. what it is for: a camera spinning in place at 90 deg/s in a walled
//      room, each depth frame delivered with motion samples running 30 ms
//      past its exposure (the frameset is assembled on delivery). Mapped with
//      the newest sample's attitude -- what the live source did -- the walls
//      smear; mapped with the attitude at the frame's time they do not.
#include "attitude_history.hpp"
#include "depth_camera.hpp"
#include "voxel_map.hpp"
#include "voxel_world.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static float wrap180(float d) { while (d > 180.f) d -= 360.f; while (d < -180.f) d += 360.f; return d; }
static float wrap360(float d) { while (d >= 360.f) d -= 360.f; while (d < 0.f) d += 360.f; return d; }

// Mean distance from each OCCUPIED map cell to the nearest true solid voxel,
// and the fraction further than `tol`.
static void smear(const sim::VoxelMap& m, const sim::VoxelWorld& w, float tol, double& mean, double& frac, long& n) {
    const sim::VoxelMapParams& p = m.params();
    double sum = 0; long far = 0; n = 0;
    for (int z = 0; z < p.nz; ++z)
        for (int y = 0; y < p.ny; ++y)
            for (int x = 0; x < p.nx; ++x) {
                if (!(m.logAt(x, y, z) > p.occThresh)) continue;
                float cx, cy, cz;
                m.cellCentre(x, y, z, cx, cy, cz);
                int wx, wy, wz;
                w.worldToCell(cx, cy, cz, wx, wy, wz);
                float best = 9.f;
                for (int dz = -4; dz <= 4; ++dz)
                    for (int dy = -4; dy <= 4; ++dy)
                        for (int dx = -4; dx <= 4; ++dx) {
                            if (!w.solid(wx + dx, wy + dy, wz + dz)) continue;
                            const float c = w.cell();
                            const float sx = w.ox() + (wx + dx + 0.5f) * c, sy = w.oy() + (wy + dy + 0.5f) * c,
                                        sz = w.oz() + (wz + dz + 0.5f) * c;
                            best = std::min(best, std::sqrt((sx - cx) * (sx - cx) + (sy - cy) * (sy - cy) +
                                                            (sz - cz) * (sz - cz)));
                        }
                sum += best;
                far += best > tol;
                ++n;
            }
    mean = n ? sum / n : 0;
    frac = n ? double(far) / n : 0;
}

int main() {
    std::printf("interpolation\n");
    {
        sim::AttitudeHistory h;
        float r, p, y;
        CHECK(h.at(10, r, p, y) == sim::AttitudeHistory::EMPTY);
        // 200 Hz, yaw from 350 deg at 90 deg/s: crosses 360 after 111 ms.
        for (int i = 0; i <= 100; ++i) {
            const double t = i * 5.0;
            h.push(t, 1.f + 0.01f * float(t), -2.f, wrap360(350.f + 0.09f * float(t)));
        }
        float worst = 0;
        for (double t = 0.5; t < 499; t += 3.7) {
            CHECK(h.at(t, r, p, y) == sim::AttitudeHistory::INTERPOLATED);
            worst = std::max(worst, std::fabs(wrap180(y - (350.f + 0.09f * float(t)))));
            worst = std::max(worst, std::fabs(r - (1.f + 0.01f * float(t))));
        }
        std::printf("  worst error over 0.5 s at 90 deg/s: %.5f deg\n", worst);
        CHECK(worst < 1e-3f);
        CHECK(h.at(108.0, r, p, y) == sim::AttitudeHistory::INTERPOLATED && std::fabs(wrap180(y - 359.72f)) < 1e-3f);
        CHECK(h.at(115.0, r, p, y) == sim::AttitudeHistory::INTERPOLATED && std::fabs(wrap180(y - 0.35f)) < 1e-3f);
        // Never extrapolated: a later frame gets the newest sample.
        CHECK(h.at(600.0, r, p, y) == sim::AttitudeHistory::HELD_NEWEST && std::fabs(wrap180(y - wrap360(350.f + 45.f))) < 1e-3f);
        // Out of order is dropped.
        h.push(250.0, 0, 0, 0);
        CHECK(h.at(250.0, r, p, y) == sim::AttitudeHistory::INTERPOLATED && std::fabs(p + 2.f) < 1e-4f);
    }

    std::printf("a camera spinning at 90 deg/s, delivered 30 ms after exposure\n");
    {
        // A 12 m room, 3 m high, walls and floor, and two pillars.
        sim::VoxelWorld w;
        const float wc = 0.1f;
        const int n = int(12.f / wc), nz = int(3.f / wc);
        w.init(wc, 0.f, 0.f, 0.f, n, n, nz);
        auto solidBox = [&](float x0, float y0, float x1, float y1) {
            for (int z = 0; z < nz; ++z)
                for (int y = int(y0 / wc); y < int(y1 / wc); ++y)
                    for (int x = int(x0 / wc); x < int(x1 / wc); ++x) { w.set(x, y, z); w.setTex(x, y, z, 0.5f); }
        };
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x) { w.set(x, y, 0); w.setTex(x, y, 0, 0.5f); }
        solidBox(0, 0, 12, 0.3f); solidBox(0, 11.7f, 12, 12); solidBox(0, 0, 0.3f, 12); solidBox(11.7f, 0, 12, 12);
        solidBox(8.f, 7.f, 8.6f, 7.6f); solidBox(3.f, 4.f, 3.6f, 4.6f);

        sim::CamParams cp;
        cp.width = 320; cp.height = 240; cp.hfovDeg = 70.f;
        const sim::DepthCamera cam(cp);
        const double rate = 90.0, deliverMs = 30.0, fps = 30.0, imuHz = 200.0;

        double meanA = 0, meanB = 0, fracA = 0, fracB = 0;
        for (int arm = 0; arm < 2; ++arm) {
            sim::VoxelMapParams mp;
            mp.cell = 0.1f; mp.nx = 140; mp.ny = 140; mp.nz = 40; mp.maxIntegM = 9.f;
            sim::VoxelMap m;
            m.init(mp, 6.f, 6.f, 1.5f);
            sim::AttitudeHistory h;
            double imuT = 0;
            int heldNewest = 0;
            for (int f = 0; f < int(fps * 4.0); ++f) {          // one full turn
                const double tf = 1000.0 * f / fps;             // exposure
                const double td = tf + deliverMs;               // delivery
                for (; imuT <= td; imuT += 1000.0 / imuHz)       // samples up to delivery
                    h.push(imuT, 0.f, 0.f, float(wrap360(float(rate * imuT / 1000.0))));
                sim::CamPose truth;
                truth.e = 6.f; truth.n = 6.f; truth.u = 1.5f;
                truth.yawDeg = float(wrap360(float(rate * tf / 1000.0)));
                const cv::Mat d = cam.renderTruth(w, truth);
                sim::CamPose used = truth;
                float r, p, y;
                if (arm == 0) {                                 // the newest sample: what it did
                    h.at(1e18, r, p, y);
                    used.yawDeg = y;
                } else {
                    const sim::AttitudeHistory::Result res = h.at(tf, r, p, y);   // the frame's own time
                    used.yawDeg = y;
                    if (res == sim::AttitudeHistory::HELD_NEWEST) ++heldNewest;
                }
                m.integrate(d, cam, used);
            }
            double mean, frac;
            long cells;
            smear(m, w, 0.15f, mean, frac, cells);
            std::printf("  %-26s %6ld occupied cells, mean %.3f m from a true surface, %.1f%% beyond 0.15 m\n",
                        arm == 0 ? "newest sample (before):" : "at the frame's time:", cells, mean, 100 * frac);
            (arm == 0 ? meanA : meanB) = mean;
            (arm == 0 ? fracA : fracB) = frac;
            if (arm == 1) CHECK(heldNewest == 0);
        }
        CHECK(meanB < 0.6 * meanA);
        CHECK(fracB < 0.5 * fracA);
        CHECK(meanB < 0.08);
    }

    if (fails) { std::printf("test_attitude_history: %d failure(s)\n", fails); return 1; }
    std::printf("test_attitude_history: all passed\n");
    return 0;
}
