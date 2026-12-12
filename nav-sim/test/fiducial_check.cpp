// fiducial_check -- the dock's pad marker (navcore/fiducial.hpp), held to what
// precision landing needs from it, on frames of the dock scene (dock_world):
//
//   1. the drawn pad decodes as itself, at every rotation
//   2. descending onto the pad from 10 m to 0.8 m -- offsets, tilt, any
//      heading, any sun, the walls' shadows and the aircraft's own on the
//      pad: the pad's centre within 3 cm (or 1 % of the height) of where it
//      truly is, its north within 3 deg, on >= 95 % of frames below 8 m
//   3. the hand-over: the big marker from high up, the small one at the end
//   4. NOTHING on ground without a pad: no detection in 150 frames
#include <cmath>
#include <cstdio>
#include <random>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "dock_world.hpp"
#include "fiducial.hpp"
#include "geo_memory.hpp"

static int fails = 0;
#define CHECK(c)                                                                         \
    do {                                                                                 \
        if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } \
    } while (0)

static bool project(const geo::CamPose& p, const geo::Pinhole& c, double e, double n, double u0, cv::Point2f& out) {
    const double PE = e - p.e, PN = n - p.n, PU = u0 - p.agl;
    const float* R = p.R;
    const double x = R[0] * PE + R[3] * PN + R[6] * PU, y = R[1] * PE + R[4] * PN + R[7] * PU,
                 z = R[2] * PE + R[5] * PN + R[8] * PU;
    if (z <= 0.01) return false;
    out = cv::Point2f(float(c.fx * x / z + c.cx), float(c.fy * y / z + c.cy));
    return true;
}

int main(int argc, char** argv) {
    const fid::PadLayout pad = fid::defaultPad();
    // ---- 1 ------------------------------------------------------------------
    {
        const cv::Mat img = fid::drawPad(pad, 560);
        cv::Mat big(760, 760, CV_8U, cv::Scalar(200));
        img.copyTo(big(cv::Rect(100, 100, 560, 560)));
        for (int k = 0; k < 4; ++k) {
            cv::Mat r = big.clone();   // NOT `= big`: rotate() into a view of big rotates big
            if (k == 1) cv::rotate(big, r, cv::ROTATE_90_CLOCKWISE);
            if (k == 2) cv::rotate(big, r, cv::ROTATE_180);
            if (k == 3) cv::rotate(big, r, cv::ROTATE_90_COUNTERCLOCKWISE);
            const auto d = fid::detect(r, pad);
            const fid::PadFix f = fid::padFix(d, pad, 0.f);
            int ids = 0;
            for (const auto& x : d) ids |= 1 << x.id;
            std::printf("[drawn] rotated %3d: %zu markers (ids %s), centre (%.1f, %.1f), north %.1f deg\n", k * 90,
                        d.size(), ids == 3 ? "0+1" : ids == 1 ? "0" : ids == 2 ? "1" : "-", f.centre.x, f.centre.y,
                        f.padNorthDeg);
            CHECK(ids == 3);
            CHECK(f.ok && std::fabs(f.centre.x - 379.5f) < 1.5f && std::fabs(f.centre.y - 379.5f) < 1.5f);
            const float want = float(k * 90 > 180 ? k * 90 - 360 : k * 90);
            CHECK(std::fabs(std::remainder(f.padNorthDeg - want, 360.f)) < 1.f);
        }
        if (argc > 1) cv::imwrite(std::string(argv[1]) + "_pad.png", img);
    }

    // ---- 2, 3 -----------------------------------------------------------------
    const geo::Pinhole cam = geo::Pinhole::fromHfov(640, 480, 100.f);
    // PORTABLE DRAWS: mt19937 is specified to the bit, but
    // uniform_real_distribution is not -- MSVC and libstdc++ map the same
    // stream to different numbers, so Windows was testing other scenes than
    // Linux and its one failure could not be reproduced here.
    std::mt19937 rng(3);
    auto U = [](std::mt19937& g) { return double(g() >> 8) * (1.0 / 16777216.0); };
    int tried = 0, found = 0, bad = 0, low = 0, lowFound = 0, bigUsed = 0, smallUsed = 0, smallLow = 0, lowN = 0;
    double sumErr = 0, maxErr = 0, sumYaw = 0, maxYaw = 0;
    for (int k = 0; k < 160; ++k) {
        kdock::DockScene sc;
        sc.geom.yawDeg = float(U(rng) * 360);
        sc.sunElevDeg = float(20 + U(rng) * 50);
        sc.sunAzDeg = float(U(rng) * 360);
        sc.groundSeed = unsigned(k + 1);
        const double h = 0.8 + U(rng) * 9.2;
        const double a = U(rng) * 6.283, r = U(rng) * 0.3 * h;
        const float rollD = float(U(rng) * 16 - 8), pitchD = float(U(rng) * 16 - 8), yawD = float(U(rng) * 360);
        const geo::CamPose p = geo::CamPose::fromAttitude(r * std::cos(a), r * std::sin(a), float(h), rollD, pitchD,
                                                          yawD);
        cv::Point2f truth, nth;
        double bx = 0, by = 0.1;   // pad north, in the box frame -> world
        const double ya = sc.geom.yawDeg * 3.14159265358979 / 180;
        const double ne = std::cos(ya) * bx + std::sin(ya) * by, nn = -std::sin(ya) * bx + std::cos(ya) * by;
        if (!project(p, cam, 0, 0, 0, truth) || !project(p, cam, ne, nn, 0, nth)) continue;
        if (truth.x < 0.15f * cam.w || truth.x > 0.85f * cam.w || truth.y < 0.15f * cam.h || truth.y > 0.85f * cam.h)
            continue;   // the pad's centre well inside the frame
        ++tried;
        const cv::Mat f = sc.render(cam, p, unsigned(k + 7));
        const auto dets = fid::detect(f, pad);
        const fid::PadFix fx = fid::padFix(dets, pad, cam.fx);
        const bool lowH = h < 8.0;
        if (lowH) ++low;
        if (h < 1.6) ++lowN;
        if (!fx.ok) {
            std::printf("  miss k=%d h=%.1f off %.2f m, pad at (%.0f, %.0f) px, sun %.0f/%.0f, %zu markers\n", k, h, r,
                        truth.x, truth.y, sc.sunElevDeg, sc.sunAzDeg, dets.size());
            if (argc > 1 && lowH) cv::imwrite(std::string(argv[1]) + "_miss" + std::to_string(k) + ".png", f);
            continue;
        }
        ++found;
        if (lowH) ++lowFound;
        (fx.id == 0 ? bigUsed : smallUsed)++;
        if (h < 1.6 && fx.id == 1) ++smallLow;
        const double err = cv::norm(fx.centre - truth);
        const double trueNorth = std::atan2(nth.x - truth.x, -(nth.y - truth.y)) * 180 / 3.14159265358979;
        const double yawErr = std::fabs(std::remainder(fx.padNorthDeg - trueNorth, 360.0));
        sumErr += err; maxErr = std::max(maxErr, err);
        sumYaw += yawErr; maxYaw = std::max(maxYaw, yawErr);
        // WHAT LANDING NEEDS: the centre within 3 cm (or 1 % of the height) ON
        // THE PAD; the north within 3 deg when the marker is big in the frame
        // (8 deg when it is 4 px a cell from 10 m up).
        const double errM = err / cam.fx * h;
        if (errM > std::max(0.03, 0.01 * h) || yawErr > (fx.sidePx > 60.f ? 3.0 : 8.0)) {
            ++bad;
            std::printf("  scene k=%d: box %.2f deg, sun %.2f/%.2f, ground %u; camera e %.3f n %.3f h %.3f, "
                        "roll %.2f pitch %.2f yaw %.2f\n", k, sc.geom.yawDeg, sc.sunElevDeg, sc.sunAzDeg,
                        sc.groundSeed, p.e, p.n, h, rollD, pitchD, yawD);
            std::printf("  BAD k=%d h=%.1f marker %d (%.0f px): centre %.1f px (%.1f cm) off, north %.1f deg off\n", k, h,
                        fx.id, fx.sidePx, err, 100 * errM, yawErr);
        }
        if (argc > 1 && (k == 5 || k == 40))
            cv::imwrite(std::string(argv[1]) + "_view" + std::to_string(k) + ".png", f);
    }
    std::printf("[descent] %d frames: found %d (below 8 m: %d/%d), big %d / small %d; centre %.2f px mean, %.2f worst; "
                "north %.2f deg mean, %.2f worst; %d bad\n",
                tried, found, lowFound, low, bigUsed, smallUsed, sumErr / std::max(1, found), maxErr,
                sumYaw / std::max(1, found), maxYaw, bad);
    std::printf("[hand-over] below 1.6 m: %d of %d frames read the small marker\n", smallLow, lowN);
    CHECK(bad == 0);
    CHECK(low > 0 && lowFound >= int(0.95 * low));
    CHECK(smallLow >= 1);

    // ---- 4 --------------------------------------------------------------------
    int falsePos = 0;
    for (int k = 0; k < 150; ++k) {
        kdock::DockScene sc;
        sc.groundSeed = unsigned(1000 + k);
        sc.sunAzDeg = float(U(rng) * 360);
        const double h = 1 + U(rng) * 15;
        const geo::CamPose p = geo::CamPose::fromAttitude(60 + U(rng) * 200, 60 + U(rng) * 200, float(h), 0, 0,
                                                          float(U(rng) * 360));
        if (!fid::detect(sc.render(cam, p, unsigned(k)), pad).empty()) ++falsePos;
    }
    std::printf("[ground only] %d of 150 frames with a detection\n", falsePos);
    CHECK(falsePos == 0);

    std::printf(fails ? "fiducial_check: %d FAILED\n" : "fiducial_check: all passed\n", fails);
    return fails ? 1 : 0;
}
