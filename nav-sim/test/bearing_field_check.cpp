// The bearing field's three subtle behaviours, pinned.
//
// This is new code carrying the whole far field, and every one of these was a
// bug I wrote and then found by looking at a picture. A picture is not a test.
//
//   g++ -O2 -std=c++17 -I. test/bearing_field_check.cpp bearing_field.cpp \
//       depth_camera.cpp voxel_world.cpp -I/usr/include/opencv4 \
//       -lopencv_core -lopencv_imgproc -o /tmp/bf && /tmp/bf

#include <cmath>
#include <cstdio>
#include <string>

#include "bearing_field.hpp"
#include "depth_camera.hpp"

using namespace sim;

static int fails = 0;
static void check(bool ok, const char* what, const std::string& d = "") {
    std::printf("  %-62s %s%s%s\n", what, ok ? "ok" : "FAIL",
                d.empty() ? "" : "  ", d.c_str());
    if (!ok) ++fails;
}

int main() {
    std::printf("bearing field\n");

    CamParams cp;
    cp.width = 424; cp.height = 240;
    cp.hfovDeg = 87.f; cp.baselineM = 0.05f;
    DepthCamera cam(cp);
    CamPose pose;                       // origin, level, facing North

    auto flat = [&](float r) { return cv::Mat(cp.height, cp.width, CV_32F,
                                              cv::Scalar(r)); };

    // --- confirmation: one frame is not enough --------------------------
    // The voxel map needs several hits to cross occThresh, and that is most of
    // why it does not speckle. A field that believes the first frame has no
    // such filter, and the pane filled with single-bin outliers until it did.
    {
        BearingField bf; BearingFieldParams p; bf.init(p);
        bf.update(flat(6.f), cam, pose);
        check(bf.rangeAt(0.f, 0.f) < 0.f,
              "a surface seen ONCE is not yet reported");
        bf.update(flat(6.f), cam, pose);
        const float r = bf.rangeAt(0.f, 0.f);
        check(r > 5.5f && r < 6.5f, "and is reported once it agrees with itself",
              std::to_string(r) + " m");
    }

    // --- the running-minimum trap ---------------------------------------
    // Minimum-of-N is biased low and the bias GROWS with N, so a bin that keeps
    // a running minimum creeps toward the nearest outlier it has ever seen and
    // never recovers. Within a frame take the nearest; across frames REPLACE.
    {
        BearingField bf; BearingFieldParams p; bf.init(p);
        for (int i = 0; i < 4; ++i) bf.update(flat(8.f), cam, pose);
        // One frame of a much nearer surface, then the truth returns.
        bf.update(flat(2.f), cam, pose);
        for (int i = 0; i < 4; ++i) bf.update(flat(8.f), cam, pose);
        const float r = bf.rangeAt(0.f, 0.f);
        check(r > 7.f, "a one-frame near outlier does not capture the bin for ever",
              std::to_string(r) + " m, expected ~8");
    }

    // --- the sample floor ------------------------------------------------
    // A single stereo outlier IS the nearest sample in its bin by construction,
    // so a bare minimum is maximally sensitive to the one thing this sensor
    // produces most.
    {
        BearingField bf; BearingFieldParams p; p.minSamples = 4; bf.init(p);
        cv::Mat d(cp.height, cp.width, CV_32F, cv::Scalar(-1.f));
        d.at<float>(cp.height / 2, cp.width / 2) = 5.f;      // exactly one pixel
        for (int i = 0; i < 6; ++i) bf.update(d, cam, pose);
        check(bf.rangeAt(0.f, 0.f) < 0.f,
              "one lone pixel never becomes a surface");
        // Enough pixels in the same bin, and it does.
        for (int v = cp.height/2 - 3; v <= cp.height/2 + 3; ++v)
            for (int u = cp.width/2 - 3; u <= cp.width/2 + 3; ++u)
                d.at<float>(v, u) = 5.f;
        for (int i = 0; i < 6; ++i) bf.update(d, cam, pose);
        const float r = bf.rangeAt(0.f, 0.f);
        check(r > 4.5f && r < 5.5f, "a patch of them does", std::to_string(r) + " m");
    }

    // --- empty sky must not become a ceiling ------------------------------
    // A bin backed by four good pixels out of four hundred looking that way
    // passes a count test and is exactly what sky is: thousands of no-returns
    // and a handful of spurious matches on cloud edge or sensor noise. The bin
    // then claims a surface and holds it, and the pane grows a roof that is not
    // there. The fill fraction is the denominator that tells them apart.
    {
        BearingField bf; BearingFieldParams p; bf.init(p);
        cv::Mat sky(cp.height, cp.width, CV_32F, cv::Scalar(-1.f));
        // Scattered noise matches: every 9th pixel, at a plausible far range.
        for (int v = 0; v < cp.height; v += 3)
            for (int u = 0; u < cp.width; u += 3) sky.at<float>(v, u) = 18.f;
        for (int i = 0; i < 6; ++i) bf.update(sky, cam, pose);
        int live = 0, tot = 0; bf.occupancy(live, tot);
        check(bf.rangeAt(0.f, 0.f) < 0.f && live == 0,
              "a sparse scatter of far matches is sky, not a surface",
              std::to_string(live) + " live bins");
        // The same scene once it is genuinely filled in.
        cv::Mat solid(cp.height, cp.width, CV_32F, cv::Scalar(18.f));
        for (int i = 0; i < 6; ++i) bf.update(solid, cam, pose);
        bf.occupancy(live, tot);
        check(bf.rangeAt(0.f, 0.f) > 0.f && live > 100,
              "and a filled one is", std::to_string(live) + " live bins");
    }

    // --- support: solid surface against silhouette edge --------------------
    // The fill fraction was a gate and the value was thrown away. It is the
    // more interesting half: a bin at 0.9 is a wall, one at 0.3 is an edge or
    // foliage. That boundary is the outline of found depth, and it is measured
    // rather than drawn.
    {
        BearingField bf; BearingFieldParams p; bf.init(p);
        // Left half a solid wall, right half empty -- a vertical silhouette.
        cv::Mat d(cp.height, cp.width, CV_32F, cv::Scalar(-1.f));
        for (int v = 0; v < cp.height; ++v)
            for (int u = 0; u < cp.width / 2; ++u) d.at<float>(v, u) = 9.f;
        for (int i = 0; i < 4; ++i) bf.update(d, cam, pose);
        // A bearing well inside the wall, and one well outside it. The wall
        // occupies negative azimuth here because column 0 is to the LEFT.
        const float inWall = bf.supportAt(-30.f, 0.f);
        const float inSky  = bf.supportAt(30.f, 0.f);
        check(inWall > 0.9f, "a bearing inside a solid wall has full support",
              std::to_string(inWall));
        check(inSky < 0.f, "and one in the empty half reports nothing",
              std::to_string(inSky));
        int solid = 0, partial = 0, none = 0;
        bf.supportHistogram(solid, partial, none);
        check(solid > 100 && partial >= 0,
              "the histogram separates solid from partial",
              std::to_string(solid) + " solid, " + std::to_string(partial) +
              " partial");
    }

    // --- neighbour consensus: a hole in a surface is not an edge ----------
    // "It is always depth segments, even if vague." A bin that failed the fill
    // test while its neighbours agree on a range is the matcher losing the
    // interior of something whose rim it resolved. Safe HERE and nowhere else,
    // because this layer scores a bearing and cannot grant permission.
    {
        BearingField bf; BearingFieldParams p; bf.init(p);
        // A wall with a textureless patch punched out of the middle of it.
        cv::Mat d(cp.height, cp.width, CV_32F, cv::Scalar(7.f));
        const int cx = cp.width / 2, cy = cp.height / 2;
        for (int v = cy - 6; v <= cy + 6; ++v)
            for (int u = cx - 6; u <= cx + 6; ++u) d.at<float>(v, u) = -1.f;
        for (int i = 0; i < 4; ++i) bf.update(d, cam, pose);
        const float r = bf.rangeAt(0.f, 0.f);
        const float sup = bf.supportAt(0.f, 0.f);
        check(r > 6.f && r < 8.f, "a hole surrounded by agreeing neighbours is filled",
              std::to_string(r) + " m");
        check(sup >= 0.f && sup < 0.5f,
              "and carries reduced support, so it renders as inferred",
              std::to_string(sup));
        // A genuine gap must survive: nothing either side to vouch for it.
        BearingField bf2; BearingFieldParams p2; bf2.init(p2);
        cv::Mat e(cp.height, cp.width, CV_32F, cv::Scalar(-1.f));
        for (int v = 0; v < cp.height; ++v)
            for (int u = 0; u < 40; ++u) e.at<float>(v, u) = 7.f;
        for (int i = 0; i < 4; ++i) bf2.update(e, cam, pose);
        check(bf2.rangeAt(20.f, 0.f) < 0.f,
              "a real gap is not filled in from one side");
    }

    // --- yaw is an exact index shift -------------------------------------
    // The whole per-frame cost collapses to a table lookup because a rotation
    // about the vertical is a rotation of the azimuth index. If that is wrong
    // the field smears every time the aircraft turns, and it would look like
    // sensor noise rather than like a bug.
    {
        BearingField bf; BearingFieldParams p; bf.init(p);
        CamPose east; east.yawDeg = 90.f;
        for (int i = 0; i < 3; ++i) bf.update(flat(7.f), cam, east);
        const float ahead = bf.rangeAt(90.f, 0.f);   // world bearing 90 = East
        const float behind = bf.rangeAt(270.f, 0.f);
        check(ahead > 6.5f && ahead < 7.5f,
              "yawed 90 deg, the surface lands at world bearing 90",
              std::to_string(ahead) + " m");
        check(behind < 0.f, "and nothing appears behind the aircraft");
    }

    // --- forgetting -------------------------------------------------------
    // A bearing bin cannot be carved -- there is no "I looked through it" -- so
    // the only way it releases a stale obstacle is by expiring. Without that it
    // would remember a tree for ever after flying past it.
    {
        BearingField bf; BearingFieldParams p; p.forgetFrames = 5; bf.init(p);
        for (int i = 0; i < 3; ++i) bf.update(flat(6.f), cam, pose);
        check(bf.rangeAt(0.f, 0.f) > 0.f, "a seen surface is held");
        cv::Mat empty(cp.height, cp.width, CV_32F, cv::Scalar(-1.f));
        for (int i = 0; i < 8; ++i) bf.update(empty, cam, pose);
        check(bf.rangeAt(0.f, 0.f) < 0.f, "and released once it expires");
    }

    // --- OBSTACLE_DISTANCE shape -----------------------------------------
    // ArduPilot wants distances by bearing, clockwise from the nose. Getting
    // the origin or the direction wrong would steer its avoidance layer into
    // the obstacle rather than away, which is worse than not sending it.
    {
        BearingField bf; BearingFieldParams p; bf.init(p);
        // A surface ahead only: a narrow band of columns about the centre.
        cv::Mat d(cp.height, cp.width, CV_32F, cv::Scalar(-1.f));
        for (int v = 0; v < cp.height; ++v)
            for (int u = cp.width/2 - 12; u <= cp.width/2 + 12; ++u)
                d.at<float>(v, u) = 4.f;
        for (int i = 0; i < 3; ++i) bf.update(d, cam, pose);
        const std::vector<float> od = bf.obstacleDistance(0.f, 72);
        check(od.size() == 72, "72 bins");
        check(od[0] > 3.5f && od[0] < 4.5f,
              "bin 0 is straight ahead and reads the surface",
              std::to_string(od[0]) + " m");
        check(od[36] < 0.f, "bin 36 is astern and knows nothing",
              std::to_string(od[36]));
    }

    // --- the pixel table is EXACT ------------------------------------------
    // It is built from a polynomial angle now, falling back to atan2 and asin
    // near a bin's edge. Every entry, against those two for every pixel.
    {
        CamParams big;
        big.width = 848; big.height = 480; big.hfovDeg = 87.f; big.baselineM = 0.05f;
        const DepthCamera c2(big);
        const cv::Mat d(big.height, big.width, CV_32F, cv::Scalar(5.f));
        BearingFieldParams p;
        const float PI = 3.14159265358979f;
        long wrong = 0, inside = 0;
        const float tilts[][2] = {{0, 0}, {0.37f, -0.21f}, {-0.4f, 0.4f}, {12.3f, 3.1f}, {-10, 0}, {31, -44}, {-60, 25}, {80, 170}};
        for (const auto& t : tilts) {
            BearingField bf; bf.init(p);
            CamPose q; q.pitchDeg = t[0]; q.rollDeg = t[1];
            bf.update(d, c2, q);
            const float cr = std::cos(t[1] * PI / 180.f), sr = std::sin(t[1] * PI / 180.f);
            const float cp2 = std::cos(t[0] * PI / 180.f), sp = std::sin(t[0] * PI / 180.f);
            for (int v = 0; v < big.height; ++v)
                for (int u = 0; u < big.width; ++u) {
                    const float ry0 = (float(v) - c2.ppy()) / c2.fy(), rx = (float(u) - c2.ppx()) / c2.fpx();
                    const float x1 = rx * cr - ry0 * sr, y1 = rx * sr + ry0 * cr;
                    const float y2 = y1 * cp2 - sp, z2 = y1 * sp + cp2;
                    const float dz = -y2, L = std::sqrt(x1 * x1 + z2 * z2 + dz * dz);
                    const float el = std::asin(std::max(-1.f, std::min(1.f, dz / L))) * 180.f / PI;
                    int row = -1, az = 0;
                    if (el >= p.elMinDeg && el < p.elMaxDeg) {
                        row = int((el - p.elMinDeg) / (p.elMaxDeg - p.elMinDeg) * p.nEl) * p.nAz;
                        float a = std::fmod(std::atan2(x1, z2) * 180.f / PI, 360.f);
                        if (a < 0.f) a += 360.f;
                        az = std::min(p.nAz - 1, int(a / 360.f * p.nAz));
                        ++inside;
                    }
                    const size_t i = size_t(v) * big.width + u;
                    wrong += bf.tableRow()[i] != row || bf.tableAz()[i] != az;
                }
        }
        check(wrong == 0 && inside > 1000000, "the pixel table is exact, entry by entry",
              std::to_string(wrong) + " wrong of 8 x 407040, " + std::to_string(inside) + " in the field");
    }

    std::printf(fails ? "FAILED (%d failures)\n" : "all checks passed (%d failures)\n",
                fails);
    return fails ? 1 : 0;
}
