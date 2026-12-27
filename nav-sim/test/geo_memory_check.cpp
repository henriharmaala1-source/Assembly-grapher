// geo_memory_check -- navcore's ground-appearance localiser, held to what its
// header claims (navcore/geo_memory.hpp):
//
//   1. the camera model: straight down, nose north, is the default pose
//   2. ORTHORECTIFY: a frame rendered from a raster, put back on the ground,
//      is that raster where the pose says (tilted and turned too)
//   3. SATELLITE: frames from anywhere in a 1 km raster, the prior up to 40 m
//      off, the heading up to 3 degrees off -> fixes within 2 m, and NO fix
//      more than 5 m wrong
//   4. AMBIGUITY: a ground of identical repeating tiles gives no fix, never a
//      wrong one
//   5. LEARNED: an empty memory taught by frames along a track localises a
//      later frame on that track; teaching the same frame again adds nothing
//   6. save / load gives the same answers
//   7. FUSION: a fix far outside the gate is refused while the estimate is
//      tight, and two agreeing fixes re-acquire after a long blind stretch
#include <cmath>
#include <cstdio>
#include <random>

#include <opencv2/imgproc.hpp>

#include "geo_memory.hpp"

static int fails = 0;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } \
    } while (0)

// A ground of random shapes at several scales: fields, buildings, blobs.
static cv::Mat shapes(int px, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> U(0, 1);
    cv::Mat g(px, px, CV_32F, cv::Scalar(0.5));
    for (int s = 0; s < 4; ++s) {
        const int n = 60 << (2 * s);
        const float size = float(px) / float(8 << (2 * s) / 2 + 8 * (s + 1));
        for (int i = 0; i < n; ++i) {
            const cv::Point c(int(U(rng) * px), int(U(rng) * px));
            const float v = 0.15f + 0.7f * U(rng);
            const cv::Size ax(std::max(1, int(size * (0.3f + U(rng)))), std::max(1, int(size * (0.3f + U(rng)))));
            if (U(rng) < 0.5f)
                cv::ellipse(g, c, ax, U(rng) * 180.0, 0, 360, cv::Scalar(v), -1);
            else
                cv::rectangle(g, cv::Rect(c.x, c.y, ax.width, ax.height), cv::Scalar(v), -1);
        }
    }
    cv::Mat n(px, px, CV_32F);
    cv::randn(n, 0, 0.03);
    g += n;
    cv::GaussianBlur(g, g, cv::Size(0, 0), 0.8);
    return g;
}

// What a downward camera at `pose` sees of a raster (pixel (0,0) centre at
// (e0, n0), `gsd` metres): every pixel's ray onto the flat ground.
static cv::Mat render(const cv::Mat& ras, double e0, double n0, double gsd, const geo::Pinhole& c,
                      const geo::CamPose& p, float noise, unsigned seed) {
    cv::Mat mx(c.h, c.w, CV_32F), my(c.h, c.w, CV_32F);
    for (int v = 0; v < c.h; ++v)
        for (int u = 0; u < c.w; ++u) {
            const double x = (u - c.cx) / c.fx, y = (v - c.cy) / c.fy;
            const double dE = p.R[0] * x + p.R[1] * y + p.R[2], dN = p.R[3] * x + p.R[4] * y + p.R[5],
                         dU = p.R[6] * x + p.R[7] * y + p.R[8];
            float X = -1, Y = -1;
            if (dU < -1e-3) {
                const double t = p.agl / -dU;
                X = float((p.e + t * dE - e0) / gsd);
                Y = float((n0 - (p.n + t * dN)) / gsd);
            }
            mx.at<float>(v, u) = X;
            my.at<float>(v, u) = Y;
        }
    cv::Mat f;
    cv::remap(ras, f, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0.5));
    cv::Mat nz(f.size(), CV_32F);
    cv::theRNG().state = seed;
    cv::randn(nz, 0, noise);
    f += nz;
    cv::Mat out;
    f.convertTo(out, CV_8U, 255.0);
    return out;
}

// The same camera turned `deg` clockwise (seen from above) about the vertical.
static geo::CamPose turned(const geo::CamPose& p, float deg) {
    const float c = std::cos(deg * 3.14159265f / 180.f), s = std::sin(deg * 3.14159265f / 180.f);
    const float Rz[9] = {c, s, 0, -s, c, 0, 0, 0, 1};
    geo::CamPose q = p;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            float t = 0;
            for (int m = 0; m < 3; ++m) t += Rz[i * 3 + m] * p.R[m * 3 + j];
            q.R[i * 3 + j] = t;
        }
    return q;
}

int main() {
    using namespace geo;
    // ---- 1. camera model ---------------------------------------------------
    {
        const CamPose a;
        const CamPose b = CamPose::fromAttitude(0, 0, 50, 0, 0, 0);
        for (int i = 0; i < 9; ++i) CHECK(std::fabs(a.R[i] - b.R[i]) < 1e-6f);
        // Nose east: image right (camera x) points south.
        const CamPose c = CamPose::fromAttitude(0, 0, 50, 0, 0, 90);
        CHECK(std::fabs(c.R[0] - 0.f) < 1e-6f && std::fabs(c.R[3] + 1.f) < 1e-6f);
        CHECK(levelFor(0.13f) == 2 && std::fabs(levelGsd(3) - 0.5f) < 1e-6f);
    }

    const int PX = 2048;
    const double GSD = 0.5, E0 = 1000.0, N0 = 2000.0;   // pixel (0,0) centre
    const cv::Mat sat = shapes(PX, 11);
    const Pinhole cam = Pinhole::fromHfov(400, 300, 80.f);

    // ---- 2. orthorectify ---------------------------------------------------
    {
        const CamPose p = CamPose::fromAttitude(E0 + 500, N0 - 600, 60, 4, -3, 30);
        const cv::Mat f = render(sat, E0, N0, GSD, cam, p, 0.f, 1);
        const GroundPatch g = orthorectify(f, cam, p, 3);
        CHECK(g.ok() && std::fabs(g.gsd - 0.5f) < 1e-6f);
        double err = 0;
        int n = 0;
        for (int i = 0; i < g.img.rows; i += 3)
            for (int j = 0; j < g.img.cols; j += 3) {
                if (!g.valid.at<uint8_t>(i, j)) continue;
                const double e = g.e0 + j * g.gsd, nn = g.n0 - i * g.gsd;
                const int sx = int(std::lround((e - E0) / GSD)), sy = int(std::lround((N0 - nn) / GSD));
                if (sx < 0 || sy < 0 || sx >= PX || sy >= PX) continue;
                err += std::fabs(g.img.at<float>(i, j) - sat.at<float>(sy, sx));
                ++n;
            }
        std::printf("[ortho] %d px compared, mean |diff| %.3f\n", n, err / std::max(1, n));
        CHECK(n > 2000 && err / n < 0.06);
    }

    // ---- 3. satellite memory, frames from anywhere --------------------------
    Memory mem;
    mem.setOrigin(E0, N0);
    {
        cv::Mat s1;
        cv::resize(sat, s1, cv::Size(PX / 2, PX / 2), 0, 0, cv::INTER_AREA);
        mem.addSatellite(fromRaster(sat, E0, N0, 3), 1);
        mem.addSatellite(fromRaster(s1, E0 + 0.25, N0 - 0.25, 4), 1);
        std::printf("[memory] %zu entries (level 3: %zu, level 4: %zu)\n", mem.size(),
                    mem.size(3, Source::SATELLITE), mem.size(4, Source::SATELLITE));
    }
    std::mt19937 rng(5);
    std::uniform_real_distribution<double> U(0, 1);
    int ok = 0, wrong = 0, tried = 0;
    double errSum = 0;
    LocaliseParams lp;
    for (int k = 0; k < 40; ++k) {
        const double e = E0 + 150 + U(rng) * (PX * GSD - 300), n = N0 - 150 - U(rng) * (PX * GSD - 300);
        const float agl = float(50 + U(rng) * 40);
        const float yaw = float(U(rng) * 360);
        const CamPose truth = CamPose::fromAttitude(e, n, agl, float(U(rng) * 6 - 3), float(U(rng) * 6 - 3), yaw);
        const cv::Mat f = render(sat, E0, N0, GSD, cam, truth, 0.02f, unsigned(k + 1));
        // The prior: up to 40 m off, heading up to 3 degrees off. Roll and
        // pitch come from the IMU, so the tilt is the true one.
        const double a = U(rng) * 6.283, r = U(rng) * 40;
        CamPose pr = turned(truth, float(U(rng) * 6 - 3));
        pr.e = e + r * std::cos(a);
        pr.n = n + r * std::sin(a);
        ++tried;
        const Fix fx = localise(f, cam, pr, 60.0, mem, lp);
        if (!fx.ok) { std::printf("  frame %2d: no fix (%s)\n", k, fx.why.c_str()); continue; }
        const double err = std::hypot(fx.e - e, fx.n - n);
        if (err > 5) {
            ++wrong;
            std::printf("  frame %2d: WRONG by %.1f m (inl %d ratio %.2f lvl %d)\n", k, err, fx.inliers,
                        fx.peakRatio, fx.level);
        } else {
            ++ok;
            errSum += err;
        }
    }
    std::printf("[satellite] %d/%d fixed, mean error %.2f m, %d wrong\n", ok, tried, errSum / std::max(1, ok), wrong);
    // 38/40 before the slide test and the half-stride inliers; those cost a
    // few fixes here and removed the wrong ones on real-looking ground.
    CHECK(ok >= 30);
    CHECK(wrong == 0);
    CHECK(ok == 0 || errSum / ok < 2.0);

    // ---- 4. ambiguity: identical tiles ----------------------------------------
    {
        const cv::Mat tile = shapes(64, 3);   // 32 m tiles at 0.5 m
        cv::Mat rep(PX, PX, CV_32F);
        for (int y = 0; y < PX; y += 64)
            for (int x = 0; x < PX; x += 64) tile.copyTo(rep(cv::Rect(x, y, 64, 64)));
        Memory m2;
        m2.setOrigin(E0, N0);
        m2.addSatellite(fromRaster(rep, E0, N0, 3), 1);
        int fixedWrong = 0, fixed = 0;
        for (int k = 0; k < 10; ++k) {
            const double e = E0 + 200 + U(rng) * 500, n = N0 - 200 - U(rng) * 500;
            const CamPose t = CamPose::fromAttitude(e, n, 60, 0, 0, 0);
            const cv::Mat f = render(rep, E0, N0, GSD, cam, t, 0.02f, unsigned(100 + k));
            CamPose pr = t;
            pr.e += 30;
            const Fix fx = localise(f, cam, pr, 60.0, m2, lp);
            if (fx.ok) {
                ++fixed;
                if (std::hypot(fx.e - e, fx.n - n) > 5) ++fixedWrong;
            }
        }
        std::printf("[repeating] %d fixes of 10, %d wrong\n", fixed, fixedWrong);
        CHECK(fixedWrong == 0);
    }

    // ---- 5. learned on the fly ------------------------------------------------
    {
        Memory m3;
        m3.setOrigin(E0, N0);
        // Teach: a track east at 30 m, frames every 10 m, true (GNSS) poses.
        size_t first = 0, again = 0;
        for (int k = 0; k < 30; ++k) {
            const CamPose t = CamPose::fromAttitude(E0 + 200 + 10 * k, N0 - 500, 30, 0, 0, 90);
            const cv::Mat f = render(sat, E0, N0, GSD, cam, t, 0.02f, unsigned(200 + k));
            const int L = levelFor(30.f / cam.fx);
            const size_t a = m3.learn(orthorectify(f, cam, t, L), 1, float(k));
            if (k == 0) first = a;
            if (k == 0) again = m3.learn(orthorectify(f, cam, t, L), 1, 0.5f);
        }
        std::printf("[learn] %zu entries; first frame %zu, the same frame again %zu\n", m3.size(), first, again);
        CHECK(first > 50 && again == 0);
        // Repeat: later, same track, other noise, offset prior.
        int got = 0, bad = 0;
        for (int k = 0; k < 10; ++k) {
            const double e = E0 + 215 + 25 * k, n = N0 - 503;
            const CamPose t = CamPose::fromAttitude(e, n, 31, 1, -1, 92);
            const cv::Mat f = render(sat, E0, N0, GSD, cam, t, 0.03f, unsigned(300 + k));
            CamPose pr = t;
            pr.e -= 12; pr.n += 9;
            const Fix fx = localise(f, cam, pr, 25.0, m3, lp);
            if (!fx.ok) continue;
            ++got;
            CHECK(fx.flightInliers > 0 && fx.satInliers == 0);
            if (std::hypot(fx.e - e, fx.n - n) > 3) ++bad;
        }
        std::printf("[repeat] %d/10 fixed from learned places, %d wrong\n", got, bad);
        CHECK(got >= 8 && bad == 0);
        m3.markPlace("home", E0 + 200, N0 - 500, 0);
        CHECK(m3.place("home") && m3.place("home")->e == E0 + 200);

        // ---- 6. save / load ----------------------------------------------------
        std::string why;
        const std::string path = "geo_memory_check.kgeo";
        CHECK(m3.save(path, why));
        Memory m4;
        CHECK(m4.load(path, why));
        CHECK(m4.size() == m3.size() && m4.place("home"));
        const CamPose t = CamPose::fromAttitude(E0 + 300, N0 - 500, 30, 0, 0, 90);
        const cv::Mat f = render(sat, E0, N0, GSD, cam, t, 0.02f, 999);
        const Fix a = localise(f, cam, t, 20.0, m3, lp), b = localise(f, cam, t, 20.0, m4, lp);
        CHECK(a.ok == b.ok && a.e == b.e && a.n == b.n);
        std::remove(path.c_str());
    }

    // ---- 7. fusion -----------------------------------------------------------
    {
        GeoFusion fu;
        fu.predict(0, 0, 0);
        fu.absolute(100, 200, 1.f);       // GNSS: world = vio + (100, 200)
        Fix good;
        good.ok = true; good.e = 110.5; good.n = 210; good.sigmaM = 1.f;
        fu.predict(10, 10, 1);
        CHECK(fu.fix(good, 10, 10));
        Fix far = good;
        far.e = 170;
        fu.predict(11, 10, 1);
        CHECK(!fu.fix(far, 11, 10));       // 60 m off a 1-2 m estimate: refused
        // A long blind stretch: 1 km flown, then the estimate is truly off.
        for (int k = 1; k <= 100; ++k) fu.predict(11 + 10 * k, 10, 1);
        CHECK(fu.sigmaM() > 25.f);
        Fix f1 = good, f2 = good;
        f1.e = 1011 + 100 + 40; f1.n = 210;      // the truth moved 40 m from the estimate
        f2.e = 1011 + 100 + 41; f2.n = 211;
        std::string why;
        const bool a1 = fu.fix(f1, 1011, 10, &why);
        const bool a2 = a1 || fu.fix(f2, 1011, 10, &why);
        CHECK(a2);
        double e, n;
        fu.world(1011, 10, e, n);
        std::printf("[fusion] after re-acquiring: world %.1f, %.1f (sigma %.1f m) -- %s\n", e, n, fu.sigmaM(), why.c_str());
        CHECK(std::fabs(e - 1151.5) < 3 && std::fabs(n - 210.5) < 3);
    }

    std::printf(fails ? "geo_memory_check: %d FAILED\n" : "geo_memory_check: all passed\n", fails);
    return fails ? 1 : 0;
}
