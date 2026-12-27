#include "dock_world.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <thread>
#include <vector>

#include "geo_world.hpp"   // kgeo::exposeFrame

namespace kdock {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline uint32_t mix(uint32_t h) {
    h ^= h >> 16; h *= 0x7feb352dU; h ^= h >> 15; h *= 0x846ca68bU; h ^= h >> 16;
    return h;
}
inline float u01(uint32_t h) { return float(h & 0xFFFFFF) / float(0x1000000); }
inline float smooth(float t) { return t * t * (3 - 2 * t); }

float vnoise(double x, double y, unsigned seed) {
    const double fx = std::floor(x), fy = std::floor(y);
    const int ix = int(fx), iy = int(fy);
    auto h = [&](int a, int b) { return u01(mix(uint32_t(a) * 0x9E3779B1U ^ mix(uint32_t(b) * 0x85EBCA77U ^ seed))); };
    const float tx = smooth(float(x - fx)), ty = smooth(float(y - fy));
    const float a = h(ix, iy), b = h(ix + 1, iy), c = h(ix, iy + 1), d = h(ix + 1, iy + 1);
    return (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * ty;
}

// Ground: gravel and grass in patches; detail finer than the pixel fades.
float groundAlbedo(double e, double n, float foot, unsigned seed) {
    float s = 0, amp = 1, tot = 0;
    double f = 1.0 / 6.0;
    for (int k = 0; k < 6; ++k) {
        const float lambda = float(1.0 / f);
        const float keep = std::exp(-std::pow(2.f * foot / lambda, 2.f));
        s += amp * keep * (vnoise(e * f + 13.1 * k, n * f - 7.7 * k, seed + unsigned(k)) - 0.5f);
        tot += amp;
        amp *= 0.6f;
        f *= 2.2;
    }
    const float grass = vnoise(e / 9.0, n / 9.0, seed + 99) > 0.55f ? 1.f : 0.f;
    return std::clamp((grass ? 0.26f : 0.42f) + 0.35f * s / tot, 0.03f, 0.9f);
}

struct Box { float x0, x1, y0, y1, z0, z1; };

// Ray (o + t d) against an axis-aligned box: the entry t and the face normal.
bool hitBox(const Box& b, const double o[3], const double d[3], double& tHit, int& axis, int& sign) {
    double tmin = -1e18, tmax = 1e18;
    const double lo[3] = {b.x0, b.y0, b.z0}, hi[3] = {b.x1, b.y1, b.z1};
    int ax = -1, sg = 0;
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(d[i]) < 1e-12) {
            if (o[i] < lo[i] || o[i] > hi[i]) return false;
            continue;
        }
        double t0 = (lo[i] - o[i]) / d[i], t1 = (hi[i] - o[i]) / d[i];
        int s = -1;
        if (t0 > t1) { std::swap(t0, t1); s = 1; }
        if (t0 > tmin) { tmin = t0; ax = i; sg = s; }
        tmax = std::min(tmax, t1);
        if (tmin > tmax) return false;
    }
    if (tmax < 1e-6 || tmin < 1e-6) return false;
    tHit = tmin;
    axis = ax;
    sign = sg;
    return true;
}

template <class F> void parallelRows(int h, F fn) {
    const unsigned nt = std::max(1u, std::thread::hardware_concurrency());
    std::atomic<int> next{0};
    std::vector<std::thread> th;
    for (unsigned k = 0; k < nt; ++k)
        th.emplace_back([&] {
            for (int r = next++; r < h; r = next++) fn(r);
        });
    for (auto& t : th) t.join();
}

}  // namespace

void DockScene::toBox(double e, double n, double& x, double& y) const {
    const double a = geom.yawDeg * kPi / 180, c = std::cos(a), s = std::sin(a);
    // The box turned clockwise by yaw: its x axis points to (cos, -sin) in E,N.
    x = c * e - s * n;
    y = s * e + c * n;
}

cv::Mat DockScene::render(const geo::Pinhole& cam, const geo::CamPose& p, unsigned noiseSeed) const {
    const float a = geom.openHalf, t = geom.wallT, h = geom.wallH;
    const Box walls[4] = {{-(a + t), a + t, a, a + t, 0.f, h},
                          {-(a + t), a + t, -(a + t), -a, 0.f, h},
                          {a, a + t, -a, a, 0.f, h},
                          {-(a + t), -a, -a, a, 0.f, h}};
    const double yaw = geom.yawDeg * kPi / 180, cy = std::cos(yaw), sy = std::sin(yaw);
    auto rotIn = [&](double e, double n, double& x, double& y) { x = cy * e - sy * n; y = sy * e + cy * n; };
    const double el = sunElevDeg * kPi / 180, az = sunAzDeg * kPi / 180;
    double sunW[3] = {std::cos(el) * std::sin(az), std::cos(el) * std::cos(az), std::sin(el)};
    double sun[3];
    rotIn(sunW[0], sunW[1], sun[0], sun[1]);
    sun[2] = sunW[2];
    double camB[3];
    rotIn(p.e, p.n, camB[0], camB[1]);
    camB[2] = p.agl;

    // The aircraft's shadow: a disc at the camera's height and position.
    auto inDroneShadow = [&](const double q[3]) {
        if (droneRadiusM <= 0.f || sun[2] <= 0.05) return false;
        const double tt = (camB[2] - q[2]) / sun[2];
        if (tt <= 0) return false;
        const double x = q[0] + tt * sun[0] - camB[0], y = q[1] + tt * sun[1] - camB[1];
        return x * x + y * y < double(droneRadiusM) * droneRadiusM;
    };
    auto shadowed = [&](const double q[3]) {
        double tt;
        int ax, sg;
        for (const Box& b : walls)
            if (hitBox(b, q, sun, tt, ax, sg)) return true;
        return inDroneShadow(q);
    };

    cv::Mat rad(cam.h, cam.w, CV_32F);
    const float* R = p.R;
    const float sky = 0.35f, sunI = 0.75f;
    parallelRows(cam.h, [&](int v) {
        float* row = rad.ptr<float>(v);
        for (int u = 0; u < cam.w; ++u) {
            const double x = (u - cam.cx) / cam.fx, y = (v - cam.cy) / cam.fy;
            const double dW[3] = {R[0] * x + R[1] * y + R[2], R[3] * x + R[4] * y + R[5], R[6] * x + R[7] * y + R[8]};
            double d[3];
            rotIn(dW[0], dW[1], d[0], d[1]);
            d[2] = dW[2];
            const double len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            for (double& k : d) k /= len;
            // Nearest: a wall, or the ground plane.
            double best = 1e18, tt;
            int bAx = -1, bSg = 0, ax, sg;
            for (const Box& b : walls)
                if (hitBox(b, camB, d, tt, ax, sg) && tt < best) { best = tt; bAx = ax; bSg = sg; }
            const double tG = d[2] < -1e-6 ? camB[2] / -d[2] : 1e18;
            float alb, cosI;
            double q[3];
            double nrm[3] = {0, 0, 1};
            if (bAx >= 0 && best < tG) {
                for (int i = 0; i < 3; ++i) q[i] = camB[i] + best * d[i];
                nrm[2] = 0;
                nrm[bAx] = bSg;
                alb = bAx == 2 ? 0.30f : 0.38f;          // grey lid rim on top, walls
                cosI = float(std::max(0.0, nrm[0] * sun[0] + nrm[1] * sun[1] + nrm[2] * sun[2]));
            } else if (tG < 1e17) {
                for (int i = 0; i < 3; ++i) q[i] = camB[i] + tG * d[i];
                const float foot = float(tG / cam.fx);
                if (std::fabs(q[0]) < a && std::fabs(q[1]) < a) {
                    const float pa = fid::padAlbedo(pad, float(q[0]), float(q[1]));
                    alb = pa >= 0.f ? pa : 0.22f;         // the box's floor round the pad
                } else {
                    double e, n;   // back to world for the texture, so it does not turn with the box
                    e = cy * q[0] + sy * q[1];
                    n = -sy * q[0] + cy * q[1];
                    alb = groundAlbedo(e, n, foot, groundSeed);
                }
                cosI = float(std::max(0.0, sun[2]));
            } else {
                row[u] = 0.6f;   // sky
                continue;
            }
            const double qo[3] = {q[0] + 1e-4 * nrm[0], q[1] + 1e-4 * nrm[1], q[2] + 1e-4 * nrm[2]};
            const bool sh = shadowed(qo);
            row[u] = alb * (sky * float(0.6 + 0.4 * nrm[2]) + (sh ? 0.f : sunI * cosI));
        }
    });
    return kgeo::exposeFrame(rad, cam, noiseSeed);
}

}  // namespace kdock
