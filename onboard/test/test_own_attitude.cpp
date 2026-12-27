// nav::OwnAttitude on an aircraft that stands in its box, goes up, leans into wind, flies
// legs and turns, with an IMU that has a gyro and an accelerometer offset and noise, and a
// compass in a field that dips 66 deg: how far its tilt and its heading are off.
//   test_own_attitude FILE    "t gx gy gz ax ay az mx my mz rest fcYaw" a line, attitudes out
#include <cstdio>
#include <random>
#include "own_attitude.hpp"
using nav::OwnAttitude;
static constexpr double k = 0.017453292519943295;
static void rot(double r, double p, double y, double R[3][3]) {
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    const double M[3][3] = {{cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy}, {cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy}, {-sp, sr * cp, cr * cp}};
    for (int i = 0; i < 9; ++i) R[i / 3][i % 3] = M[i / 3][i % 3];
}
int main(int c, char** v) {
    if (c > 1) {
        std::FILE* f = std::fopen(v[1], "r");
        OwnAttitude o;
        double t, y; float g[3], a[3], m[3]; int rest;
        while (f && std::fscanf(f, "%lf %f %f %f %f %f %f %f %f %f %d %lf", &t, g, g + 1, g + 2, a, a + 1, a + 2, m, m + 1, m + 2, &rest, &y) == 12) {
            o.step(t, g, a, m, rest != 0, y);
            std::printf("%.3f %.3f %.3f %.3f %d\n", t, o.rollDeg(), o.pitchDeg(), o.yawDeg(), int(o.ready()));
        }
        return 0;
    }
    int bad = 0;
    for (const bool begunInTheAir : {false, true}) {
        double sT = 0, sY = 0, worst = 0; long n = 0;
        for (int seed = 0; seed < 20; ++seed) {
            std::mt19937 G(unsigned(seed + 1));
            std::normal_distribution<double> N(0, 1);
            OwnAttitude o;
            const double gb[3] = {0.2 * k * N(G), 0.2 * k * N(G), 0.2 * k * N(G)}, ab[3] = {0.08 * N(G), 0.08 * N(G), 0.08 * N(G)};
            const double yaw0 = 360 * seed / 20.0, decl = 12 * k, dip = 66 * k, F[3] = {std::cos(dip) * std::cos(decl), std::cos(dip) * std::sin(decl), std::sin(dip)};
            double r = 0, p = 0, y = yaw0 * k, vN = 0, vE = 0;
            const double dt = 0.01;
            for (double t = 0; t < 200; t += dt) {
                const bool rest = t < 10;
                // Legs of 25 s at 4 m/s in 6 m/s of wind: lean = drag + acceleration.
                const double a0 = 1.3 * int((t - 10) / 25), sp = rest || t < 20 ? 0 : 4, aN = std::clamp(1.2 * (sp * std::cos(a0) - vN), -1.0, 1.0), aE = std::clamp(1.2 * (sp * std::sin(a0) - vE), -1.0, 1.0);
                if (!rest) { vN += aN * dt; vE += aE * dt; }
                const double fN = rest ? 0 : aN + 0.4 * (vN - 5), fE = rest ? 0 : aE + 0.4 * (vE - 3), wantY = rest ? yaw0 * k : a0;
                const double y1 = y + std::clamp(std::remainder(wantY - y, 6.2831853), -0.8 * dt, 0.8 * dt);
                const double fw = fN * std::cos(y1) + fE * std::sin(y1), rt = -fN * std::sin(y1) + fE * std::cos(y1);
                const double p1 = p + 5 * dt * (-std::atan(fw / 9.81) - p), r1 = r + 5 * dt * (std::atan(rt / 9.81) - r);
                double A[3][3], B[3][3];
                rot(r, p, y, A); rot(r1, p1, y1, B);
                // body rates: A^T B = 1 + [w dt]x
                double W[3][3] = {};
                for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) for (int q = 0; q < 3; ++q) W[i][j] += A[q][i] * B[q][j];
                const double w[3] = {0.5 * (W[2][1] - W[1][2]) / dt, 0.5 * (W[0][2] - W[2][0]) / dt, 0.5 * (W[1][0] - W[0][1]) / dt};
                r = r1; p = p1; y = y1;
                const double f[3] = {rest ? 0 : aN, rest ? 0 : aE, -9.81};      // specific force, NED
                float g[3], a[3], m[3];
                for (int i = 0; i < 3; ++i) {
                    g[i] = float(w[i] + gb[i] + 0.3 * k * N(G));
                    a[i] = float(B[0][i] * f[0] + B[1][i] * f[1] + B[2][i] * f[2] + ab[i] + 0.3 * N(G));
                    m[i] = float(0.55 * (B[0][i] * F[0] + B[1][i] * F[1] + B[2][i] * F[2]) + 0.003 * N(G));
                }
                if (begunInTheAir && t < 60) continue;
                if (begunInTheAir && !o.ready()) o.start(r / k + 3, p / k - 2, y / k + 2);      // the FC's, a little off
                o.step(t, g, a, m, rest, y / k);
                if (t < (begunInTheAir ? 90 : 11)) continue;
                const double e = std::hypot(o.rollDeg() - r / k, o.pitchDeg() - p / k), ey = std::remainder(o.yawDeg() - y / k, 360.0);
                sT += e * e; sY += ey * ey; worst = std::max(worst, e); ++n;
            }
        }
        const double T = std::sqrt(sT / double(n)), Y = std::sqrt(sY / double(n));
        // (Begun in the air it does not know the gyro's offset yet: it is worse, and must stay bounded.)
        const bool ok = begunInTheAir ? T < 4.0 && worst < 10.0 && Y < 10.0 : T < 2.0 && worst < 5.0 && Y < 5.0;
        bad += !ok;
        std::printf("  %-34s tilt %.1f deg off (rms), %.1f at most; heading %.1f  %s\n", begunInTheAir ? "taken up in the air:" : "from the box, legs in wind:", T, worst, Y, ok ? "ok" : "FAIL");
    }
    std::printf(bad ? "%d FAILED\n" : "test_own_attitude: all passed\n", bad);
    return bad != 0;
}
