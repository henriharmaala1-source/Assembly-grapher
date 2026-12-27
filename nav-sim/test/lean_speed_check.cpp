// nav::LeanSpeed on a point aircraft with drag that flies legs in a gusting wind, the FC
// holding the speed the camera TELLS it: a camera whose scale is off by 20 % (sd), a
// quarter of the time by 40 % more (crowns under it), for 4 to 12 s at a time, as 81
// trips' logs have it. How far off the position is over the whole way (rms), by the
// camera alone and with the lean's word; over three drag laws. (The END of a square is
// the wrong question: the errors of opposite legs cancel there.) And where the camera
// is right, over a field, the lean must leave it be.
#include "lean_speed.hpp"
#include "wind_hold.hpp"
#include <cstdio>
#include <random>
int main() {
    int bad = 0;
    for (const bool trees : {true, false})
        for (const int law : {0, 1, 2})
            for (const double wind : {0.0, 3.0, 6.0, 8.0}) {
                double cam = 0, both = 0; int better = 0;
                const int N = 100;
                for (int seed = 0; seed < N; ++seed) {
                    std::mt19937 g(unsigned(seed * 977 + int(wind) + 31 * law));
                    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
                    std::normal_distribution<double> G(0, 1);
                    const double wd = U(0, 6.283), wE = wind * std::sin(wd), wN = wind * std::cos(wd), k = U(0.8, 1.25), a0 = U(0, 6.283);
                    const double corner = U(0.4, 1.6) * (U(0, 1) < 0.5 ? -1 : 1), gs = std::max(0.3, 0.18 * wind);
                    auto drag = [&](double uE, double uN, double u) {
                        const double s = std::hypot(uE, uN);
                        return u * k * (law == 0 ? 0.036 * s : law == 1 ? 0.06 + 0.030 * s : 0.30);      // square, mixed, linear
                    };
                    nav::LeanSpeed f;
                    double vE = 0, vN = 0, aE = 0, aN = 0, gE = 0, gN = 0, e = 0, n = 0, cE = 0, cN = 0, fE = 0, fN = 0, scale = 1, until = 0, qc = 0, qf = 0;
                    int m = 0;
                    const double dt = 0.1;      // the camera's
                    for (double t = 0; t < 130; t += dt) {
                        if (trees && t > until) { scale = std::exp(0.2 * G(g) + (U(0, 1) < 0.25 ? 0.35 : 0)); until = t + U(4, 12); }
                        const double a = a0 + corner * int(t / 35), sp = t < 8 ? 0 : 5;
                        gE += dt * -gE / 8 + G(g) * gs * std::sqrt(2 * dt / 8); gN += dt * -gN / 8 + G(g) * gs * std::sqrt(2 * dt / 8);
                        const double uE = vE - wE - gE, uN = vN - wN - gN, dE = drag(uE, uN, uE), dN = drag(uE, uN, uN);
                        double wantE = 0.8 * (sp * std::sin(a) - scale * vE) + dE, wantN = 0.8 * (sp * std::cos(a) - scale * vN) + dN;
                        const double w = std::hypot(wantE, wantN); if (w > 5.6) { wantE *= 5.6 / w; wantN *= 5.6 / w; }
                        aE += dt * 4 * (wantE - aE); aN += dt * 4 * (wantN - aN);
                        vE += dt * (aE - dE); vN += dt * (aN - dN); e += vE * dt; n += vN * dt;
                        const double jE = scale * vE * dt, jN = scale * vN * dt;
                        cE += jE; cN += jN;
                        f.step(dt, aE + 0.1 * G(g), aN + 0.1 * G(g), U(0, 1) > 0.03, jE + 0.02 * G(g), jN + 0.02 * G(g));
                        double oE, oN;
                        f.motion(dt, true, jE, jN, oE, oN);
                        fE += oE; fN += oN;
                        qc += (cE - e) * (cE - e) + (cN - n) * (cN - n); qf += (fE - e) * (fE - e) + (fN - n) * (fN - n); ++m;
                    }
                    const double c = std::sqrt(qc / m), b = std::sqrt(qf / m);
                    cam += c / N; both += b / N; better += b < c;
                }
                const bool ok = trees ? both < cam : both < 5;
                bad += !ok;
                std::printf("  %-9s %-6s drag, wind %.0f m/s: %5.1f m off by the camera, %5.1f with the lean, better in %3d of %d  %s\n", trees ? "crowns," : "a field,",
                            law == 0 ? "square" : law == 1 ? "mixed" : "linear", wind, cam, both, better, N, ok ? "ok" : "FAIL");
            }
    std::printf(bad ? "%d FAILED\n" : "lean_speed_check: all passed\n", bad);
    return bad != 0;
}
