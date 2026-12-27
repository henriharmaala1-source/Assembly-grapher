// nav::WindHold on a point aircraft with drag: it flies legs, goes blind, and is
// to stand where it is. Level, the same aircraft goes with the wind.
#include "wind_hold.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
using nav::WindHold;
int main() {
    int bad = 0;
    for (const bool quadratic : {false, true})
        for (const double wind : {0.0, 3.0, 6.0, 9.0}) {
            double worst = 0, sum = 0, levelSum = 0;
            const int N = 40;
            for (int seed = 0; seed < N; ++seed) {
                std::mt19937 g(unsigned(seed * 131 + int(wind)));
                auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
                std::normal_distribution<double> G(0, 1);
                const double wd = U(0, 6.283), D = U(0.15, 0.5), wE = wind * std::sin(wd), wN = wind * std::cos(wd), yaw = U(0, 360);
                const double v1 = U(0, 6.283), blind = U(40, 100);
                WindHold h;
                double e = 0, n = 0, vE = 0, vN = 0, le = 0, ln = 0, lvE = 0, lvN = 0, aE = 0, aN = 0, gE = 0, gN = 0, eB = 0, nB = 0;
                const double dt = 0.05;
                for (double t = 0; t < blind + 60; t += dt) {
                    const bool seen = t < blind;
                    gE += dt * (-gE / 4 + 0.10 * wind * G(g) / std::sqrt(dt) / 2);      // gusts round the mean
                    gN += dt * (-gN / 4 + 0.10 * wind * G(g) / std::sqrt(dt) / 2);
                    auto drag = [&](double v, double w, double vo, double wo) {
                        const double s = std::hypot(v - w, vo - wo);
                        return D * (v - w) * (quadratic ? s / 6.0 : 1.0);
                    };
                    double cE, cN;
                    if (seen) {                                   // the FC on a position: straight up for 10 s, then legs, a corner every 25 s
                        const double a = v1 + 1.571 * int(t / 25), sp = t < 10 ? 0 : 5;
                        cE = 1.2 * (sp * std::sin(a) - vE) + drag(vE, wE, vN, wN); cN = 1.2 * (sp * std::cos(a) - vN) + drag(vN, wN, vE, wE);
                    } else {
                        double r, p;
                        h.lean(yaw, r, p);
                        WindHold::push(r, -p, yaw, cE, cN);
                    }
                    aE += dt * 4 * (cE - aE); aN += dt * 4 * (cN - aN);
                    const double ex = wE + gE, nx = wN + gN;
                    vE += dt * (aE - drag(vE, ex, vN, nx)); vN += dt * (aN - drag(vN, nx, vE, ex));
                    e += vE * dt; n += vN * dt;
                    h.step(t, seen, aE + 0.05 * G(g), aN + 0.05 * G(g), vE + 0.1 * G(g), vN + 0.1 * G(g), 20);
                    if (seen) { eB = le = e; nB = ln = n; lvE = vE; lvN = vN; }
                    else { lvE += dt * -drag(lvE, ex, lvN, nx); lvN += dt * -drag(lvN, nx, lvE, ex); le += lvE * dt; ln += lvN * dt; }
                }
                const double d = std::hypot(e - eB, n - nB);
                worst = std::max(worst, d); sum += d;
                levelSum += std::hypot(le - eB, ln - nB);
            }
            const bool ok = wind < 1 ? sum / N < 45 : sum < 0.35 * levelSum;      // (no wind: level is right, and it may not be much worse)
            bad += !ok;
            std::printf("  drag %-9s wind %.0f m/s: a minute blind, drifted %5.1f m on average, %5.1f at most (level: %5.1f on average)  %s\n",
                        quadratic ? "quadratic" : "linear", wind, sum / N, worst, levelSum / N, ok ? "ok" : "FAIL");
        }
    // COMING DOWN BLIND from 20 m, through a wind that is less lower down -- by two laws, neither
    // of them the one it reckons with -- and how fast it is still sliding at the ground.
    for (const bool field : {false, true})
        for (const double wind : {6.0, 9.0, 12.0}) {
            double sum[2] = {0, 0}, worst[2] = {0, 0}, drift[2] = {0, 0};
            const int N = 40;
            for (int knows = 0; knows < 2; ++knows)
                for (int seed = 0; seed < N; ++seed) {
                    std::mt19937 g(unsigned(seed * 131 + int(wind)));
                    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
                    std::normal_distribution<double> G(0, 1);
                    const double wd = U(0, 6.283), D = U(0.15, 0.5), wE = wind * std::sin(wd), wN = wind * std::cos(wd), yaw = U(0, 360), v1 = U(0, 6.283);
                    WindHold h;
                    double up = 0, vE = 0, vN = 0, aE = 0, aN = 0, gE = 0, gN = 0, e = 0, n = 0, v = 0;
                    const double dt = 0.05;
                    for (double t = 0; t < 80 || up > 0; t += dt) {
                        const bool seen = t < 80;
                        up += dt * (seen ? std::min(2.0, 20 - up) : -0.55);
                        const double k = field ? std::pow(std::max(0.0, up) / 20, 0.16) : std::sqrt(std::clamp(up / 10, 0.0, 1.0));
                        gE += dt * (-gE / 4 + 0.05 * wind * G(g) / std::sqrt(dt)); gN += dt * (-gN / 4 + 0.05 * wind * G(g) / std::sqrt(dt));
                        const double ex = k * wE + gE, nx = k * wN + gN, s = std::hypot(vE - ex, vN - nx) / 6;
                        const double dE = D * (vE - ex) * s, dN = D * (vN - nx) * s;
                        double cE, cN;
                        if (seen) {
                            const double a = v1 + 1.571 * int(t / 25), sp = t < 10 ? 0 : 5;
                            cE = 1.2 * (sp * std::sin(a) - vE) + dE; cN = 1.2 * (sp * std::cos(a) - vN) + dN;
                        } else {
                            double r, p;
                            h.lean(yaw, r, p);
                            WindHold::push(r, -p, yaw, cE, cN);
                            e += vE * dt; n += vN * dt;
                        }
                        aE += dt * 4 * (cE - aE); aN += dt * 4 * (cN - aN);
                        vE += dt * (aE - dE); vN += dt * (aN - dN);
                        h.step(t, seen, aE + 0.05 * G(g), aN + 0.05 * G(g), vE + 0.1 * G(g), vN + 0.1 * G(g), knows ? up : 20);
                        v = std::hypot(vE, vN);
                    }
                    sum[knows] += v / N; worst[knows] = std::max(worst[knows], v); drift[knows] += std::hypot(e, n) / N;
                }
            const bool ok = sum[1] < 0.75 * sum[0] || (field && sum[1] < 1.3 * sum[0]);
            bad += !ok;
            std::printf("  down blind, wind %2.0f m/s %-22s sliding %.1f m/s at the ground, %.1f at most, %.0f m off (one lean all the way: %.1f, %.1f, %.0f)  %s\n",
                        wind, field ? "over an open field:" : "as SITL has it:", sum[1], worst[1], drift[1], sum[0], worst[0], drift[0], ok ? "ok" : "FAIL");
        }
    std::printf(bad ? "%d FAILED\n" : "wind_hold_check: all passed\n", bad);
    return bad != 0;
}
