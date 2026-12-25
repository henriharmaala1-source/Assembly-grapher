// nav::HomeSearch on thousands of random homecomings: drift that goes on growing,
// an FC that believes something else, blind spells, wind, wrong matches, ground
// that looks like home's, slow mode changes.  home_search_mass [FROM TO [v]]
// (v: one homecoming told). It fails if one in a thousand lands off the box, or
// less than 98.5 % end in it (60 000 on 2026-12-24: 99.3 %, the rest hovering).
#include <array>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "home_search.hpp"
using nav::HomeSearch;
using P = HomeSearch::Phase;
using FM = HomeSearch::FcMode;
int main(int c, char** v) {
    const int s0 = c > 2 ? atoi(v[1]) : 0, s1 = c > 2 ? atoi(v[2]) : 4000;
    const bool V = c > 3;
    std::map<std::string, int> R;
    std::map<std::string, std::vector<int>> ex;
    double tsum = 0;
    int nd = 0;
    for (int seed = s0; seed < s1; ++seed) {
        std::mt19937 g(seed * 7919u + 13);
        auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
        const bool tour = U(0, 1) < 0.25;
        HomeSearch::Params p;
        if (tour) {
            p.lookS = 4;
            p.ringStepM = 5;
            p.ringMaxM = 10;
            p.giveUpS = 180;
        }
        HomeSearch hs(p);
        // the world of this homecoming
        const double trip = tour ? U(3, 5.5) : U(12, 30), wind = U(0, 9), wd = U(0, 6.283), driftA = U(0, 6.283),
                     drift0 = std::fabs(std::normal_distribution<double>(0, tour ? 4 : 18)(g));
        const double driftRate = U(0, 0.12), fcOff = U(0, 1) < 0.4 ? U(0, 18) : U(0, 2), fcA = U(0, 6.283),
                     sees = tour ? 0 : U(18, 40), pfix = U(0.15, 0.95), wrong = U(0, 1) < 0.4 ? U(0, 0.35) : 0,
                     alike = U(0, 1) < 0.15 ? 1 : 0;
        const double aE = U(-60, 60), aN = U(-60, 60), modeLag = U(0.05, 1.8), accel = U(0.8, 2.5), vmax = U(3, 5),
                     blindEvery = U(0, 1) < 0.4 ? U(15, 90) : 1e9, mk = U(0.7, 1.05);
        double e = (tour ? 45 : 70) * std::sin(1.), n = (tour ? 45 : 70) * std::cos(1.), up = trip, ve = 0, vn = 0,
               vu = 0, oe = e - drift0 * std::sin(driftA), on = n - drift0 * std::cos(driftA), t = 0, blindT = U(4, 30),
               blindEnd = -1;
        FM mode = FM::MISSION, want = mode;
        double wantT = 0;
        bool landed = false, failsafe = false;
        double noVision = 0;
        std::vector<std::array<double, 3>> been;
        double climb = 0, lowOff = 99;
        std::string said;
        int i = 0;
        if (blindEvery > 1e8) blindT = 1e9;
        for (; i < 20 * 1200; ++i) {
            t += .05;
            if (t > blindT) {
                blindEnd = t + U(0.5, 9);
                blindT = t + blindEvery * U(.6, 1.4) + 10;
            }
            const bool blind = t < blindEnd;
            HomeSearch::In s;
            s.t = t;
            s.fc = mode;
            s.airborne = true;
            s.e = oe;
            s.n = on;
            s.up = up;
            s.speed = std::hypot(ve, vn);
            s.valid = !blind;
            const double d = std::hypot(e, n);
            const double fe = oe + fcOff * std::sin(fcA), fn = on + fcOff * std::cos(fcA);
            s.fcHomeM = std::hypot(fe, fn);
            s.homeward = true;
            s.marker = !blind && up < 10 && d < std::min(8.0, mk * up) && U(0, 1) < 0.7;
            s.markerE = e + U(-.05, .05);
            s.markerN = n + U(-.05, .05);
            if (!blind && !tour && i % 10 == 0 && up > 7 && d < sees && U(0, 1) < pfix) {
                s.fix = true;
                s.fixE = e + U(-.7, .7);
                s.fixN = n + U(-.7, .7);
                if (U(0, 1) < wrong) {
                    s.fixE += U(-60, 60);
                    s.fixN += U(-60, 60);
                }
            } else if (alike && !blind && i % 10 == 0 && std::hypot(e - aE, n - aN) < 12 && U(0, 1) < .6) {
                s.fix = true;
                s.fixE = e - aE + U(-1, 1);
                s.fixN = n - aN + U(-1, 1);
            }  // ground that looks like home's, the same wrong place each time
            auto o = hs.step(s);
            if (!o.say.empty()) {
                said = o.say;
                if (V) printf("%.0f (%.0f,%.0f,%.0f) odo %.0f,%.0f %s\n", t, e, n, up, oe, on, o.say.c_str());
            }
            auto ask = [&](FM m) {
                if (want != m) {
                    want = m;
                    wantT = t + modeLag;
                }
            };
            if (o.mode == HomeSearch::Mode::GUIDED)
                ask(FM::GUIDED);
            else if (o.mode == HomeSearch::Mode::ALT_HOLD)
                ask(FM::ALT_HOLD);
            else if (o.mode == HomeSearch::Mode::LAND)
                ask(FM::LAND);
            else if (o.mode == HomeSearch::Mode::MISSION)
                ask(FM::MISSION);
            if (want != mode && t >= wantT) mode = want;
            noVision = blind ? noVision + .05 : 0;
            if (noVision > 8 && (mode == FM::MISSION || mode == FM::GUIDED) && !failsafe) {
                failsafe = true;
                mode = want = FM::LAND;
            }
            // where the FC steers, in ITS frame, and the truth moves the same
            double te = 0, tn = 0, tu = up;
            bool pos = true;
            if (mode == FM::MISSION) {
                te = -fe;
                tn = -fn;
                if (s.fcHomeM < 3) tu = 0;
            } else if (mode == FM::GUIDED && o.target) {
                te = o.e - hs.e(s);
                tn = o.n - hs.n(s);
                tu = o.up;
            } else if (mode == FM::LAND) {
                tu = 0;
                if (s.marker || (d < 3 && up < 8)) {
                    te = -e;
                    tn = -n;
                } else
                    pos = !blind;
            } else if (mode == FM::ALT_HOLD)
                pos = false;
            double wv = std::hypot(te, tn), we = 0, wn = 0;
            if (pos && wv > 1e-6) {
                double q = std::min(vmax, std::min(wv, std::sqrt(2 * 0.6 * accel * wv)));
                we = te / wv * q;
                wn = tn / wv * q;
            }
            if (!pos) {
                we = wind * 0.35 * std::sin(wd);
                wn = wind * 0.35 * std::cos(wd);
            }
            auto lim = [&](double& x, double w, double a) { x += std::max(-a * .05, std::min(a * .05, w - x)); };
            lim(ve, we, accel);
            lim(vn, wn, accel);
            lim(vu, std::max(-1.0, std::min(1.0, tu - up)), 2);
            e += ve * .05;
            n += vn * .05;
            up += vu * .05;
            const double st = std::hypot(ve, vn) * .05;
            oe += ve * .05 * (1 + driftRate * std::sin(driftA + t * .05));
            on += vn * .05 * (1 + driftRate * std::cos(driftA + t * .05));
            if (blind) {
                oe += U(-.05, .05);
                on += U(-.05, .05);
            }
            (void)st;
            double k = -1;
            for (auto& q : been)
                if (std::hypot(q[0] - e, q[1] - n) < 2.5) k = std::max(k, q[2]);
            if (k >= 0 && up > k + .6 && mode != FM::MISSION) climb = std::max(climb, up - k);
            if (i % 8 == 0) been.push_back({e, n, up});
            if (d > 6 && hs.steering() && hs.phase() != P::BLIND) lowOff = std::min(lowOff, up);
            if (up < .1) {
                landed = true;
                break;
            }
            if (hs.phase() == P::HOVER && t > 60 && said.find("NOT FOUND") != std::string::npos) {
                static double h0;
                if (h0 <= 0 || h0 > t) h0 = t;
                if (t - h0 > 20) {
                    h0 = 0;
                    break;
                }
            }
        }
        const double d = std::hypot(e, n);
        std::string r;
        if (landed && d < .5)
            r = "IN THE BOX";
        else if (landed && failsafe)
            r = "LANDED OFF: the FC's failsafe";
        else if (landed)
            r = d < 3 ? "LANDED BESIDE THE BOX (0.5-3 m)" : "LANDED FAR OFF";
        else if (hs.phase() == P::HOVER)
            r = drift0 < 15 ? "hovers, not found (drift under 15 m)" : "hovers, not found";
        else
            r = std::string("NEVER ENDS: ") + HomeSearch::name(hs.phase());
        R[r]++;
        if (ex[r].size() < 6) ex[r].push_back(seed);
        if (climb > 1) {
            R["  climbed where it had not been"]++;
            if (ex["  climbed where it had not been"].size() < 6) ex["  climbed where it had not been"].push_back(seed);
        }
        if (landed && d < .5) {
            tsum += t;
            ++nd;
        }
        if (V)
            printf(
                "%s d %.1f trip %.0f drift0 %.0f rate %.2f fcOff %.0f sees %.0f pfix %.2f wrong %.2f alike "
                "%d(%.0f,%.0f) tour %d lag %.1f wind %.0f blindEvery %.0f climb %.1f\n",
                r.c_str(), d, trip, drift0, driftRate, fcOff, sees, pfix, wrong, (int)alike, aE, aN, tour, modeLag,
                wind, blindEvery, climb);
    }
    printf("%d homecomings, mean %.0f s to the box\n", s1 - s0, tsum / std::max(1, nd));
    for (auto& k : R) {
        printf("%7d %5.1f%%  %-44s e.g.", k.second, 100. * k.second / (s1 - s0), k.first.c_str());
        for (int q : ex[k.first]) printf(" %d", q);
        puts("");
    }
    if (s1 - s0 >= 1000) {
        int off = 0;
        for (auto& k : R)
            if (k.first.rfind("LANDED", 0) == 0) off += k.second;
        const bool ok = off * 1000 <= s1 - s0 && R["IN THE BOX"] >= 0.985 * (s1 - s0) &&
                        !R.count("  climbed where it had not been");
        puts(ok ? "home_search_mass: ok" : "home_search_mass: FAILED");
        return ok ? 0 : 1;
    }
}
