// SCRIPT mode's `nav direct` routes through random obstacle fields, thousands of them:
// woods, walls, corridors, courtyards with one way in; an estimate that drifts, wind
// that pushes the aircraft off its hold by what ArduPilot's own log shows (0.25 m at
// 6 m/s), a braking-limited airframe, a camera that sees 87 degrees and misses
// returns. A flood fill of the true field says which could be done at all.
//
//   route_mass [FROM TO [v]]     (v: one route told, second by second)
//
// 2026-12-24, 1200 routes: 97.8 % there, 1 contact (0.1 %), 5 given up that could be
// done. Before near_guard.hpp 10.5 % touched something; before local_route.hpp 6 %
// of what could be done was given up. NOT the simulator: 2-D, the certified leg is
// taken from the true field. It finds what is worth flying there.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "controller.hpp"
#include "mission_compile.hpp"
#include "script_mode.hpp"
struct Seg {
    double e0, n0, e1, n1, r;
    // Just over or under the height it flies at: too near for the certified leg's 3-D
    // body, not in the ring's band, and not in the way.
    bool low = false;
};
int main(int c, char** v) {
    const bool FAN = !std::getenv("NOFAN"), OPEN = std::getenv("OPEN");
    const int s0 = c > 2 ? atoi(v[1]) : 0, s1 = c > 2 ? atoi(v[2]) : 40;
    const bool V = c > 3;
    std::map<std::string, int> R;
    std::map<std::string, std::vector<int>> ex;
    double T = 0;
    int nt = 0;
    std::map<std::string, int> back;
    for (int seed = s0; seed < s1; ++seed) {
        std::mt19937 g(seed * 104729u + 7);
        auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
        std::vector<Seg> W;
        int kind = int(U(0, 6));
        if (const char* q = std::getenv("KIND")) kind = std::atoi(q);
        const char* KN[] = {"wood", "walls", "corridors", "courtyards", "mixed", "undergrowth"};
        auto post = [&](double e, double n, double r) { W.push_back({e, n, e, n, r}); };
        auto wall = [&](double a, double b, double d, double e) { W.push_back({a, b, d, e, 0.15}); };
        if (kind == 5) {
            int k = int(U(25, 60));
            for (int i = 0; i < k; ++i) {
                post(U(-18, 18), U(3, 42), U(.1, .5));
                W.back().low = U(0, 1) < .45;
            }
        }
        if (kind == 0 || kind == 4) {
            int k = int(U(8, 46));
            for (int i = 0; i < k; ++i) post(U(-18, 18), U(3, 42), U(.1, .5));
        }
        if (kind == 1 || kind == 4) {
            int k = int(U(3, 11));
            for (int i = 0; i < k; ++i) {
                double e = U(-16, 16), n = U(4, 40), b = U(0, 3.14), l = U(2, 11);
                wall(e, n, e + l * std::cos(b), n + l * std::sin(b));
            }
        }
        if (kind == 2) {
            double w = U(1.4, 2.6);
            double n = 4;
            for (int i = 0; i < 3; ++i) {
                double L = U(6, 12);
                wall(-w, n, -w, n + L);
                wall(w, n, w, n + L);
                if (U(0, 1) < .6) wall(-w, n + L, w, n + L);
                n += L + U(2.5, 5);
            }
        }
        if (kind == 3) {
            for (int i = 0; i < 4; ++i) {
                double e = U(-12, 4), n = U(5, 32), a = U(5, 10), b = U(5, 10);
                double gap = U(1.8, 3);
                int side = int(U(0, 4));
                auto w4 = [&](double x0, double y0, double x1, double y1, bool open) {
                    if (!open) {
                        wall(x0, y0, x1, y1);
                        return;
                    }
                    double L = std::hypot(x1 - x0, y1 - y0), m = U(gap / 2, L - gap / 2), ux = (x1 - x0) / L,
                           uy = (y1 - y0) / L;
                    wall(x0, y0, x0 + ux * (m - gap / 2), y0 + uy * (m - gap / 2));
                    wall(x0 + ux * (m + gap / 2), y0 + uy * (m + gap / 2), x1, y1);
                };
                w4(e, n, e + a, n, side == 0);
                w4(e + a, n, e + a, n + b, side == 1);
                w4(e + a, n + b, e, n + b, side == 2);
                w4(e, n + b, e, n, side == 3);
            }
        }
        auto room = [&](double e, double n, bool low = true) {
            double d = 1e9;
            for (auto& s : W) {
                if (s.low && !low) continue;
                double x = s.e1 - s.e0, y = s.n1 - s.n0, L = x * x + y * y,
                       t = L > 0 ? std::clamp(((e - s.e0) * x + (n - s.n0) * y) / L, 0., 1.) : 0;
                d = std::min(d, std::hypot(e - s.e0 - t * x, n - s.n0 - t * y) - s.r);
            }
            return d;
        };
        W.erase(std::remove_if(W.begin(), W.end(),
                               [&](const Seg& s) {
                                   double x = s.e1 - s.e0, y = s.n1 - s.n0, L = x * x + y * y,
                                          t = L > 0 ? std::clamp((-s.e0 * x - s.n0 * y) / L, 0., 1.) : 0;
                                   return std::hypot(s.e0 + t * x, s.n0 + t * y) - s.r < 2.2;
                               }),
                W.end());
        std::vector<std::pair<double, double>> P;
        const int np = 1 + int(U(0, 4));
        double pe = 0, pn = 0;
        for (int i = 0; i < np; ++i) {
            pe = std::clamp(pe + U(-12, 12), -15., 15.);
            pn += U(7, 14);
            P.push_back({pe, pn});
        }
        // Could it be done at all? Flood fill at 0.7 m of room, 0.25 m cells, start to each point in turn (within its
        // radius).
        bool can = true;
        {
            const int G = 280;
            const double cz = .25;
            std::vector<char> ok(G * G);
            auto X = [&](int i) { return -35 + i * cz; };
            auto Y = [&](int j) { return -10 + j * cz; };
            for (int j = 0; j < G; ++j)
                for (int i = 0; i < G; ++i) ok[j * G + i] = room(X(i), Y(j)) > .7;
            std::vector<char> v2(G * G, 0);
            std::vector<int> q{int(10 / cz) * G + int(35 / cz)};
            v2[q[0]] = 1;
            for (size_t h = 0; h < q.size(); ++h) {
                int i = q[h] % G, j = q[h] / G;
                const int D[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                for (auto& d : D) {
                    int a = i + d[0], b = j + d[1];
                    if (a < 0 || b < 0 || a >= G || b >= G || v2[b * G + a] || !ok[b * G + a]) continue;
                    v2[b * G + a] = 1;
                    q.push_back(b * G + a);
                }
            }
            for (size_t k = 0; k < P.size(); ++k) {
                bool r = false;
                const double rr = k + 1 < P.size() ? 2.4 : .75;
                for (int j = 0; j < G && !r; ++j)
                    for (int i = 0; i < G; ++i)
                        if (v2[j * G + i] && std::hypot(X(i) - P[k].first, Y(j) - P[k].second) < rr) {
                            r = true;
                            break;
                        }
                can &= r;
            }
        }
        char buf[200];
        std::string src = "fence 90 m\ntimeout 25 min\nnav direct\n";
        for (size_t i = 0; i < P.size(); ++i) {
            snprintf(buf, 200, "let p%zu = enu(%.2f, %.2f)\n", i, P[i].first, P[i].second);
            src += buf;
        }
        for (size_t i = 0; i < P.size(); ++i) {
            snprintf(buf, 200, "goto p%zu radius %.1f m timeout 120 s\n", i, i + 1 < P.size() ? 1.2 : 0.8);
            src += buf;
        }
        src += "end\n";
        auto cr = kms::compile(src, "x");
        if (!cr.ok) {
            printf("%s", cr.report("x").c_str());
            return 1;
        }
        ScriptMode::Params p;
        p.mission.useVoxel = true;
        p.mission.useMap = false;
        p.mission.settleSec = .5f;
        p.mission.cruise = .3f;
        auto E = [](const char* n, auto& x) {
            if (const char* q = std::getenv(n)) x = std::atof(q);
        };
        E("BT", p.backTries);
        E("BL", p.blindTries);
        E("RM", p.roundMaxS);
        E("BX", p.boxedS);
        E("NG", p.newGroundM);
        E("BM", p.branchM);
        E("LB", p.lookBack);
        E("NEAR", p.guard.nearM);
        E("REFUSE", p.refusedAfterS);
        E("CREEP", p.creepAfterS);
        E("KEEP", p.route.keepWay);
        E("ROUTE", p.route.on);
        E("HARD", p.route.hardM);
        E("UNK", p.route.unknown);
        ScriptMode m(p);
        std::string err;
        m.load(cr.program, &err);
        Controller ctl;
        WorldState s;
        s.estValid = true;
        s.estEphM = .3f;
        s.vehAltM = 4;
        s.vehBattery = .9f;
        s.vehLink = s.vehArmed = true;
        s.corridorValid = true;
        s.corridorOpen = 1;
        m.onEnter(s);
        s.missionGo = true;
        const double drift = U(0, 1) < .5 ? U(0, .05) : 0, dA = U(0, 6.28), wind = U(0, 9), wA = U(0, 6.28),
                     acc = U(.8, 2.5), lag = U(.1, .45), range = U(5, 10), drop = U(0, 1) < .4 ? U(0, .25) : 0,
                     noise = U(0, .05);
        double e = 0, n = 0, yaw = U(-60, 60), vf = 0, vr = 0, oe = 0, on = 0, t = 0, nearest = 1e9, te0 = 0, tn0 = 0,
               tHit = -1;
        bool usedBack = false, round = false;
        double ox = 0, oy = 0, oxv = 0, oyv = 0, offM = 0;
        (void)te0;
        (void)tn0;
        double legF = 0, legB = 0, seenT = -9;
        std::vector<float> prox(WorldState::kProxBins, -1.f);
        auto ray = [&](double b, double body, double mx) {
            double f = 0, sb = std::sin(b * 3.14159265358979 / 180), cb = std::cos(b * 3.14159265358979 / 180);
            for (int k = 0; k < 200 && f < mx; ++k) {
                double q = room(e + f * sb, n + f * cb, body > 0) - body;
                if (q < .02) break;
                f += std::max(.04, q);
            }
            return std::min(f, mx);
        };
        std::string lastS;
        int i = 0;
        for (; i < 20 * 1500 && !m.finished(); ++i) {
            t += .05;
            s.tickMonoS = t;
            s.corridorStampS = t;
            s.estPe = oe;
            s.estPn = on;
            s.vehYawDeg = std::fmod(yaw + 720, 360);
            s.estSpeed = s.vehGroundspeed = std::hypot(vf, vr);
            s.vehAltAgeS = 0;
            if (i % 2 == 0) {
                for (int k = 0; k < WorldState::kProxBins; ++k) {
                    double a = std::fmod(k * 360. / WorldState::kProxBins + 180, 360) - 180;
                    if (std::fabs(a) > 43.5) {
                        prox[k] = -1;
                        continue;
                    }
                    double d = 20;
                    for (double o : {-2., 0., 2.}) d = std::min(d, ray(yaw + a + o, 0, 20));
                    prox[k] = d < range && U(0, 1) >= drop ? float(std::max(.2, d + U(-noise, noise) * d))
                              : d < range                  ? -1.f
                                                           : float(-1);
                    if (d >= range) prox[k] = -1;
                }
                seenT = t;
                // the certified leg: what the map confirms free, inside its range
                if (i % 4 == 0) {
                    double best = 0, bo = 1e9, bb = yaw;
                    for (double o = -40; o <= 40; o += 5) {
                        double f = ray(yaw + o, .6, std::min(4.5, range - .6));
                        double q = std::fabs(std::remainder(yaw + o - s.missionGoalBearing, 360.));
                        if (f >= 1.5 && q < bo) {
                            best = f;
                            bb = yaw + o;
                            bo = q;
                        }
                    }
                    legF = best;
                    legB = bb;
                }
            }
            s.voxProxN = WorldState::kProxBins;
            s.voxProxStampS = seenT;
            for (int k = 0; k < WorldState::kProxBins; ++k) s.voxProx[k] = prox[k];
            s.voxFanN = FAN ? WorldState::kProxBins : 0;
            s.voxFanCapM = float(std::min(4.5, range - .6));
            if (s.missionPhase != "THINK" && s.missionPhase != "SCAN") std::fill(s.voxFan, s.voxFan + s.voxFanN, -1.f);
            else if (i % 4 == 0)
                for (int k = 0; k < s.voxFanN; ++k)
                    if (std::fabs(std::remainder(k * 5. - yaw, 360.)) <= 35) {
                        // OPEN: over a field nothing confirms the air at its own height past 0.6 m.
                        const float f = float(ray(k * 5., .6, s.voxFanCapM));
                        s.voxFanSeenM[k] = f;
                        s.voxFan[k] = OPEN ? std::min(f, .6f) : f;
                    }
            s.voxValid = true;
            s.voxMoving = std::hypot(vf, vr) > .35;
            s.voxFrames = 20;
            s.voxStampS = t;
            s.voxLegFreeM = OPEN ? std::min(.6f, float(legF)) : float(legF);
            s.voxLegBearingDeg = float(std::fmod(legB + 720, 360));
            ControlCtx cx;
            cx.dt = .05f;
            cx.frameW = 640;
            cx.frameH = 480;
            cx.controller = &ctl;
            ControlCmd k = m.update(s, cx);
            if (!k.valid) k = ControlCmd();
            double gust = wind * .045 * std::sin(t * .9 + wA) * std::sin(t * .31 + 1);
            double hd = yaw * 3.14159265358979 / 180, wf = gust * std::cos(wA - hd), wr = gust * std::sin(wA - hd);
            auto go = [&](double& x, double w) {
                double q = (w - x) * .05 / lag;
                x += std::clamp(q, -acc * .05, acc * .05);
            };
            go(vf, 4 * k.pitch);
            go(vr, 4 * k.roll);
            yaw += k.yaw * 90 * .05;
            // ArduPilot's hold: the commanded motion is a moving position, and the wind pushes the aircraft off IT,
            // against a spring
            hd = yaw * 3.14159265358979 / 180;
            oxv += (gust * 2.2 * std::sin(wA) - 1.6 * ox - 2.2 * oxv) * .05;
            oyv += (gust * 2.2 * std::cos(wA) - 1.6 * oy - 2.2 * oyv) * .05;
            ox += oxv * .05;
            oy += oyv * .05;
            (void)wf;
            (void)wr;
            double de = (std::sin(hd) * vf + std::cos(hd) * vr) * .05 + oxv * .05,
                   dn = (std::cos(hd) * vf - std::sin(hd) * vr) * .05 + oyv * .05;
            e += de;
            n += dn;
            offM = std::max(offM, std::hypot(ox, oy));
            oe += de + drift * std::hypot(de, dn) * std::sin(dA);
            on += dn + drift * std::hypot(de, dn) * std::cos(dA);
            double q = room(e, n, false);
            if (q < nearest) nearest = q;
            if (q < .3 && tHit < 0) {
                tHit = t;
                if (V)
                    printf("%.1f HIT at %.1f,%.1f room %.2f v %.1f,%.1f phase %s | %s\n", t, e, n, q, vf, vr,
                           s.missionPhase.c_str(), m.status().c_str());
                break;
            }
            const std::string& st = m.status();
            if (st.find("BOXED") != st.npos) usedBack = true;
            if (st.find("way round") != st.npos) round = true;
            if (V && i % 60 == 0)
                printf("%.0f (%.1f,%.1f) est %.1f,%.1f hdg %.0f %s | %s\n", t, e, n, oe, on, s.vehYawDeg,
                       s.missionPhase.c_str(), st.c_str());
        }
        std::string r;
        if (tHit >= 0)
            r = "TOUCHED";
        else if (m.finished() && !m.failed())
            r = "there";
        else if (m.finished())
            r = "gave up: " + m.status().substr(m.status().find(':') + 2, 34);
        else
            r = "never ended";
        if (r != "there" && tHit < 0) r = (can ? "COULD: " : "cannot: ") + r;
        r = r + (r == "TOUCHED" ? std::string(" (") + s.missionPhase + ")" : "");
        R[r]++;
        if (ex[r].size() < 7) ex[r].push_back(seed);
        if (r == "there") {
            T += t;
            ++nt;
        }
        if (usedBack) back[r]++;
        back[std::string("kind ") + KN[kind] +
             (r == "there"                 ? " there"
              : r.rfind("TOUCHED", 0) == 0 ? " TOUCHED"
                                           : " not")]++;
        if (V)
            printf(
                "%s can %d kind %s points %zu drift %.2f wind %.0f acc %.1f lag %.2f range %.0f drop %.2f near %.2f "
                "pushed %.2f\n",
                r.c_str(), (int)can, KN[kind], P.size(), drift, wind, acc, lag, range, drop, nearest, offM);
    }
    printf("%d routes, mean %.0f s\n", s1 - s0, T / std::max(1, nt));
    for (auto& k : R) {
        printf("%6d %5.1f%%  %-48s e.g.", k.second, 100. * k.second / (s1 - s0), k.first.c_str());
        for (int q : ex[k.first]) printf(" %d", q);
        puts("");
    }
    for (auto& k : back)
        printf("   %s: %d\n", (k.first.rfind("kind", 0) == 0 ? k.first : "went back, then " + k.first).c_str(),
               k.second);
    int hit = 0;
    for (auto& k : R)
        if (k.first.rfind("TOUCHED", 0) == 0) hit += k.second;
    if (c <= 2) {
        const bool ok = hit == 0 && R["there"] >= 36;
        puts(ok ? "route_mass: ok" : "route_mass: FAILED");
        return ok ? 0 : 1;
    }
    return 0;
}
