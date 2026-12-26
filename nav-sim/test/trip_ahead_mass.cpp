// A station trip over a wood whose tops reach the height it flies at: random
// treetops, a line that drifts, gusts, a forward camera that sees 43 deg to each
// side and 15 m. The FC flies the line (AUTO) and looks at nothing; HomeSearch,
// given the camera's ring, brakes, steps past and goes on.
//   trip_ahead_mass [FROM TO [v]]
// It fails if the ring does not take away nine contacts in ten, or if fewer trips
// than nine in ten of those it flies end in the box.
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
struct Result { int touched = 0; double nearest = 99, t = 0, d = 0, up = 0; bool landed = false, whole = false; P ph = P::IDLE; int detours = 0; std::string said; };
static Result fly(int seed, bool eyes, bool V) {
    std::mt19937 g(unsigned(seed) * 7919u + 5);
    auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
    std::mt19937 gw(unsigned(seed) + 77u);
    std::normal_distribution<double> G(0, 1);
    struct Tree { double e, n, r; };
    std::vector<Tree> trees;
    const double every = U(14, 45);                       // a treetop per this many metres squared
    const int nT = int(300.0 * 300.0 / (every * every));
    for (int i = 0; i < nT; ++i) {
        Tree q{U(-150, 150), U(-150, 150), U(0.3, 2.2)};
        if (std::hypot(q.e, q.n) > 14 + q.r) trees.push_back(q);
    }
    const double dir = U(0, 6.283), L = U(50, 110), wind = U(0, 8), wd = U(0, 6.283), driftA = U(0, 6.283), driftRate = U(0, 0.12);
    std::vector<std::pair<double, double>> wps;
    for (int k = 0; k < 3; ++k) wps.push_back({L * std::sin(dir + 0.9 * k), L * std::cos(dir + 0.9 * k)});
    wps.push_back({0, 0});
    size_t wp = 0;
    HomeSearch hs;
    double e = 0, n = 0, up = 20, ve = 0, vn = 0, oe = 0, on = 0, hdg = dir / 0.0174533, yawRate = 0, t = 0, gE = 0, gN = 0, turnTo = 0;
    FM mode = FM::MISSION, want = mode;
    double wantT = 0;
    bool in = false;
    Result r;
    std::vector<float> ring;
    HomeSearch::Out o;
    const double dt = 0.05, lag = U(0.1, 0.5), charge0 = U(0.6, 1.0);
    for (int i = 0; i < 20 * 1500; ++i) {
        t += dt;
        // the camera, 10 a second
        if (eyes && i % 2 == 0) {
            ring.assign(72, -1.f);
            for (int b = 0; b < 72; ++b) {
                const double rel = std::remainder(b * 5.0, 360.0);
                if (std::fabs(rel) > 43) continue;
                double best = 1e9;
                for (double f : {-2.0, 0.0, 2.0}) {
                    const double a = (hdg + rel + f) * 0.0174533, ue = std::sin(a), un = std::cos(a);
                    for (const Tree& q : trees) {
                        const double x = (q.e - e) * ue + (q.n - n) * un, y = std::fabs((q.e - e) * un - (q.n - n) * ue);
                        if (x > 0 && y < q.r) best = std::min(best, x - std::sqrt(q.r * q.r - y * y));
                    }
                }
                if (best < 15 && U(0, 1) > 0.1) ring[size_t(b)] = float(std::max(0.3, best * (1 + 0.02 * G(gw))));
            }
        }
        HomeSearch::In s;
        const double d = std::hypot(e, n);
        s.t = t; s.fc = mode; s.airborne = true;
        s.e = oe; s.n = on; s.up = up; s.speed = std::hypot(ve, vn); s.valid = true;
        s.vE = ve; s.vN = vn; s.heading = hdg;
        s.ring = eyes && i % 2 == 0 ? &ring : nullptr;
        s.fcHomeM = std::hypot(oe, on); s.charge = std::max(0.0, charge0 - 0.0026 * t);      // SITL's, on the 3 kg quad
        s.marker = up < 10 && d < 0.9 * up; s.markerE = e; s.markerN = n;
        if (i % 10 == 0 && up > 7 && d < 30 && U(0, 1) < 0.7) { s.fix = true; s.fixE = e + U(-.5, .5); s.fixN = n + U(-.5, .5); }
        o = hs.step(s);
        if (!o.say.empty()) {
            r.said += o.say + "; ";
            r.detours += o.say.find("IN THE WAY") != std::string::npos;
            if (V) std::printf("%6.1f s (%.1f,%.1f,%.0f) %.1f m/s %s\n", t, e, n, up, s.speed, o.say.c_str());
        }
        const auto ask = [&](FM m) { if (want != m) { want = m; wantT = t + lag; } };
        switch (o.mode) {
        case HomeSearch::Mode::GUIDED: ask(FM::GUIDED); break;
        case HomeSearch::Mode::ALT_HOLD: ask(FM::ALT_HOLD); break;
        case HomeSearch::Mode::LAND: ask(FM::LAND); break;
        case HomeSearch::Mode::MISSION: ask(FM::MISSION); break;
        case HomeSearch::Mode::BRAKE: ask(FM::BRAKE); break;
        case HomeSearch::Mode::NONE: break;
        }
        if (want != mode && t >= wantT) mode = want;
        // the FC: where to, in ITS frame, at what acceleration
        double te = 0, tn = 0, acc = 1.0, tu = up;
        if (mode == FM::MISSION) {
            while (wp + 1 < wps.size() && std::hypot(wps[wp].first - oe, wps[wp].second - on) < 2) ++wp;
            te = wps[wp].first - oe; tn = wps[wp].second - on;
            if (std::hypot(te, tn) > 3) turnTo = std::atan2(te, tn) / 0.0174533;
        } else if (mode == FM::GUIDED && o.target) {
            te = o.e - hs.e(s); tn = o.n - hs.n(s); tu = o.up;
            turnTo = o.turn ? o.yaw : 0;
        } else if (mode == FM::LAND) { te = -e; tn = -n; tu = 0; }
        else if (mode == FM::BRAKE) acc = 3.0;
        const double wv = std::hypot(te, tn), q = wv > 1e-6 ? std::min(5.0, std::min(wv, std::sqrt(2 * 0.7 * acc * wv))) : 0;
        // (SITL holds a hover within 0.25 m in 6 m/s of gusting wind: what a gust leaves is slow.)
        gE += dt * (-gE / 3) + 0.025 * wind * G(gw) * std::sqrt(dt); gN += dt * (-gN / 3) + 0.025 * wind * G(gw) * std::sqrt(dt);
        const double we = (wv > 1e-6 ? te / wv * q : 0) + gE + 0.03 * wind * std::sin(wd), wn = (wv > 1e-6 ? tn / wv * q : 0) + gN + 0.03 * wind * std::cos(wd);
        const double de = we - ve, dn = wn - vn, dv = std::hypot(de, dn), k = dv > acc * dt ? acc * dt / dv : 1;
        ve += de * k; vn += dn * k;
        const double yr = std::max(-60.0, std::min(60.0, 3 * std::remainder(turnTo - hdg, 360.0)));
        yawRate += std::max(-120 * dt, std::min(120 * dt, yr - yawRate)); hdg += yawRate * dt;
        up += dt * std::max(-1.0, std::min(1.0, tu - up));
        e += ve * dt; n += vn * dt;
        oe += ve * dt * (1 + driftRate * std::sin(driftA + t * 0.03)); on += vn * dt * (1 + driftRate * std::cos(driftA + t * 0.03));
        double cl = 99;
        if (up > 10) for (const Tree& a : trees) cl = std::min(cl, std::hypot(a.e - e, a.n - n) - a.r);
        r.nearest = std::min(r.nearest, cl);
        if (cl < 0.3 && !in) { in = true; ++r.touched; if (V) std::printf("%6.1f s TOUCHED at (%.1f,%.1f) %.1f m/s, %s\n", t, e, n, std::hypot(ve, vn), HomeSearch::name(hs.phase())); }
        if (cl > 1) in = false;
        if (up < 0.1) { r.landed = true; break; }
        if (hs.phase() == P::HOVER && r.said.size() > 4 && s.speed < 0.5 && t > 1200) break;
    }
    r.whole = wp + 1 >= wps.size();
    r.t = t; r.d = std::hypot(e, n); r.up = up; r.ph = hs.phase();
    return r;
}
int main(int c, char** v) {
    const int s0 = c > 2 ? std::atoi(v[1]) : 0, s1 = c > 2 ? std::atoi(v[2]) : 300;
    const bool V = c > 3;
    int touched[2] = {0, 0}, box[2] = {0, 0}, close = 0, det = 0, whole = 0, flat = 0, laps = 0;
    std::map<std::string, std::vector<int>> ex;
    double T[2] = {0, 0};
    for (int s = s0; s < s1; ++s)
        for (int eyes = V ? 1 : 0; eyes < 2; ++eyes) {
            const Result r = fly(s, eyes != 0, V);
            touched[eyes] += r.touched > 0;
            const bool in = r.landed && r.d < 1.0;
            box[eyes] += in; T[eyes] += r.t;
            if (eyes) {
                close += r.nearest < 0.6; flat += r.said.find("AT ITS END") != std::string::npos; det += r.detours; whole += r.whole; laps += r.said.find("once round the box") != std::string::npos;
                if (r.touched) ex["touched something"].push_back(s);
                if (r.said.find("AT ITS END") != std::string::npos) ex["the battery at its end first"].push_back(s);
                if (!in) ex[r.landed ? "landed off the box" : std::string("ends: ") + HomeSearch::name(r.ph)].push_back(s);
            }
        }
    const int N = s1 - s0;
    std::printf("%d trips: touched a treetop %d without the camera, %d with it (%d nearer than 0.6 m); in the box %d, %d; %.0f s, %.0f s on average; "
                "%.1f stops a trip, the whole mission flown by %d; the battery's end came first for %d; %d went round the box first\n", N, touched[0], touched[1], close, box[0], box[1], T[0] / N, T[1] / N, double(det) / N, whole, flat, laps);
    for (auto& [k, q] : ex) {
        std::printf("   %-50s %4zu  e.g.", k.c_str(), q.size());
        for (size_t i = 0; i < std::min<size_t>(8, q.size()); ++i) std::printf(" %d", q[i]);
        std::printf("\n");
    }
    const bool ok = V || (touched[1] * 10 <= touched[0] && box[1] * 10 >= N * 9 && flat * 50 <= N && laps * 10 >= N * 9);
    std::printf(ok ? "trip_ahead_mass: ok\n" : "trip_ahead_mass: FAILED\n");
    return !ok;
}
