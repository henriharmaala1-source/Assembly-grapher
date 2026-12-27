// nav::HomeSearch on a point aircraft: the FC comes home on an odometry that is
// off by a given amount; the place memory answers when the camera is within
// sight of the box's clearing; the marker reads from 9 m up within 6 m.
#include "home_search.hpp"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
using nav::HomeSearch;
using P = HomeSearch::Phase;
static int bad = 0;
static double worstClimb = 0;
static void check(const char* w, bool ok, const std::string& d) { std::printf("  %-66s %s  %s\n", w, ok ? "ok" : "FAIL", d.c_str()); bad += !ok; }
struct World {
    double driftE = 0, driftN = 0;     // truth minus odometry
    double sees = 35;                  // the memory answers this near the box
    double wrongRate = 0;              // of the answers, wrong ones (a look-alike 40 m off)
    double blindFrom = -1, blindTo = -1;
    double takeoverBySomeone = -1;
    double up = 20;                    // the height it comes home at
    double dipAt = -1;                 // ArduPilot starts down on the way, from here
    double fcOffE = 0;                 // the FC believes it is this far from where the odometry says
    bool   lastLeg = false;            // the FC says the mission is on its last leg
    bool   windHolds = false;          // on the mission it gets nowhere: 0.05 m/s
    double windAloft = -1;             // ...above 8 m
    double windUse = -1;               // what standing still takes of its lean, from 3 s on
    bool   climb = false;              // it has only just left the box, straight up; then the mission takes it off
    double lostNear = 0;               // no answers within this of the box (after the first few)
    double charge = -1, perS = 0;      // what is in the battery at the start, and what a second takes
    double vmax = 4;                   // m/s, going anywhere: less against a wind
    bool   tour = false;               // from the box out to 90 m and home, by the odometry...
    double outM = 90;                  // (or this far)
    bool   blinks = false;             // the camera, on the mission: 0.6 s of every 3 without
    double spells = 0;                 // ...and 2.5 s dark this often (s)
    double sag = 0;                    // GUIDED, it flies this much under the height asked for
    double jumpE = 0;                  // ...which is this much off from 60 m out on
    int    few = 1 << 30;              // on the way home so many answers and no more
    double wrongUntil = 1e9;           // (until then)
    double wrongE = 0;                 // every answer is off by this
    bool   wood = false;               // trees 11 m high under it but for 8 m round the box
    bool   strip = false;              // ...and round (40, y)
    bool   trees = false;              // jagged under it, but for a clearing round (40, y)
    bool   lookAlike = false;          // the memory answers everywhere, each time somewhere else
};
struct End { P ph; double e, n, up, t, minUpUnfound; int modeAlt; bool landed; int resumed; double blindClimb; std::string said; double farthest; double crown = 99; double top = 0; double landUp = -1; double lapLow = 99; };
static End fly(const World& w, const HomeSearch::Params& prm = {}) {
    HomeSearch hs(prm);
    HomeSearch::In s;
    double e = w.driftE + 70, n = w.driftN, up = w.up, t = 0, ve = 0, vn = 0;      // truth
    if (w.climb || w.tour) { e = n = 0; up = 2; }
    double jump = 0;
    bool home = false;
    int few = w.few;
    auto mode = HomeSearch::FcMode::MISSION;
    End r{}; r.minUpUnfound = 99;
    unsigned rs = 7;
    std::vector<std::array<double, 3>> been;       // where it has been, in truth
    auto u = [&] { rs = rs * 1664525u + 1013904223u; return double(rs >> 8) / double(1u << 24); };
    HomeSearch::Out last;
    for (int i = 0; i < 20 * 900; ++i) {
        t += 0.05;
        const bool blind = (t > w.blindFrom && t < w.blindTo) || (w.blinks && up > 15 && std::fmod(t, 3.0) < 0.6) || (w.spells > 0 && up > 15 && t > 30 && std::fmod(t, w.spells) < 2.5);
        s = {};
        s.t = t; s.fc = mode; s.airborne = true;
        if (w.tour && e > 60) jump = w.jumpE;
        s.e = e - w.driftE - jump; s.n = n - w.driftN; s.up = up; s.speed = std::hypot(ve, vn); s.valid = !blind;
        s.charge = w.charge < 0 ? -1 : std::max(0.0, w.charge - w.perS * t); s.agl = w.trees && std::fabs(e - 40) > 8 ? std::max(0.5, up - 8 * u()) : w.wood && std::hypot(e, n) > 8 && !(w.strip && std::fabs(e - 40) < 8) ? std::max(0.2, up - 8 - 3 * u()) : up;
        if (s.charge == 0) { r.said += "FELL"; break; }
        s.homeward = w.lastLeg || home; s.windUse = s.windUseUp = t > 3 ? (up > 8 && w.windAloft > 0 ? w.windAloft : w.windUse) : -1;
        s.fcHomeM = std::hypot(e - w.driftE - jump - w.fcOffE, n - w.driftN);
        s.marker = !blind && up < 9.5 && std::hypot(e, n) < std::min(6.0, 0.9 * up); s.markerE = e; s.markerN = n;
        if (!blind && i % 10 == 0 && up > 7) {
            const double d = std::hypot(e, n);
            if (w.lookAlike) { s.fix = true; s.fixE = e + 80 * (u() - 0.5); s.fixN = n + 80 * (u() - 0.5); }
            else if ((d < w.sees || (w.wrongE != 0 && w.wrongUntil < 1e8 && t < w.wrongUntil)) && d > w.lostNear && (!home || few-- > 0)) {
                s.fix = true; s.fixE = e + (t < w.wrongUntil ? w.wrongE : 0) + 0.6 * (u() - 0.5); s.fixN = n + 0.6 * (u() - 0.5);
                if (u() < w.wrongRate) { s.fixE += 40; s.fixN -= 20; }
            }
        }
        if (w.takeoverBySomeone > 0 && t > w.takeoverBySomeone && hs.steering()) mode = HomeSearch::FcMode::OTHER;
        const auto o = hs.step(s);
        if (!o.say.empty()) { r.said += o.say + "; "; if (std::getenv("V")) std::printf("%.0f s (%.0f,%.0f,%.0f) %s\n", t, e, n, up, o.say.c_str()); }
        if (o.mode == HomeSearch::Mode::GUIDED) mode = HomeSearch::FcMode::GUIDED;
        if (o.mode == HomeSearch::Mode::ALT_HOLD) { mode = HomeSearch::FcMode::ALT_HOLD; ++r.modeAlt; }
        if (o.mode == HomeSearch::Mode::LAND) { mode = HomeSearch::FcMode::LAND; if (r.landUp < 0) r.landUp = up; }
        if (o.mode == HomeSearch::Mode::MISSION) { mode = HomeSearch::FcMode::MISSION; ++r.resumed; }
        double te = e, tn = n, tu = up;
        if (mode == HomeSearch::FcMode::MISSION) { te = w.driftE + w.fcOffE; tn = w.driftN; if (std::hypot(te - e, tn - n) < 3) tu = 0; }    // home as the FC has it, and down
        else if (mode == HomeSearch::FcMode::GUIDED && o.target) { te = e + (o.e - hs.e(s)); tn = n + (o.n - hs.n(s)); tu = o.up - w.sag; }
        else if (mode == HomeSearch::FcMode::LAND) { tu = 0; if (hs.phase() != P::EMPTY && hs.phase() != P::DARK) { te = 0; tn = 0; } }
        else if (mode == HomeSearch::FcMode::ALT_HOLD) tu = o.sink ? up - 0.7 : up;
        if (mode == HomeSearch::FcMode::MISSION && w.dipAt > 0 && t > w.dipAt && t < w.blindFrom) tu = 8;
        if (w.tour && mode == HomeSearch::FcMode::MISSION) { home = home || e > w.outM; te = up < 19 ? 0 : home ? jump : w.outM + 10; tn = 0; tu = 20; }
        if (w.climb && mode == HomeSearch::FcMode::MISSION) { te = up > 19.5 ? 200 : 0; tn = 0; tu = 20; }
        const double d = std::hypot(te - e, tn - n), v = std::min(w.windHolds && mode == HomeSearch::FcMode::MISSION ? 0.05 : w.vmax, d);
        ve = d > 1e-6 ? (te - e) / d * v : 0; vn = d > 1e-6 ? (tn - n) / d * v : 0;
        e += ve * 0.05; n += vn * 0.05; up += std::max(w.dipAt > 0 && mode == HomeSearch::FcMode::MISSION ? -4.0 : -1.0, std::min(w.windAloft > 0 ? 2.5 : 1.5, tu - up)) * 0.05;
        if (std::hypot(e, n) > 6) r.minUpUnfound = std::min(r.minUpUnfound, up);
        if (mode == HomeSearch::FcMode::LAND && up < 0.1) { r.landed = true; break; }
        r.farthest = std::max(r.farthest, std::hypot(e, n));
        r.top = std::max(r.top, up);
        if (hs.phase() == P::LAP) r.lapLow = std::min(r.lapLow, up);
        if (w.wood && std::hypot(e, n) > 9) r.crown = std::min(r.crown, up - 11);
        if (hs.phase() == P::YIELDED) break;
        last = o;
        // UP ONLY WHERE IT HAS BEEN: nothing on it looks up.
        double known = -1;
        for (const auto& q : been) if (std::hypot(q[0] - e, q[1] - n) < 2.0) known = std::max(known, q[2]);
        if (known >= 0 && up > known + 0.3) r.blindClimb = std::max(r.blindClimb, up - known);
        if (i % 2 == 0) been.push_back({e, n, up});
    }
    worstClimb = std::max(worstClimb, r.blindClimb);
    r.ph = hs.phase(); r.e = e; r.n = n; r.up = up; r.t = t;
    return r;
}
static std::string str(const End& r) {
    char b[200]; std::snprintf(b, sizeof b, "%s at %.1f,%.1f up %.1f after %.0f s", HomeSearch::name(r.ph), r.e, r.n, r.up, r.t);
    return b;
}
int main() {
    { World w; w.driftE = 1; const End r = fly(w); check("1 m off: lands in the box", r.landed && std::hypot(r.e, r.n) < 0.5, str(r)); }
    { World w; w.driftE = 7.5; const End r = fly(w); check("7.5 m off (the trip that landed on the grass): in the box", r.landed && std::hypot(r.e, r.n) < 0.5, str(r)); }
    for (int a = 0; a < 8; ++a) {
        World w; w.driftE = 60 * std::sin(a * 0.785); w.driftN = 60 * std::cos(a * 0.785);
        const End r = fly(w);
        check("60 m off, any side: circles, finds it, lands in the box", r.landed && std::hypot(r.e, r.n) < 0.5 && r.minUpUnfound > 7, str(r));
    }
    { World w; w.driftE = 20; w.wrongRate = 0.3; const End r = fly(w); check("three answers in ten wrong: still the box", r.landed && std::hypot(r.e, r.n) < 0.5, str(r)); }
    { World w; w.driftE = 25; w.lostNear = 12; const End r = fly(w); check("the match goes quiet 12 m out: down on the last one, not off again", r.landed && std::hypot(r.e, r.n) < 0.5, str(r)); }
    { World w; w.driftN = 200; const End r = fly(w); check("200 m off, never in sight: hovers high, does NOT land", !r.landed && r.ph == P::HOVER && r.up > 19 && r.minUpUnfound > 15, str(r)); }
    { World w; w.driftN = 200; w.lookAlike = true; const End r = fly(w); check("answers that never agree are not believed", !r.landed && r.up > 7, str(r)); }
    // Region 1: seven right answers on the way out ("0 m off") outvoted the first on the way home, 28 m off.
    for (const int few : {1, 2, 4, 1 << 30}) for (const double j : {15.0, -12.0}) { World w; w.tour = true; w.jumpE = j; w.few = few; w.sees = 30; const End r = fly(w);
        check("out by known ground and home with the odometry off: what it knew then is not now", (few < 3 || (r.landed && std::hypot(r.e, r.n) < 0.5)) && r.said.find("position 0 m off") == std::string::npos, str(r) + (few < 3 ? " (" + std::to_string(few) + " answers: not enough to know by)" : "")); }
    { World w; w.driftE = 10; w.wrongE = 28; w.sees = 60; w.wood = true; const End r = fly(w);
      check("answers that all name one wrong place, in the wood: not down among the crowns", r.crown > 2, str(r) + ", " + std::to_string(r.crown).substr(0, 4) + " m over them at least"); }
    // Held up over treetops for want of a marker, with the charge going: it lands, it does not fall.
    { int fell = 0; for (int k = 0; k < 60; ++k) { World w; w.driftE = -14; w.driftN = 18; w.trees = true; w.sees = 17; w.vmax = 2.5; w.charge = 0.30 + 0.0075 * k; w.perS = 0.0045; fell += fly(w).said.find("FELL") != std::string::npos; }
      check("held up over a treetop as the charge ends: down, not falling", fell == 0, std::to_string(fell) + " of 60 fell"); }
    // Region 1: 20 s blind on the way, 90 m off by it; the right answers were taken for impossible.
    { World w; w.driftE = 95; w.blindFrom = 3; w.blindTo = 23; w.sees = 110; w.charge = 0.9; w.perS = 0.004; const End r = fly(w);
      check("95 m off after 20 s blind: the camera's word is taken, and it is home", r.landed && std::hypot(r.e, r.n) < 0.5, str(r)); }
    for (const double dark : {8.0, 20.0}) { World w; w.driftE = 10; w.blindFrom = 3; w.blindTo = 3 + dark; const End r = fly(w);
      check("dark for 8 s: on with the mission; for 20: home from there", r.landed && std::hypot(r.e, r.n) < 0.5 && r.resumed == (dark < 15 ? 1 : 0), str(r) + ", back to the mission " + std::to_string(r.resumed) + " times"); }
    // Region 3: far out on a small pack and home by the rule, the box beyond where home seemed to be: time to look.
    { int in = 0, n = 0, fell = 0; for (const double j : {15.0, 25.0}) for (const double dn : {-15.0, 0.0, 15.0}) for (int k = 0; k < 40; k += 4) {
          World w; w.tour = true; w.outM = 600; w.jumpE = j; w.driftN = dn; w.sees = 14; w.vmax = 3; w.charge = 0.60 + 0.01 * k; w.perS = 0.0027; const End r = fly(w);
          ++n; fell += r.said.find("FELL") != std::string::npos; in += r.landed && std::hypot(r.e, r.n) < 0.5; }
      // (All 60 with twice the reserve; 40 with none. What is left for looking is a choice: HomeSearch::Params::homeSperM.)
      check("far out on a small pack, home some way off: time to look, mostly", in >= 40 && fell == 0, std::to_string(in) + " of " + std::to_string(n) + " home, " + std::to_string(fell) + " fell"); }
    // ONCE ROUND THE BOX, and then the trip.
    { World w; w.tour = true; w.outM = 120; w.charge = 0.95; w.perS = 0.0015; const End r = fly(w); const auto at = r.said.find("round the box: on with");
      check("a lap round the box first, then the trip, then home", r.landed && std::hypot(r.e, r.n) < 0.5 && at != std::string::npos && r.farthest > 115, str(r) + ", " + std::to_string(int(r.farthest)) + " m out"); }
    { World w; w.tour = true; w.outM = 120; w.sag = 1.0; const End r = fly(w); check("...at its height all the way round, flying a metre low in a wind", r.lapLow > 18 && r.lapLow < 30, str(r) + ", " + std::to_string(r.lapLow).substr(0, 4) + " m at the lowest"); }
    { World w; w.tour = true; w.outM = 120; w.charge = 0.5; w.perS = 0.0010; const End r = fly(w); check("...not with half a pack", r.landed && r.said.find("once round") == std::string::npos, str(r)); }
    { World w; w.tour = true; w.outM = 120; w.blindFrom = 45; w.blindTo = 53; const End r = fly(w); check("...the camera dark for 8 s on the lap: level, then the rest of it, the mission, home", r.said.find("round the box: on with") != std::string::npos && r.landed && std::hypot(r.e, r.n) < 0.5 && r.farthest > 115 && r.said.find("blind") != std::string::npos, str(r)); }
    // Over trees the camera blinks. That is not the dark; 2 s now and then is not the end of a trip either.
    { World w; w.tour = true; w.outM = 300; w.blinks = true; const End r = fly(w); check("a camera that blinks over the trees: the whole mission all the same", r.landed && std::hypot(r.e, r.n) < 0.5 && r.farthest > 295, str(r) + ", " + std::to_string(int(r.farthest)) + " m out"); }
    { World w; w.tour = true; w.outM = 300; w.blinks = true; w.spells = 45; const End r = fly(w); check("...and dark for 2.5 s every 45: too", r.landed && std::hypot(r.e, r.n) < 0.5 && r.farthest > 295, str(r) + ", " + std::to_string(int(r.farthest)) + " m out, back to the mission " + std::to_string(r.resumed) + " times"); }
    // Region 2, 9 m/s: a lull over the box, and all its lean at the top. Found out on the way, not up there.
    { World w; w.climb = true; w.windUse = 0.52; w.windAloft = 0.88; const End r = fly(w);
      check("a lull below, too much above: known 14 m up, not at the top, and back into the box", r.landed && std::hypot(r.e, r.n) < 0.5 && r.top < 15, str(r) + ", " + std::to_string(int(r.top)) + " m up at the most"); }
    // Region 7: known 27 m from the box, 28 m up, as the charge ended; 25 was as far as it would go.
    {
        int knew = 0, in = 0, fell = 0;
        for (int k = 0; k < 60; ++k) {
            World w; w.driftE = 24; w.driftN = 24; w.up = 28; w.sees = 36; w.vmax = 1.3; w.charge = 0.40 + 0.003 * k; w.perS = 0.0025;
            const End r = fly(w);
            fell += r.said.find("FELL") != std::string::npos;
            if (r.said.find("knows this ground") == std::string::npos) continue;
            ++knew; in += r.landed && std::hypot(r.e, r.n) < 0.5;
        }
        check("known 34 m from the box as the battery ends, from 28 m up: into it", knew > 20 && in == knew && fell == 0,
              std::to_string(in) + " of the " + std::to_string(knew) + " that knew it, " + std::to_string(fell) + " fell");
    }
    // Region 8: on its way to open ground for want of charge it knew where the box was, and was not asked.
    {
        int knew = 0, in = 0, fell = 0, late = 0;
        for (int k = 0; k < 80; ++k) {
            World w; w.driftE = -14; w.driftN = 18; w.wood = w.strip = true; w.sees = 17; w.vmax = 2.0; w.charge = 0.34 + 0.003 * k; w.perS = 0.0045;
            const End r = fly(w);
            fell += r.said.find("FELL") != std::string::npos;
            late += r.said.find("after all") != std::string::npos;
            if (r.said.find("knows this ground") == std::string::npos) continue;
            ++knew; in += r.landed && std::hypot(r.e, r.n) < 0.5;
        }
        check("known only as it comes down, or looks for a place to: into the box", in == knew && fell == 0 && late > 0,
              std::to_string(in) + " of the " + std::to_string(knew) + " that knew it, " + std::to_string(late) + " late, " + std::to_string(fell) + " fell");
    }
    // Region 2: sure of a wrong place, no marker there; then it is home's own surroundings that are searched.
    for (const double off : {70.0, -70.0, 100.0}) { World w; w.driftE = 14; w.wrongE = off; w.wrongUntil = 30; w.sees = 12; w.charge = 0.9; w.perS = 0.0035; const End r = fly(w);
        check("sure of a place far off, and no box there: back to its own reckoning, and found", r.landed && std::hypot(r.e, r.n) < 0.5, str(r)); }
    // Region 5: known ground 20 m from the box as the charge ran out, and it came down 9.6 m beside it. The
    // charge ends at every moment of the last stretch, from before the ground is known to over the box.
    {
        int knew = 0, in = 0, fell = 0;
        for (int k = 0; k < 60; ++k) {        // against a wind: 1 m/s is what that one made
            World w; w.driftE = 20; w.driftN = 8; w.up = 30; w.sees = 20; w.vmax = 1.0; w.charge = 0.44 + 0.003 * k; w.perS = 0.0022;
            const End r = fly(w);
            fell += r.said.find("FELL") != std::string::npos;
            if (r.said.find("knows this ground") == std::string::npos && r.said.find("marker") == std::string::npos) continue;
            ++knew; in += r.landed && std::hypot(r.e, r.n) < 0.5;
        }
        check("the box known and near as the battery ends: down into it, not beside it", knew > 20 && in == knew && fell == 0,
              std::to_string(in) + " of the " + std::to_string(knew) + " that knew it, " + std::to_string(fell) + " fell");
    }
    { World w; w.driftE = 10; w.blindFrom = 5; w.blindTo = 14; const End r = fly(w); check("blind on the way home: level, up, on with the mission, into the box", r.landed && r.modeAlt > 0 && r.resumed == 1 && std::hypot(r.e, r.n) < 0.5, str(r)); }
    { World w; w.driftE = 10; w.blindFrom = 5; w.blindTo = 55; const End r = fly(w); check("blind for 50 s: level all that time, then home", r.landed && std::hypot(r.e, r.n) < 0.5, str(r)); }
    // DARK FOR A MINUTE: down where it is, not till the battery's end.
    { World w; w.driftE = 10; w.blindFrom = 5; w.blindTo = 9999; const End r = fly(w); check("blind for good: a minute level, then down slowly", r.landed && r.ph == P::DARK && r.t > 5 + 60 && r.t < 5 + 60 + 50, str(r)); }
    { World w; w.driftE = 10; w.trees = true; w.blindFrom = 5; w.blindTo = 9999; const End r = fly(w); check("...over a wood: a crown under it is not the ground, no LAND up there", r.landed && r.landUp < 4, str(r) + ", LAND from " + std::to_string(r.landUp).substr(0, 4) + " m"); }
    { World w; w.driftE = 10; w.blindFrom = 5; w.blindTo = 67; const End r = fly(w); check("...seeing again before it is lower than its trip: home", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("NOT COMING BACK") != std::string::npos, str(r)); }
    { World w; w.driftE = 60; w.blindFrom = 5; w.blindTo = 78; const End r = fly(w); check("...seeing again low: down there, seeing, and not up again", r.landed && r.ph == P::DARK && r.said.find("low: landing here") != std::string::npos && std::hypot(r.e, r.n) > 20, str(r)); }
    { World w; w.driftE = 10; w.up = 28; w.blindFrom = 16; w.blindTo = 86; const End r = fly(w); check("...low, and it knows the ground: over to its box, no higher for it", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("after all") != std::string::npos, str(r)); }
    { World w; w.driftE = 10; w.fcOffE = 15; const End r = fly(w); check("the FC thinks it is home 15 m before the odometry does: not down there", r.landed && std::hypot(r.e, r.n) < 0.5 && r.minUpUnfound > 7, str(r)); }
    { World w; w.driftN = 200; w.charge = 0.9; w.perS = 0.002; const End r = fly(w); check("the box never found: down before the battery is empty, not falling", r.landed && r.ph == P::EMPTY && r.said.find("FELL") == std::string::npos && r.t > 380, str(r)); }
    { World w; w.driftN = 200; w.trees = true; w.charge = 0.9; w.perS = 0.012; const End r = fly(w); check("...over trees: to the clearing it passed, not through a crown", r.landed && r.ph == P::EMPTY && r.said.find("open ground") != std::string::npos && std::fabs(r.e - 40) < 8, str(r)); }
    { World w; w.driftE = 10; w.blindFrom = 5; w.blindTo = 9999; w.charge = 0.2; w.perS = 0.002; const End r = fly(w); check("blind for good, the battery's end first: down slowly then", r.landed && r.ph == P::EMPTY && r.said.find("blind: down slowly") != std::string::npos && r.said.find("FELL") == std::string::npos, str(r)); }
    { World w; w.driftE = 10; w.windHolds = true; w.charge = 0.5; w.perS = 0.004; const End r = fly(w); check("the charge for the way home left: breaks off the mission for it", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("CHARGE LEFT") != std::string::npos, str(r)); }
    { World w; w.driftE = 10; w.charge = 0.9; w.perS = 0.001; const End r = fly(w); check("...and with charge to spare is left alone", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("CHARGE") == std::string::npos, str(r)); }
    for (const bool last : {true, false}) {
        World w; w.driftE = -20; w.lastLeg = last; w.sees = 15;      // on the way home it flies over its box, and on by 20 m
        const End r = fly(w);
        check(last ? "over its box on the last leg, 20 m off: knows the ground, to the box" : "...in mid-mission: remembers how far off it is, no more",
              r.landed && std::hypot(r.e, r.n) < 0.5 && (r.said.find("KNOWN GROUND") != std::string::npos) == last, str(r));
    }
    { World w; w.driftE = 10; w.windHolds = true; const End r = fly(w); check("held by the wind on the mission: home, not hanging there", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("NO HEADWAY") != std::string::npos && r.t < 200, str(r)); }
    { World w; w.driftE = 10; w.windUse = 0.85; const End r = fly(w); check("too much wind to come back against: home at once", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("TOO MUCH WIND") != std::string::npos, str(r)); }
    { World w; w.climb = true; w.windUse = 1.1; const End r = fly(w); check("...known on the climb: back down into the box, from there", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("back down into the box") != std::string::npos && r.farthest < 1 && r.t < 60, str(r)); }
    { World w; w.climb = true; w.windUse = 0.4; const End r = fly(w); check("...a wind it can fly in: feels it, then up and off", r.said.find("fit to fly in") != std::string::npos && r.farthest > 100 && r.landed, str(r)); }
    { World w; w.driftE = 10; w.windUse = 0.5; const End r = fly(w); check("...a wind it can fly against: on with it", r.landed && r.said.find("TOO MUCH WIND") == std::string::npos, str(r)); }
    { World w; w.driftE = 10; w.windUse = 0.9; w.lastLeg = true; const End r = fly(w); check("...and on its way home anyway: left to it", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("TOO MUCH WIND") == std::string::npos, str(r)); }
    { World w; w.driftE = 10; const End r = fly(w); check("...and a mission that gets on is left alone", r.landed && r.said.find("NO HEADWAY") == std::string::npos, str(r)); }
    { World w; w.driftE = 30; w.takeoverBySomeone = 25; const End r = fly(w); check("someone changes the mode: it lets go", r.ph == P::YIELDED, str(r)); }
    { World w; w.driftE = 6; w.up = 4; w.sees = 0;
      HomeSearch::Params q; q.lookS = 4; q.ringStepM = 5; q.ringMaxM = 10; q.giveUpS = 180;     // kestrel sitl --tour's
      const End r = fly(w, q); check("a tour home 4 m up, 6 m off: found at that height", r.landed && std::hypot(r.e, r.n) < 0.5, str(r)); }
    { World w; w.driftE = 10; w.dipAt = 4; w.blindFrom = 6; w.blindTo = 12; const End r = fly(w); check("blind low, among branches: back the way it came, then the box", r.landed && std::hypot(r.e, r.n) < 0.5 && r.said.find("back the way it came") != std::string::npos, str(r)); }
    { char d[48]; std::snprintf(d, sizeof d, "at most %.1f m over its own track", worstClimb); check("never up where it has not been, in any of them", worstClimb < 0.5, d); }
    std::printf(bad ? "%d FAILED\n" : "home_search_check: all passed\n", bad);
    return bad != 0;
}
