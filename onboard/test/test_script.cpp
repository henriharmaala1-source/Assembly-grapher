// MISSION SCRIPTS end to end: text -> compiler -> .kmb bytes -> loader ->
// SCRIPT mode flying a point-mass aircraft through the REAL MissionController.
//
//   compile      a good program compiles; mistakes are errors with a line
//   loader       a damaged or tampered .kmb is refused, never interpreted
//   goto         a place 10 m away is reached and the program moves on
//   seen         `let p = seen person`: a box low in the image, at altitude,
//                becomes a ground position on the right bearing at the right
//                range -- and a path written relative to it is flown
//   handlers     battery low fires `on`, which hands RTL to the FC
//   failure      a goto that cannot finish takes its else; without one the
//                program STOPS (hovers), it does not carry on
//   fence        leaving the fence stops it
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "control_mode.hpp"
#include "mission_compile.hpp"
#include "mission_program.hpp"
#include "modes.hpp"
#include "script_mode.hpp"

static int fails = 0;
static void check(const std::string& what, bool ok, const std::string& got = "") {
    std::printf("  %-60s %s  %s\n", what.c_str(), ok ? "ok  " : "FAIL", got.c_str());
    if (!ok) ++fails;
}

static kms::Program compileOk(const std::string& src) {
    kms::CompileResult r = kms::compile(src, "test.kms");
    if (!r.ok) std::printf("%s", r.report("test.kms").c_str());
    // Through the bytes, as the Pi gets it.
    kms::Program p;
    std::string err;
    if (!kms::deserialize(kms::serialize(r.program), p, &err)) std::printf("load: %s\n", err.c_str());
    return p;
}

// A point-mass aircraft: pitch -> forward speed (lagged), yaw -> yaw rate. The
// corridor is always open, the estimate is the truth.
struct Sim {
    WorldState s;
    Controller ctl;
    float v = 0.f, vr = 0.f;       // forward and rightward speed
    double t = 0;
    void init() {
        s.estValid = true; s.estEphM = 0.5f;
        s.vehAltM = 5.f; s.vehBattery = 0.9f; s.vehLink = true; s.vehArmed = true;
        s.corridorValid = true; s.corridorOpen = 1.f; s.corridorOffset = 0.f;
        s.missionGo = true;
    }
    void step(ScriptMode& m, int frameW = 640, int frameH = 480) {
        const float dt = 0.05f;
        t += dt;
        s.tickMonoS = t; s.corridorStampS = t;
        ControlCtx c; c.dt = dt; c.frameW = frameW; c.frameH = frameH;
        c.controller = &ctl;
        const ControlCmd cmd = m.update(s, c);
        if (cmd.valid) {
            s.vehYawDeg += cmd.yaw * 90.f * dt;
            while (s.vehYawDeg >= 360.f) s.vehYawDeg -= 360.f;
            while (s.vehYawDeg < 0.f) s.vehYawDeg += 360.f;
            v += (cmd.pitch * 4.f - v) * dt / 0.35f;
            vr += (cmd.roll * 4.f - vr) * dt / 0.35f;
            s.vehAltM = std::max(0.f, s.vehAltM + cmd.throttle * 1.5f * dt);   // 1.5 m/s at full
        } else {
            v *= 0.9f; vr *= 0.9f;
        }
        const float a = s.vehYawDeg * 3.14159265f / 180.f;
        s.estPe += std::sin(a) * v * dt + std::cos(a) * vr * dt;
        s.estPn += std::cos(a) * v * dt - std::sin(a) * vr * dt;
        s.estSpeed = std::fabs(v); s.vehGroundspeed = std::fabs(v);
    }
};

static ScriptMode::Params params() {
    ScriptMode::Params p;
    p.mission.useMap = false;          // corridor only: open everywhere
    p.mission.settleSec = 0.3f;
    p.detHfovDeg = 60.f;
    p.detTiltDeg = -30.f;              // looking down 30 deg
    return p;
}

int main() {
    std::printf("mission scripts\n");

    // ------------------------------------------------------------ compile
    {
        kms::CompileResult r = kms::compile(
            "fence 30 m\nlet a = enu(40, 0)\ngoto b\nclimb 3 s\nresume\n", "bad.kms");
        int errs = 0;
        for (const auto& d : r.diags) errs += d.error;
        check("mistakes are errors, each with its line", !r.ok && errs == 4,
              std::to_string(errs) + " errors");
        const std::string rep = r.report("bad.kms");
        check("  ...and the fence one names the place and distance",
              rep.find("bad.kms:2:") != std::string::npos && rep.find("40.0 m") != std::string::npos);
    }

    // ------------------------------------------------------------- loader
    {
        kms::CompileResult r = kms::compile("let a = enu(5, 0)\ngoto a\nland\n", "t");
        std::vector<uint8_t> b = kms::serialize(r.program);
        kms::Program p; std::string err;
        check("a compiled program loads back", kms::deserialize(b, p, &err), err);
        std::vector<uint8_t> bad = b; bad[bad.size() / 2] ^= 0x40;
        check("one flipped bit is refused (checksum)", !kms::deserialize(bad, p, &err), err);
        // Tampered AND re-checksummed: an out-of-range jump must still be caught.
        kms::Program evil = r.program;
        evil.code[0].jump = 999;
        check("an out-of-range jump is refused even with a valid checksum",
              !kms::deserialize(kms::serialize(evil), p, &err), err);
        std::vector<uint8_t> trunc(b.begin(), b.begin() + long(b.size() - 3));
        check("a truncated file is refused", !kms::deserialize(trunc, p, &err), err);
    }

    // --------------------------------------------------------------- goto
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("let a = enu(10, 0)\ngoto a radius 1 m\nhold 1 s\nend\n"), &err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 0.f;            // facing north; the place is east
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 120 && !m.finished(); ++i) sim.step(m);
        const double d = std::hypot(sim.s.estPe - 10.0, sim.s.estPn);
        char b[96]; std::snprintf(b, sizeof b, "%.2f m off, %.0f s, %s", d, sim.t, m.status().c_str());
        check("goto reaches a place 10 m away (turns to it first)", m.finished() && !m.failed() && d < 1.6, b);
    }

    // ------------------------------- `nav direct`'s DEPTH BRAKE: something in
    // the way. A goto 20 m north; at 10 m north a 0.8 m object comes into the
    // track as the aircraft nears it, stays 6 s and goes. The proximity scan
    // is what the depth camera would give: the object's near face in its bin,
    // 20 m (clear) elsewhere across the 87 deg view, unknown behind.
    for (int sidewaysCase = 0; sidewaysCase < 2; ++sidewaysCase) {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("nav direct\nlet a = enu(0, 20)\ngoto a radius 1 m\nend\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        // Case 1: the same object 1.5 m to the side of the track -- not in the
        // corridor, and the brake must not touch it.
        const double ox = sidewaysCase ? 1.5 : 0.0, oy = 10.0, rad = 0.4;
        double appearT = -1, goneT = -1, closest = 1e9, brakedS = 0;
        for (int i = 0; i < 20 * 90 && !m.finished(); ++i) {
            const double dx = ox - sim.s.estPe, dy = oy - sim.s.estPn, dist = std::hypot(dx, dy);
            if (appearT < 0 && dist < 7.0) appearT = sim.t;
            const bool there = appearT >= 0 && sim.t - appearT < 6.0;
            if (appearT >= 0 && !there && goneT < 0) goneT = sim.t;
            sim.s.voxProxN = WorldState::kProxBins;
            sim.s.voxProxStampS = sim.t;
            const double brg = std::atan2(dx, dy) * 180.0 / 3.14159265358979;
            const double rel = std::fmod(brg - sim.s.vehYawDeg + 720.0, 360.0);
            for (int k = 0; k < WorldState::kProxBins; ++k) {
                const double a = std::fmod(k * 5.0 + 180.0, 360.0) - 180.0;
                sim.s.voxProx[k] = std::fabs(a) <= 43.5 ? 20.f : -1.f;
            }
            if (there) sim.s.voxProx[int(std::lround(rel / 5.0)) % WorldState::kProxBins] = float(dist - rad);
            sim.step(m);
            if (there) closest = std::min(closest, std::hypot(ox - sim.s.estPe, oy - sim.s.estPn) - rad);
            if (m.status().find("BRAKE") != std::string::npos) brakedS += 0.05;
        }
        const double d = std::hypot(sim.s.estPe, sim.s.estPn - 20.0);
        char b[200];
        std::snprintf(b, sizeof b, "nearest %.2f m while there; braked %.1f s; ends %.2f m off at %.0f s; %s", closest,
                      brakedS, d, sim.t, m.status().c_str());
        if (!sidewaysCase)
            check("nav direct: brakes for something in the track, goes on once it has gone",
                  closest > 1.5 && brakedS > 3.0 && m.finished() && !m.failed() && d < 1.6, b);
        else
            check("nav direct: does not brake for something beside the track", brakedS == 0.0 && m.finished() && d < 1.6,
                  b);
    }

    // A CAREFUL LEG ENDS STANDING. An airframe that brakes at 1 m/s^2 (the dock's
    // ArduPilot settings), 1.2 m/s of cruise, a certified leg of 2.5 m: how far
    // past the leg's end does it come to rest?
    for (const bool slow : {false, true}) {
        MissionController::Params mp;
        mp.useMap = false; mp.useVoxel = true; mp.settleSec = 0.3f; mp.cruise = 0.3f;
        if (!slow) mp.voxSlowM = 0.f;
        MissionController mc(mp);
        WorldState w;
        w.estValid = true; w.estEphM = 0.3f; w.vehAltM = 5.f; w.vehArmed = true; w.vehLink = true; w.missionGo = true;
        mc.enable(true);
        double t = 0, v = 0, y = 0, legEnd = -1, rest = -1;
        for (int i = 0; i < 20 * 40 && rest < 0; ++i) {
            t += 0.05;
            w.tickMonoS = t; w.estPn = y; w.estSpeed = float(v);
            w.voxValid = true; w.voxMoving = false; w.voxFrames = 20; w.voxStampS = t;
            w.voxLegFreeM = legEnd < 0 ? 3.0f : 0.f; w.voxLegBearingDeg = 0.f; w.voxBlocked = false;
            const ControlCmd c = mc.update(w, 0.05f);
            if (mc.phase() == MissionController::Phase::MOVE && legEnd < 0) legEnd = y + 2.5;
            const double want = 4.0 * c.pitch;
            v += std::max(-1.0 * 0.05, std::min(1.0 * 0.05, want - v));
            y += v * 0.05;
            if (legEnd > 0 && mc.phase() != MissionController::Phase::MOVE && v < 0.02) rest = y - legEnd;
        }
        char d[64]; std::snprintf(d, sizeof d, "comes to rest %.2f m past the leg's end", rest);
        if (slow) check("a careful leg ends standing, inside its margin", rest > -0.3 && rest < 0.25, d);
        else      check("  (flown at cruise to its end it ran on)", rest > 0.5, d);
    }

    // THE WAY ROUND. A world of round posts, seen as the depth camera sees it
    // (87 deg ahead, from where the aircraft is) and certified as the voxel
    // layer would: the longest straight leg with 0.6 m of room, nearest the goal.
    //   0  a tree in the track that stays
    //   1  the same, with the way round switched off: it stands there (the bug)
    //   2  a pocket: walls ahead and to both sides, 5 m deep, open only behind
    //   3  walled in all round: it must give up and say so
    //   4  a fork: a corridor that leads the right way and is shut 14 m on, with
    //      an opening in its side 9 m back, passed on the way in. Only a drone
    //      that remembers the opening gets out
    //   5  two openings back, the nearer one a dead end itself: then the other
    // Each once by the places it remembers alone, and once with the small map of walls
    // (local_route.hpp): then it need not go back, only get there.
    for (const bool map : {false, true})
    for (int world = 0; world < 6; ++world) {
        struct Post { double e, n, r; };
        std::vector<Post> posts;
        auto wall = [&](double e0, double n0, double e1, double n1) {
            const double L = std::hypot(e1 - e0, n1 - n0);
            for (double t = 0; t <= L; t += 0.2) posts.push_back({e0 + (e1 - e0) * t / L, n0 + (n1 - n0) * t / L, 0.15});
        };
        if (world <= 1) posts.push_back({0.1, 10.0, 0.4});
        if (world == 2) { wall(-2.0, 12, 2.0, 12); wall(-2.0, 7, -2.0, 12); wall(2.0, 7, 2.0, 12); }
        if (world == 3) { wall(-2.5, 5, 2.5, 5); wall(-2.5, -3, -2.5, 5); wall(2.5, -3, 2.5, 5); wall(-2.5, -3, 2.5, -3); }
        if (world >= 4) {
            // The corridor: 3.6 m wide, x -1.8..1.8, from y -2 to its end at 16.
            wall(-1.8, 16, 1.8, 16); wall(-1.8, -2, 1.8, -2);
            wall(-1.8, -2, -1.8, 16);
            if (world == 4) { wall(1.8, -2, 1.8, 4); wall(1.8, 8, 1.8, 16); }
            if (world == 5) {
                wall(1.8, -2, 1.8, 1); wall(1.8, 5, 1.8, 7); wall(1.8, 11, 1.8, 16);
                wall(1.8, 7, 7, 7); wall(1.8, 11, 7, 11); wall(7, 7, 7, 11);      // the nearer opening: a closet
            }
        }
        // Metres free from (e,n) along a bearing for a body of radius `body`.
        auto ray = [&](double e, double n, double brgDeg, double body, double upTo) {
            const double a = brgDeg * 3.14159265358979 / 180, de = std::sin(a), dn = std::cos(a);
            double free = upTo;
            for (const Post& q : posts) {
                const double x = q.e - e, y = q.n - n, along = x * de + y * dn, R = q.r + body;
                const double across2 = x * x + y * y - along * along;
                if (along <= 0 || across2 >= R * R) continue;
                free = std::min(free, std::max(0.0, along - std::sqrt(R * R - across2)));
            }
            return free;
        };
        ScriptMode::Params p = params();
        p.mission.useVoxel = true;
        p.wayRound = world != 1;
        p.route.on = map;
        const std::string how = map ? " (with the small map)" : "";
        ScriptMode m(p);
        std::string err;
        m.load(compileOk(std::string("fence 60 m\nnav direct\nlet a = enu(0, ") + (world >= 4 ? "24" : "20") + ")\ngoto a radius 1 m\nend\n"), &err);
        const double goalN = world >= 4 ? 24.0 : 20.0;
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        double closest = 1e9;
        bool back = false, round = false;
        for (int i = 0; i < 20 * 900 && !m.finished(); ++i) {
            WorldState& s = sim.s;
            s.voxProxN = WorldState::kProxBins; s.voxProxStampS = sim.t;
            for (int k = 0; k < WorldState::kProxBins; ++k) {
                const double a = std::fmod(k * 5.0 + 180.0, 360.0) - 180.0;
                double d = 20.0;
                for (double o : {-2.0, -1.0, 0.0, 1.0, 2.0}) d = std::min(d, ray(s.estPe, s.estPn, s.vehYawDeg + a + o, 0.0, 20.0));
                s.voxProx[k] = std::fabs(a) <= 43.5 ? float(d) : -1.f;
            }
            double best = 0, bestB = s.vehYawDeg, bestOff = 1e9;
            for (double o = -40; o <= 40; o += 5) {
                const double f = ray(s.estPe, s.estPn, s.vehYawDeg + o, 0.6, 4.5);
                const double g = std::fabs(std::remainder(s.vehYawDeg + o - s.missionGoalBearing, 360.0));
                if (f >= 1.5 && g < bestOff) { best = f; bestB = s.vehYawDeg + o; bestOff = g; }
            }
            s.voxValid = true; s.voxMoving = false; s.voxFrames = 20; s.voxStampS = sim.t;
            s.voxLegFreeM = float(best); s.voxLegBearingDeg = float(std::fmod(bestB + 360.0, 360.0));
            sim.step(m);
            for (const Post& q : posts) closest = std::min(closest, std::hypot(q.e - s.estPe, q.n - s.estPn) - q.r);
            back = back || m.status().find("BOXED IN") != std::string::npos;
            round = round || m.status().find("way round") != std::string::npos;
        }
        const double d = std::hypot(sim.s.estPe, sim.s.estPn - goalN);
        char b[220];
        std::snprintf(b, sizeof b, "nearest %.2f m; ends %.2f m off at %.0f s; %s%s%s", closest, d, sim.t,
                      round ? "went round; " : "", back ? "went back; " : "", m.status().c_str());
        if (world == 0) check("way round: a tree that stays is flown past" + how, m.finished() && !m.failed() && d < 1.6 && closest > 0.4 && round, b);
        const double home = std::hypot(sim.s.estPe, sim.s.estPn);
        if (world == 1) check("way round off: it stands behind the tree until the goto gives up", m.failed() && d > 8.0, b);
        // GIVING UP IS NOT LANDING: back where it began, by its own track, and there it hovers.
        if (world == 1 || world == 3)
            check(world == 1 ? "  ...then goes back to where it began, and hovers" : "  ...and is back where it began, hovering",
                  m.failed() && home < 1.2 && sim.s.fcRequest == WorldState::FcRequest::NONE &&
                      m.status().find("back where it began") != std::string::npos, std::to_string(home) + " m: " + m.status());
        if (world == 2) check("way round: out of a pocket by its own track, and past it" + how, m.finished() && !m.failed() && d < 1.6 && closest > 0.4 && (back || map), b);
        if (world == 4) check("way round: back to the opening it passed, and out" + how, m.finished() && !m.failed() && d < 1.6 && closest > 0.3 && (back || map), b);
        if (world == 5) check("way round: the nearer opening is a closet: back again, to the other" + how, m.finished() && !m.failed() && d < 1.6 && closest > 0.3 && (back || map), b);
        if (world == 3) check("way round: walled in, it gives up and says why" + how, m.failed() && closest > 0.3 && m.status().find("no way round") != std::string::npos, b);
    }

    // A POINT ON THE WAY INSIDE A TREE: near is past it, and on. The LAST point is
    // still a place to be: blocked, it is looked for a way to.
    for (const bool last : {false, true}) {
        ScriptMode::Params bp = params();
        bp.mission.useVoxel = true;
        ScriptMode m(bp);
        std::string err;
        m.load(compileOk(std::string("fence 60 m\nnav direct\nlet a = enu(0, 12)\nlet b = enu(-12, 9)\ngoto a radius 1 m\n") +
                         (last ? "" : "goto b radius 1 m\n") + "end\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        double closest = 1e9;
        const auto room = [](double e, double n) { return std::hypot(e, n - 12.0) - 1.0; };      // a trunk 2 m across, on `a`
        for (int i = 0; i < 20 * 120 && !m.finished(); ++i) {
            WorldState& s = sim.s;
            const auto ray = [&](double b, double body, double max) {
                double f = 0;
                while (f < max && room(s.estPe + f * std::sin(b * 3.14159265 / 180), s.estPn + f * std::cos(b * 3.14159265 / 180)) > body) f += 0.05;
                return f;
            };
            s.voxProxN = WorldState::kProxBins; s.voxProxStampS = sim.t;
            for (int k = 0; k < WorldState::kProxBins; ++k) {
                const double a = std::fmod(k * 5.0 + 180.0, 360.0) - 180.0;
                s.voxProx[k] = std::fabs(a) <= 43.5 ? float(ray(s.vehYawDeg + a, 0.0, 20.0)) : -1.f;
            }
            double best = 0, bestB = s.vehYawDeg, bestOff = 1e9;
            for (double o = -40; o <= 40; o += 5) {
                const double f = ray(s.vehYawDeg + o, 0.6, 4.5);
                const double g = std::fabs(std::remainder(s.vehYawDeg + o - s.missionGoalBearing, 360.0));
                if (f >= 1.5 && g < bestOff) { best = f; bestB = s.vehYawDeg + o; bestOff = g; }
            }
            s.voxValid = true; s.voxMoving = false; s.voxFrames = 20; s.voxStampS = sim.t;
            s.voxLegFreeM = float(best); s.voxLegBearingDeg = float(std::fmod(bestB + 360.0, 360.0));
            sim.step(m);
            closest = std::min(closest, room(s.estPe, s.estPn));
        }
        char b[200];
        std::snprintf(b, sizeof b, "nearest %.2f m, ends %.1f m from b at %.0f s: %s", closest,
                      std::hypot(sim.s.estPe + 12.0, sim.s.estPn - 9.0), sim.t, m.status().c_str());
        if (!last) check("a point on the way, inside a tree: passed near it, on to the next", m.finished() && !m.failed() && sim.t < 60 && closest > 0.4, b);
        else       check("  ...the last one is not: it goes on looking", !m.finished() && closest > 0.4, b);
    }

    // A CLIMB THE CAMERA CHECKS. Boxes in the air; a camera 87 x 58 degrees that
    // remembers what it saw from where it stands (one vantage, as the voxel map),
    // and certified legs through seen, empty space alone. `overhead`: how near a
    // box came to the aircraft; `unseen`: metres climbed through space the camera
    // had not looked at first.
    for (int world = 0; world < 7; ++world) {
        struct Box { double e0, n0, u0, e1, n1, u1; };
        std::vector<Box> boxes;
        if (world == 1) boxes.push_back({-60, -3, 8, 60, 3, 9});          // a bridge, the aircraft under it
        if (world == 2) boxes.push_back({-60, -60, 8, 60, 60, 9});        // a hall's roof: no way up at all
        if (world == 3) for (int k = 0; k < 8; ++k) {                     // a clearing 11 m across, trees to 14 m
            const double a = k * 45 * 3.14159265 / 180; const double e = 8.5 * std::sin(a), n = 8.5 * std::cos(a);
            boxes.push_back({e - 3, n - 3, 0, e + 3, n + 3, 14});
        }
        if (world == 4) boxes.push_back({-60, -3, 8, 60, 3, 9});          // the bridge, ramp off: the old climb
        const auto dist = [&](double e, double n, double u) {
            double d = 1e9;
            for (const Box& b : boxes)
                d = std::min(d, std::sqrt(std::pow(std::max({b.e0 - e, 0.0, e - b.e1}), 2) + std::pow(std::max({b.n0 - n, 0.0, n - b.n1}), 2) +
                                          std::pow(std::max({b.u0 - u, 0.0, u - b.u1}), 2)));
            return d;
        };
        ScriptMode::Params p = params();
        p.mission.useVoxel = true;
        p.rampClimb = world != 4;
        ScriptMode m(p);
        std::string err;
        // 5, 6: open sky as the real camera has it -- no echo, so nothing up there is
        // ever seen free -- without and with the author's `open sky`.
        m.load(compileOk(std::string("fence 60 m\n") + (world == 6 ? "open sky\n" : "") + "climb to 14 m\nend\n"), &err);
        Sim sim; sim.init(); sim.s.vehAltM = 3.f;
        m.onEnter(sim.s); sim.s.missionGo = true;
        double closest = 1e9, steepest = 0, far = 0, le = 0, ln = 0, lu = 3;
        for (int i = 0; i < 20 * 900 && !m.finished(); ++i) {
            WorldState& s = sim.s;
            const double g = s.missionGlideDeg * 3.14159265 / 180;
            double best = 0, bestB = s.vehYawDeg, bestOff = 1e9;
            for (double o = -40; o <= 40; o += 5) {
                if (std::fabs(s.missionGlideDeg) > 29) break;             // outside what it can see
                if (world >= 5 && s.missionGlideDeg > 1) break;           // the sky: no echo
                const double a = (s.vehYawDeg + o) * 3.14159265 / 180;
                double f = 0;
                while (f < 4.5 && dist(s.estPe + f * std::cos(g) * std::sin(a), s.estPn + f * std::cos(g) * std::cos(a),
                                       s.vehAltM + f * std::sin(g)) > 0.6) f += 0.1;
                const double off = std::fabs(std::remainder(s.vehYawDeg + o - s.missionGoalBearing, 360.0));
                if (f >= 1.5 && off < bestOff) { best = f; bestB = s.vehYawDeg + o; bestOff = off; }
            }
            s.voxValid = true; s.voxMoving = false; s.voxFrames = 20; s.voxStampS = sim.t;
            s.voxLegFreeM = float(best); s.voxLegBearingDeg = float(std::fmod(bestB + 360.0, 360.0));
            sim.step(m);
            closest = std::min(closest, dist(s.estPe, s.estPn, s.vehAltM));
            far = std::max(far, double(std::hypot(s.estPe, s.estPn)));
            if (s.vehAltM - lu > 1.0) {                                   // the slope over each metre climbed
                steepest = std::max(steepest, std::atan2(s.vehAltM - lu, std::hypot(s.estPe - le, s.estPn - ln)) * 180 / 3.14159265);
                le = s.estPe; ln = s.estPn; lu = s.vehAltM;
            } else if (s.vehAltM < lu) { le = s.estPe; ln = s.estPn; lu = s.vehAltM; }
        }
        char b[230];
        std::snprintf(b, sizeof b, "%.1f m up at %.0f s, %.1f m from where it began (at most %.1f), steepest %.0f deg, nearest %.2f m; %s",
                      double(sim.s.vehAltM), sim.t, std::hypot(sim.s.estPe, sim.s.estPn), far, steepest, closest, m.status().c_str());
        const bool up = m.finished() && !m.failed() && std::fabs(sim.s.vehAltM - 14.0) < 0.6 && steepest < 35;
        if (world == 0) check("climb: a ramp in the open, back over the place", up && far < 12 && std::hypot(sim.s.estPe, sim.s.estPn) < 1.6, b);
        if (world == 1) check("climb: under a bridge, out past its edge and up", up && closest > 0.35, b);
        if (world == 2) check("climb: under a roof, no way up, and it says so", m.failed() && closest > 0.35 && sim.s.vehAltM < 7.8, b);
        if (world == 3) check("climb: in a clearing 11 m across", closest > 0.35 && (up || m.failed()), b);
        if (world == 5) check("climb: open sky, which gives no echo: refused, and says what to write", m.failed() && sim.s.vehAltM < 4 &&
                              m.status().find("open sky") != std::string::npos, b);
        if (world == 6) check("climb: `open sky`: straight up, on the author's word", m.finished() && !m.failed() && std::fabs(sim.s.vehAltM - 14) < 0.5 && far < 0.5, b);
        if (world == 4) check("  (the old climb goes straight into the bridge)", closest < 0.1, b);
    }

    // ...and it looks no farther than it is going. A post 2.5 m past a TURN is
    // not in the way (the route bends before it); one 0.6 m past the place is,
    // since the aircraft needs that room to stop.
    for (const double past : {2.5, 0.6}) {
        ScriptMode::Params bp = params();
        bp.wayRound = false;               // the brake alone
        ScriptMode m(bp);
        std::string err;
        m.load(compileOk("nav direct\nlet a = enu(0, 12)\nlet b = enu(12, 12)\ngoto a radius 0.6 m\ngoto b radius 1 m\nend\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        double closest = 1e9;
        for (int i = 0; i < 20 * 90 && !m.finished(); ++i) {
            const double dx = -sim.s.estPe, dy = 12.0 + past - sim.s.estPn, dist = std::hypot(dx, dy);
            const double rel = std::fmod(std::atan2(dx, dy) * 180.0 / 3.14159265358979 - sim.s.vehYawDeg + 720.0, 360.0);
            sim.s.voxProxN = WorldState::kProxBins;
            sim.s.voxProxStampS = sim.t;
            for (int k = 0; k < WorldState::kProxBins; ++k) {
                const double a = std::fmod(k * 5.0 + 180.0, 360.0) - 180.0;
                sim.s.voxProx[k] = std::fabs(a) <= 43.5 ? 20.f : -1.f;
            }
            const double seen = std::fmod(rel + 180.0, 360.0) - 180.0;
            if (std::fabs(seen) <= 43.5) sim.s.voxProx[int(std::lround(rel / 5.0)) % WorldState::kProxBins] = float(dist - 0.1);
            sim.step(m);
            closest = std::min(closest, dist - 0.1);
        }
        const double d = std::hypot(sim.s.estPe - 12.0, sim.s.estPn - 12.0);
        char b[200];
        std::snprintf(b, sizeof b, "a post %.1f m past the turn: nearest %.2f m, ends %.2f m off at %.0f s; %s", past, closest,
                      d, sim.t, m.status().c_str());
        if (past > 2.0) check("nav direct: a post well past the turn does not stop it short", m.finished() && d < 1.6, b);
        else check("nav direct: one just past the place still does", !m.finished() && closest > 0.6, b);
    }

    // --------------------------------------------- seen -> a path around it
    {
        ScriptMode m(params());
        std::string err;
        const bool ok = m.load(compileOk(
            "let p = seen person else { end }\n"
            "let past = p + (ahead 2)\n"
            "goto past radius 1 m\n"
            "end\n"), &err);
        check("a detection-relative program loads", ok, err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 90.f;           // facing east
        // A person: box centred horizontally at +80 px, bottom edge at row 400.
        // f = 320/tan(30) = 554 px; bottom is 160 px below centre = 16.1 deg
        // below the optical axis, which itself is 30 deg down: 46.1 deg below
        // the horizon at 5 m altitude -> 4.81 m out; bearing 90 + atan(80/554).
        Detection d; d.label = "person"; d.confidence = 0.9f;
        d.box = cv::Rect(360, 300, 80, 100);
        sim.s.detections = {d};
        sim.s.detStampS = 0.0;
        m.onEnter(sim.s); sim.s.missionGo = true;
        sim.s.detStampS = 0.05;
        sim.step(m);
        double pe = 0, pn = 0;
        const bool marked = m.targetPos(1, pe, pn);
        const double brg = 90.0 + std::atan(80.0 / 554.26) * 180.0 / 3.14159265;
        const double dep = 30.0 + std::atan(160.0 / 554.26) * 180.0 / 3.14159265;
        const double rng = 5.0 / std::tan(dep * 3.14159265 / 180.0);
        const double we = rng * std::sin(brg * 3.14159265 / 180.0);
        const double wn = rng * std::cos(brg * 3.14159265 / 180.0);
        char b[128];
        std::snprintf(b, sizeof b, "at (%.2f, %.2f), want (%.2f, %.2f)", pe, pn, we, wn);
        check("the box becomes a ground position (bearing + altitude range)",
              marked && std::hypot(pe - we, pn - wn) < 0.05, b);
        sim.s.detections.clear();
        for (int i = 0; i < 20 * 120 && !m.finished(); ++i) sim.step(m);
        const double wantE = we + 2.0 * std::sin(brg * 3.14159265 / 180.0);
        const double wantN = wn + 2.0 * std::cos(brg * 3.14159265 / 180.0);
        const double off = std::hypot(sim.s.estPe - wantE, sim.s.estPn - wantN);
        std::snprintf(b, sizeof b, "%.2f m off, %s", off, m.status().c_str());
        check("  ...and `p + (ahead 2)` -- past it on the line of sight -- is flown to",
              m.finished() && !m.failed() && off < 1.6, b);
    }

    // ---------------------------------------------- not seen -> its else
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("let p = seen person else { say \"none\"; rtl }\nend\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 10 && !m.finished(); ++i) sim.step(m);
        check("nothing in view: its else runs (here: rtl to the FC)",
              m.finished() && sim.s.fcRequest == WorldState::FcRequest::RTL, m.status());
    }

    // ----------------------------------------------------------- handlers
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("on battery < 25% { rtl }\nhold 60 s\nend\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 40; ++i) sim.step(m);
        const bool early = !m.finished();
        sim.s.vehBattery = 0.2f;
        for (int i = 0; i < 5; ++i) sim.step(m);
        check("`on battery < 25%` fires mid-hold and hands RTL to the FC",
              early && m.finished() && sim.s.fcRequest == WorldState::FcRequest::RTL, m.status());
        // ...and the manager turns that into its RTH path.
        ModeManager mm;
        auto* sm = new ScriptMode(params());
        sm->load(compileOk("rtl\n"), &err);
        mm.add(std::unique_ptr<IControlMode>(sm));
        WorldState w; w.missionGo = false;
        mm.select("SCRIPT", w);
        w.missionGo = true; w.estValid = true;
        ControlCtx c; c.dt = 0.05f;
        bool rth = false;
        mm.tick(w, c, rth);
        check("  ...which the ModeManager turns into its RTH trigger", rth);
    }

    // ------------------------------------------------------------ failure
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("let a = enu(10, 0)\ngoto a timeout 2 s else { say \"too slow\"; end }\nend\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 5 && !m.finished(); ++i) sim.step(m);
        check("a goto that times out takes its else", m.finished() && !m.failed(), m.status());

        ScriptMode m2(params());
        m2.load(compileOk("let a = enu(10, 0)\ngoto a timeout 2 s\nhold 30 s\nland\n"), &err);
        Sim sim2; sim2.init();
        m2.onEnter(sim2.s); sim2.s.missionGo = true;
        for (int i = 0; i < 20 * 5 && !m2.finished(); ++i) sim2.step(m2);
        check("without an else it STOPS -- does not carry on to land",
              m2.finished() && m2.failed() && sim2.s.fcRequest == WorldState::FcRequest::NONE,
              m2.status());
    }

    // -------------------------------------------------------------- fence
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("fence 5 m\nexplore 60 s\nend\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 60 && !m.finished(); ++i) sim.step(m);
        const double d = std::hypot(sim.s.estPe, sim.s.estPn);
        char b[96]; std::snprintf(b, sizeof b, "%.1f m out: %s", d, m.status().c_str());
        check("exploring past the fence stops it", m.finished() && m.failed() && d < 7.0, b);
    }

    // ----------------------------------------------------- nothing before GO
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("let a = enu(10, 0)\ngoto a\nend\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s);                 // GO is off
        for (int i = 0; i < 100; ++i) sim.step(m);
        check("before GO it only hovers", std::hypot(sim.s.estPe, sim.s.estPn) < 0.01 && !m.finished(),
              m.status());
    }

    // ------------------------------------------------- move left, keep heading
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("move right 2 m\nmove forward 3 m\nend\n"), &err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 0.f;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 120 && !m.finished(); ++i) sim.step(m);
        char b[128];
        std::snprintf(b, sizeof b, "at (%.2f, %.2f) heading %.0f, %s", sim.s.estPe, sim.s.estPn,
                      sim.s.vehYawDeg, m.status().c_str());
        const double hd = std::fabs(std::remainder(sim.s.vehYawDeg, 360.0));
        check("`move right 2 m; move forward 3 m` ends 2 E 3 N, facing north again",
              m.finished() && !m.failed() && std::hypot(sim.s.estPe - 2, sim.s.estPn - 3) < 0.9 &&
                  hd < 6, b);
    }

    // ------------------------------- THE DOOR: detect -> track -> state -> behaviour
    // The detector (YOLO) runs every 10th tick; the tracker every tick once a
    // script hands it a box. A state machine patrols, a `when` trigger fires
    // on the door, the tracker takes over, and the behaviour flies.
    {
        const char* src =
            "mission \"door\"\n"
            "state patrol {\n"
            "  when seen door -> acquire\n"
            "  yaw right 90\n"
            "  hold 1 s\n"
            "  -> patrol\n"
            "}\n"
            "state acquire {\n"
            "  track door timeout 5 s else { -> patrol }\n"
            "  -> go_through\n"
            "}\n"
            // A trigger belongs to the state where it MATTERS: losing the
            // door while approaching it means start again; losing it while
            // stepping aside (which turns the camera away) is the plan.
            "state go_through {\n"
            "  when not tracking door -> patrol\n"
            "  approach door fill 0.5 timeout 60 s\n"
            "  -> step_aside\n"
            "}\n"
            "state step_aside {\n"
            "  untrack\n"
            "  move left 1 m\n"
            "  land\n"
            "}\n";
        kms::CompileResult cr = kms::compile(src, "door.kms");
        check("the door state machine compiles", cr.ok, cr.report("door.kms"));
        ScriptMode m(params());
        std::string err;
        m.load(compileOk(src), &err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 0.f;
        const double doorE = 8.0, doorN = 0.5;     // east of the start: patrol must turn to it
        const int W = 640, H = 480;
        const double f = 320.0 / std::tan(30.0 * 3.14159265 / 180.0);
        int detTicks = 0, trackerLocks = 0, lastReq = 0;
        bool locked = false, sawTracking = false;
        std::vector<std::string> states;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 180 && !m.finished(); ++i) {
            // Where the door is in the image, if at all.
            const double de = doorE - sim.s.estPe, dn = doorN - sim.s.estPn;
            const double dist = std::hypot(de, dn);
            double off = std::atan2(de, dn) * 180.0 / 3.14159265 - sim.s.vehYawDeg;
            while (off > 180) off -= 360;
            while (off <= -180) off += 360;
            const bool inView = std::fabs(off) < 28.0;
            cv::Rect box;
            if (inView) {
                const int cx = int(W / 2 + f * std::tan(off * 3.14159265 / 180.0));
                const int h = int(std::min(470.0, H / dist)), w = h / 2;
                box = cv::Rect(cx - w / 2, H / 2 - h / 2, w, h);
            }
            // THE DETECTOR: slow.
            if (i % 10 == 0) {
                ++detTicks;
                sim.s.detections.clear();
                if (inView) {
                    Detection d; d.label = "door"; d.confidence = 0.8f; d.box = box;
                    sim.s.detections.push_back(d);
                }
                sim.s.detStampS = sim.t;
            }
            // THE TRACKER: locks on a handed box, then follows every tick.
            if (sim.s.trackRequestSeq != lastReq) { lastReq = sim.s.trackRequestSeq; locked = true; ++trackerLocks; }
            sim.s.targetValid = sim.s.targetLocked = locked && inView;
            if (locked && inView) {
                sim.s.targetBox = box;
                sim.s.targetStampS = sim.t;
                sim.s.targetFixAgeS = 0.f;
            }
            sawTracking |= m.stateName() == "go_through";
            if ((states.empty() || states.back() != m.stateName()) && states.size() < 12)
                states.push_back(m.stateName());
            sim.step(m, W, H);
        }
        std::string path;
        for (const auto& st : states) path += (path.empty() ? "" : " > ") + st;
        check("patrol -> acquire -> go_through -> step_aside, once",
              path == "patrol > acquire > go_through > step_aside", path);
        check("the detector handed off ONCE; the tracker did the rest",
              trackerLocks == 1 && sawTracking, std::to_string(trackerLocks) + " lock(s)");
        const double dE = doorE - sim.s.estPe, dN = doorN - sim.s.estPn;
        char b[160];
        std::snprintf(b, sizeof b, "%.2f m from the door, %s", std::hypot(dE, dN), m.status().c_str());
        check("it approached to fill 0.5 (2 m), stepped left, and handed LAND to the FC",
              m.finished() && sim.s.fcRequest == WorldState::FcRequest::LAND &&
                  std::hypot(dE, dN) > 1.4 && std::hypot(dE, dN) < 3.2, b);
    }

    // ------------------------------------------------ RANGE FROM ITS SIZE
    // No depth: `size person 1.7 m` and a 94 px tall box at the optical
    // centre is f * 1.7 / 94 = 10.0 m away, on the heading.
    {
        ScriptMode::Params pp = params();
        pp.detTiltDeg = 0.f;
        ScriptMode m(pp);
        std::string err;
        m.load(compileOk("size person 1.7 m\nlet p = seen person else { end }\nend\n"), &err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 90.f;
        Detection d; d.label = "person"; d.confidence = 0.9f;
        d.box = cv::Rect(320 - 20, 240 - 47, 40, 94);
        sim.s.detections = {d};
        m.onEnter(sim.s); sim.s.missionGo = true;
        sim.s.detStampS = 0.05;
        sim.step(m);
        double pe = 0, pn = 0;
        const bool ok = m.targetPos(1, pe, pn);
        const double want = 554.256 * 1.7 / 94.0;
        char b[96]; std::snprintf(b, sizeof b, "at (%.2f, %.2f), want (%.2f, 0)", pe, pn, want);
        check("`size person 1.7 m`: a 94 px box is placed 10.0 m out on its bearing",
              ok && std::fabs(pe - want) < 0.05 && std::fabs(pn) < 0.05, b);
    }

    // ------------------- RANGE THROUGH THE TRACKER: detector once, scale after
    // The detector sees the door ONCE and is never run again. The tracker's
    // box is square and its own size, but it SCALES with the door -- so the
    // range at hand-off, carried by that scale, says when it is 3 m away.
    for (int scales = 1; scales >= 0; --scales) {
        ScriptMode::Params pp = params();
        pp.detTiltDeg = 0.f;
        ScriptMode m(pp);
        std::string err;
        m.load(compileOk("size door 2.0 m\n"
                         "track door timeout 5 s else { end }\n"
                         "approach door to 3 m timeout 60 s else { say \"no range\"; end }\n"
                         "land\n"), &err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 90.f;
        const double doorE = 9.0, f = 554.256;
        int lastReq = 0; bool locked = false;
        sim.s.targetCore = scales ? "fused" : "mosse";
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 90 && !m.finished(); ++i) {
            const double dist = doorE - sim.s.estPe;
            const int h = int(f * 2.0 / dist);
            const cv::Rect det(320 - h / 4, 240 - h / 2, h / 2, h);
            // THE DETECTOR: only in the first half second.
            sim.s.detections.clear();
            if (i < 10) {
                Detection d; d.label = "door"; d.confidence = 0.9f; d.box = det;
                sim.s.detections.push_back(d);
                sim.s.detStampS = sim.t;
            }
            if (sim.s.trackRequestSeq != lastReq) { lastReq = sim.s.trackRequestSeq; locked = true; }
            sim.s.targetValid = sim.s.targetLocked = locked;
            if (locked) {
                // Square, and NOT the door's size -- a scaling core keeps its
                // CHANGE right; a fixed one does not change at all.
                const int side = scales ? int(150.0 * 4.0 / dist) : 60;
                sim.s.targetBox = cv::Rect(320 - side / 2, 240 - side / 2, side, side);
                sim.s.targetStampS = sim.t; sim.s.targetFixAgeS = 0.f;
            }
            sim.step(m, 640, 480);
        }
        const double dist = doorE - sim.s.estPe;
        char b[128]; std::snprintf(b, sizeof b, "stopped %.2f m from it: %s", dist, m.status().c_str());
        if (scales)
            check("a SCALING tracker carries the range: `approach door to 3 m` stops at 3 m",
                  sim.s.fcRequest == WorldState::FcRequest::LAND && std::fabs(dist - 3.0) < 0.5, b);
        else
            check("  ...a fixed-size tracker cannot, and it says so instead of guessing",
                  m.finished() && sim.s.fcRequest == WorldState::FcRequest::NONE && dist > 3.4, b);
    }

    // ------------------------------- LIGHTPOLES: no voxel map, pole after pole
    // missions/lightpoles.kms against three poles in a line north of the
    // start. The "detector" sees a pole only from the camera geometry: in
    // front, inside the FoV, within 40 m, its box's foot where the ground
    // is at that range from 12 m up with the camera 30 deg down.
    {
        ScriptMode m(params());
        std::string err;
        const kms::CompileResult cr = kms::compileFile(std::string(KESTREL_MISSIONS_DIR) + "/lightpoles.kms");
        check("missions/lightpoles.kms compiles (with its `nav direct` warning)", cr.ok,
              cr.report("lightpoles.kms"));
        kms::Program pr;
        kms::deserialize(kms::serialize(cr.program), pr, &err);
        m.load(pr, &err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 0.f;
        const double poles[3][2] = {{1.0, 15.0}, {-1.5, 32.0}, {0.5, 50.0}};
        double best[3] = {1e9, 1e9, 1e9};
        const double f = 554.256, tilt = 30.0, W = 640, H = 480;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 400 && !m.finished(); ++i) {
            sim.s.detections.clear();
            for (const auto& p : poles) {
                const double de = p[0] - sim.s.estPe, dn = p[1] - sim.s.estPn;
                const double d = std::hypot(de, dn);
                double off = std::atan2(de, dn) * 57.2958 - sim.s.vehYawDeg;
                while (off > 180) off -= 360;
                while (off <= -180) off += 360;
                if (d < 1.0 || d > 40.0 || std::fabs(off) > 28.0) continue;
                const double alt = sim.s.vehAltM;
                const double depFoot = std::atan2(alt, d) * 57.2958;          // below horizon
                const double depTop  = std::atan2(alt - 6.0, d) * 57.2958;
                const double yFoot = H / 2 + f * std::tan((depFoot - tilt) / 57.2958);
                const double yTop  = H / 2 + f * std::tan((depTop - tilt) / 57.2958);
                if (yFoot > H - 1 || yFoot < 0) continue;                  // foot out of view
                const double cx = W / 2 + f * std::tan(off / 57.2958);
                Detection dd; dd.label = "lightpole"; dd.confidence = 0.8f;
                const int top = int(std::max(0.0, yTop));
                dd.box = cv::Rect(int(cx) - 4, top, 8, std::max(4, int(yFoot) - top));
                sim.s.detections.push_back(dd);
            }
            sim.s.detStampS = sim.t;
            if (m.status().find("hold") != std::string::npos)
                for (int k = 0; k < 3; ++k)
                    best[k] = std::min(best[k], std::hypot(poles[k][0] - sim.s.estPe,
                                                           poles[k][1] - sim.s.estPn));
            sim.step(m, 640, 480);
        }
        char b[160];
        std::snprintf(b, sizeof b, "hovered %.2f / %.2f / %.2f m from them; %s", best[0], best[1],
                      best[2], m.status().c_str());
        check("over each lightpole in turn, then home (no voxel map, no depth)",
              best[0] < 1.6 && best[1] < 1.6 && best[2] < 1.6 &&
                  sim.s.fcRequest == WorldState::FcRequest::RTL, b);
    }

    // ------------------- A PATH DRAWN AROUND THE TRACKED OBJECT, RE-GROUNDED
    // The door is 10 m north. The detector's range reads 4 % long per metre
    // (+40 % at 10 m, +8 % at 2 m), so the anchor starts 4 m too far. The
    // path's points are relative to the door; re-measured as the aircraft
    // closes, they land where they were drawn -- and `facing` ends looking
    // at it.
    {
        ScriptMode::Params pp = params();
        pp.detTiltDeg = 0.f;
        ScriptMode m(pp);
        std::string err;
        const char* src =
            "path door facing {\n"
            "  to ahead -3 right -2\n"
            "  to ahead -2 right 2\n"
            "} else { end }\n"
            "end\n";
        m.load(compileOk(src), &err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 0.f;
        const double doorE = 0.0, doorN = 10.0, f = 554.256;
        double firstAnchorN = -1;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 120 && !m.finished(); ++i) {
            const double de = doorE - sim.s.estPe, dn = doorN - sim.s.estPn;
            const double d = std::hypot(de, dn);
            double off = std::atan2(de, dn) * 57.2958 - sim.s.vehYawDeg;
            while (off > 180) off -= 360;
            while (off <= -180) off += 360;
            sim.s.detections.clear();
            if (std::fabs(off) < 28.0 && d > 0.5) {
                Detection dd; dd.label = "door"; dd.confidence = 0.9f;
                const int cx = int(320 + f * std::tan(off / 57.2958));
                dd.box = cv::Rect(cx - 20, 200, 40, 80);
                dd.rangeM = float(d * (1.0 + 0.04 * d));          // biased depth
                sim.s.detections.push_back(dd);
            }
            sim.s.detStampS = sim.t;
            sim.step(m, 640, 480);
            double e, n;
            if (firstAnchorN < 0 && m.targetPos(1, e, n)) firstAnchorN = n;
        }
        const double wantE = 2.0, wantN = 8.0;               // ahead -2, right 2 of the door
        const double errM = std::hypot(sim.s.estPe - wantE, sim.s.estPn - wantN);
        double look = std::atan2(doorE - sim.s.estPe, doorN - sim.s.estPn) * 57.2958 - sim.s.vehYawDeg;
        while (look > 180) look -= 360;
        while (look <= -180) look += 360;
        char b[200];
        std::snprintf(b, sizeof b, "anchor first read %.1f m north (truth 10); ends %.2f m from the "
                      "drawn point, looking %.0f deg off it; %s", firstAnchorN, errM, look,
                      m.status().c_str());
        check("a path drawn round the tracked door lands where drawn (re-grounded)",
              m.finished() && !m.failed() && firstAnchorN > 13.0 && errM < 0.9, b);
        check("  ...and `facing` leaves it looking at the door", std::fabs(look) < 10.0, b);
    }

    // -------------------------- STEER ON THE LOCK: aim point, speed, until
    // The door (1 m wide) 10 m north; the "detector" gives its box and a
    // true range every tick. Aim at its centre: stop at 3 m. Aim 1.5 widths
    // right of it: pass it on the right. Strafe: no yaw at all.
    struct SteerRun { double e, n, yaw; bool done; std::string st; };
    auto steerRun = [&](const char* src) {
        ScriptMode::Params pp = params();
        pp.detTiltDeg = 0.f;
        ScriptMode m(pp);
        std::string err;
        m.load(compileOk(src), &err);
        Sim sim; sim.init();
        sim.s.vehYawDeg = 0.f;
        const double f = 554.256;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 60 && !m.finished(); ++i) {
            const double de = 0.0 - sim.s.estPe, dn = 10.0 - sim.s.estPn;
            const double d = std::hypot(de, dn);
            double off = std::atan2(de, dn) * 57.2958 - sim.s.vehYawDeg;
            while (off > 180) off -= 360;
            while (off <= -180) off += 360;
            sim.s.detections.clear();
            if (std::fabs(off) < 40.0 && d > 0.5) {
                Detection dd; dd.label = "door"; dd.confidence = 0.9f;
                const int w = int(f * 1.0 / d), h = int(std::min(470.0, f * 2.0 / d));
                const int cx = int(320 + f * std::tan(off / 57.2958));
                dd.box = cv::Rect(cx - w / 2, 240 - h / 2, w, h);
                dd.rangeM = float(d);
                sim.s.detections.push_back(dd);
            }
            sim.s.detStampS = sim.t;
            sim.step(m, 640, 480);
        }
        return SteerRun{sim.s.estPe, sim.s.estPn, sim.s.vehYawDeg, m.finished() && !m.failed(),
                        m.status()};
    };
    {
        const SteerRun r = steerRun("steer door aim centre speed 1 m/s until range to door < 3 m "
                                    "timeout 30 s else { end }\nend\n");
        char b[128]; std::snprintf(b, sizeof b, "stopped %.2f m short, %.2f m off its line; %s",
                                   10.0 - r.n, r.e, r.st.c_str());
        check("steer at the lock's centre, 1 m/s, until range < 3 m: stops ~3 m out",
              r.done && 10.0 - r.n > 2.4 && 10.0 - r.n < 3.3 && std::fabs(r.e) < 0.3, b);
    }
    {
        const SteerRun r = steerRun("steer door aim right 1.5 speed 1 m/s until range to door < 2.5 m "
                                    "timeout 30 s else { end }\nend\n");
        char b[128]; std::snprintf(b, sizeof b, "ended %.2f m right of the door, %.2f m short; %s",
                                   r.e, 10.0 - r.n, r.st.c_str());
        check("aim 1.5 box-widths RIGHT of it: it ends up passing on its right",
              r.done && r.e > 0.5, b);
    }

    // ================================================================ HEIGHT
    // A camera 30 deg down; an object at (e, n) with its top `top` m up
    // gives a box from the geometry, and a true line-of-sight range.
    auto boxFor = [](const WorldState& s, double oe, double on, double top, double wM,
                     Detection& out) {
        const double f = 554.256, tilt = 30.0, W = 640, H = 480;
        const double de = oe - s.estPe, dn = on - s.estPn, d = std::hypot(de, dn);
        double off = std::atan2(de, dn) * 57.2958 - s.vehYawDeg;
        while (off > 180) off -= 360;
        while (off <= -180) off += 360;
        if (d < 0.3 || std::fabs(off) > 40.0) return false;
        auto row = [&](double z) {                    // image row of height z at range d
            const double dep = std::atan2(s.vehAltM - z, d) * 57.2958;    // below horizon
            return H / 2 + f * std::tan((dep - tilt) / 57.2958);
        };
        const double yTop = row(top), yFoot = row(0.0);
        if (yFoot < 0 || yTop > H - 1) return false;
        const double cx = W / 2 + f * std::tan(off / 57.2958);
        const double w = std::max(4.0, f * wM / d);
        out.box = cv::Rect(int(cx - w / 2), int(std::max(0.0, yTop)), int(w),
                           std::max(4, int(std::min(H - 1, yFoot) - std::max(0.0, yTop))));
        out.rangeM = float(std::hypot(d, s.vehAltM - top * 0.5));
        out.confidence = 0.9f;
        return true;
    };
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("altitude 3 m\nhold 1 s\ndown 10 m else { say \"floor\" }\nend\n"), &err);
        Sim sim; sim.init();
        double after1 = -1;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 60 && !m.finished(); ++i) {
            sim.step(m);
            if (after1 < 0 && m.status().find("hold") != std::string::npos) after1 = sim.s.vehAltM;
        }
        char b[128]; std::snprintf(b, sizeof b, "altitude 3 m -> %.2f; down 10 m -> %.2f (floor 1.0); %s",
                                   after1, sim.s.vehAltM, m.status().c_str());
        check("`altitude 3 m` descends to 3 m; `down 10 m` stops at the 1 m floor",
              std::fabs(after1 - 3.0) < 0.25 && std::fabs(sim.s.vehAltM - 1.0) < 0.25, b);
    }
    {
        // FROM HIGH DOWN TO AN OBJECT: 12 m up, a 0.8 m crate on the ground
        // 15 m ahead. Marked from the camera (its top from the box's top
        // edge), then `over crate above 1.5 m`: across and down to 2.3 m.
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("nav direct\nlet crate = here\n"
                         "set crate = seen crate else { end }\n"
                         "over crate above 1.5 m hold 1 s\nend\n"), &err);
        Sim sim; sim.init();
        sim.s.vehAltM = 12.f;
        double markedTop = -1;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 120 && !m.finished(); ++i) {
            sim.s.detections.clear();
            Detection d; d.label = "crate";
            if (boxFor(sim.s, 0.0, 15.0, 0.8, 1.0, d)) sim.s.detections.push_back(d);
            sim.s.detStampS = sim.t;
            sim.step(m, 640, 480);
        }
        const double off = std::hypot(sim.s.estPe, sim.s.estPn - 15.0);
        char b[160]; std::snprintf(b, sizeof b, "ended %.2f m across from it at %.2f m up (want 2.3); %s",
                                   off, sim.s.vehAltM, m.status().c_str());
        (void)markedTop;
        check("from 12 m up: across to the crate and DOWN to 1.5 m above its top",
              m.finished() && !m.failed() && off < 1.1 && std::fabs(sim.s.vehAltM - 2.3) < 0.5, b);
    }
    {
        // STEER ... DIVE: down the line of sight to it, stop at 4 m.
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("steer crate aim centre speed 1.5 m/s dive until range to crate < 4 m "
                         "timeout 60 s else { end }\nend\n"), &err);
        Sim sim; sim.init();
        sim.s.vehAltM = 10.f;
        m.onEnter(sim.s); sim.s.missionGo = true;
        double lowest = 1e9;
        for (int i = 0; i < 20 * 60 && !m.finished(); ++i) {
            sim.s.detections.clear();
            Detection d; d.label = "crate";
            if (boxFor(sim.s, 0.0, 22.0, 0.8, 1.0, d)) sim.s.detections.push_back(d);
            sim.s.detStampS = sim.t;
            sim.step(m, 640, 480);
            lowest = std::min(lowest, double(sim.s.vehAltM));
        }
        const double rng = std::hypot(22.0 - sim.s.estPn, sim.s.vehAltM - 0.4);
        char b[160]; std::snprintf(b, sizeof b, "from 10 m up to %.2f m, %.2f m from it; lowest %.2f; %s",
                                   sim.s.vehAltM, rng, lowest, m.status().c_str());
        check("`steer ... dive` flies down the line of sight and stops at its range",
              m.finished() && !m.failed() && sim.s.vehAltM < 6.0 && lowest >= 0.99 && rng < 5.0, b);
    }
    {
        // FOLLOW: a person walks away at 0.8 m/s, then turns back toward the
        // aircraft. It keeps 4 m: closing while they walk away, BACKING OFF
        // while they come toward it.
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("follow person at 4 m max 2 m/s height 3 m for 30 s else { end }\nend\n"), &err);
        Sim sim; sim.init();
        sim.s.vehAltM = 3.f;
        double pn = 8.0, errSum = 0; int errN = 0; bool backed = false; double minRange = 1e9;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 32 && !m.finished(); ++i) {
            const double t = i * 0.05;
            pn += (t < 15.0 ? 0.8 : -0.8) * 0.05;
            sim.s.detections.clear();
            Detection d; d.label = "person";
            if (boxFor(sim.s, 0.0, pn, 1.7, 0.5, d)) sim.s.detections.push_back(d);
            sim.s.detStampS = sim.t;
            const double before = sim.s.estPn;
            sim.step(m, 640, 480);
            if (t > 18.0 && sim.s.estPn < before - 1e-4) backed = true;
            const double r = std::hypot(pn - sim.s.estPn, sim.s.vehAltM - 0.85);   // straight-line
            minRange = std::min(minRange, r);
            if (t > 6.0) { errSum += std::fabs(r - 4.0); ++errN; }
        }
        char b[160]; std::snprintf(b, sizeof b, "mean |range - 4| %.2f m, closest %.2f m, backed off: %s; %s",
                                   errSum / std::max(1, errN), minRange, backed ? "yes" : "no",
                                   m.status().c_str());
        check("`follow person at 4 m`: keeps the distance, backs off when they come back",
              m.finished() && !m.failed() && errSum / std::max(1, errN) < 0.8 && backed && minRange > 2.5, b);
    }

    // ======================================================= THE CROSSHAIR LAW
    // One tick, exact numbers: camera 30 deg down, 60 deg FoV, 640x480,
    // 4 m/s and 1.5 m/s per full stick, 10 m up. These same cases pin the
    // JavaScript copy in nav-sim/control_playground.html (test/crosshair_cases).
    {
        struct Case { double x, y, t, yaw, pitch, thr; };
        const Case cases[] = {
            // x, y (-1..1, + right/up), throttle -> yaw, pitch, throttle sticks
            {0.0, 0.0, 0.5, 0.0, 0.4330, -0.6667},
            // el = -30 + atan(120/554.26) = -17.78 deg: 0.5 cos, 0.5*4*sin/1.5
            {0.0, 0.5, 0.5, 0.0, 0.4761, -0.4072},
            // az = atan(160/554.26) = 16.10 deg: yaw 1.2*16.10/90; pitch eased
            // by (1 - 16.10/30); el -42.2 deg saturates the vertical stick
            {0.5, -0.5, 0.8, 0.2147, 0.2745, -1.0000},
        };
        bool all = true; std::string got;
        for (const Case& k : cases) {
            ScriptMode m(params());
            std::string err;
            char src[160];
            std::snprintf(src, sizeof src, "fly crosshair %.2f %.2f throttle %.2f for 5 s\nend\n", k.x, k.y, k.t);
            m.load(compileOk(src), &err);
            WorldState w; w.estValid = true; w.vehAltM = 10.f; w.missionGo = true;
            m.onEnter(w); w.missionGo = true;
            ControlCtx c; c.dt = 0.05f; c.frameW = 640; c.frameH = 480;
            const ControlCmd cmd = m.update(w, c);
            const bool ok = std::fabs(cmd.yaw - k.yaw) < 2e-3 && std::fabs(cmd.pitch - k.pitch) < 2e-3 &&
                            std::fabs(cmd.throttle - k.thr) < 2e-3;
            char b[120]; std::snprintf(b, sizeof b, "[%.4f %.4f %.4f] ", cmd.yaw, cmd.pitch, cmd.throttle);
            got += b;
            all &= ok;
        }
        check("the crosshair law: exact sticks for three crosshairs", all, got);
    }
    {
        // Fly 4 s at a crosshair half-way down the frame from 10 m up: it
        // goes forward AND down along that ray (camera 30 deg down + 12 deg).
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("fly crosshair 0 -0.5 throttle 0.5 for 4 s\nend\n"), &err);
        Sim sim; sim.init();
        sim.s.vehAltM = 10.f;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 6 && !m.finished(); ++i) sim.step(m);
        const double fwd = sim.s.estPn, down = 10.0 - sim.s.vehAltM;
        const double slope = std::atan2(down, fwd) * 57.2958;
        char b[128]; std::snprintf(b, sizeof b, "%.2f m forward, %.2f m down: slope %.0f deg (ray 42)", fwd, down, slope);
        check("`fly crosshair 0 -0.5`: forward and down along the ray", m.finished() && down > 1.0 &&
              fwd > 1.0 && slope > 30.0 && slope < 55.0, b);
    }

    // ========================================= OVER IT: DISTANCE GOES TO 0
    // A crate 30 m ahead on the ground, 8 m up, camera 30 deg down: it
    // leaves the view BELOW well before the aircraft is over it. The object
    // memory keeps where it was seen, so `pass over` still goes right over
    // it, and `distance to crate` (horizontal) reaches ~0 out of sight.
    {
        ScriptMode m(params());
        std::string err;
        m.load(compileOk(
            "nav direct\n"
            "state go {\n"
            "  when distance to crate < 1 m -> overhead\n"
            "  cruise speed 2 m/s until seen crate timeout 30 s\n"
            "  pass over crate above 3 m speed 2 m/s beyond 4 m else { end }\n"
            "}\n"
            "state overhead {\n"
            "  pass over crate above 3 m speed 2 m/s beyond 4 m else { end }\n"
            "  end\n"
            "}\n"), &err);
        Sim sim; sim.init();
        sim.s.vehAltM = 8.f;
        double minD = 1e9, overheadAt = -1, outOfViewAt = -1;
        bool seenOnce = false;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 60 && !m.finished(); ++i) {
            sim.s.detections.clear();
            Detection d; d.label = "crate";
            const bool inView = boxFor(sim.s, 0.0, 30.0, 0.75, 1.0, d);
            if (inView) { sim.s.detections.push_back(d); seenOnce = true; }
            else if (seenOnce && outOfViewAt < 0) outOfViewAt = std::hypot(sim.s.estPe, 30.0 - sim.s.estPn);
            sim.s.detStampS = sim.t;
            sim.step(m, 640, 480);
            const double dh = std::hypot(sim.s.estPe, 30.0 - sim.s.estPn);
            minD = std::min(minD, dh);
            if (overheadAt < 0 && m.stateName() == "overhead") overheadAt = dh;
        }
        char b[200];
        std::snprintf(b, sizeof b, "out of view %.1f m before it; `distance < 1 m` fired at %.2f m; "
                      "closest %.2f m; ends %.1f m up (want 3.75); %s", outOfViewAt, overheadAt, minD,
                      sim.s.vehAltM, m.status().c_str());
        check("pass over: right over it although it left the view; distance goes to ~0",
              m.finished() && !m.failed() && outOfViewAt > 1.5 && overheadAt >= 0 && overheadAt < 1.0 &&
                  minD < 0.5 && std::fabs(sim.s.vehAltM - 3.75) < 0.6, b);
    }
    {
        // `param` changes a knob from that line on: the 1 m floor lowered.
        ScriptMode m(params());
        std::string err;
        m.load(compileOk("param min_alt 0.4 m\ndown 10 m else { end }\nend\n"), &err);
        Sim sim; sim.init();
        sim.s.vehAltM = 3.f;
        m.onEnter(sim.s); sim.s.missionGo = true;
        for (int i = 0; i < 20 * 20 && !m.finished(); ++i) sim.step(m);
        char b[96]; std::snprintf(b, sizeof b, "down 10 m from 3 m stops at %.2f (floor set to 0.4)", sim.s.vehAltM);
        check("`param min_alt 0.4 m` moves the floor", std::fabs(sim.s.vehAltM - 0.4) < 0.2, b);
    }

    // ================================================== THE PID, PINNED
    // Six steps of kp 1.2, ki 0.5, kd 0.15 (filter 0.1 s), 50 ms apart --
    // the same numbers pin the JavaScript copy (nav-sim/test/crosshair_parity.js).
    {
        PidGains g{1.2f, 0.5f, 0.15f, 0.3f, 0.1f, 0.5f};
        Pid p; p.reset();
        const float errs[] = {0.2f, 0.15f, 0.08f, 0.02f, -0.01f, 0.f};
        const float want[] = {0.245000f, 0.138750f, 0.003417f, -0.093639f, -0.116926f, -0.056284f};
        bool ok = true; std::string got;
        for (int i = 0; i < 6; ++i) {
            const float o = p.step(errs[i], -errs[i], 0.05f, g);
            ok &= std::fabs(o - want[i]) < 1e-4f;
            char b[16]; std::snprintf(b, sizeof b, "%.4f ", o); got += b;
        }
        check("the PID: six steps match their pinned values", ok, got);
    }

    // ================================================ PD ONTO THE TARGET POINT
    // A real airframe answers the yaw stick with a lag, and the image a
    // tracker works on is late. Yaw-rate lag 0.3 s, the box 150 ms old; a
    // target point 40 deg right, far away. Aggressive P alone overshoots and
    // rings; the same P with D settles. `gains` sets them in the program.
    auto yawRun = [&](const char* gainsLine, double& overshoot, double& settleS) {
        ScriptMode m(params());
        std::string err;
        std::string src = std::string(gainsLine) + "\nsteer door aim centre speed 0 m/s for 8 s\nend\n";
        m.load(compileOk(src), &err);
        WorldState w; w.estValid = true; w.vehAltM = 5.f; w.missionGo = true;
        m.onEnter(w); w.missionGo = true;
        const double f = 554.256, target = 40.0, dt = 0.05;
        double yaw = 0, rate = 0, t = 0;
        std::vector<double> hist(3, 0.0);                    // headings 150 ms back
        overshoot = 0; settleS = -1;
        for (int i = 0; i < 160 && !m.finished(); ++i) {
            t += dt;
            const double seenYaw = hist.front();             // the image is late
            double off = target - seenYaw;
            Detection d; d.label = "door"; d.confidence = 0.9f;
            const int cx = int(320 + f * std::tan(off / 57.2958));
            d.box = cv::Rect(cx - 10, 200, 20, 40);
            w.detections = {d};
            w.detStampS = t; w.tickMonoS = t; w.vehYawDeg = float(yaw);
            ControlCtx c; c.dt = float(dt); c.frameW = 640; c.frameH = 480;
            const ControlCmd cmd = m.update(w, c);
            rate += (cmd.yaw * 90.0 - rate) * dt / 0.3;      // the airframe's lag
            yaw += rate * dt;
            hist.erase(hist.begin()); hist.push_back(yaw);
            overshoot = std::max(overshoot, yaw - target);
            if (std::fabs(yaw - target) > 2.0) settleS = -1;
            else if (settleS < 0) settleS = t;
        }
    };
    {
        double osP, stP, osPD, stPD;
        yawRun("gains yaw kp 4 kd 0", osP, stP);
        yawRun("gains yaw kp 4 kd 0.6", osPD, stPD);
        char b[160]; std::snprintf(b, sizeof b, "P: overshoot %.1f deg, settled %.1f s;  PD: %.1f deg, %.1f s",
                                   osP, stP, osPD, stPD);
        check("PD onto the target point: D damps what aggressive P overshoots",
              osP > 4.0 && osPD < 0.5 * osP && stPD > 0.0 && (stP < 0.0 || stPD < stP), b);
    }

    // ---- found by the review of 2026-12-23 --------------------------------
    // The whole mode registry, as aboard: `run MODE` finds the real ones.
    struct Rig {
        ModeManager m; Controller c; Sim sim; ScriptMode* sm = nullptr;
        ControlCmd last; bool rth = false; double lastBat = 0;
        explicit Rig(const std::string& src) {
            MissionController::Params mp; mp.useMap = false; mp.settleSec = 0.3f;
            register_standard_modes(m, mp, params());
            sm = static_cast<ScriptMode*>(m.find("SCRIPT"));
            sim.init();
            std::string err;
            if (!sm->load(compileOk(src), &err)) std::printf("load: %s\n", err.c_str());
            m.select("SCRIPT", sim.s);
            sim.s.missionGo = true;
        }
        void run(double secs) { for (int i = 0; i < int(secs / 0.05); ++i) sim.step(*sm); }
        bool landing() const { return sim.s.fcRequest == WorldState::FcRequest::LAND; }
    };
    {
        Rig r("run FOLLOW_ROAD for 30 s\nland\n");
        r.run(1);
        r.sim.s.missionGo = false; r.run(0.5);
        r.sim.s.missionGo = true; r.run(1);              // a null delegate was called here
        check("GO off and on during `run`: it carries on", r.sm->status().find("running") == 0, r.sm->status());
    }
    {
        Rig r("state look {\n hold 1 s\n if seen door { -> thru }\n}\nstate landing { land }\n"
              "state thru { hold 5 s\n land }\n");
        r.run(4);
        check("a state that ends in an `if` does not run into the next one",
              !r.landing() && r.sm->stateName() == "look", r.sm->status());
        Rig h("on battery < 95% { if alt > 50 m { resume } }\non seen person { land }\nhold 60 s\n");
        h.run(2);
        check("nor a handler into the next handler", !h.landing(), h.sm->status());
        const kms::CompileResult both = kms::compile("hold 1 s\nif alt > 3 m { land } else { rtl }\n", "t");
        check("an if/else that ends both ways is a whole program", both.ok, both.report("t"));
    }
    {
        Rig r("on battery < 50% { rtl }\nstate a {\n when seen door -> b\n hold 1 s\n}\nstate b { land }\n");
        r.run(4);
        const bool waiting = !r.sm->finished();
        r.sim.s.vehBattery = 0.4f;
        r.run(1);
        check("a state whose steps ran out keeps the mission's handlers live",
              waiting && r.sim.s.fcRequest == WorldState::FcRequest::RTL, r.sm->status());
    }
    {
        Rig r("run AUTONOMY for 2 s\nhold 1 s\nland\n");
        r.run(6);
        check("`run AUTONOMY` ending does not switch the script's GO off", r.landing(), r.sm->status());
    }
    {
        Rig r("on battery < 80% { say \"low-ish\"\n resume }\nup 5 m\nhold 60 s\n");
        for (int i = 0; i < 20 * 40; ++i) { r.sim.step(*r.sm); if (r.sim.s.vehAltM > 9.f) r.sim.s.vehBattery = 0.7f; }
        char b[48]; std::snprintf(b, sizeof b, "from 5 m to %.1f m", double(r.sim.s.vehAltM));
        check("`up 5 m` interrupted and resumed climbs 5 m, not 9", std::fabs(r.sim.s.vehAltM - 10.f) < 0.3f, b);
    }
    // NO MOTION WITHOUT A POSITION, whatever flies the step.
    for (const char* step : {"nav direct\nlet a = enu(60, 0)\ngoto a timeout 60 s", "cruise speed 2 m/s for 60 s",
                             "fly crosshair 0 0 throttle 0.5 for 60 s"}) {
        const std::string src = std::string("fence 100 m\n") + step + "\nland\n";
        const std::string name = std::string(step).substr(0, 10);
        Rig r(src);
        r.run(4);
        const double v0 = std::fabs(r.sim.v);
        r.sim.s.fcEkfValid = true; r.sim.s.fcEkfVelVar = 1.5f; r.sim.s.fcEkfFlags = 0xFF;
        r.run(4);
        check((name + "...: a failing EKF stops it").c_str(), v0 > 0.5 && std::fabs(r.sim.v) < 0.1, r.sm->status());
        // Nothing reaches the FC's estimator (it says it is fine): stop, do not
        // land; and when it is fed again, go on.
        Rig q(src);
        q.run(4);
        q.sim.s.fcPosSource = 6; q.sim.s.fcEkfValid = true; q.sim.s.fcEkfFlags = 0xFF; q.sim.s.fcEkfVelVar = 0.01f;
        q.sim.s.fcEkfStarvedS = 2.0f;
        q.run(2);
        const double v1 = std::fabs(q.sim.v);
        q.sim.s.fcEkfStarvedS = 3.0f;
        q.run(4);
        const double v2 = std::fabs(q.sim.v);
        const bool landed = q.sim.s.fcRequest != WorldState::FcRequest::NONE;
        q.sim.s.fcEkfStarvedS = 0.f;
        q.run(4);
        check((name + "...: an FC given nothing stops it, unlanded, until it is fed").c_str(),
              v1 > 0.5 && v2 < 0.1 && !landed && std::fabs(q.sim.v) > 0.5, q.sm->status());
        Rig e(src);
        e.run(4);
        e.sim.s.estValid = false;
        e.run(4);
        const double at = std::hypot(e.sim.s.estPe, e.sim.s.estPn);
        e.run(4);
        check((name + "...: no estimate, no motion, so no lost fence").c_str(),
              std::hypot(e.sim.s.estPe, e.sim.s.estPn) - at < 0.1, e.sm->status());
        Rig g(src);
        g.sim.s.fcPosSource = 3; g.sim.s.vehFix = 3;
        g.run(4);
        g.sim.s.vehFix = 0;
        g.run(0.2);
        check((name + "...: GNSS lost while flying on it: LAND").c_str(), g.landing(), g.sm->status());
    }
    {   // ONE DETECTION IS ONE MEASUREMENT: a box held for most of a second
        // while the aircraft flies on must not carry its object along.
        ScriptMode::Params p = params();
        ScriptMode m(p);
        std::string err;
        m.load(compileOk("cruise speed 3 m/s until distance to person < 0.1 m timeout 9 s\nland\n"), &err);
        Sim sim; sim.init();
        m.onEnter(sim.s); sim.s.missionGo = true;
        const double f = 320.0 / std::tan(30.0 * 3.14159265 / 180.0), obj = 12.0;
        double next = 0, worst = 0;
        for (int i = 0; i < 20 * 5; ++i) {
            if (sim.t >= next && obj - sim.s.estPn > 2.0) {
                const double d = obj - sim.s.estPn, dep = std::atan2(5.0, d);          // its foot, from 5 m up
                const double y = std::tan(dep - 30.0 * 3.14159265 / 180.0) * f;
                Detection det; det.label = "person"; det.confidence = 0.9f;
                det.box = cv::Rect(300, int(240 + y) - 60, 40, 60);
                sim.s.detections = {det};
                sim.s.detStampS = sim.t;
                next = sim.t + 0.8;
            }
            sim.step(m);
            double e, n, u;
            if (sim.t > 0.1 && m.memory("person", e, n, u)) worst = std::max(worst, std::fabs(n - obj));
        }
        char b[64]; std::snprintf(b, sizeof b, "at worst %.2f m off", worst);
        check("a remembered object stays put between detections", worst > 0.0 && worst < 0.8, b);
    }

    std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return fails ? 1 : 0;
}
