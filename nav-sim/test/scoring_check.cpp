// scoring_check -- the simulator's own judgement, on the truth: did it touch
// anything, for how long did it fly, and did it fly on what it would know.
//
// Every number in docs/ rests on these, and each was wrong once:
//   - the benchmarks measured clearance to cell CENTRES, up to 0.87 of a cell
//     too generous, and only where a step ended;
//   - every contact was filed as "into unknown", asked of the wrong cell;
//   - an autopilot's own mission could go through a house and "DOCK";
//   - the clock stopped when a script ended;
//   - a GNSS-denied flight steered on the simulator's true position.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>

#include "flight_show.hpp"
#include "mission_compile.hpp"
#include "rl_env.hpp"
#include "voxel_world.hpp"

using namespace sim;

static int fails = 0;
static void check(bool ok, const char* what) {
    std::printf("  %-74s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok) ++fails;
}

// Every cell in reach, no shortcuts.
static float slow(const VoxelWorld& w, float x, float y, float z, float maxR) {
    int cx, cy, cz;
    w.worldToCell(x, y, z, cx, cy, cz);
    const float c = w.cell();
    const int r = int(maxR / c) + 2;
    float best = maxR;
    for (int k = cz - r; k <= cz + r; ++k)
        for (int j = cy - r; j <= cy + r; ++j)
            for (int i = cx - r; i <= cx + r; ++i) {
                if (!w.solid(i, j, k)) continue;
                float wx, wy, wz;
                w.cellCentre(i, j, k, wx, wy, wz);
                const float dx = std::max(std::fabs(wx - x) - c / 2, 0.f), dy = std::max(std::fabs(wy - y) - c / 2, 0.f),
                            dz = std::max(std::fabs(wz - z) - c / 2, 0.f);
                best = std::min(best, std::sqrt(dx * dx + dy * dy + dz * dz));
            }
    return best;
}

static void clearance() {
    std::printf("clearance\n");
    std::mt19937 g(5);
    for (int layout : {0, 1}) {                          // dense, sparse bricks
        VoxelWorld::forceLayout(layout);
        VoxelWorld w;
        w.init(0.25f, -8, -8, 0, 64, 64, 32);
        std::uniform_int_distribution<int> X(0, 63), Z(0, 31);
        for (int i = 0; i < 900; ++i) w.set(X(g), X(g), Z(g));
        std::uniform_real_distribution<float> P(-9, 9), U(-1, 9), D(-0.4f, 0.4f);
        float worst = 0, worstAlong = 0;
        bool nearest = true;
        for (int i = 0; i < 4000; ++i) {
            const float a[3] = {P(g), P(g), U(g)};
            VoxelWorld::Nearest n;
            const float c = w.clearance(a[0], a[1], a[2], 1.2f, &n);
            worst = std::max(worst, std::fabs(c - slow(w, a[0], a[1], a[2], 1.2f)));
            if (n.any) {
                const float d = std::max({std::fabs(n.x - a[0]), std::fabs(n.y - a[1]), std::fabs(n.z - a[2])}) - 0.125f;
                nearest = nearest && d <= c + 1e-4f;
            } else nearest = nearest && c == 1.2f;
            if (i % 4) continue;
            const float b[3] = {a[0] + D(g), a[1] + D(g), a[2] + D(g)};
            float least = 1.2f;
            for (int k = 0; k <= 200; ++k) {
                const float t = k / 200.f;
                least = std::min(least, slow(w, a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t,
                                             a[2] + (b[2] - a[2]) * t, 1.2f));
            }
            worstAlong = std::max(worstAlong, std::fabs(w.clearanceAlong(a, b, 1.2f) - least));
        }
        check(worst < 1e-4f, layout ? "sparse: to the cells' surfaces, exactly" : "dense: to the cells' surfaces, exactly");
        check(nearest, "and the nearest cell is the nearest");
        check(worstAlong < 0.011f, "along a step: the least of it, to 1 cm");
    }
    VoxelWorld::forceLayout(-1);
}

// The benchmark's episodes, against the geometry.
static void bench() {
    std::printf("the benchmark's own count\n");
    int hits = 0, agree = 0, n = 0, mapped = 0;
    bool under = true;
    for (BaselinePolicy pol : {BaselinePolicy::Goal, BaselinePolicy::Random})
        for (int seed = 101; seed <= 104; ++seed) {
            EnvConfig c;
            c.objective = EnvConfig::RANGE; c.world = "maze"; c.seed = unsigned(seed); c.maxSteps = 250;
            c.camW = 160; c.camH = 120; c.truthDepth = true; c.horizonS = 0.6f;
            VoxelEnv e(c);
            unsigned rng = unsigned(seed) * 7919u;
            EnvStep st;
            float least = 9.f;
            for (int t = 0; t < c.maxSteps; ++t) {
                st = e.step(chooseIn(pol, e, rng));
                float x, y, z;
                e.position(x, y, z);
                least = std::min(least, slow(e.world(), x, y, z, 1.2f));
                if (st.done || st.truncated) break;
            }
            ++n;
            hits += st.collisions > 0;
            mapped += st.collisions > 0 && !st.hitUnknown;
            // Never more generous than the geometry where the steps ended.
            under = under && st.minClearM <= least + 1e-3f;
            agree += (st.collisions > 0) || least >= c.robotR;
        }
    std::printf("  %d of %d touched something, %d of them something already mapped\n", hits, n, mapped);
    check(under, "minClearM is never above the true clearance");
    check(agree == n, "no episode under the body's radius is scored clean");
}

// EnvConfig::knowHeight: told how high it is, a planner is not offered the move
// that would put it onto the ground its camera cannot see. Flown by the worst
// pilot there is, who always takes the steepest way down on offer -- not by a
// planner, whose choices differ in the last bit from one compiler to the next.
static void height() {
    std::printf("the planners' height\n");
    int below[2] = {0, 0};
    float lowest = 9.f;
    for (int knows : {0, 1})
        for (int seed : {106, 110}) {
            EnvConfig c;
            c.objective = EnvConfig::RANGE; c.world = "maze"; c.seed = unsigned(seed); c.maxSteps = 80;
            c.camW = 160; c.camH = 120; c.truthDepth = true; c.horizonS = 0.6f; c.knowHeight = knows != 0;
            VoxelEnv e(c);
            EnvStep st;
            for (int t = 0; t < c.maxSteps && !st.done; ++t) {
                const auto& m = e.actionMask();
                const auto& o = e.observation();
                const size_t F = size_t(VoxelEnv::obsFeaturesPerPrim());
                int act = 0;
                float down = 9.f;
                for (size_t i = 0; i < m.size(); ++i)
                    if (m[i] && o[i * F + 4] < down) { down = o[i * F + 4]; act = int(i); }     // endEl
                st = e.step(act);
                float x, y, z;
                e.position(x, y, z);
                if (knows) lowest = std::min(lowest, z);
            }
            below[knows] += st.collisions && st.hitBelow;
        }
    std::printf("  always down: onto the ground %d of 2 not knowing, %d of 2 knowing; lowest then %.2f m\n", below[0],
                below[1], double(lowest));
    check(below[0] == 2, "without its height it can be flown onto the ground");
    check(below[1] == 0 && lowest > 0.6f, "with it, it cannot");
}

// An airframe moved along a path by hand, with an estimate of its own.
struct Rails : kshow::Plant {
    bool passenger = false;
    float ve = 0, vu = 0, errE = 0;
    float fly = 0;                        // seconds before it lands
    CamPose at;
    bool started = false, handed = false;
    double t = 0;
    const char* name() const override { return "rails"; }
    void start(const CamPose& s, float floor) override { at = s; at.u = floor + 0.15f; floor_ = floor; }
    bool ready(CamPose& truth) override {
        t += 0.05;
        if (passenger || handed) {
            at.e += ve * 0.05f;
            at.u = std::max(floor_ + 0.15f, at.u + vu * 0.05f);
        } else if (at.u < floor_ + 1.5f) { at.u += 0.05f; truth = at; return false; }
        truth = at;
        return !passenger;
    }
    void step(const ControlCmd&, float, CamPose& truth, float& speed) override { truth = at; speed = 0; }
    void handOff(WorldState::FcRequest) override { handed = true; vu = -0.5f; }
    double timeS() const override { return t; }
    bool moduleWhileIdle() const override { return false; }
    bool telemetry(double, WorldState& s) override {
        s.vehArmed = true; s.vehAltM = at.u - floor_ - 0.15f;
        s.estValid = true; s.estPe = at.e + errE; s.estPn = at.n; s.estEphM = 0.5f;
        return true;
    }
    float floor_ = 0;
};

static void flights() {
    kshow::FlightParams p;
    p.world = "gallery"; p.camW = 160; p.camH = 120; p.stereo = false;
    std::printf("a flight the autopilot flies by itself\n");
    {
        auto r = std::make_shared<Rails>();
        r->passenger = true;
        p.plant = r;
        kshow::FlightShow f(p);
        for (int i = 0; i < 40; ++i) f.tick();
        check(f.stats().collisions == 0, "standing on the ground is not a collision");
        r->vu = 1.f;
        for (int i = 0; i < 30; ++i) f.tick();
        r->vu = 0; r->ve = 4.f;
        for (int i = 0; i < 200; ++i) f.tick();          // 40 m, through the walls of a 10-12 m room
        check(f.stats().collisions >= 1, "going through a wall is");
    }
    std::printf("a script that ends in `land`, on an estimate 3 m out\n");
    {
        const kms::CompileResult cr = kms::compile("hold 2 s\nland\n", "scoring");
        check(cr.ok, "the script compiles");
        if (!cr.ok) { std::printf("%s", cr.report("scoring").c_str()); return; }
        auto r = std::make_shared<Rails>();
        r->errE = 3.f;
        p.plant = r;
        p.script = std::make_shared<kms::Program>(cr.program);
        kshow::FlightShow f(p);
        int i = 0;
        for (; i < 400 && !f.scriptEnded(); ++i) f.tick();
        check(f.scriptEnded() && r->handed, "it lands");
        check(std::fabs(f.state().estPe - f.truth().e - 3.f) < 0.01f, "it was steered on its own estimate, not the truth");
        const float t0 = f.stats().timeS;
        for (int k = 0; k < 100; ++k) f.tick();          // 5 s of landing
        check(std::fabs(f.stats().timeS - t0 - 5.f) < 0.1f, "the clock runs on while it lands");
        check(f.stats().collisions == 0, "touching down is not a collision");
    }
}

int main() {
    clearance();
    bench();
    height();
    flights();
    std::printf(fails ? "scoring_check: %d FAILED\n" : "scoring_check: all passed\n", fails);
    return fails ? 1 : 0;
}
