#include "rl_env.hpp"
#include "ego_planner.hpp"
#include "frontier_goal.hpp"
#include "footage.hpp"

#include <cstdlib>
#include <cstring>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <queue>
#include <cstdio>
#include <unordered_map>

namespace sim {

namespace {
// Is there room to begin here? To the cells' CENTRES, as it always was, so that
// every episode in docs/ still begins where it did -- and never touching.
bool roomToStart(const VoxelWorld& w, float x, float y, float z, float want, float robotR) {
    int cx, cy, cz; w.worldToCell(x, y, z, cx, cy, cz);
    const int r = int((want + 0.5f) / w.cell()) + 1;
    for (int dz = -r; dz <= r; ++dz)
        for (int dy = -r; dy <= r; ++dy)
            for (int dx = -r; dx <= r; ++dx) {
                if (!w.solid(cx + dx, cy + dy, cz + dz)) continue;
                float wx, wy, wz; w.cellCentre(cx + dx, cy + dy, cz + dz, wx, wy, wz);
                if (std::sqrt((wx-x)*(wx-x) + (wy-y)*(wy-y) + (wz-z)*(wz-z)) < want) return false;
            }
    return w.clearance(x, y, z, want) >= robotR;
}
}  // namespace

struct VoxelEnv::Impl {
    VoxelWorld  world;
    VoxelMap    map;
    // THE LADDER, as voxel_live and voxel_sim run it. One 0.25 m map is honest
    // to about 3.5 m and blind past it, so a planner marching it alone rejects
    // everything further out as UNCONFIRMED -- not because anything is there,
    // but because nothing has been measured. The coarser levels buy range at
    // the cost of resolution, and the planner queries the FINEST level whose
    // honest range still covers the distance being marched.
    VoxelMap    mapMid, mapFar;
    VoxelMapParams mpMid, mpFar;
    BearingField bfield;
    std::unique_ptr<DepthCamera> cam;
    TrajectoryPlanner traj;
    CamParams cp;
    VoxelMapParams mp;

    float px = 0, py = 0, pz = 0, yaw = 0;
    float goalE = 0, goalN = 0, goalU = 0;
    float startDist = 1.f, prevDist = 1.f;
    float startX = 0.f, startY = 0.f;        // for netDisp; see EnvStep
    float prevNet = 0.f;                     // last step's net displacement
    float worldSpan = 100.f;                 // for the RANGE scaling
    float travel = 0.f, minClear = 1e9f;
    float minGoalDist = 1e9f; int minGoalStep = 0;
    // Episode totals per reward term. EnvStep is built fresh every step, so
    // these have to live with the episode or they accumulate nothing.
    float aProgress = 0, aCoverage = 0, aTime = 0, aStop = 0, aClear = 0, aSeen = 0, aRevisit = 0, aTerm = 0;
    int   steps = 0, stopped = 0, collisions = 0;
    // Visit counts, so a policy can know it has been here before. The maze
    // failure is a planner re-deriving the same local preference at a junction
    // it has already left once.
    std::unordered_map<long long, float> visits;
    // The flown path, world metres. Kept only for the watch view -- nothing in
    // the observation or the reward reads it, so recording it cannot change
    // what the policy learns.
    std::vector<cv::Point2f> trail;
    // The last depth image, kept only so it can be looked at.
    cv::Mat lastDepth;
    // The EGO-style baseline's state (egoAction): its current trajectory, how
    // long it has been followed, and which waypoint it is flying to.
    EgoPlanner ego;
    float egoT = 0.f;
    int   egoSince = 0, egoWp = 0;
    bool  egoHavePrev = false;
    float egoPrev[3] = {0, 0, 0};
    // FreeMF / EgoF / EgoM: the frontier, updated every few steps, and a
    // second EGO optimiser that treats unknown as a wall.
    FrontierGoal fg;
    int   fgTick = 0;
    int   commitTick = 0;
    float commitAz = 0.f;
    EgoPlanner egoK;
    float egoKT = 0.f;
    int   egoKSince = 0;
    bool  egoKHavePrev = false;
    float egoKPrev[3] = {0, 0, 0};
    float startZ = 0.f;
    float groundZ = -1e9f;                   // under the start: see EnvConfig::knowHeight

    Impl(const TrajParams& tp) : traj(tp) {}

    long long visitKey(float x, float y, float cellM) const {
        const long long ix = (long long)std::floor(x / cellM);
        const long long iy = (long long)std::floor(y / cellM);
        return ix * 1000003LL + iy;
    }
};

VoxelEnv::VoxelEnv(const EnvConfig& c) : cfg_(c) {
    TrajParams tp;
    tp.robotR = cfg_.robotR;
    tp.horizonS = cfg_.horizonS;
    tp.dt = cfg_.dt;
    tp.coreFrac = cfg_.coreFrac;
    im_.reset(new Impl(tp));
    reset(cfg_.world, cfg_.seed);
}

VoxelEnv::~VoxelEnv() = default;

const char* baselineName(BaselinePolicy p) {
    switch (p) {
        case BaselinePolicy::Random:   return "random";
        case BaselinePolicy::FreeM:    return "freeM";
        case BaselinePolicy::Goal:     return "goal";
        case BaselinePolicy::Score:    return "score";
        case BaselinePolicy::FreeG:    return "freeG";
        case BaselinePolicy::NovelG:   return "novelG";
        case BaselinePolicy::Cover:    return "cover";
        case BaselinePolicy::FrontRaw: return "frontRaw";
        case BaselinePolicy::Ego:      return "ego";
        case BaselinePolicy::FreeMF:   return "freeMF";
        case BaselinePolicy::EgoF:     return "egoF";
        case BaselinePolicy::EgoM:     return "egoM";
        case BaselinePolicy::FreeMC:   return "freeMC";
        default:                       return "circler";
    }
}

int chooseBaseline(BaselinePolicy pol, const std::vector<float>& obs,
                   const std::vector<uint8_t>& mask, int nPrims, unsigned& rng) {
    // Ego plans on the MAP, which the observation does not carry. Answering
    // with some other planner's choice would put the wrong row under its name.
    if (pol == BaselinePolicy::Ego || pol == BaselinePolicy::FreeMF || pol == BaselinePolicy::EgoF ||
        pol == BaselinePolicy::EgoM || pol == BaselinePolicy::FreeMC)
        throw std::invalid_argument(std::string(baselineName(pol)) +
                                    " needs the map: use VoxelEnv (chooseIn)");
    const int F = VoxelEnv::obsFeaturesPerPrim();
    std::vector<int> legal;
    for (int i = 0; i < nPrims && i < (int)mask.size(); ++i)
        if (mask[i]) legal.push_back(i);
    if (legal.empty()) return 0;
    if (pol == BaselinePolicy::Random) {
        rng = rng * 1664525u + 1013904223u;
        return legal[rng % legal.size()];
    }
    // EVERY WEIGHT BELOW IS HAND-SET AND NONE OF THEM WERE SWEPT. These exist
    // to bracket the objective from the classical side, not to be the best
    // planner obtainable -- a tuned baseline and an untuned policy is no more
    // honest a comparison than the reverse. They are quoted as written.
    int best = legal[0];
    float bestV = -1e30f;
    for (int i : legal) {
        const float* o = &obs[size_t(i) * F];
        // HORIZONTAL confirmed-free distance. o[0] is the free length ALONG
        // the path, so a steep climb buys o[0] without covering any ground --
        // and net displacement and cells visited are both horizontal. cos of
        // the end elevation projects it down. (o[4] is endEl/90, hence the
        // quarter turn.)
        const float ground = o[0] * std::cos(o[4] * 1.57079633f);
        const float turn   = std::fabs(o[6]);
        // FRACTION OF THE COMMANDED PATH THAT IS CONFIRMED FREE, and it has to
        // be a ratio. o[0] is freeM/(3*horizonS) and o[5] is speed/3, so
        // o[5] is exactly the commanded distance in the same units -- the
        // quotient is dimensionless and, crucially, independent of horizonS,
        // which is 0.6 in the maze and 2.0 everywhere else. A fixed threshold
        // on o[0] alone would mean a different number of metres per world.
        const float sfree  = std::min(1.f, o[0] / std::max(0.05f, o[5]));
        float vv;
        switch (pol) {
            case BaselinePolicy::FreeM: vv = o[0]; break;
            case BaselinePolicy::Goal:  vv = -o[3]; break;
            // o[0], NOT o[1]. This read o[1] when that slot held e.clear --
            // and e.clear was freeLen/(vMax*horizonS) while o[0] is
            // freeM/(3*horizonS) with vMax exactly 3, so the two were the same
            // number. o[1] now carries a SIGNED bearing, which would have made
            // this baseline prefer primitives to the right of the goal and
            // avoid ones to the left. Pointing at the surviving copy restores
            // the previous behaviour bit-for-bit rather than approximately.
            case BaselinePolicy::Score:
                vv = 0.7f * o[0] - 1.0f * o[3] - 0.25f * turn
                   + 0.5f * o[2] - 2.0f * std::max(0.f, o[4]);
                break;
            case BaselinePolicy::FreeG:
                vv = ground * (1.f - 0.20f * turn);
                break;
            case BaselinePolicy::NovelG:
                // o[8] is the decayed visit count at the endpoint, already in
                // [0,1], so 0.35 trades a fully-revisited cell against about a
                // third of the best available ground.
                vv = ground * (1.f - 0.20f * turn) - 0.35f * o[8];
                break;
            case BaselinePolicy::Cover:
                // o[7] is "this rollout stopped on UNKNOWN" -- the frontier.
                // The hinge is the safety gate: the frontier bonus is worth
                // nothing until most of the commanded path is confirmed free,
                // and full value only when all of it is. Unknown is not free,
                // so steering at it is only allowed along known-clear air.
                vv = ground
                   + 0.45f * o[7] * (std::max(0.f, sfree - 0.6f) / 0.4f)
                   - 0.35f * o[8]
                   - ground * (0.20f * turn + 0.35f * std::fabs(o[4]));
                break;
            case BaselinePolicy::FrontRaw:
                // The gate removed, and nothing else. o[0] is a tiebreak only.
                vv = o[7] + 0.02f * o[0];
                break;
            default:   // Circler
                vv = turn + 0.05f * o[0];
                break;
        }
        if (vv > bestV) { bestV = vv; best = i; }
    }
    return best;
}

int chooseIn(BaselinePolicy pol, VoxelEnv& env, unsigned& rng) {
    if (pol == BaselinePolicy::Ego) return env.egoAction();
    if (pol == BaselinePolicy::FreeMF) return env.frontierAction();
    if (pol == BaselinePolicy::EgoF) return env.egoToAction(true);
    if (pol == BaselinePolicy::EgoM) return env.egoToAction(false);
    if (pol == BaselinePolicy::FreeMC) return env.commitAction();
    return chooseBaseline(pol, env.observation(), env.actionMask(), env.nPrims(), rng);
}

int VoxelEnv::nPrims() const { return int(im_->traj.librarySize()); }

// THE STOPPING PATH (EnvConfig::backupCore): from the start through the next
// replan point (the rollout's first sample -- what step() flies) and on for
// the braking distance at the primitive's own speed, every sample's body must
// have no occupied cell and a core of backupCore x robotR confirmed FREE.
// Past the braking distance the primitive may see unknown, as before.
bool VoxelEnv::backupClear(size_t i, float speed) const {
    const Impl& I = *im_;
    const TrajParams& tp = I.traj.params();
    const std::vector<std::array<float, 3>>& pts = I.traj.primPoints(i);
    if (pts.empty()) return false;
    const float stop = speed * tp.reactS + speed * speed / (2.f * std::max(0.1f, tp.decelMs2));
    const float ca = std::cos(I.yaw * sim::PI_F / 180.f), sa = std::sin(I.yaw * sim::PI_F / 180.f);
    auto clearAt = [&](const std::array<float, 3>& b) {
        const float wx = I.px + b[0] * ca + b[1] * sa, wy = I.py - b[0] * sa + b[1] * ca, wz = I.pz + b[2];
        if (!I.map.sphereClear(wx, wy, wz, tp.robotR, 0.f)) return false;
        if (cfg_.backupNearM > 0.f && !I.map.occupiedNear(wx, wy, wz, cfg_.backupNearM)) return true;
        if (cfg_.backupBall) return I.map.sphereClear(wx, wy, wz, tp.robotR, cfg_.backupCore);
        return I.map.discFree(wx, wy, wz, tp.robotR * cfg_.backupCore, I.map.params().cell);
    };
    float s = 0.f, reach = -1.f;
    std::array<float, 3> prev{0.f, 0.f, 0.f};
    for (size_t k = 0; k < pts.size(); ++k) {
        s += std::sqrt((pts[k][0] - prev[0]) * (pts[k][0] - prev[0]) + (pts[k][1] - prev[1]) * (pts[k][1] - prev[1]) +
                       (pts[k][2] - prev[2]) * (pts[k][2] - prev[2]));
        prev = pts[k];
        if (k == 0) reach = s + stop;              // the replan point, plus the stop
        if (!clearAt(pts[k])) return false;
        if (s >= reach) return true;
    }
    // A rollout shorter than the stop: carry on straight along its last leg.
    if (pts.size() >= 2) {
        const std::array<float, 3>& a = pts[pts.size() - 2];
        const std::array<float, 3>& b = pts.back();
        const float L = std::max(1e-3f, std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) +
                                                  (b[2] - a[2]) * (b[2] - a[2])));
        const float step = std::max(0.05f, I.map.params().cell);
        for (float t = step; s + t <= reach + 1e-4f; t += step) {
            const std::array<float, 3> q{b[0] + (b[0] - a[0]) / L * t, b[1] + (b[1] - a[1]) / L * t,
                                         b[2] + (b[2] - a[2]) / L * t};
            if (!clearAt(q)) return false;
        }
    }
    return true;
}

// THE EGO-STYLE BASELINE (ego_planner.hpp). It needs the map, not just the
// observation, so it lives here rather than in chooseBaseline -- but it picks
// from the same mask, and its choice is flown by the same step(), so it is
// scored through the identical harness.
//
// WAYPOINTS: the goal, then back to the spawn, then the goal again. A
// waypoint planner given one waypoint would hover on it for the rest of a
// travel-objective episode, which measures nothing; flying a patrol between
// two is what such a planner is for. Under RANGE the goal is scaffolding
// either way.
//
// It replans every kReplanSteps (EGO replans continuously; 0.5 s here) or
// when the aircraft has drifted off the trajectory, and flies the admissible
// primitive whose rollout lies closest to the trajectory over its horizon.
int VoxelEnv::egoAction() {
    Impl& I = *im_;
    std::vector<int> legal;
    for (int i = 0; i < nPrims() && i < (int)mask_.size(); ++i)
        if (mask_[i]) legal.push_back(i);
    if (legal.empty()) return 0;
    constexpr int kReplanSteps = 5;
    constexpr float kDeviationM = 0.5f;
    const float dt = cfg_.dt;
    const EgoPlanner::V3 pos{I.px, I.py, I.pz};
    EgoPlanner::V3 vel{0, 0, 0};
    if (I.egoHavePrev)
        for (int a = 0; a < 3; ++a) vel[a] = (pos[a] - I.egoPrev[a]) / dt;
    for (int a = 0; a < 3; ++a) I.egoPrev[a] = pos[a];
    I.egoHavePrev = true;

    auto waypoint = [&]() {
        return I.egoWp == 0 ? EgoPlanner::V3{I.goalE, I.goalN, I.goalU}
                            : EgoPlanner::V3{I.startX, I.startY, I.startZ};
    };
    EgoPlanner::V3 wp = waypoint();
    bool replan = !I.ego.valid() || I.egoSince >= kReplanSteps;
    if (std::hypot(wp[0] - pos[0], wp[1] - pos[1]) < cfg_.goalTolM) {
        I.egoWp ^= 1; wp = waypoint(); replan = true;
    }
    if (!replan) {
        const EgoPlanner::V3 s = I.ego.sample(I.egoT);
        if (std::hypot(std::hypot(s[0] - pos[0], s[1] - pos[1]), s[2] - pos[2]) > kDeviationM) replan = true;
    }
    if (replan) {
        I.ego.plan(I.map, pos, vel, wp);
        I.egoT = 0.f; I.egoSince = 0;
    }

    int best = legal[0];
    float bestC = 1e30f;
    const float ca = std::cos(I.yaw * sim::PI_F / 180.f), sa = std::sin(I.yaw * sim::PI_F / 180.f);
    for (int i : legal) {
        float c = 0.f;
        if (I.ego.valid()) {
            const auto& pts = I.traj.primPoints(size_t(i));
            for (size_t k = 0; k < pts.size(); ++k) {
                const float wx = I.px + pts[k][0] * ca + pts[k][1] * sa;
                const float wy = I.py - pts[k][0] * sa + pts[k][1] * ca;
                const float wz = I.pz + pts[k][2];
                const EgoPlanner::V3 s = I.ego.sample(I.egoT + float(k + 1) * dt);
                c += (wx - s[0]) * (wx - s[0]) + (wy - s[1]) * (wy - s[1]) + (wz - s[2]) * (wz - s[2]);
            }
        } else {
            // No trajectory: EGO would brake. The slowest, straightest
            // admissible primitive is the nearest thing in the library.
            float sp, yr, cl;
            I.traj.primCommand(size_t(i), sp, yr, cl);
            c = sp + std::fabs(yr) / 100.f + std::fabs(cl);
        }
        if (c < bestC) { bestC = c; best = i; }
    }
    I.egoT += dt;
    ++I.egoSince;
    return best;
}

// ------------------------------------------------- frontier and EGO variants
namespace {
// freeM's own choice, bit for bit: the first admissible primitive with the
// largest o[0] (chooseBaseline, BaselinePolicy::FreeM).
int freeMChoice(const std::vector<float>& obs, const std::vector<int>& legal) {
    const int F = VoxelEnv::obsFeaturesPerPrim();
    int best = legal[0];
    float bv = -1e30f;
    for (int i : legal)
        if (obs[size_t(i) * F] > bv) { bv = obs[size_t(i) * F]; best = i; }
    return best;
}
float angDiff(float a, float b) {
    float d = a - b;
    while (d > 180.f) d -= 360.f;
    while (d < -180.f) d += 360.f;
    return d;
}
}  // namespace

int VoxelEnv::frontierCells() const { return im_->fg.frontierCells(); }

int VoxelEnv::frontierAction() {
    Impl& I = *im_;
    std::vector<int> legal;
    for (int i = 0; i < nPrims() && i < (int)mask_.size(); ++i)
        if (mask_[i]) legal.push_back(i);
    if (legal.empty()) return 0;
    // Every 5 steps (0.5 s): a frontier moves only as the map grows.
    constexpr int kEvery = 5;
    if (I.fgTick % kEvery == 0) I.fg.update(I.map, I.px, I.py, I.pz, kEvery, I.yaw);
    ++I.fgTick;
    if (!I.fg.have()) return freeMChoice(obs_, legal);
    // HAND-SET, NOT SWEPT, like every baseline weight here: 0.6 means a
    // primitive aimed straight at the frontier path is worth 1.6x its
    // confirmed-free length and one aimed away 0.4x. It leans; it never
    // admits anything the mask did not.
    //
    // AND IT LEANS ONLY AMONG PRIMITIVES THAT CAN STOP INSIDE WHAT THEY HAVE
    // SEEN (EnvConfig::brakeMask's rule). The first version leaned over every
    // admissible primitive and crashed 4 times in 24 where freeM crashed in
    // none, all into unknown space: leaning toward a frontier trades
    // confirmed-free length for direction at full speed -- the failure every
    // goal-leaning planner here has (docs/ego_bench.md). freeM avoids it by
    // maximising that length. A frontier may cost distance, never safety.
    constexpr float kLean = 0.6f;
    const int F = obsFeaturesPerPrim();
    const auto& ev = I.traj.evals();
    const TrajParams& tp = I.traj.params();
    std::vector<int> stoppable;
    for (int i : legal) {
        const auto& e = ev[size_t(i)];
        const float usable = std::max(0.f, e.freeM - tp.robotR * tp.freeMarginFrac);
        if (e.speed * tp.reactS + e.speed * e.speed / (2.f * tp.decelMs2) <= usable) stoppable.push_back(i);
    }
    if (stoppable.empty()) return freeMChoice(obs_, legal);
    int best = stoppable[0];
    float bv = -1e30f;
    for (int i : stoppable) {
        const float d = angDiff(ev[size_t(i)].endAz, I.fg.bearingDeg()) * sim::PI_F / 180.f;
        const float v = obs_[size_t(i) * F] * (1.f + kLean * std::cos(d));
        if (v > bv) { bv = v; best = i; }
    }
    return best;
}

int VoxelEnv::egoToAction(bool towardFrontier) {
    Impl& I = *im_;
    std::vector<int> legal;
    for (int i = 0; i < nPrims() && i < (int)mask_.size(); ++i)
        if (mask_[i]) legal.push_back(i);
    if (legal.empty()) return 0;
    constexpr int kReplanSteps = 5;
    constexpr float kDeviationM = 0.5f;
    const float dt = cfg_.dt;
    const EgoPlanner::V3 pos{I.px, I.py, I.pz};
    EgoPlanner::V3 vel{0, 0, 0};
    if (I.egoKHavePrev)
        for (int a = 0; a < 3; ++a) vel[a] = (pos[a] - I.egoKPrev[a]) / dt;
    for (int a = 0; a < 3; ++a) I.egoKPrev[a] = pos[a];
    I.egoKHavePrev = true;

    // WHERE TO: the frontier path's look-ahead point, or freeM's chosen
    // direction carried out to EGO's planning horizon. With no frontier the
    // frontier arm falls back to freeM's direction too.
    const float horizon = 7.5f;
    bool haveF = false;
    if (towardFrontier) {
        if (I.fgTick % 5 == 0) I.fg.update(I.map, I.px, I.py, I.pz, 5, I.yaw);
        ++I.fgTick;
        haveF = I.fg.have();
    }
    EgoPlanner::V3 wp;
    if (haveF) {
        wp = {I.fg.lookE(), I.fg.lookN(), I.pz};
    } else {
        const float az = I.traj.evals()[size_t(freeMChoice(obs_, legal))].endAz * sim::PI_F / 180.f;
        wp = {I.px + horizon * std::sin(az), I.py + horizon * std::cos(az), I.pz};
    }
    bool replan = !I.egoK.valid() || I.egoKSince >= kReplanSteps;
    if (!replan) {
        const EgoPlanner::V3 s = I.egoK.sample(I.egoKT);
        if (std::hypot(std::hypot(s[0] - pos[0], s[1] - pos[1]), s[2] - pos[2]) > kDeviationM) replan = true;
    }
    if (replan) {
        I.egoK.plan(I.map, pos, vel, wp);
        I.egoKT = 0.f; I.egoKSince = 0;
    }
    // The admissible primitive closest to the trajectory, as for Ego.
    int best = legal[0];
    float bestC = 1e30f;
    const float ca = std::cos(I.yaw * sim::PI_F / 180.f), sa = std::sin(I.yaw * sim::PI_F / 180.f);
    for (int i : legal) {
        float c = 0.f;
        if (I.egoK.valid()) {
            const auto& pts = I.traj.primPoints(size_t(i));
            for (size_t k = 0; k < pts.size(); ++k) {
                const float wx = I.px + pts[k][0] * ca + pts[k][1] * sa;
                const float wy = I.py - pts[k][0] * sa + pts[k][1] * ca;
                const float wz = I.pz + pts[k][2];
                const EgoPlanner::V3 s = I.egoK.sample(I.egoKT + float(k + 1) * dt);
                c += (wx - s[0]) * (wx - s[0]) + (wy - s[1]) * (wy - s[1]) + (wz - s[2]) * (wz - s[2]);
            }
        } else {
            float sp, yr, cl;
            I.traj.primCommand(size_t(i), sp, yr, cl);
            c = sp + std::fabs(yr) / 100.f + std::fabs(cl);
        }
        if (c < bestC) { bestC = c; best = i; }
    }
    I.egoKT += dt;
    ++I.egoKSince;
    return best;
}

int VoxelEnv::commitAction() {
    Impl& I = *im_;
    std::vector<int> legal;
    for (int i = 0; i < nPrims() && i < (int)mask_.size(); ++i)
        if (mask_[i]) legal.push_back(i);
    if (legal.empty()) return 0;
    const auto& ev = I.traj.evals();
    if (I.commitTick++ % 5 == 0) {                 // freeM decides, every 5 steps
        const int f = freeMChoice(obs_, legal);
        I.commitAz = ev[size_t(f)].endAz;
        return f;
    }
    const int F = obsFeaturesPerPrim();
    int best = legal[0];
    float bd = 1e30f, bf = -1e30f;
    for (int i : legal) {
        const float d = std::fabs(angDiff(ev[size_t(i)].endAz, I.commitAz));
        const float fr = obs_[size_t(i) * F];
        if (d < bd - 1e-3f || (std::fabs(d - bd) <= 1e-3f && fr > bf)) { bd = d; bf = fr; best = i; }
    }
    return best;
}

int VoxelEnv::egoStat(const char* which) const {
    const EgoPlanner::Stats& s = im_->ego.stats();
    const std::string w = which;
    if (w == "plans") return s.plans;
    if (w == "failures") return s.failures;
    if (w == "astarFails") return s.astarFails;
    if (w == "collidingAfter") return s.collidingAfter;
    return 0;
}

void VoxelEnv::position(float& e, float& n, float& u) const {
    e = im_->px; n = im_->py; u = im_->pz;
}
float VoxelEnv::goalPathM(float cellM) const {
    const Impl& I = *im_;
    // 26-connected flood fill on a coarse lattice. Coarse on purpose: this
    // answers "is there a route", not "what is the optimal route", and a 1 m
    // lattice over a 60 m maze is 6e4 cells rather than the 1.5e7 the 0.25 m
    // voxel grid would be.
    const float lo[3] = {std::min(I.px, I.goalE) - 40.f,
                         std::min(I.py, I.goalN) - 40.f,
                         std::max(0.5f, std::min(I.pz, I.goalU) - 8.f)};
    const float hi[3] = {std::max(I.px, I.goalE) + 40.f,
                         std::max(I.py, I.goalN) + 40.f,
                         std::max(I.pz, I.goalU) + 8.f};
    const int nx = std::max(1, int((hi[0] - lo[0]) / cellM));
    const int ny = std::max(1, int((hi[1] - lo[1]) / cellM));
    const int nz = std::max(1, int((hi[2] - lo[2]) / cellM));
    // -2, NOT -1. A lattice too big to search and a goal with no route are
    // completely different answers, and collapsing them would have printed
    // "NO ROUTE" for the 300 m city -- a false alarm of exactly the kind this
    // check exists to prevent, raised by the check itself.
    if ((long long)nx * ny * nz > 40000000LL) return -2.f;   // not attempted

    auto idx = [&](int x, int y, int z) { return (z * ny + y) * nx + x; };
    auto toCell = [&](float wx, float wy, float wz, int& x, int& y, int& z) {
        x = int((wx - lo[0]) / cellM); y = int((wy - lo[1]) / cellM);
        z = int((wz - lo[2]) / cellM);
    };
    // EUCLIDEAN COST, NOT A MOVE COUNT. The first version of this counted
    // lattice moves and multiplied by the cell size, with 26-connectivity --
    // so a diagonal move costing sqrt(2) or sqrt(3) cells was charged 1. It
    // reported a 33.0 m path between points 44.1 m apart, which is impossible
    // on its face and is the only reason the bug was visible at all. A path
    // length that can come out shorter than the straight line is not a path
    // length.
    const float INF = 1e30f;
    std::vector<float> dist(size_t(nx) * ny * nz, INF);
    int sx, sy, sz, gx, gy, gz;
    toCell(I.px, I.py, I.pz, sx, sy, sz);
    toCell(I.goalE, I.goalN, I.goalU, gx, gy, gz);
    auto inside = [&](int x, int y, int z) {
        return x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz;
    };
    if (!inside(sx, sy, sz) || !inside(gx, gy, gz)) return -2.f;

    auto freeAt = [&](int x, int y, int z) {
        const float wx = lo[0] + (x + 0.5f) * cellM;
        const float wy = lo[1] + (y + 0.5f) * cellM;
        const float wz = lo[2] + (z + 0.5f) * cellM;
        return I.world.clearance(wx, wy, wz, cfg_.robotR + 0.05f) >= cfg_.robotR;
    };

    // Dijkstra, because the edge costs are 1, sqrt(2) and sqrt(3) cells and a
    // queue that ignores that returns the fewest MOVES rather than the
    // shortest DISTANCE.
    std::priority_queue<std::pair<float, int>,
                        std::vector<std::pair<float, int>>,
                        std::greater<std::pair<float, int>>> q;
    dist[size_t(idx(sx, sy, sz))] = 0.f;
    q.push({0.f, idx(sx, sy, sz)});
    while (!q.empty()) {
        const float d = q.top().first;
        const int c = q.top().second;
        q.pop();
        if (d > dist[size_t(c)]) continue;          // a stale entry
        const int z = c / (nx * ny), rem = c % (nx * ny);
        const int y = rem / nx, x = rem % nx;
        if (x == gx && y == gy && z == gz) return d;
        for (int dz = -1; dz <= 1; ++dz)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    if (!dx && !dy && !dz) continue;
                    const int a = x + dx, b = y + dy, cc = z + dz;
                    if (!inside(a, b, cc)) continue;
                    const int k = idx(a, b, cc);
                    const float step = cellM * std::sqrt(float(dx * dx + dy * dy
                                                             + dz * dz));
                    if (d + step >= dist[size_t(k)]) continue;
                    if (!freeAt(a, b, cc)) continue;
                    dist[size_t(k)] = d + step;
                    q.push({d + step, k});
                }
    }
    return -1.f;                     // the goal is in another component
}

VoxelEnv::Difficulty VoxelEnv::difficulty(int samples) const {
    const Impl& I = *im_;
    const VoxelWorld& w = I.world;
    Difficulty d;
    unsigned st = cfg_.seed * 2654435761u + 12345u;
    auto u01 = [&st]() { st = st * 1664525u + 1013904223u; return float(st >> 8) / float(1u << 24); };
    const float x0 = w.ox(), y0 = w.oy();
    const float sx = w.nx() * w.cell(), sy = w.ny() * w.cell();
    const float z = I.startZ;
    std::vector<float> runs, gaps;
    for (int tries = 0; tries < 50 * samples && int(gaps.size()) < samples; ++tries) {
        const float x = x0 + u01() * sx, y = y0 + u01() * sy;
        const float c = w.clearance(x, y, z, 3.f);
        if (c < cfg_.robotR) continue;                    // the airframe does not fit here
        const float a = 2.f * sim::PI_F * u01();
        runs.push_back(w.raycast(x, y, z, std::sin(a), std::cos(a), 0.f, 30.f));
        gaps.push_back(c / cfg_.robotR);
    }
    if (gaps.empty()) return d;
    std::sort(gaps.begin(), gaps.end());
    double sum = 0; for (float r : runs) sum += r;
    d.freeRunM = float(sum / double(runs.size()));
    d.gapP10 = gaps[gaps.size() / 10];
    d.gapMed = gaps[gaps.size() / 2];
    d.samples = int(gaps.size());
    return d;
}

void VoxelEnv::goal(float& e, float& n, float& u) const {
    e = im_->goalE; n = im_->goalN; u = im_->goalU;
}

void VoxelEnv::reset(const std::string& world, unsigned seed) {
    Impl& I = *im_;
    I.world = VoxelWorld();
    I.visits.clear();
    I.aProgress = I.aCoverage = I.aTime = I.aStop = I.aClear = I.aSeen = I.aRevisit = I.aTerm = 0.f;
    // A PHANTOM FIRST LEG. This seeded the trail with I.px/I.py BEFORE the
    // world dispatch below assigns them, so the first point was wherever the
    // PREVIOUS episode ended and every plan view drew a straight line from
    // there to the new spawn. The trail is seeded after the spawn is known --
    // see the end of this function.
    I.trail.clear();

    // FIVE STYLES, NOT TWO, AND VARIED WITHIN EACH. Training on forest and maze
    // alone lets a policy learn "forest behaviour" and "maze behaviour" -- two
    // modes selected by what the first frame looks like -- rather than
    // obstacle avoidance. The obstacle geometry differs completely between
    // these: trunks, corridor walls, building blocks, thin poles and wires, and
    // a trap with one way out. A policy that handles all five is doing
    // something more general than one that handles two.
    //
    // The PARAMETERS are drawn per seed as well, so "forest" is not one forest:
    // stem density, block pitch, street width and pole spacing all move. A
    // fixed generator with a moving seed still presents one distribution.
    unsigned ws = seed * 2246822519u + 374761393u;
    auto wrand = [&ws](float lo, float hi) {
        ws = ws * 1664525u + 1013904223u;
        return lo + (float(ws >> 8) * (1.0f / 16777216.0f)) * (hi - lo);
    };
    // Where a start or goal may be sampled. Every generator here builds from
    // the origin, so the box is the world's own extent inset by a margin.
    float bx0, bx1, by0, by1;

    if (world == "maze") {
        MazeParams m; m.cell = cfg_.cell; m.seed = seed;
        m.cellsX = int(wrand(5, 9)); m.cellsY = int(wrand(5, 9));
        m.corridorM = wrand(3.0f, 5.5f);
        float sx = 0, sy = 0, gx = 0, gy = 0;
        genMaze(I.world, m, &sx, &sy, &gx, &gy);
        I.px = sx; I.py = sy; I.pz = 1.5f;
        I.goalE = gx; I.goalN = gy; I.goalU = 1.5f;
        bx0 = std::min(sx, gx); bx1 = std::max(sx, gx);
        by0 = std::min(sy, gy); by1 = std::max(sy, gy);
    } else if (world == "corridor") {
        CorridorParams p; p.cell = cfg_.cell; p.seed = seed;
        p.sizeM = 140.f;
        p.widthMin = wrand(2.2f, 3.2f); p.widthMax = wrand(4.5f, 7.5f);
        p.nPaths = int(wrand(3, 7)); p.turnDeg = wrand(40.f, 80.f);
        float sx = 0, sy = 0, gx = 0, gy = 0;
        genCorridor(I.world, p, &sx, &sy, &gx, &gy);
        I.px = sx; I.py = sy; I.pz = 1.5f;
        I.goalE = gx; I.goalN = gy; I.goalU = 1.5f;
        bx0 = std::min(sx, gx); bx1 = std::max(sx, gx);
        by0 = std::min(sy, gy); by1 = std::max(sy, gy);
    } else if (world == "city") {
        CityParams p; p.cell = 0.5f; p.seed = seed; p.sizeM = 300.f;
        p.blockM = wrand(40.f, 80.f); p.streetM = wrand(10.f, 20.f);
        genCity(I.world, p);
        // THE CITY GOAL WAS FURTHER AWAY THAN AN EPISODE CAN FLY. Opposite
        // corners of a 300 m world is a 367.7 m straight line, and straight
        // line is a LOWER BOUND on the path -- a city is a grid, you go round
        // blocks. Measured over 3000 steps, the best classical planner covers
        // 260-278 m of path in every world here; it saturates. So the city
        // goal sat beyond the budget by a wide margin however well anything
        // flew, which is the same failure as the 1500-step episode cap that
        // made the forest goal unreachable -- and it showed up the same way,
        // as one world stuck near zero while the rest learned: over the
        // reference run city reached its goal 10-17 % of the time against
        // road's 98-100 %, and the ordering across all six worlds tracked
        // journey length almost exactly.
        //
        // 183.8 m matches road (180 m), the world with the highest goal rate.
        // The far half of the city is still built and still in the way; it is
        // the JOURNEY that is now the size of an episode, not the map.
        I.px = 20.f; I.py = 20.f; I.pz = 8.f;
        I.goalE = 150.f; I.goalN = 150.f; I.goalU = 8.f;
        bx0 = by0 = 15.f; bx1 = by1 = 285.f;
    } else if (world == "road") {
        // Thin, tall and few against a wide open background: the worst case
        // for a stereo mapper and the easiest for an openness histogram, so it
        // is where two planners are most likely to differ.
        RoadParams p; p.cell = 0.10f; p.seed = seed;
        p.poleEveryM = wrand(18.f, 34.f); p.nVehicles = int(wrand(6, 20));
        genRoad(I.world, p);
        I.px = p.widthM * 0.5f; I.py = 10.f; I.pz = 3.f;
        I.goalE = p.widthM * 0.5f; I.goalN = p.lengthM - 10.f; I.goalU = 3.f;
        bx0 = 4.f; bx1 = p.widthM - 4.f; by0 = 8.f; by1 = p.lengthM - 8.f;
    } else if (world == "gallery" || world == "hall") {
        // THE TWO DEMO WORLDS. Everything in them sits on the 2.0 m lattice the
        // coarsest map rung uses, so a wall is one coarse voxel, four mid ones
        // and sixty-four fine ones covering the same volume -- approaching it
        // subdivides it and never moves it. See GalleryParams.
        //
        // THE SPAWN SETS THE PHASE of all three rungs, and genGallery returns
        // one on the lattice for exactly that reason. It is used verbatim
        // below; rounding or nudging it here would undo the world's whole
        // point without changing anything visible in this file.
        GalleryParams g; g.cell = cfg_.cell; g.seed = seed;
        g.sizeM = 160.f;
        g.pitchM = wrand(12.f, 16.f);
        g.wallFrac = (world == "hall") ? 0.65f : 0.30f;
        g.ceiling = (world == "hall");
        // TALL ENOUGH THAT OVER IS NOT A ROUTE. The aircraft flies at 4 m and
        // can climb; an obstacle it can top is one it does not have to avoid,
        // and a demo of a planner that never turns is a demo of nothing.
        g.minHM = (world == "hall") ? 10.f : 14.f;
        g.maxHM = (world == "hall") ? 14.f : 24.f;
        float sx = 0, sy = 0, gx = 0, gy = 0;
        genGallery(I.world, g, &sx, &sy, &gx, &gy);
        I.px = sx; I.py = sy;
        // AN EVEN HEIGHT, to keep the fine and mid rungs in vertical phase too
        // -- their z origins are centre - 6.0 and centre - 10.0. The coarse
        // rung cannot be brought in with them; GalleryParams says why.
        I.pz = 4.f;
        I.goalE = gx; I.goalN = gy; I.goalU = 4.f;
        bx0 = sx; bx1 = gx; by0 = sy; by1 = gy;
    } else if (world == "town" || world == "woodland") {
        // THE HIGH-DEFINITION WORLDS (navcore/voxel_world_hd.cpp): 0.125 m,
        // with materials. Town: start at a junction, 2.2 m up -- over the
        // parked cars, under the power lines. Woodland: start on the trail,
        // 1.8 m over the ground, which rolls -- under the spruce branches.
        WorldSpawn sp;
        float span, up;
        if (world == "town") {
            TownParams p; p.seed = seed;
            p.blockM = wrand(36.f, 44.f);
            p.carsPerStreet = int(wrand(2, 7));
            genTown(I.world, p, &sp);
            span = p.sizeM; up = 2.2f;
        } else {
            WoodlandParams p; p.seed = seed;
            p.stemsPerHa = wrand(450.f, 900.f);
            p.coniferFrac = wrand(0.25f, 0.65f);
            genWoodland(I.world, p, &sp);
            span = p.sizeM; up = 1.8f;
        }
        I.px = sp.sx; I.py = sp.sy; I.pz = sp.sGround + up;
        I.goalE = sp.gx; I.goalN = sp.gy; I.goalU = sp.gGround + up;
        bx0 = by0 = 5.f; bx1 = by1 = span - 5.f;
    } else if (world == "culdesac") {
        CulDeSacParams p; p.cell = 0.5f; p.seed = seed; p.sizeM = 200.f;
        p.widthM = wrand(40.f, 70.f); p.depthM = wrand(45.f, 75.f);
        genCulDeSac(I.world, p);
        I.px = 100.f; I.py = 20.f; I.pz = 6.f;
        I.goalE = 100.f; I.goalN = 175.f; I.goalU = 6.f;
        bx0 = by0 = 15.f; bx1 = by1 = 185.f;
    } else {                                   // forest
        ForestParams f; f.cell = cfg_.cell; f.seed = seed;
        f.stemsPerHa = wrand(600.f, 1800.f);
        f.undergrowth = wrand(0.05f, 0.30f);
        genForest(I.world, f, nullptr);
        I.px = 15.f; I.py = 10.f; I.pz = 6.f;
        I.goalE = 120.f; I.goalN = 150.f; I.goalU = 8.f;
        bx0 = by0 = 15.f; bx1 = by1 = 185.f;
    }
    // VARIED START AND GOAL, deterministic in the seed so a run is still
    // reproducible. See EnvConfig::varyGoal for why fixed geometry was a
    // problem: a policy could pass every test here by learning one bearing.
    if (cfg_.varyGoal) {
        unsigned rs = seed * 2654435761u + 1013904223u;
        auto urand = [&rs]() {
            rs = rs * 1664525u + 1013904223u;
            return float(rs >> 8) * (1.0f / 16777216.0f);
        };
        // The box the world actually occupies. For the maze the two corners
        // genMaze handed back ARE its extent; for the forest it is the plot
        // inset far enough that a goal is never outside the trees.
        const float x0 = bx0, x1 = bx1, y0 = by0, y1 = by1;
        // SIX TENTHS OF THE JOURNEY THE GENERATOR CHOSE, not of the box.
        // The box is how much world there is; the journey is how much of it
        // fits in an episode, and those are not the same number. In the city
        // the box diagonal is 382 m, so every sampled journey was at least
        // 229 m -- near or past the ~260-280 m of path an episode can cover,
        // which made --vary-goal quietly unwinnable there in exactly the way
        // the fixed geometry was. Against the nominal journey it is still
        // scale-free, and for the maze the two are the same number anyway
        // because genMaze's own two corners ARE the box.
        const float nominal = std::hypot(I.goalE - I.px, I.goalN - I.py);
        const float minSep = 0.6f * nominal;
        const float want = cfg_.robotR * 1.6f;
        auto sampleClear = [&](float& ox, float& oy, float z,
                               float fromX, float fromY, float sep) {
            for (int i = 0; i < 200; ++i) {
                const float x = x0 + urand() * (x1 - x0);
                const float y = y0 + urand() * (y1 - y0);
                if (sep > 0.f && std::hypot(x - fromX, y - fromY) < sep) continue;
                if (roomToStart(I.world, x, y, z, want, cfg_.robotR)) {
                    ox = x; oy = y; return true;
                }
            }
            return false;                      // keep the nominal one
        };
        float sx = I.px, sy = I.py, gx = I.goalE, gy = I.goalN;
        if (sampleClear(sx, sy, I.pz, 0.f, 0.f, 0.f)) { I.px = sx; I.py = sy; }
        if (sampleClear(gx, gy, I.goalU, I.px, I.py, minSep)) {
            I.goalE = gx; I.goalN = gy;
        }
    }

    // THE SPAWN WAS NEVER CHECKED AGAINST THE WORLD IT LANDED IN. The forest
    // start was hardcoded at (15, 10, 6) whatever the trees did, so on 4 of 20
    // seeds the aircraft began with LESS clearance than its own radius: 0.19 m,
    // 0.38 m, 0.43 m, 0.17 m against robotR 0.6. Those episodes are lost before
    // the first action -- the run either scores an immediate collision or sits
    // still for the whole budget -- and every planner suffers it equally: on
    // forest seed 103 the random baseline also travelled 0.1 m in 600 steps.
    //
    // For training that is worse than a bad benchmark. Roughly a fifth of
    // forest episodes handed the policy -50 for a state no action could have
    // avoided, which teaches that the opening position is catastrophic rather
    // than teaching anything about flying.
    //
    // The maze never had this because genMaze returns a corridor start. The
    // forest now gets the same courtesy: nudge outward until there is room.
    {
        const float want = cfg_.robotR * 1.6f;
        if (!roomToStart(I.world, I.px, I.py, I.pz, want, cfg_.robotR)) {
            const float sx = I.px, sy = I.py;
            bool found = false;
            for (float r = 1.f; r <= 12.f && !found; r += 1.f)
                for (int a = 0; a < 24 && !found; ++a) {
                    const float th = a * 2.f * sim::PI_F / 24.f;
                    const float x = sx + r * std::cos(th), y = sy + r * std::sin(th);
                    if (roomToStart(I.world, x, y, I.pz, want, cfg_.robotR)) {
                        I.px = x; I.py = y; found = true;
                    }
                }
            // Nothing within 12 m: climb instead. A forest is open above the
            // canopy, so this always terminates somewhere flyable, and leaving
            // the aircraft inside a trunk is not an option worth preserving.
            if (!found) I.pz += 4.f;
        }
    }

    I.yaw = std::atan2(I.goalE - I.px, I.goalN - I.py) * 180.f / sim::PI_F;

    // Camera and map exactly as voxel_sim derives them, so a policy trained
    // here meets the same Z_max and the same dropout the classical planner did.
    I.cp = CamParams();
    I.cp.width = cfg_.camW; I.cp.height = cfg_.camH;
    I.cp.hfovDeg = 70.f; I.cp.baselineM = 0.12f; I.cp.maxRangeM = 12.f;
    I.cam.reset(new DepthCamera(I.cp));

    I.mp = VoxelMapParams();
    I.mp.cell = cfg_.cell; I.mp.nx = 240; I.mp.ny = 240; I.mp.nz = 96;
    I.mp.maxCarveM = 11.f;
    I.mp.depthSigCoef = I.cp.subpixelPx / (I.cam->fpx() * I.cp.baselineM);
    I.mp.maxIntegM = std::sqrt(I.mp.cell * I.cam->fpx() * I.cp.baselineM
                               / I.cp.subpixelPx) * 0.75f;
    I.map.init(I.mp, I.px, I.py, I.pz);
    I.map.seedFree(I.px, I.py, I.pz, cfg_.robotR * 1.5f);

    // Same numbers voxel_sim uses, so a policy trained here meets the same
    // ladder the sim and the live tool fly. maxIntegM is the honest marking
    // range for that cell size: sqrt(cell * f * B / sigma) * 0.75.
    const float fpx = I.cam->fpx();
    I.mpMid = VoxelMapParams();
    I.mpMid.cell = 1.0f; I.mpMid.nx = 128; I.mpMid.ny = 128; I.mpMid.nz = 40;
    I.mpMid.maxIntegM = std::sqrt(I.mpMid.cell * fpx * I.cp.baselineM
                                  / I.cp.subpixelPx) * 0.75f;
    I.mpMid.maxCarveM = 25.f;
    I.mpMid.integrateStride = 2;      // a quarter of the rays
    I.mpMid.depthSigCoef = I.mp.depthSigCoef;
    I.mpMid.carveWinPx = 0;           // the min-filter is a fine-scale guard
    I.mapMid.init(I.mpMid, I.px, I.py, I.pz);

    I.mpFar = VoxelMapParams();
    I.mpFar.cell = 2.0f; I.mpFar.nx = 128; I.mpFar.ny = 128; I.mpFar.nz = 42;
    I.mpFar.maxIntegM = std::sqrt(I.mpFar.cell * fpx * I.cp.baselineM
                                  / I.cp.subpixelPx) * 0.75f;
    I.mpFar.maxCarveM = 40.f;
    I.mpFar.integrateStride = 4;      // a sixteenth of the rays
    I.mpFar.depthSigCoef = I.mp.depthSigCoef;
    I.mpFar.carveWinPx = 0;
    I.mapFar.init(I.mpFar, I.px, I.py, I.pz);
    I.bfield = BearingField();
    // init() is not optional -- rangeAt() on a default-constructed field is a
    // segfault, and the planner queries it on the very first observation.
    I.bfield.init(BearingFieldParams{});

    I.startDist = std::hypot(I.goalE - I.px, I.goalN - I.py);
    I.prevDist = I.startDist;
    // The spawn is only known HERE -- after the world dispatch, the --vary-goal
    // sampling and the clearance nudge have all had their say. Seeding the
    // trail any earlier drew a line from the previous episode's last position.
    I.startX = I.px; I.startY = I.py; I.startZ = I.pz;
    // The ground it took off from: the lowest thing under the start and round
    // it, so that a branch below is not taken for the ground.
    I.groundZ = 1e9f;
    for (int k = 0; k < 9; ++k) {
        const float th = k * sim::PI_F / 4.f, r = k < 8 ? 1.5f : 0.f;
        I.groundZ = std::min(I.groundZ, I.pz - I.world.raycast(I.px + r * std::cos(th), I.py + r * std::sin(th), I.pz,
                                                                0.f, 0.f, -1.f, 60.f));
    }
    {
        EgoParams ep;
        ep.robotR = cfg_.robotR;
        // The SAME top speed as the primitive library it is matched against.
        // At EGO's own 2.5 m/s its trajectories matched the 2 m/s primitives
        // while freeM took the 3 m/s ones, which made the travel column partly
        // a speed comparison (docs/ego_bench.md, first run).
        ep.maxVel = I.traj.params().vMax;
        ep.unknownFree = !cfg_.egoKnownOnly;
        I.ego = EgoPlanner(ep);
        I.egoT = 0.f; I.egoSince = 0; I.egoWp = 0; I.egoHavePrev = false;
        ep.unknownFree = false;
        I.egoK = EgoPlanner(ep);
        I.egoKT = 0.f; I.egoKSince = 0; I.egoKHavePrev = false;
        FrontierParams fp;
        fp.robotR = cfg_.robotR;
        I.fg = FrontierGoal(fp);
        I.fg.reset();
        I.fgTick = 0;
        I.commitTick = 0;
    }
    I.prevNet = 0.f;
    // How big this world is, so RANGE pays the same for covering the same
    // FRACTION of a 60 m maze and a 300 m city.
    I.worldSpan = std::max(10.f, std::hypot(bx1 - bx0, by1 - by0));
    I.trail.push_back(cv::Point2f(I.px, I.py));
    I.travel = 0.f; I.minClear = 1e9f;
    I.minGoalDist = I.startDist; I.minGoalStep = 0;
    I.steps = 0; I.stopped = 0; I.collisions = 0;

    last_ = EnvStep();
    last_.distToGoalM = I.startDist;
    if (cfg_.oracleMap)
        I.map.imprint(I.world, I.px, I.py, I.pz, cfg_.oracleRadiusM, 3.f);
    buildObservation();
}

EnvStep VoxelEnv::step(int action) {
    Impl& I = *im_;
    EnvStep out;

    // --- act ---------------------------------------------------------------
    // A masked or out-of-range index is treated as HOLD rather than as an
    // error: a policy that has not learned the mask yet should be penalised by
    // the reward, not crash the trainer.
    float speed = 0, yawRate = 0, climb = 0;
    const bool legal = action >= 0 && action < nPrims()
                    && action < (int)mask_.size() && mask_[action];
    if (legal) I.traj.primCommand((size_t)action, speed, yawRate, climb);

    // FLY THE ROLLOUT, not the nominal speed. The path sphereClear approved was
    // integrated with the vehicle's first-order velocity lag, so applying the
    // commanded speed directly travels further than what was checked -- and
    // collides on a primitive the veto had passed.
    const float dt = cfg_.dt;
    float bx = 0, by = 0, bz = 0;
    if (legal) I.traj.primFirstStep((size_t)action, bx, by, bz);
    const float ca = std::cos(I.yaw * sim::PI_F / 180.f);
    const float sa = std::sin(I.yaw * sim::PI_F / 180.f);
    const float nx = I.px + bx * ca + by * sa;
    const float ny = I.py - bx * sa + by * ca;
    const float nz = I.pz + bz;
    I.yaw += yawRate * dt;
    const float moved = std::sqrt((nx-I.px)*(nx-I.px) + (ny-I.py)*(ny-I.py)
                                + (nz-I.pz)*(nz-I.pz));
    const float from[3] = {I.px, I.py, I.pz}, to[3] = {nx, ny, nz};
    I.px = nx; I.py = ny; I.pz = nz;
    I.trail.push_back(cv::Point2f(I.px, I.py));
    I.travel += moved;
    ++I.steps;
    if (speed < 0.1f) ++I.stopped;

    // --- score against TRUTH, which the policy never sees ------------------
    VoxelWorld::Nearest touched;
    const float clr = I.world.clearanceAlong(from, to, 1.2f, &touched);
    I.minClear = std::min(I.minClear, clr);
    const bool hit = clr < cfg_.robotR;
    if (hit) ++I.collisions;
    // WAS IT BLIND, OR WAS THE VETO WRONG? Asked at the moment of contact and
    // against the map the POLICY built, not the truth -- the truth is what it
    // just hit. With maskUnsafe on, flying into a cell already marked OCCUPIED
    // should not be reachable; if it is, the veto has a bug. UNKNOWN is the
    // honest failure and points at sensing range instead.
    // OF WHAT WAS TOUCHED. It asked about the cell the aircraft's own centre was
    // in, which nothing ever marks OCCUPIED: every crash read as "unknown".
    if (hit) out.hitUnknown = I.map.stateAt(touched.x, touched.y, touched.z) != VoxelMap::OCCUPIED;
    if (hit) out.hitBelow = I.pz - touched.z > 2.f * std::hypot(touched.x - I.px, touched.y - I.py);
    if (hit && I.world.hasMaterials()) out.hitMaterial = touched.mat;

    // --- sense: render, integrate. The map is one the policy BUILT ---------
    CamPose pose; pose.e = I.px; pose.n = I.py; pose.u = I.pz; pose.yawDeg = I.yaw;
    cv::Mat d = cfg_.truthDepth ? I.cam->renderTruth(I.world, pose)
                                : I.cam->renderStereo(I.world, pose, nullptr);
    I.lastDepth = d.clone();
    I.map.integrate(d, *I.cam, pose);
    I.map.recentre(I.px, I.py, I.pz);
    I.mapMid.integrate(d, *I.cam, pose);
    I.mapMid.recentre(I.px, I.py, I.pz);
    I.mapFar.integrate(d, *I.cam, pose);
    I.mapFar.recentre(I.px, I.py, I.pz);
    if (cfg_.oracleMap)
        I.map.imprint(I.world, I.px, I.py, I.pz, cfg_.oracleRadiusM, 3.f);
    I.bfield.update(d, *I.cam, pose, 1);

    // --- reward ------------------------------------------------------------
    const float dist = std::hypot(I.goalE - I.px, I.goalN - I.py);
    if (dist < I.minGoalDist) { I.minGoalDist = dist; I.minGoalStep = I.steps; }
    const float progress = I.prevDist - dist;
    I.prevDist = dist;

    // COVERAGE, not raw distance. Rewarding metres travelled pays a policy that
    // orbits; rewarding NEWLY VISITED cells pays one that goes somewhere.
    const long long key = I.visitKey(I.px, I.py, cfg_.visitCellM);
    auto it = I.visits.find(key);
    const float novelty = (it == I.visits.end()) ? 1.f : 0.f;
    I.visits[key] = (it == I.visits.end()) ? 1.f : it->second + 1.f;

    // Fraction of the journey, not metres -- see EnvConfig::progressScaleM.
    const float wscale = cfg_.progressScaleM / std::max(1.f, I.startDist);
    const bool range = cfg_.objective == EnvConfig::RANGE;
    // RANGE pays for getting AWAY from the spawn, per metre gained. It
    // telescopes to the final displacement, so the route taken is free and only
    // the outcome is paid for -- and a loop back to the start pays nothing,
    // which is the whole point.
    const float netNow = std::hypot(I.px - I.startX, I.py - I.startY);
    const float rscale = cfg_.rangeScaleM / I.worldSpan;
    const float tRange = range ? cfg_.wRange * (netNow - I.prevNet) * rscale
                               : 0.f;
    I.prevNet = netNow;
    const float tProgress = range ? tRange : cfg_.wProgress * progress * wscale;
    // Coverage is scaled the same way under RANGE -- it is the other
    // distance-like term and would otherwise favour the big worlds exactly as
    // raw progress once did.
    // A new cell is worth more the further out it is, when wFar > 0.
    const float farBonus = (range && cfg_.wFar > 0.f)
        ? (1.f + cfg_.wFar * std::min(1.f, netNow / I.worldSpan)) : 1.f;
    const float tCoverage = cfg_.wCoverage * novelty * (range ? rscale : 1.f)
                          * farBonus;
    // Every step spent on ground already covered. This is what makes hovering
    // cost something; see EnvConfig::wRevisit for the arithmetic.
    const float tRevisit = range ? -cfg_.wRevisit * (1.f - novelty) : 0.f;
    const float tTime     = -cfg_.wTime * dt;
    const float tStop     = -cfg_.wStop * (speed < 0.1f ? 1.f : 0.f)
                            - (legal ? 0.f : cfg_.wStop);
    // Same scale as progress, so a near-miss costs the same FRACTION of a step
    // of progress in a 35 m maze as in a 340 m city -- see EnvConfig::scaleClear.
    // How much of the primitive the policy just chose had actually been seen.
    // Read from the evals the OBSERVATION was built from, so it is exactly the
    // number the policy had in front of it when it chose.
    float tSeen = 0.f;
    if (cfg_.wSeen > 0.f) {
        const auto& evs = I.traj.evals();
        if (action >= 0 && action < (int)evs.size()) {
            const float reach = std::max(0.1f, 3.f * cfg_.horizonS);
            const float seen = std::min(1.f, evs[size_t(action)].freeM / reach);
            tSeen = -cfg_.wSeen * (1.f - seen);
        }
    }
    const float tClear    = -cfg_.wClear * std::max(0.f, cfg_.clearTarget - clr)
                          * (cfg_.scaleClear ? wscale : 1.f);
    float r = tProgress + tCoverage + tTime + tStop + tClear + tSeen + tRevisit;
    I.aProgress += tProgress; I.aCoverage += tCoverage; I.aTime += tTime;
    I.aStop += tStop;         I.aClear += tClear; I.aSeen += tSeen;
    I.aRevisit += tRevisit;

    // Under RANGE the goal is scaffolding and nothing more: it still points the
    // planner's rollouts somewhere, but arriving is not an event. Ending the
    // episode there would cap exactly the thing being rewarded.
    out.reachedGoal = !range && dist <= cfg_.goalTolM;
    // Scaled against the most progress this episode could ever have paid, so a
    // crash cannot be bought with metres in a big world -- see EnvConfig.
    // The same in every world now, which is the point: a collision costs the
    // same relative to the best possible episode wherever it happens.
    const float maxProgress = range ? cfg_.wRange * cfg_.rangeScaleM
                                    : cfg_.wProgress * cfg_.progressScaleM;
    const float goalR    = std::max(cfg_.rGoal,    cfg_.goalScale    * maxProgress);
    const float collideR = std::max(cfg_.rCollide, cfg_.collideScale * maxProgress);
    if (out.reachedGoal) { r += goalR;    I.aTerm += goalR; }
    if (hit)             { r -= collideR; I.aTerm -= collideR; }

    out.done      = out.reachedGoal || hit;
    out.truncated = !out.done && I.steps >= cfg_.maxSteps;
    out.reward = r;
    out.travelM = I.travel; out.distToGoalM = dist; out.minClearM = I.minClear;
    out.minDistToGoalM = I.minGoalDist; out.minDistStep = I.minGoalStep;
    out.rProgress = I.aProgress; out.rCoverage = I.aCoverage; out.rTime = I.aTime;
    out.rStop = I.aStop; out.rClear = I.aClear; out.rSeen = I.aSeen; out.rRevisit = I.aRevisit; out.rTerminal = I.aTerm;
    out.collisions = I.collisions; out.stoppedSteps = I.stopped; out.steps = I.steps;
    out.startDistM = I.startDist;
    out.netDispM = std::hypot(I.px - I.startX, I.py - I.startY);
    out.cellsVisited = int(I.visits.size());

    buildObservation();
    last_ = out;
    return out;
}

void VoxelEnv::buildObservation() {
    Impl& I = *im_;
    const int F = obsFeaturesPerPrim();
    const int n = nPrims();
    obs_.assign(size_t(n) * F + obsGlobalFeatures(), 0.f);
    mask_.assign(n, 0);

    // Re-plan to refresh the per-primitive evaluation against the new map. The
    // classical planner's own argmax is discarded -- only its ROLLOUTS are used,
    // so the policy chooses from exactly the set sphereClear admitted.
    const float gAz = std::atan2(I.goalE - I.px, I.goalN - I.py) * 180.f / sim::PI_F;
    const float gEl = std::atan2(I.goalU - I.pz,
                                 std::hypot(I.goalE - I.px, I.goalN - I.py))
                    * 180.f / sim::PI_F;
    TrajectoryPlanner::FarBearings fb{&I.bfield, 20.f};
    // The ladder was empty here, so every rollout past ~3.5 m marched into
    // unmeasured space and came back "unconfirmed". The policy saw a wall of
    // why==2 on anything far and had no way to tell unexplored from blocked
    // beyond the fine map's honest range.
    const std::vector<TrajectoryPlanner::CoarseLevel> coarse = {
        {&I.mapMid, I.mpMid.maxIntegM},
        {&I.mapFar, I.mpFar.maxIntegM},
    };
    I.traj.plan(I.map, I.px, I.py, I.pz, I.yaw, gAz, gEl, coarse, &fb);

    const auto& ev = I.traj.evals();
    const float reach = std::max(0.1f, 3.f * cfg_.horizonS);
    // EnvConfig::backupClutter: how much of the view near the horizon is
    // something within 3 m.
    bool backupNow = cfg_.backupCore > 0.f;
    if (backupNow && cfg_.backupClutter > 0.f) {
        const cv::Mat& d = I.lastDepth;
        float clutter = 0.f;
        if (!d.empty()) {
            const int c = d.rows / 2, band = std::max(1, int(std::tan(10.f * sim::PI_F / 180.f) * I.cam->fpx()));
            long n = 0, nearN = 0;
            for (int v = std::max(0, c - band); v < std::min(d.rows, c + band); v += 2) {
                const float* row = d.ptr<float>(v);
                for (int u = 0; u < d.cols; u += 2) {
                    ++n;
                    nearN += (row[u] > 0.f && row[u] < 3.f);
                }
            }
            clutter = n ? float(nearN) / float(n) : 0.f;
        }
        backupNow = clutter >= cfg_.backupClutter;
    }
    int nAdm = 0;
    float sumFree = 0.f, maxFree = 0.f;
    for (int i = 0; i < n && i < (int)ev.size(); ++i) {
        const auto& e = ev[i];
        float* o = &obs_[size_t(i) * F];
        o[0] = e.freeM / reach;                       // confirmed-free length
        // SIGNED BEARING TO THE GOAL. This slot used to be e.clear, which is
        // freeLen / (vMax * horizonS) -- and o[0] is freeM / (3 * horizonS)
        // with vMax exactly 3, so the two were the SAME NUMBER. 210 of 1914
        // inputs were a bit-exact duplicate, confirmed by measurement: both
        // channels reported min 0.000, max 0.714, mean 0.406, std 0.180.
        //
        // What goes here instead is the thing the policy could not previously
        // work out. Its only goal channel is o[3] = goalErr, which is
        // |wrap(endAz - goalAz)|/180 + |endEl - goalEl|/90 * 0.5 -- an ABSOLUTE
        // value, so a primitive 30 degrees left of the goal and one 30 degrees
        // right are numerically identical. There was no signed left/right
        // gradient anywhere in the observation. Measured over 18 held-out
        // episodes, the policy orbited in 12 to 14 of them: a long path, almost
        // no displacement, and a closing fraction that would not move. That is
        // what "cannot tell which way to turn" looks like from outside.
        //
        // Range [-1, 1], and it costs nothing: the slot was already there.
        {
            float d = e.endAz - gAz;
            while (d > 180.f) d -= 360.f;
            while (d < -180.f) d += 360.f;
            o[1] = d / 180.f;
        }
        o[2] = e.farOpen;                             // advisory only
        o[3] = e.goalErr;
        o[4] = e.endEl / 90.f;
        o[5] = e.speed / 3.f;
        o[6] = e.yawRate / 100.f;
        // OBSERVABILITY, and this is the channel that must exist. why==2 means
        // the rollout stopped on UNKNOWN rather than on a surface: the
        // primitive is not blocked, it is unexplored, and those want opposite
        // responses. A single scalar cannot say it.
        o[7] = (e.why == 2) ? 1.f : 0.f;
        // Visit count at the endpoint, decayed -- "have I been down here".
        const float ex = I.px + std::sin(e.endAz * sim::PI_F / 180.f) * e.freeM;
        const float ey = I.py + std::cos(e.endAz * sim::PI_F / 180.f) * e.freeM;
        auto it = I.visits.find(I.visitKey(ex, ey, cfg_.visitCellM));
        o[8] = (it == I.visits.end()) ? 0.f : std::min(1.f, it->second / 20.f);

        // maskUnsafe=false hands the policy every primitive, including the
        // ones that end inside something. nAdm still counts what geometry
        // WOULD have approved, so the observation and the logging do not change
        // meaning between the two modes -- only what is selectable does.
        bool ok = e.admissible;
        if (ok && cfg_.brakeMask) {
            const TrajParams& tp = I.traj.params();
            const float usable = std::max(0.f, e.freeM - tp.robotR * tp.freeMarginFrac);
            const float v = e.speed;
            ok = v * tp.reactS + v * v / (2.f * tp.decelMs2) <= usable;
        }
        if (ok && backupNow) ok = backupClear(size_t(i), e.speed);
        if (ok && cfg_.knowHeight) {
            // Never lower than the body needs; and if it is already lower, only up.
            const float least = std::min(I.groundZ + cfg_.robotR + cfg_.heightMarginM, I.pz) - 1e-3f;
            for (const auto& q : I.traj.primPoints(size_t(i))) ok = ok && I.pz + q[2] >= least;
        }
        if (ok) ++nAdm;
        if (ok || !cfg_.maskUnsafe) mask_[i] = 1;
        sumFree += e.freeM; maxFree = std::max(maxFree, e.freeM);
    }

    float* g = &obs_[size_t(n) * F];
    const float dist = std::hypot(I.goalE - I.px, I.goalN - I.py);
    g[0] = std::min(1.f, dist / std::max(1.f, I.startDist));
    // BODY FRAME, NOT WORLD FRAME. These were sin/cos of the WORLD azimuth to
    // the goal, while every action the policy can take is expressed relative to
    // where the aircraft is pointing -- and the heading itself was not in the
    // observation at all. So the two channels that name the goal direction
    // could not be acted on: "the goal is north" is only useful if you know
    // which way you are facing.
    //
    // Relative bearing is what an action can be chosen against, and it also
    // makes the feature invariant to the world's orientation, so what is
    // learned in one maze transfers to the same maze rotated.
    {
        const float rel = (gAz - I.yaw) * sim::PI_F / 180.f;
        g[1] = std::sin(rel);
        g[2] = std::cos(rel);
    }
    g[3] = gEl / 90.f;
    g[4] = float(nAdm) / std::max(1, n);
    g[5] = (n ? sumFree / n : 0.f) / reach;
    g[6] = maxFree / reach;
    g[7] = std::min(1.f, float(I.stopped) / std::max(1, I.steps));
    g[8] = std::min(1.f, float(I.steps) / std::max(1, cfg_.maxSteps));
    g[9] = std::min(1.f, I.travel / std::max(1.f, I.startDist));
    // A coarse bearing summary, WITH its mask: 12 azimuth sectors, each a
    // normalised range and a "did anything answer here" flag. Absence of a
    // return is absence of knowledge, and the policy has to be able to tell.
    // WHERE HOME IS, AND HOW FAR. See EnvConfig::homeward -- net displacement
    // is half of what the range objective pays for and was not observable.
    //
    // ONE VECTOR, NOT A BEARING. sin/cos of the relative bearing alone would
    // say which way home is and never how far, and the distance is the half
    // that gets PAID. Scaling the unit vector by the normalised displacement
    // puts both in the two channels: hypot(g[22],g[23]) is how far from the
    // spawn, atan2 of them is which way it lies. It also starts at (0,0),
    // which is exactly what the channels held before this existed, so the
    // value at reset does not jump for a checkpoint that never saw them.
    //
    // Body frame, like g[1]/g[2], because every action is relative to the nose.
    // Normalised by rangeScaleM -- the same length the RANGE reward divides by,
    // so "1.0 here" and "a full unit of reward there" are the same distance.
    if (cfg_.homeward) {
        const float dx = I.startX - I.px, dy = I.startY - I.py;
        const float m = std::min(1.f, std::hypot(dx, dy)
                                          / std::max(1.f, cfg_.rangeScaleM));
        const float spawnAz = std::atan2(dx, dy) * 180.f / sim::PI_F;
        const float rel = (spawnAz - I.yaw) * sim::PI_F / 180.f;
        g[22] = m * std::sin(rel);
        g[23] = m * std::cos(rel);
    }
    for (int k = 0; k < 6; ++k) {
        const float az = -90.f + k * 36.f;
        const float rr = I.bfield.rangeAt(I.yaw + az, 0.f);
        g[10 + k * 2]     = (rr < 0.f) ? 0.f : std::min(1.f, rr / 20.f);
        g[10 + k * 2 + 1] = (rr < 0.f) ? 0.f : 1.f;      // the mask
    }
}



// --------------------------------------------------------------------- watch
// THE FPV VIEW, from inside the map the aircraft has built -- the same
// renderLadder the sim labels "VOXEL FPV (what it believes)". Not a top-down
// slice: a slice shows a plan, and what you want while a policy trains is what
// the policy is looking at. Pale is UNKNOWN, drawn as fog and never as air,
// which is the whole point -- where the map is wrong the aircraft flies into
// haze, and that is visible here and invisible in a reward curve.
//
// One layer, not three. The env keeps a single map at one cell size, so the
// ladder that voxel_live builds across fine/mid/far collapses to its one rung.
// The 1.15 inflation on the outer edge is kept for the same reason it exists
// there: it covers cells marked slightly beyond maxIntegM before the aircraft
// moved, which otherwise render as a round blind spot.
std::vector<uint8_t> VoxelEnv::renderDepth(int w, int h) const {
    const Impl& I = *im_;
    w = std::max(80, std::min(1600, w));
    h = std::max(60, std::min(1200, h));
    cv::Mat out(h, w, CV_8UC3, cv::Scalar(60, 60, 60));
    if (!I.lastDepth.empty()) {
        // Same ramp as the sim's DEPTH pane, so the two cannot disagree about
        // what a colour means. Grey stays grey: no stereo match is not "far".
        cv::Mat dv(I.lastDepth.rows, I.lastDepth.cols, CV_8UC3,
                   cv::Scalar(60, 60, 60));
        for (int y = 0; y < I.lastDepth.rows; ++y)
            for (int x = 0; x < I.lastDepth.cols; ++x) {
                const float r = I.lastDepth.at<float>(y, x);
                if (!(r > 0.f)) continue;
                const float f = std::min(1.f, r / I.cp.maxRangeM);
                dv.at<cv::Vec3b>(y, x) = cv::Vec3b(uchar(255 * (1 - f)),
                                                   uchar(80 + 100 * f),
                                                   uchar(255 * f));
            }
        cv::resize(dv, out, cv::Size(w, h), 0, 0, cv::INTER_NEAREST);
    }
    std::vector<uint8_t> buf(size_t(out.rows) * out.cols * 3);
    if (out.isContinuous()) std::memcpy(buf.data(), out.data, buf.size());
    else for (int y = 0; y < out.rows; ++y)
        std::memcpy(buf.data() + size_t(y) * out.cols * 3, out.ptr(y),
                    size_t(out.cols) * 3);
    return buf;
}

const VoxelWorld& VoxelEnv::world() const { return im_->world; }
CamPose VoxelEnv::pose() const {
    CamPose p;
    p.e = im_->px; p.n = im_->py; p.u = im_->pz; p.yawDeg = im_->yaw;
    return p;
}

std::vector<uint8_t> VoxelEnv::renderFootage(int w, int h) const {
    const Impl& I = *im_;
    w = std::max(80, std::min(1600, w));
    h = std::max(60, std::min(1200, h));
    CamPose pose;
    pose.e = I.px; pose.n = I.py; pose.u = I.pz; pose.yawDeg = I.yaw;
    const cv::Mat img = sim::renderFootage(I.world, pose, w, h, I.cp.hfovDeg,
                                           60.f, I.world.oz() + 0.3f,
                                           I.world.hasMaterials() ? sim::materialStyle()
                                                                  : sim::FootageStyle());
    return std::vector<uint8_t>(img.data, img.data + size_t(w) * h * 3);
}

std::vector<uint8_t> VoxelEnv::renderFrame(int w, int h, bool topDown) const {
    const Impl& I = *im_;
    w = std::max(80, std::min(1600, w));
    h = std::max(60, std::min(1200, h));

    cv::Mat img;
    if (topDown) {
        img = I.map.sliceImage(I.pz, std::min(w, h));
        const VoxelMapParams& mp = I.map.params();
        const int px = img.cols;
        auto toPx = [&](float wx, float wy) {
            int cx, cy, cz;
            I.map.worldToCell(wx, wy, I.pz, cx, cy, cz);
            return cv::Point(int((cx + 0.5f) * float(px) / float(mp.nx)),
                             int((mp.ny - 1 - cy + 0.5f) * float(px) / float(mp.ny)));
        };
        // The goal is usually OFF this frame -- the map is a local grid and the
        // goal often a hundred metres past its edge -- so clamped to the border
        // it still reads as a direction instead of being silently absent.
        cv::Point g = toPx(I.goalE, I.goalN);
        const bool off = g.x < 0 || g.y < 0 || g.x >= px || g.y >= px;
        g.x = std::max(6, std::min(px - 7, g.x));
        g.y = std::max(6, std::min(px - 7, g.y));
        cv::drawMarker(img, g, cv::Scalar(60, 200, 60),
                       off ? cv::MARKER_TRIANGLE_UP : cv::MARKER_TILTED_CROSS,
                       std::max(8, px / 22), 2, cv::LINE_AA);
        for (size_t i = 1; i < I.trail.size(); ++i)
            cv::line(img, toPx(I.trail[i-1].x, I.trail[i-1].y),
                          toPx(I.trail[i].x,   I.trail[i].y),
                     cv::Scalar(40, 90, 220), 2, cv::LINE_AA);
        const cv::Point a = toPx(I.px, I.py);
        const float yr = I.yaw * sim::PI_F / 180.f;
        const float lead = std::max(6.f, px / 16.f);
        cv::line(img, a, cv::Point(a.x + int(std::sin(yr) * lead),
                                   a.y - int(std::cos(yr) * lead)),
                 cv::Scalar(255, 210, 90), 2, cv::LINE_AA);
        cv::circle(img, a, std::max(3, px / 60), cv::Scalar(255, 210, 90), -1, cv::LINE_AA);
        if (img.cols != w || img.rows != h) cv::resize(img, img, cv::Size(w, h), 0, 0, cv::INTER_NEAREST);
    } else {
        // All three rungs, as the sim draws them. The 1.15 inflation belongs
        // only on the OUTERMOST edge: on an internal handover it creates a
        // shell one layer owns and has no data for, which renders as a round
        // blind spot.
        std::vector<VoxelMap::Layer> ladder;
        ladder.push_back({&I.map,    0.f,               I.mp.maxIntegM});
        ladder.push_back({&I.mapMid, I.mp.maxIntegM,    I.mpMid.maxIntegM});
        ladder.push_back({&I.mapFar, I.mpMid.maxIntegM, I.mpFar.maxIntegM * 1.15f});
        img = VoxelMap::renderLadder(ladder, I.px, I.py, I.pz, I.yaw, 0.f,
                                     w, h, I.cp.hfovDeg);
        if (img.empty()) img = cv::Mat(h, w, CV_8UC3, cv::Scalar(30, 30, 36));

        // A heading tape, because an FPV view of fog looks the same at every
        // yaw and a policy that is spinning would otherwise be indistinguishable
        // from one that is flying straight.
        const float bearing = std::atan2(I.goalE - I.px, I.goalN - I.py) * 180.f / sim::PI_F;
        float rel = bearing - I.yaw;
        while (rel > 180.f) rel -= 360.f;
        while (rel < -180.f) rel += 360.f;
        const int gx = int(w * 0.5f + (rel / (I.cp.hfovDeg * 0.5f)) * (w * 0.5f));
        if (gx >= 0 && gx < w)
            cv::drawMarker(img, cv::Point(gx, 14), cv::Scalar(60, 220, 60),
                           cv::MARKER_TRIANGLE_DOWN, 12, 2, cv::LINE_AA);
        else
            cv::putText(img, rel < 0 ? "<goal" : "goal>",
                        cv::Point(rel < 0 ? 4 : w - 46, 18),
                        cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(60, 220, 60), 1, cv::LINE_AA);
    }

    std::vector<uint8_t> out(size_t(img.rows) * img.cols * 3);
    if (img.isContinuous()) std::memcpy(out.data(), img.data, out.size());
    else for (int y = 0; y < img.rows; ++y)
        std::memcpy(out.data() + size_t(y) * img.cols * 3, img.ptr(y), size_t(img.cols) * 3);
    return out;
}

}  // namespace sim
