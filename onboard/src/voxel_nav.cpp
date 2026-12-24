#include "voxel_nav.hpp"

#include "perf_stats.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <vector>

VoxelNavModule::VoxelNavModule(std::unique_ptr<sim::FrameSource> src,
                               const Params& p)
    : src_(std::move(src)), p_(p) {
    p_.nav.seedBodyM = p_.bodyR;
    p_.nav.legCoreM  = p_.bodyR;
    if (src_ && src_->ok()) {
        nav_.init(src_->camera(), p_.nav, sim::CamPose{});
        if (p_.vio || p_.slam) {
            sim::VisualPoseParams vp;
            vp.mode = p_.slam ? sim::PoseMode::Slam : sim::PoseMode::Vio;
            vp.emitter = p_.emitter;
            vp.vio = p_.vioParams;
            vp.slamSocket = p_.slamSocket;
            vp.slamInertial = p_.slamInertial;
            visual_.init(*src_, vp);
        }
    }
}

VoxelNavModule::Lane::~Lane() {
    {
        std::lock_guard<std::mutex> lk(m_);
        quit_ = true;
    }
    cv_.notify_all();
    if (t_.joinable()) t_.join();
}

void VoxelNavModule::Lane::start(std::function<void()> job) {
    if (!t_.joinable()) t_ = std::thread([this] { loop(); });
    {
        std::lock_guard<std::mutex> lk(m_);
        job_ = std::move(job);
        busy_ = true;
    }
    cv_.notify_all();
}

void VoxelNavModule::Lane::wait() {
    std::unique_lock<std::mutex> lk(m_);
    cv_.wait(lk, [this] { return !busy_; });
    if (err_) {
        std::exception_ptr e = err_;
        err_ = nullptr;
        std::rethrow_exception(e);
    }
}

void VoxelNavModule::Lane::loop() {
    std::unique_lock<std::mutex> lk(m_);
    for (;;) {
        cv_.wait(lk, [this] { return quit_ || job_; });
        if (!job_) return;                       // quit, nothing pending
        std::function<void()> f = std::move(job_);
        job_ = nullptr;
        lk.unlock();
        try { f(); } catch (...) { lk.lock(); err_ = std::current_exception(); lk.unlock(); }
        lk.lock();
        busy_ = false;
        cv_.notify_all();
    }
}

std::unique_ptr<VoxelNavModule> VoxelNavModule::live(const Params& p, int width,
                                                     int height, int fps,
                                                     std::string* err) {
    // Emitter ON: the D435i's projector is what gives a blank wall texture to
    // match on, and a blank wall is the obstacle stereo is otherwise blind to.
    // With VIO it STROBES: VIO must not see the dots (vio.hpp), and depth
    // keeps them on every other frame.
    const bool track = p.vio || p.slam;
    const Params::Emitter em = track ? p.emitter : Params::Emitter::On;
    auto src = sim::makeLiveSource(width, height, fps, em != Params::Emitter::Off, err,
                                   em == Params::Emitter::Strobe, p.slam);
    return std::unique_ptr<VoxelNavModule>(new VoxelNavModule(std::move(src), p));
}

void VoxelNavModule::run(const cv::Mat& /*colour -- see header*/, WorldModel& wm) {
    if (!isReady()) return;

    cv::Mat depth;
    sim::PoseHint hint;
    {
        // Includes the wait for the camera's next frame: at 30 fps a stage
        // that finishes early spends the rest of the period here.
        PerfStats::Scope t(perf(), "vox.frame");
        if (!src_->next(depth, hint) || depth.empty()) return;
    }
    // THE SAME FRAME AGAIN IS NOT A MEASUREMENT. A stalled pipeline can keep
    // handing back its last frame -- with its last driver time. Mapped, it
    // would hold a picture of the world from before the stall while the
    // aircraft flew on through it; published, it would keep the proximity
    // ring looking fresh. So it is treated as the camera having stopped: no
    // map, no ring, no VIO, and the mission holds on stale data as it does
    // for a dead camera (kestrel sitl --fault depth-freeze measures both).
    {
        const double ft = src_->depthTimeS();
        if (ft >= 0.0 && ft == lastFrameT_) {
            if (++staleFrames_ == 15)
                std::fprintf(stderr, "[voxel] the camera keeps handing back the same frame (driver time %.3f s): "
                                     "not a measurement -- mapping stopped until it moves\n", ft);
            return;
        }
        if (staleFrames_ >= 15) std::fprintf(stderr, "[voxel] new frames again after %ld repeats\n", staleFrames_);
        staleFrames_ = 0;
        lastFrameT_ = ft;
    }

    const WorldState s = wm.snapshot();

    // WHERE THE CAMERA IS (VIO or SLAM), on every frame and before the
    // gate: it is the estimate the persistMap branch is placed by. Published
    // as vio* whenever it produced something new. Nothing below reads it, so
    // with Params::parallelVio it runs on the worker while the rest of the
    // frame runs here; `join` waits for it on every way out of run().
    auto trackPose = [&] {
        PerfStats::Scope t(perf(), p_.slam ? "vox.slam" : "vox.vio");
        const sim::PoseEstimate& e = visual_.step(*src_, depth, attitudeFor(hint, s),
                                                  s.vehYawDeg, monoNowS());
        if (e.fresh)
            wm.with([&](WorldState& w) {
                w.vioValid = e.valid;
                if (e.valid) {
                    w.vioPe = e.e; w.vioPn = e.n; w.vioPu = e.u;
                    w.vioVe = e.ve; w.vioVn = e.vn;
                    w.vioYawDeg = e.yawDeg;
                }
                w.vioTracked = e.tracked;
                w.vioResets = e.resets;
                w.vioLost = e.lost;
                w.vioStampS = monoNowS();
            });
    };
    const bool tracking = p_.vio || p_.slam;
    struct Join {
        Lane* l = nullptr;
        ~Join() noexcept(false) {
            if (!l) return;
            if (std::uncaught_exceptions() == 0) { l->wait(); return; }
            try { l->wait(); } catch (...) {}     // already unwinding: keep the first
        }
    } join;
    if (tracking && p_.parallelVio) {
        lane_.start(trackPose);
        join.l = &lane_;
    }

    // PROXIMITY FIRST, and on EVERY frame -- before the stillness gate, because
    // it needs only attitude and is most needed while the aircraft moves.
    {
        PerfStats::Scope t(perf(), "vox.prox");
        sim::CamPose att;
        if (p_.preferCameraImu && hint.valid && hint.attitudeOnly) {
            att.rollDeg = hint.pose.rollDeg; att.pitchDeg = hint.pose.pitchDeg;
        } else if (hint.valid && !hint.attitudeOnly) {
            att.rollDeg = hint.pose.rollDeg; att.pitchDeg = hint.pose.pitchDeg;
        } else {
            att.rollDeg = s.vehRollDeg; att.pitchDeg = s.vehPitchDeg + p_.mountTiltDeg;
        }
        std::vector<float> prox =
            sim::obstacleDistanceFromFrame(depth, src_->camera(), att,
                                           WorldState::kProxBins);
        sim::closeUnseen(prox, sim::groundSeenFromFrame(depth, src_->camera(), att, WorldState::kProxBins), src_->camera(), att,
                         s.vehAltM);
        sim::closeWindows(prox);
        wm.with([&](WorldState& w) {
            for (int i = 0; i < WorldState::kProxBins; ++i) w.voxProx[i] = prox[size_t(i)];
            w.voxProxN = WorldState::kProxBins;
            w.voxProxStampS = monoNowS();
        });
    }

    if (tracking && !p_.parallelVio) trackPose();

    // STILL OR NOT. Under a mission, only the phases the cycle defines as a
    // stable vantage count: THINK and SCAN (and ARMED, hovering for GO).
    // SETTLE does NOT -- it is the phase in which the aircraft is still
    // bleeding off the last leg's speed, and 0.3 m/s of drift across a 1.5 s
    // settle is two cells of smear in a map with no translation to correct
    // it. Without a mission the ground speed alone decides. Either way the
    // ground speed can veto: it catches motion nobody asked for (wind, a
    // pilot on the sticks).
    // A GAP IS A MOVE UNTIL SHOWN OTHERWISE. "Moving" ends a vantage only if a
    // frame arrives during the move; with the camera out for the whole leg
    // none did, and the old vantage's map was carried to the new place: it
    // certified 3 m of clear air through a wall 1.5 m ahead.
    // By the camera's clock, which also catches one that restarted; a source
    // that has no clock (a replay) is not judged.
    if (lastFrameT_ >= 0.0) {
        if (lastPassT_ >= 0.0 && (lastFrameT_ < lastPassT_ || lastFrameT_ - lastPassT_ > p_.vantageGapS))
            still_ = false;
        lastPassT_ = lastFrameT_;
    }
    const std::string& ph = s.missionPhase;
    const bool vantage = !s.missionActive || ph == "THINK" || ph == "SCAN" ||
                         ph == "ARMED";
    const bool still = vantage && s.vehGroundspeed < p_.stillSpeedMs;
    const bool persist = p_.persistMap && s.estValid;

    // THE ONE MAP HAS LOST ITS PLACE. Without this it carried on as if at the
    // origin, painting what is ahead now over what was mapped at take-off:
    // 40 cells of a known wall came out FREE. The map is kept, untouched, for
    // when the estimate comes back; meanwhile there is no plan.
    if (p_.persistMap && mapInit_ && !s.estValid) {
        wm.with([&](WorldState& w) {
            w.voxValid = false;
            w.voxMoving = false;
            w.voxStampS = monoNowS();
        });
        return;
    }

    if (!still && !(persist && p_.integrateMoving)) {
        still_ = false;
        wm.with([&](WorldState& w) {
            w.voxValid  = false;
            w.voxMoving = true;
            w.voxFrames = 0;          // the old vantage's map is gone
            w.voxStampS = monoNowS();
        });
        return;
    }
    // ATTITUDE. Origin fixed at (0,0,0); only the rotation varies.
    sim::CamPose pose;
    pose.yawDeg = s.vehYawDeg;           // heading: the FC's, compass-referenced
    if (p_.preferCameraImu && hint.valid && hint.attitudeOnly) {
        pose.rollDeg  = hint.pose.rollDeg;
        pose.pitchDeg = hint.pose.pitchDeg;
    } else {
        pose.rollDeg  = s.vehRollDeg;
        pose.pitchDeg = s.vehPitchDeg + p_.mountTiltDeg;
    }
    // A source that knows its pose outright (the sim) is believed entirely --
    // that is what makes the module testable against ground truth.
    if (hint.valid && !hint.attitudeOnly) pose = hint.pose;
    if (persist) {                       // architecture B: odometry places it
        pose.e = s.estPe; pose.n = s.estPn; pose.u = s.vehAltM;
    }

    if (persist) {                       // ONE map, created once
        if (!mapInit_) {
            sim::CamPose origin; origin.e = pose.e; origin.n = pose.n; origin.u = pose.u;
            nav_.reset(origin);
            mapInit_ = true;
            ++resets_;
        }
        still_ = true;
    } else if (!still_) {                // a new vantage: start a new map
        sim::CamPose origin;             // architecture C: the origin is here
        origin.e = pose.e; origin.n = pose.n; origin.u = pose.u;
        nav_.reset(origin);
        still_ = true;
        ++resets_;
    }

    sim::GeneralResult r;
    {
        PerfStats::Scope t(perf(), "vox.map+plan");
        r = nav_.step(depth, pose);
    }
    PerfStats::Scope tLegs(perf(), "vox.legs");
    // THE LEG. The mission flies a straight, level line, and the planner's
    // bearing is the endpoint of a curved primitive chosen for openness -- so
    // a straight leg on exactly that bearing is often short or clipped. Search
    // the bearings the camera can actually see, certify each one on the
    // straight line it would fly (nav_pipeline.hpp: straightFreeM), and take
    // the longest, ties to the planner's bearing. Params::farChoose instead
    // lets the far tier pick among near-equal legs; it measured worse and is
    // off -- the numbers are in voxel_nav.hpp.
    if (fanReset_ != resets_) { fanReset_ = resets_; fan_.fill(-1.f); }
    std::array<float, WorldState::kProxBins> now;
    now.fill(-1.f);
    std::array<float, WorldState::kProxBins> seen{};
    const auto fanBin = [](float brg) { return ((int(std::lround(brg / 5.f)) % WorldState::kProxBins) + WorldState::kProxBins) % WorldState::kProxBins; };
    struct Cand { float brg, len, far, dev; };
    std::vector<Cand> cands;
    auto add = [&](float brg) {
        float seenAt = 0.f;
        const float len = nav_.straightFreeM(pose, brg, p_.legMaxM, s.missionGlideDeg, &seenAt);
        const size_t k = size_t(fanBin(brg));
        if (std::max(0.f, len) > now[k]) { now[k] = std::max(0.f, len); seen[k] = seenAt; }
        if (len <= 0.f) return;
        float d = brg - r.azDeg;
        while (d > 180.f) d -= 360.f;
        while (d <= -180.f) d += 360.f;
        const float fr = nav_.farRangeAt(brg, 0.f);
        const float far = fr < 0.f ? 0.f : std::min(fr, p_.nav.farRangeM);
        cands.push_back({brg, len, far, std::fabs(d)});
    };
    if (!r.blocked) add(r.azDeg);
    const float half = src_->camera().params().hfovDeg * 0.5f - p_.legFovMarginDeg;
    for (float o = -half; o <= half + 1e-3f; o += p_.legStepDeg)
        add(pose.yawDeg + o);

    for (size_t i = 0; i < now.size(); ++i)
        if (now[i] >= 0.f) { fan_[i] = now[i]; fanSeen_[i] = seen[i]; }

    float legBrg = r.azDeg, legFree = 0.f, legFar = 0.f;
    if (!cands.empty()) {
        float bestLen = 0.f;
        for (const Cand& c : cands) bestLen = std::max(bestLen, c.len);
        const Cand* best = nullptr;
        float bestScore = -1e9f;
        for (const Cand& c : cands) {
            float score;
            if (p_.farChoose) {
                if (c.len < p_.legKeepFrac * bestLen) continue;   // near decides first
                score = c.far - p_.legTieM * c.dev / 90.f;
            } else if (s.missionGoalValid) {
                // GOING SOMEWHERE (a SCRIPT goto): departure from the GOAL
                // costs goalTieM per 90 deg -- the leg leans toward the target
                // and still takes a clearly longer certified line round an
                // obstacle. Every candidate is still certified; this only
                // chooses among them.
                float g = c.brg - s.missionGoalBearing;
                while (g > 180.f) g -= 360.f;
                while (g <= -180.f) g += 360.f;
                score = c.len - p_.goalTieM * std::fabs(g) / 90.f;
                if (s.missionLegOffDeg > 0.f && std::fabs(g) > s.missionLegOffDeg) score -= 100.f;   // only if there is no other
            } else {
                score = c.len - p_.legTieM * c.dev / 90.f;
            }
            if (score > bestScore) { bestScore = score; best = &c; }
        }
        legBrg = best->brg; legFree = best->len; legFar = best->far;
    }

    wm.with([&](WorldState& w) {
        w.voxValid      = true;
        w.voxMoving     = false;
        w.voxBlocked    = r.blocked;
        w.voxBearingDeg = r.azDeg;
        w.voxElDeg      = r.elDeg;
        w.voxSpeed      = r.blocked ? 0.f : r.speed;
        w.voxFreeM      = r.freeM;
        w.voxOpenM      = r.openM;
        w.voxLegFreeM   = legFree;
        w.voxLegBearingDeg = legBrg;
        w.voxLegFarM    = legFar;
        w.voxFrames     = nav_.frames();
        for (int i = 0; i < WorldState::kProxBins; ++i) { w.voxFan[i] = fan_[size_t(i)]; w.voxFanSeenM[i] = fanSeen_[size_t(i)]; }
        w.voxFanN    = std::fabs(s.missionGlideDeg) < 1.f ? WorldState::kProxBins : 0;     // level legs only
        w.voxFanCapM = std::min(p_.legMaxM, nav_.legCapM());
        w.voxStampS     = monoNowS();
    });
}


sim::CamPose VoxelNavModule::attitudeFor(const sim::PoseHint& hint, const WorldState& s) const {
    sim::CamPose att;
    att.yawDeg = s.vehYawDeg;
    if (hint.valid) {
        att.rollDeg = hint.pose.rollDeg; att.pitchDeg = hint.pose.pitchDeg;
        att.yawDeg  = hint.pose.yawDeg;
    } else {
        att.rollDeg = s.vehRollDeg; att.pitchDeg = s.vehPitchDeg + p_.mountTiltDeg;
    }
    return att;
}


