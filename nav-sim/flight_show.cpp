#include "flight_show.hpp"

#include "nav_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace kshow {
namespace {
PlaceBuilder g_placeBuilder = nullptr;
}  // namespace
void setPlaceBuilder(PlaceBuilder b) { g_placeBuilder = b; }
}  // namespace kshow

namespace kshow {

namespace {
constexpr float kPi = 3.14159265358979f;
constexpr float kBodyR = 0.3f;     // the airframe; the planner's 0.6 m has margin
}  // namespace

// The D435i as the aircraft has it: depth, and the camera's own attitude, but
// NOT its position -- exactly test_voxel_nav's AttitudeOnlySource. It also
// keeps the last frame for the display, which is the only thing added.
class FlightShow::Source : public sim::FrameSource {
public:
    Source(const sim::VoxelWorld& w, const sim::CamParams& p, bool stereo,
           const sim::CamPose* truth, bool ir, bool irPair, Plant* plant)
        : sim_(w, p, /*truth depth*/ !stereo), truth_(truth), plant_(plant) {
        // The left IR image for VIO; the pair, a baseline apart, for a stereo SLAM.
        if (ir || irPair) sim_.enableIR(irPair);
    }
    bool intensity(cv::Mat& out) const override { return sim_.intensity(out); }
    bool intensityRight(cv::Mat& out) const override { return sim_.intensityRight(out); }
    double intensityTimeS() const override { return sim_.intensityTimeS(); }
    void setTimeS(double t) { sim_.setTimeS(t); }
    // The airframe's IMU, when the plant has one (a stereo-inertial SLAM).
    void takeImu(std::vector<sim::ImuRaw>& out) override {
        if (plant_) plant_->takeImu(out); else out.clear();
    }
    const char* name() const override { return "sim-d435i-attitude-only"; }
    bool ok() const override { return true; }
    const sim::CamParams& params() const override { return sim_.params(); }
    const sim::DepthCamera& camera() const override { return sim_.camera(); }
    bool next(cv::Mat& depth, sim::PoseHint& hint) override {
        if (fault == 1) return false;                      // the camera has stopped
        sim_.setPose(*truth_);
        sim::PoseHint full;
        if (!sim_.next(depth, full)) return false;
        if (fault == 2) {                                  // a stalled driver: the same frame again
            if (frozen.empty()) { frozen = last.empty() ? depth.clone() : last.clone(); frozenT = frameT; }
            depth = frozen.clone();
        } else {
            frameT = double(count + 1) / 30.0;             // the driver's clock: one tick a frame
        }
        hint.valid = true;
        hint.attitudeOnly = true;          // translation is NOT given
        hint.pose = sim::CamPose{};
        hint.pose.rollDeg  = full.pose.rollDeg;
        hint.pose.pitchDeg = full.pose.pitchDeg;
        hint.pose.yawDeg   = full.pose.yawDeg;
        last = depth;                      // shared, read-only from here on
        lastPose = *truth_;
        ++count;
        return true;
    }
    cv::Mat last;
    sim::CamPose lastPose;
    long count = 0;
    int fault = 0;                         // FlightShow::cameraFault
    cv::Mat frozen;
    double frameT = -1.0, frozenT = -1.0;
    double depthTimeS() const override { return fault == 2 ? frozenT : frameT; }
private:
    sim::SimFrameSource sim_;
    const sim::CamPose* truth_;
    Plant* plant_ = nullptr;
};

FlightShow::FlightShow(const FlightParams& p)
    : p_(p), world_(std::make_shared<sim::VoxelWorld>()) {
    // THE WORLD: the demo's gallery or hall -- VoxelEnv's generator and
    // parameter ranges (the room pitch is drawn from the seed here, so a seed
    // is not the same layout as VoxelEnv's) -- or a high-definition town or
    // woodland.
    sim::GalleryParams g;
    g.cell = 0.25f; g.seed = p.seed; g.sizeM = 160.f;
    float worldSizeM = g.sizeM;
    float sx = 0, sy = 0, gx = 0, gy = 0;
    if (p.world == "town" || p.world == "woodland" || p.world == "region" || p.world == "place") {
        // THE HIGH-DEFINITION WORLDS (navcore/voxel_world_hd.cpp), at their
        // own 0.125 m and with materials, so the chase view reads as a
        // street or a wood. The floor is the ground under the spawn: the
        // woodland's rolls, and the aircraft holds height above where it
        // took off, as ArduPilot's altitude hold does.
        sim::WorldSpawn sp;
        if (p.world == "town") {
            sim::TownParams t; t.seed = p.seed;
            sim::genTown(*world_, t, &sp);
            worldSizeM = t.sizeM;
        } else if (p.world == "region") {
            // A KILOMETRE OF COUNTRY (genRegion): town, forest, lake, fields,
            // roads; sparse storage, built in about a minute and a half.
            sim::RegionParams r; r.seed = p.seed;
            world_ = sim::regionShared(r, &sp);       // built once per process
            worldSizeM = r.sizeM;
        } else if (p.world == "place") {
            // A REAL PLACE, from a map folder (place_world.hpp): built once
            // per process; the callers load it first and report a failure.
            std::string why = "this program cannot build places";
            std::shared_ptr<sim::VoxelWorld> pw = g_placeBuilder ? g_placeBuilder(p.placeDir, &sp, why) : nullptr;
            if (pw) {
                world_ = pw;
                worldSizeM = float(pw->nx()) * pw->cell();
            } else {
                std::fprintf(stderr, "[flight] --place %s: %s -- an empty town instead\n", p.placeDir.c_str(), why.c_str());
                sim::TownParams t; t.seed = p.seed;
                sim::genTown(*world_, t, &sp);
                worldSizeM = t.sizeM;
            }
        } else {
            sim::WoodlandParams wd; wd.seed = p.seed;
            sim::genWoodland(*world_, wd, &sp);
            worldSizeM = wd.sizeM;
        }
        sx = sp.sx; sy = sp.sy; gx = sp.gx; gy = sp.gy;
        floorZ_ = sp.sGround;
    } else {
        {
            unsigned r = p.seed * 2654435761u + 7u;
            r = r * 1664525u + 1013904223u;
            const bool gal = p.world != "hall";
            const float lo = p.pitchMinM > 0.f ? p.pitchMinM : (gal ? 10.f : 12.f);
            const float hi = p.pitchMaxM > 0.f ? p.pitchMaxM : (gal ? 12.f : 16.f);
            g.pitchM = lo + (hi - lo) * float(r >> 8) / float(1u << 24);
        }
        const bool hall = p.world == "hall";
        g.wallFrac = p.wallFrac >= 0.f ? p.wallFrac : (hall ? 0.65f : 0.30f);
        g.ceiling  = hall;
        g.minHM = hall ? 10.f : 14.f;
        g.maxHM = hall ? 14.f : 24.f;
        sim::genGallery(*world_, g, &sx, &sy, &gx, &gy);
        floorZ_ = g.latticeM;                  // the floor slab's top (genGallery)
    }
    spawnE_ = sx; spawnN_ = sy;
    // THE DOCK (sim::carveDock): the box the ground station's synthetic map
    // draws too.
    if (p.dock) sim::carveDock(*world_, sx, sy, floorZ_, p.dockHalfM, p.dockWallM);

    truth_ = sim::CamPose{};
    truth_.e = sx; truth_.n = sy; truth_.u = floorZ_ + p.altM;
    truth_.yawDeg = 0.f;
    vantage_ = truth_;

    sim::CamParams cp;
    cp.width = p.camW; cp.height = p.camH; cp.hfovDeg = 87.f; cp.baselineM = 0.05f;
    cp.irBandLimit = true;

    // THE AIRCRAFT'S CONFIGURATION, as main.cpp builds it for --voxel: the
    // leg certified to stepM + the stop margin; everything else the defaults
    // that fly.
    MissionController::Params mp;
    mp.useVoxel = true; mp.useMap = false;
    VoxelNavModule::Params vp;
    vp.stillSpeedMs = mp.settleSpeedMs;
    vp.vio = p.vio;
    vp.slam = p.slam;
    vp.slamSocket = p.slamSocket;
    vp.slamInertial = p.slamInertial;
    vp.emitter = sim::EmitterMode::Off;
    vp.legMaxM = std::max(mp.stepM + mp.voxStopMarginM, 1.f);
    vp.persistMap = vp.integrateMoving = p.persistMap;
    if (p.persistMap) vp.nav.mapSpanM = 120.f;      // a route, not a stop: room for a tour

    src_ = new Source(*world_, cp, p.stereo, &truth_, p.vio, p.slam, p.plant.get());
    mod_.reset(new VoxelNavModule(std::unique_ptr<sim::FrameSource>(src_), vp));
    mission_.reset(new MissionController(mp));
    mission_->enable(true);
    if (p.script) {
        // The aircraft's SCRIPT mode, with the same cycle parameters every
        // goto flies -- and the D435i's field of view for "is it in front".
        ScriptMode::Params sp;
        sp.mission = mp;
        sp.mission.hFovDeg = cp.hfovDeg;
        sp.detHfovDeg = cp.hfovDeg;
        script_.reset(new ScriptMode(sp, {}));
        std::string err;
        if (!script_->load(*p.script, &err)) {
            std::fprintf(stderr, "[flight] script refused: %s\n", err.c_str());
            script_.reset();
        } else {
            wm_.with([&](WorldState& s) { script_->onEnter(s); s.missionGo = true; });
        }
    }

    const int n = int(worldSizeM);
    visited_.assign(size_t(n) * size_t(n), 0);
    trail_.push_back({truth_.e, truth_.n, truth_.u});
    if (p_.plant) p_.plant->start(truth_, floorZ_);
}

FlightShow::~FlightShow() = default;

const sim::DepthCamera& FlightShow::camera() const { return src_->camera(); }
const cv::Mat& FlightShow::lastDepth() const { return src_->last; }
const sim::CamPose& FlightShow::lastDepthPose() const { return src_->lastPose; }
long FlightShow::depthFrames() const { return src_->count; }

float FlightShow::clearance(float px, float py, float pz, float upTo) const {
    return world_->clearance(px, py, pz, upTo);
}

// Telemetry the aircraft would have (test_voxel_nav's closed loop).
void FlightShow::telemetry() {
    wm_.with([&](WorldState& s) {
        s.tickMonoS = monoNowS();
        s.missionGo = true;
        if (p_.plant && p_.plant->telemetry(s.tickMonoS, s)) return;      // what the aircraft knows
        s.vehYawDeg = truth_.yawDeg; s.vehGroundspeed = std::hypot(v_, vr_);
        s.estValid = true; s.estPe = truth_.e; s.estPn = truth_.n;
        s.estSpeed = std::hypot(v_, vr_);
        s.vehAltM = truth_.u - floorZ_;
        if (p_.vio || p_.slam) { s.vehRollDeg = truth_.rollDeg; s.vehPitchDeg = truth_.pitchDeg; }
        s.vehArmed = true;                 // it only runs airborne
    });
}

// THE SCORE, on the truth, in EVERY phase of a flight. It used to run only
// while the autonomy flew: an autopilot's own mission, a take-off and a landing
// could go through a house unseen, and the clock stopped when a script ended.
//   counted  time and distance too (the autonomy's flight)
//   ground   it may be on the ground: touching something under a metre up is
//            standing, landing or lifting off, not a collision
void FlightShow::score(bool counted, bool ground, float dt) {
    if (!scoredSet_) { scoredAt_ = truth_; scoredSet_ = true; }
    const float from[3] = {scoredAt_.e, scoredAt_.n, scoredAt_.u}, to[3] = {truth_.e, truth_.n, truth_.u};
    scoredAt_ = truth_;
    if (counted) {
        stats_.timeS += dt;
        stats_.travelM += std::hypot(to[0] - from[0], to[1] - from[1]);
        stats_.netM = std::hypot(truth_.e - spawnE_, truth_.n - spawnN_);
        const int n = int(std::sqrt(double(visited_.size())));
        const int ce = int(truth_.e), cn = int(truth_.n);
        if (ce >= 0 && cn >= 0 && ce < n && cn < n && !visited_[size_t(cn) * n + ce]) {
            visited_[size_t(cn) * n + ce] = 1;
            ++stats_.cells;
        }
        const cv::Point3f& b = trail_.back();
        if (std::hypot(truth_.e - b.x, truth_.n - b.y) > 0.1f) trail_.push_back({truth_.e, truth_.n, truth_.u});
    }
    if (ground && std::min(from[2], to[2]) - floorZ_ < 1.f) { inContact_ = false; return; }
    sim::VoxelWorld::Nearest near;
    const float cl = world_->clearanceAlong(from, to, 2.f, &near);
    if (cl < stats_.minClearM) {
        stats_.minClearM = cl;
        stats_.minClearE = truth_.e; stats_.minClearN = truth_.n; stats_.minClearUp = truth_.u - floorZ_;
        stats_.minClearMaterial = near.any && world_->hasMaterials() ? int(near.mat) : -1;
    }
    if (cl < kBodyR && !inContact_) ++stats_.collisions;
    inContact_ = cl < kBodyR;
}

// Each NEW valid VIO/SLAM pose to the plant, once (fc_odometry.hpp, as
// main.cpp), and the module's proximity with it (main.cpp's FcLink path).
bool FlightShow::aheadRing(std::vector<float>& ring) {
    cv::Mat depth;
    sim::PoseHint hint;
    if (!src_ || !src_->next(depth, hint) || depth.empty()) return false;
    sim::CamPose att;
    att.rollDeg = hint.pose.rollDeg; att.pitchDeg = hint.pose.pitchDeg;
    ring = sim::obstacleDistanceFromFrame(depth, src_->camera(), att, 72, 8.f, 12, 2, 20.f, 0.8f);
    return true;
}

void FlightShow::cameraFault(int mode) {
    if (!src_) return;
    src_->fault = mode;
    if (mode != 2) src_->frozen.release();
}

void FlightShow::feedVision() {
    if (!p_.plant) return;
    {
        const WorldState s = wm_.snapshot();
        if (s.voxProxN > 0 && s.voxProxStampS != lastProxS_) {
            lastProxS_ = s.voxProxStampS;
            p_.plant->proximity(s.voxProx, s.voxProxN);
        }
    }
    if (!p_.vio && !p_.slam) return;
    if (visionMuted_) return;                              // --fault vio-lost
    const WorldState s = wm_.snapshot();
    VisionOdom v;
    if (s.vioStampS == lastVisionS_ || !visionOdomFromWorld(s, v)) return;
    lastVisionS_ = s.vioStampS;
    p_.plant->vision(v);
}

void FlightShow::tick() {
    const float dt = kDt;
    // The frame time a SLAM is handed: the plant's clock (SITL's sim time),
    // else the tick's.
    const double tS = p_.plant && p_.plant->timeS() >= 0.0 ? p_.plant->timeS()
                                                            : double(ticks_) * kDt;
    src_->setTimeS(tS);
    const bool track = p_.vio || p_.slam;
    if (p_.plant && !p_.plant->ready(truth_)) {           // not airborne yet
        // ...but the module runs, as aboard, and what it makes is sent: the
        // FC's pre-arm checks want the proximity sensor ("PRX1: No Data"),
        // and a GNSS-denied FC arms only on the VIO. Not before the plant's
        // clock is known, though: frames stamped on the tick count and then
        // on SITL's time JUMP, and a stereo-inertial SLAM resets on a jump.
        if (p_.plant->timeS() >= 0.0 && p_.plant->moduleWhileIdle()) {
            telemetry(); mod_->run(cv::Mat(), wm_); feedVision();
        }
        score(false, true, dt);
        return;
    }
    telemetry();
    // The think tier runs at camera rate while a vantage is open, and
    // occasionally otherwise (it must still say "moving"). With VIO, every
    // tick: an odometry fed at 3 Hz is not one.
    const std::string ph = wm_.snapshot().missionPhase;
    // With a plant the module runs every tick, as aboard on its own thread:
    // the proximity the FC's avoidance gets is per frame.
    if (track || p_.plant || ph == "THINK" || ph == "SCAN" || ticks_ % 6 == 0)
        mod_->run(cv::Mat(), wm_);
    feedVision();
    if (mod_->resets() != lastResets_) {       // a new vantage: a new map, here
        lastResets_ = mod_->resets();
        vantage_ = truth_;
        // ONE MAP OVER A ROUTE (persistMap) is not in the vantage frame: the
        // module places it by the ESTIMATE -- e, n from the EKF, up from the
        // altitude over home -- and it began wherever that estimate stood. So
        // the vantage is the world point under the map's (0,0,0): every pane
        // that works map = world - vantage then lines up with it. Taking the
        // truth here put the films' eye 3 m under a map begun in the air, and
        // the voxel pane drew nothing but the far tier.
        if (p_.persistMap) {
            const WorldState w = wm_.snapshot();
            vantage_.e = truth_.e - w.estPe;
            vantage_.n = truth_.n - w.estPn;
            vantage_.u = truth_.u - w.vehAltM;
        }
        ++stats_.stops;
    }
    // THE DISPLAY LADDER: each new depth frame, at the pose the module used
    // (the estimate's position, the frame's attitude).
    if (p_.persistMap && src_ && src_->count != dispSeen_ && !src_->last.empty() && lastResets_ > 0) {
        dispSeen_ = src_->count;
        const WorldState w = wm_.snapshot();
        if (w.estValid) {
            sim::CamPose pose = src_->lastPose;
            pose.e = w.estPe; pose.n = w.estPn; pose.u = w.vehAltM;
            const float cells[2] = {0.5f, 1.0f};
            const int strides[2] = {4, 6};
            for (int i = 0; i < 2; ++i) {
                if (!disp_[i]) {
                    sim::VoxelMapParams mp = sim::fineMapParams(camera(), cells[i], strides[i]);
                    mp.nx = mp.ny = int(120.f / cells[i]);
                    mp.nz = int(24.f / cells[i]);
                    disp_[i].reset(new sim::VoxelMap);
                    disp_[i]->init(mp, pose.e, pose.n, pose.u);
                }
                disp_[i]->integrate(src_->last, camera(), pose);
                disp_[i]->recentre(pose.e, pose.n, pose.u);
            }
            ++dispCount_;
        }
    }

    ControlCmd c;
    if (script_) {
        if (scriptEnded_) {                            // landed / home, or the FC is seeing to that
            if (p_.plant) score(true, true, dt);
            return;
        }
        wm_.with([&](WorldState& s) {
            ControlCtx cx;
            cx.dt = dt; cx.frameW = p_.camW; cx.frameH = p_.camH;
            c = script_->update(s, cx);
            if (s.fcRequest != WorldState::FcRequest::NONE) {
                scriptEnded_ = true;
                if (p_.plant) p_.plant->handOff(s.fcRequest);
            }
        });
        if (!c.valid) c = ControlCmd();                // released: hover
        if (script_->finished()) scriptEnded_ = true;
    } else {
        wm_.with([&](WorldState& s) {
            c = mission_->update(s, dt);
            // THE MISSION CAN HAND OFF TOO (GNSS lost: LAND), once -- as
            // main.cpp does on the aircraft for whoever set the request.
            if (s.fcRequest != WorldState::FcRequest::NONE && !missionHandedOff_) {
                missionHandedOff_ = true;
                if (p_.plant) p_.plant->handOff(s.fcRequest);
            }
        });
    }
    const WorldState s = wm_.snapshot();
    if (s.missionPhase == "MOVE" && phase_ != "MOVE") {
        ++stats_.legs;
        Leg l;
        l.e0 = truth_.e; l.n0 = truth_.n; l.bearingDeg = s.voxLegBearingDeg;
        l.lengthM = std::hypot(s.missionWpE - s.estPe, s.missionWpN - s.estPn);
        legs_.push_back(l);
    }
    phase_ = s.missionPhase;
    // The end of a MissionController flight -- not of a script's: that goes back and
    // tries elsewhere. (It stopped the clock under it, and the retreat with it.)
    if (phase_ == "STUCK" && !script_) {
        stats_.stuck = true;
        if (p_.plant) score(true, false, dt);
        return;
    }

    // (Distance is counted from where the LAST tick ended, in score(): a
    // plant's ready() has already moved truth_ to its newest pose, and
    // measuring across step() alone read 6.5 m for ~20 flown.)
    if (p_.plant) {
        p_.plant->step(c, dt, truth_, v_);
    } else {
        if (!scoredSet_) { scoredAt_ = truth_; scoredSet_ = true; }
        // The airframe: pitch -> forward speed (lagged), yaw -> yaw rate.
        const float tau = 0.35f, vPerPitch = 1.f / MissionController::Params().cruise;
        truth_.yawDeg += c.yaw * 90.f * dt;
        while (truth_.yawDeg >= 360.f) truth_.yawDeg -= 360.f;
        while (truth_.yawDeg < 0.f) truth_.yawDeg += 360.f;
        v_ += (c.pitch * vPerPitch - v_) * dt / tau;
        // A script's height changes: 0.8 m/s at full stick, up or down -- never
        // into the floor slab.
        truth_.u = std::max(floorZ_ + 0.2f, truth_.u + c.throttle * 0.8f * dt);
        const float a = truth_.yawDeg * kPi / 180.f;
        // ...and roll -> sideways, the same: the script keeps off a wall beside it.
        vr_ += (c.roll * vPerPitch - vr_) * dt / tau;
        truth_.e += (std::sin(a) * v_ + std::cos(a) * vr_) * dt;
        truth_.n += (std::cos(a) * v_ - std::sin(a) * vr_) * dt;
    }
    ++ticks_;
    score(true, false, dt);
}

}  // namespace kshow
