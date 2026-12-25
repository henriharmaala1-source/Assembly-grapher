#include "sitl_plant.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

namespace ksitl {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMPerDegLat = 111319.49;   // WGS84 equatorial, as ArduPilot's own
// The D435i above SITL's reference point. SITL puts that point AT the ground
// when landed, and a camera there would sit in the floor slab and see half a
// floor -- nothing for VIO to track before takeoff.
constexpr float kCamAboveRefM = 0.15f;
double nowS() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}
}  // namespace

SitlPlant::SitlPlant(const SitlParams& p) : p_(p) {
    prxHold_.configure(p_.prxHold, p_.prxHoldAltM);
    // THE KINEMATIC PLANT'S STICK, so every gain tuned on it means the same
    // speed here: pitch 1 = 4 m/s (MissionController cruise 0.25 = 1 m/s),
    // yaw 1 = 90 deg/s, throttle 1 = 0.8 m/s (FlightShow's script climb).
    MavlinkBackend::StickScale k;
    k.mps = 1.f / MissionController::Params().cruise;
    k.yawDps = 90.f;
    k.climbMps = 0.8f;
    fc_.setStickScale(k);
}

SitlPlant::~SitlPlant() = default;

bool SitlPlant::connect() {
    // SITL may still be starting (CI starts both at once; so does a person):
    // a refused connection is retried for 30 s before it is a failure.
    bool ok = fc_.connect(p_.connect, 115200);
    for (int i = 0; !ok && i < 30; ++i) {
        if (i == 0) std::printf("[sitl] waiting for SITL at %s ...\n", p_.connect.c_str());
        std::this_thread::sleep_for(std::chrono::seconds(1));
        ok = fc_.connect(p_.connect, 115200);
    }
    if (!ok) {
        failure_ = "nothing answered at " + p_.connect +
                   " -- is ArduPilot SITL running? (nav-sim/RUN_ME_windows.txt, SITL)";
        stage_ = Stage::FAILED;
        return false;
    }
    fc_.requestSimTruth(50);
    fc_.setExpectVision(p_.vio);
    if (p_.imu) fc_.requestImu(200);       // the parameter report then checks VISO_* / EK3_*
    t0_ = stageT_ = nowS();
    return true;
}

const char* SitlPlant::stageName() const {
    switch (stage_) {
    case Stage::LINK:    return "link + parameters";
    case Stage::GUIDED:  return "GUIDED";
    case Stage::ARM:     return "arming";
    case Stage::TAKEOFF: return "taking off";
    case Stage::FLYING:  return "flying";
    case Stage::FAILED:  return "failed";
    case Stage::PASSENGER: return "passenger: the FC flies";
    }
    return "?";
}

void SitlPlant::service() {
    gusts();
    fc_.tick();
    if (fc_.fcTextCount() != textSeen_) {
        textSeen_ = fc_.fcTextCount();
        if (p_.verbose) std::printf("[sitl] FC: %s\n", fc_.fcText().c_str());
    }
}

void SitlPlant::start(const sim::CamPose& spawn, float floorZ) {
    spawnE_ = spawn.e; spawnN_ = spawn.n; floorZ_ = floorZ;
}

// SITL truth (geodetic, NED attitude) -> the world's pose: ENU metres from the
// first fix, laid on the spawn point, height from the floor slab. Equirect-
// angular about the origin, which is exact to millimetres over a 160 m world.
void SitlPlant::truthToPose(sim::CamPose& out) const {
    const MavlinkBackend::SimTruth& t = fc_.simTruth();
    const double dN = (t.latDeg - lat0_) * kMPerDegLat;
    const double dE = (t.lonDeg - lon0_) * kMPerDegLat * std::cos(lat0_ * kPi / 180.0);
    out.e = spawnE_ + float(dE);
    out.n = spawnN_ + float(dN);
    out.u = floorZ_ + kCamAboveRefM + (t.altMslM - alt0_);
    // Same conventions both sides: yaw clockwise from North, nose-up pitch and
    // right-wing-down roll positive (depth_camera.cpp camToWorld).
    float yaw = float(t.yawRad * 180.0 / kPi);
    while (yaw < 0.f) yaw += 360.f;
    while (yaw >= 360.f) yaw -= 360.f;
    out.yawDeg = yaw;
    out.pitchDeg = float(t.pitchRad * 180.0 / kPi);
    out.rollDeg = float(t.rollRad * 180.0 / kPi);
}

bool SitlPlant::ready(sim::CamPose& truth) {
    service();
    if (stage_ == Stage::FLYING) { truthToPose(truth); return !p_.handsOff; }
    if (stage_ == Stage::PASSENGER) { truthToPose(truth); return false; }
    if (stage_ == Stage::FAILED) return false;

    // ON SITL'S CLOCK once it is known. Under soft lockstep SITL can run at
    // x0.05: 120 s of wall is 6 s of ArduPilot's time, too short for its GPS
    // lock and its 10 s accel-consistency window, so a wall-clock timeout
    // failed every slow run ("Accels inconsistent", "waiting for home").
    // The retries below are paced on the same clock, so they are not spam.
    const double sim = timeS();
    if (sim >= 0.0 && simT0_ < 0.0) { simT0_ = sim; stageT_ = sim; lastAskS_ = -1e9; }
    const double t = sim >= 0.0 ? sim : nowS();
    const double elapsed = sim >= 0.0 ? sim - simT0_ : t - t0_;
    const auto next = [&](Stage s) {
        stage_ = s; stageT_ = t; lastAskS_ = -1e9;
        if (p_.verbose) std::printf("[sitl] %.1f s%s: %s\n", elapsed, sim >= 0.0 ? " (SITL time)" : "",
                                    stageName());
    };
    if (elapsed > p_.startTimeoutS) {
        failure_ = std::string("not airborne after ") + std::to_string(int(p_.startTimeoutS)) +
                   " s of " + (sim >= 0.0 ? "SITL" : "wall") + " time (stuck at: " + stageName() +
                   "; last FC message: \"" + fc_.fcText() + "\")";
        stage_ = Stage::FAILED;
        return false;
    }
    const bool ask = t - lastAskS_ > 2.0;
    const MavlinkBackend::SimTruth& st = fc_.simTruth();
    switch (stage_) {
    case Stage::LINK:
        if (fc_.linkUp() && fc_.paramsResolved() && st.valid) {
            // The origin: where SITL has the aircraft standing, before it moves.
            lat0_ = st.latDeg; lon0_ = st.lonDeg; alt0_ = st.altMslM;
            originSet_ = true;
            // With no GPS the EKF has no origin, and GUIDED nothing to work
            // in: give it where SITL says it is, as fc.origin_* does aboard.
            if (p_.vio) fc_.setEkfOrigin(lat0_, lon0_, alt0_);
            if (p_.verbose) std::printf("%s", fc_.paramReport().c_str());
            next(p_.passenger ? Stage::PASSENGER : Stage::GUIDED);
            if (p_.passenger) { truthToPose(truth); return false; }
        } else if (t - stageT_ > 10.0 && !st.valid && fc_.linkUp() && ask) {
            lastAskS_ = t;
            std::printf("[sitl] no SIM_STATE yet: is this ArduPilot SITL? (a real FC never sends it)\n");
        }
        break;
    case Stage::GUIDED:
        if (fc_.copterMode() == mav::COPTER_GUIDED) next(Stage::ARM);
        else if (ask) { lastAskS_ = t; fc_.setMode(FcMode::OFFBOARD); }
        break;
    case Stage::ARM: {
        FcTelemetry tel;
        fc_.poll(tel);
        if (tel.armed) { next(Stage::TAKEOFF); fc_.takeoff(p_.takeoffM); lastAskS_ = t; }
        else if (fc_.copterMode() != mav::COPTER_GUIDED) next(Stage::GUIDED);
        else if (ask) { lastAskS_ = t; fc_.arm(false); }   // never forced
        break;
    }
    case Stage::TAKEOFF: {
        const float up = st.altMslM - alt0_;
        FcTelemetry tel;
        fc_.poll(tel);
        if (!tel.armed) next(Stage::ARM);                    // disarmed on the ground
        else if (up > 0.85f * p_.takeoffM) {
            next(Stage::FLYING);
            if (p_.handsOff) { truthToPose(truth); return false; }
        }
        else if (t - lastAskS_ > 4.0 && up < 0.1f) { lastAskS_ = t; fc_.takeoff(p_.takeoffM); }
        break;
    }
    default: break;
    }
    if (originSet_) truthToPose(truth);
    return stage_ == Stage::FLYING;
}

void SitlPlant::step(const ControlCmd& c, float, sim::CamPose& truth, float& speed) {
    if (!p_.oa) {
        fc_.sendControl(c);
    } else {
        // ARDUPILOT FLIES THE LEG (SitlParams::oa).
        FcTelemetry tel;
        fc_.poll(tel);
        const double now = timeS() >= 0.0 ? timeS() : nowS();
        if (oaPending_ && tel.localValid) {
            const float b = oaBearing_ * float(kPi) / 180.f;
            oaN_ = tel.localN + p_.oaLegM * std::cos(b);
            oaE_ = tel.localE + p_.oaLegM * std::sin(b);
            oaD_ = tel.localD;
            oaActive_ = true; oaPending_ = false;
            oaBest_ = 1e9f; oaBestT_ = now; oaSentT_ = -1e9;
            ++oaTargets_;
        }
        if (oaActive_ && tel.localValid) {
            const float d = std::hypot(oaN_ - tel.localN, oaE_ - tel.localE);
            if (d < oaBest_ - 0.3f) { oaBest_ = d; oaBestT_ = now; }
            if (d < 0.8f) { oaActive_ = false; ++oaReached_; }
            else if (now - oaBestT_ > 8.0) { oaActive_ = false; ++oaStalled_; }   // stopped short
        }
        if (oaActive_) {
            if (now - oaSentT_ >= 0.5) { fc_.sendPositionLocal(oaN_, oaE_, oaD_); oaSentT_ = now; }
        } else {
            // No target: hover, but turn as the mission asks -- its SCAN is
            // how it looks around before the next leg.
            const auto cl = [](float v) { return std::max(-1.f, std::min(1.f, v)); };
            fc_.sendVelocityBody(0.f, 0.f, 0.f, cl(c.yaw) * 90.f * float(kPi) / 180.f);
        }
    }
    service();
    truthToPose(truth);
    const MavlinkBackend::SimTruth& t = fc_.simTruth();
    // Signed along the nose, as the kinematic plant's v.
    const float a = truth.yawDeg * float(kPi) / 180.f;
    speed = t.vN * std::cos(a) + t.vE * std::sin(a);
}

double SitlPlant::timeS() const {
    return fc_.fcTimeMs() ? double(fc_.fcTimeMs()) * 1e-3 : -1.0;
}

void SitlPlant::takeImu(std::vector<sim::ImuRaw>& out) {
    out.clear();
    std::vector<MavlinkBackend::ImuSample> s;
    fc_.takeImu(s);
    for (const MavlinkBackend::ImuSample& q : s) {
        sim::ImuRaw g; g.tS = q.tS; g.gyro = true;
        g.x = q.gyro[1]; g.y = q.gyro[2]; g.z = q.gyro[0];
        sim::ImuRaw a; a.tS = q.tS; a.gyro = false;
        a.x = q.acc[1]; a.y = q.acc[2]; a.z = q.acc[0];
        out.push_back(g); out.push_back(a);
    }
}

bool SitlPlant::fcEkf(float& velVar, float& posVar, uint16_t& flags) const {
    FcTelemetry tel;
    const_cast<MavlinkBackend&>(fc_).poll(tel);
    if (!tel.ekfValid) return false;
    velVar = tel.ekfVelVar; posVar = tel.ekfPosHorizVar; flags = tel.ekfFlags;
    return true;
}

// main.cpp's fly loop, from "est.setHeading" to "localEstimate", on SITL's
// clock: under soft lockstep it runs slower than the wall, and a position 0.1 s
// old there would read as a lost one here.
bool SitlPlant::telemetry(double now, WorldState& s) {
    const double sim = timeS();
    if (sim < 0.0) return false;
    FcTelemetry t;
    fc_.poll(t);
    const auto onSitl = [&](Heard& h, double stamp) {
        if (stamp != h.stamp) { h.stamp = stamp; h.simT = sim; }
        return stamp < 0.0 ? stamp : now - (sim - h.simT);
    };
    t.localStampS = onSitl(heardLocal_, t.localStampS);
    t.baroStampS = onSitl(heardBaro_, t.baroStampS);
    const double vio = s.vioStampS;
    const double vioAged = onSitl(heardVio_, vio);

    const int fix = s.vehFix;
    vehicleFromTelemetry(t, now, s);
    if (!t.linkUp) s.vehFix = fix;            // a wall-clock link: slow, not lost
    est_.setHeading(t.yawDeg);
    if (lastTelT_ >= 0.0) est_.predict(float(std::max(0.0, sim - lastTelT_)));
    lastTelT_ = sim;
    fuseFcGps(est_, t);
    est_.updateBaro(t.baroAltM);
    const StateEstimator::State es = est_.state();
    estimateToWorld(es, false, s);
    if (!es.valid) {
        s.vioStampS = vioAged;
        localEstimate(t, true, now, s, src_);
        s.vioStampS = vio;
    }
    // Both begin where SITL stood: the spawn.
    s.estPe += spawnE_; s.estPn += spawnN_;
    return true;
}

void SitlPlant::gusts() {
    const double t = timeS();
    if (windMps_ <= 0.f || t < 0 || (gustT_ >= 0 && t - gustT_ < 0.5)) return;
    const double dt = gustT_ < 0 ? 0.5 : std::min(2.0, t - gustT_);
    gustT_ = t;
    std::normal_distribution<double> G(0, 1);
    gustS_ += -gustS_ * dt / 8.0 + 0.18 * std::sqrt(2 * dt / 8.0) * G(gustRng_);
    gustD_ += -gustD_ * dt / 15.0 + 10.0 * std::sqrt(2 * dt / 15.0) * G(gustRng_);
    fc_.setParam("SIM_WIND_SPD", float(windMps_ * std::max(0.2, 1.0 + gustS_)));
    fc_.setParam("SIM_WIND_DIR", float(std::fmod(windFrom_ + gustD_ + 360.0, 360.0)));
}

void SitlPlant::setWind(float mps, float fromDeg, float turb, unsigned seed) {
    windMps_ = mps; windFrom_ = fromDeg; gustRng_.seed(seed);
    fc_.setParam("SIM_WIND_TC", 0.5f);
    fc_.setParam("SIM_WIND_T", 0.f);
    fc_.setParam("SIM_WIND_T_ALT", 10.f);
    fc_.setParam("SIM_WIND_DIR", fromDeg);
    fc_.setParam("SIM_WIND_TURB", turb);
    fc_.setParam("SIM_WIND_SPD", mps);
}

void SitlPlant::fault(const std::string& kind, bool on) {
    if (kind == "gps-lost" || kind == "gps-log-lost") fc_.setParam("SIM_GPS1_ENABLE", on ? 0.f : 1.f);
    else if (kind == "gust") {
        windMps_ = 0;                           // (nobody else steers it now)
        fc_.setParam("SIM_WIND_T", 1.f);        // 8 m/s where it flies, however low
        fc_.setParam("SIM_WIND_DIR", 90.f);
        fc_.setParam("SIM_WIND_TURB", on ? 2.f : 0.f);
        fc_.setParam("SIM_WIND_SPD", on ? 8.f : 0.f);
    } else if (kind == "companion-crash" || kind == "link-stall") {
        fc_.mute(on);
    }
}

void SitlPlant::proximity(const float* distM, int n) {
    // SITL's clock once it is known, the wall's before. The two are different
    // clocks: a time that went BACKWARDS is the switch, not "too soon" -- held
    // as too soon, nothing was ever sent again and ArduPilot refused to arm
    // ("PRX1: No Data").
    const double t = timeS() >= 0.0 ? timeS() : nowS();
    if (t >= lastProxT_ && t - lastProxT_ < 0.1) return;
    lastProxT_ = t;
    float d[72];
    n = std::max(0, std::min(72, n));
    for (int i = 0; i < n; ++i) d[i] = distM[i];
    FcTelemetry tel;
    fc_.poll(tel);
    if (prxHold_.apply(d, n, tel.armed, tel.baroAltM)) ++proxHeld_;
    if (fc_.sendProximity(d, n)) ++proxSent_;
}

void SitlPlant::crash() {
    fc_.forceDisarm();
    if (p_.verbose) std::printf("[sitl] contact: motors cut (forced disarm), the airframe falls\n");
}

void SitlPlant::vision(const VisionOdom& v) {
    if (!p_.vio) return;
    // IN SITL'S CLOCK. Under soft lockstep SITL runs slower than the wall,
    // and ArduPilot maps a companion's timestamps onto its own clock by their
    // offset (jitter correction): two clocks at different rates would drift
    // apart and every frame would land at the wrong time. The frame was
    // rendered this tick, so SITL's time now is its time.
    VisionOdom w = v;
    if (timeS() >= 0.0) w.stampS = timeS();
    if (fc_.sendVisionOdometry(w)) ++visSent_;
}

void SitlPlant::handOff(WorldState::FcRequest r) {
    if (r == WorldState::FcRequest::LAND) fc_.setMode(FcMode::LAND);
    if (r == WorldState::FcRequest::RTL)  fc_.setMode(FcMode::RTL);
}

void SitlPlant::land(double timeoutS) {
    if (!fc_.linkUp()) return;
    fc_.setMode(FcMode::LAND);
    const double t0 = nowS();
    double ask = t0;
    for (;;) {
        service();
        FcTelemetry tel;
        fc_.poll(tel);
        if (!tel.armed) { if (p_.verbose) std::printf("[sitl] landed and disarmed\n"); return; }
        if (nowS() - t0 > timeoutS) { std::printf("[sitl] still armed after %.0f s of LAND\n", timeoutS); return; }
        if (nowS() - ask > 3.0 && fc_.copterMode() != mav::COPTER_LAND) { ask = nowS(); fc_.setMode(FcMode::LAND); }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

}  // namespace ksitl
