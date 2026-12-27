#pragma once
// ---------------------------------------------------------------------------
// SitlPlant -- ArduPilot SITL as FlightShow's airframe (`kestrel sitl`).
//
// The aircraft's own autonomy (VoxelNavModule, MissionController, ScriptMode)
// flies exactly as in `kestrel demo` and `mission sim`; what changes is the
// thing under it:
//
//   commands  ControlCmd -> onboard's MavlinkBackend -> ArduCopter, over the
//             same code that flies the aircraft (tcp:/udp: instead of a UART,
//             byte_link.hpp). GUIDED, so the velocity uplink: a full stick is
//             the kinematic plant's 4 m/s, 90 deg/s, 0.8 m/s climb.
//   pose      ArduPilot's SIMULATOR TRUTH (SIM_STATE), not its EKF: the
//             stereo pair and depth are rendered from where its physics put
//             the airframe. Origin = where it stood at start, mapped onto the
//             world's spawn point; heights from the floor slab.
//
// Not lockstep: SITL runs on its own clock and this one paces itself to the
// wall (kestrel_sitl.cpp), so a frame that takes too long to render is a late
// frame, as it would be aboard. SITL knows nothing of the world -- a wall is
// air to it -- so contact is judged here against the true voxels, the same
// clearance test FlightShow always used, and a run ends at the first one by
// default.
//
// Getting airborne (ready() false until then): wait for the link, the
// parameter readback and a truth fix; ask for GUIDED until the FC is in it;
// arm until it is armed (ArduPilot refuses until its EKF has a position, which
// takes SITL ~20-30 s from boot); NAV_TAKEOFF to the flight height; ready once
// within 85 % of it. Every step is retried and every FC STATUSTEXT printed, so
// a refusal says why.
// ---------------------------------------------------------------------------

#include "prox_ground_hold.hpp"
#include <random>
#include <memory>
#include <string>

#include "flight_show.hpp"
#include "mavlink_backend.hpp"   // onboard
#include "vehicle_state.hpp"     // onboard: telemetry and estimate -> world model

namespace ksitl {

struct SitlParams {
    std::string connect = "tcp:127.0.0.1:5760";   // ArduPilot SITL's SERIAL0
    float takeoffM = 1.5f;     // above the ground; FlightParams::altM
    double startTimeoutS = 120.0;
    // GNSS-DENIED: kestrel's VIO is the FC's position (ODOMETRY into EKF3).
    // SITL must be started with nav-sim/sitl/kestrel_vio.parm, which turns
    // its GPS off and makes ExternalNav the EKF source; the EKF origin is set
    // from SITL's own first fix, as fc.origin_* is aboard.
    bool vio = false;          // ...from DepthVio or (FlightParams::slam) ORB-SLAM3
    bool imu = false;          // stream HIGHRES_IMU at 200 Hz (stereo-inertial SLAM)
    // ARDUPILOT FLIES THE LEGS (`--oa`). The Pi still maps, still sends the 72
    // obstacle distances, and still picks each leg's bearing (the mission);
    // but instead of its veto-checked velocity commands, ArduPilot gets a
    // POSITION target oaLegM along that bearing -- past what the Pi has
    // confirmed free -- and its own path planner (OA_TYPE 1, BendyRuler, on
    // the proximity ring) and simple avoidance fly it. Start SITL with
    // nav-sim/sitl/kestrel_oa.parm too. The question it answers: is
    // ArduPilot's avoidance, given kestrel's depth as an outline, a better
    // pilot than the Pi's own planner?
    bool oa = false;
    float oaLegM = 8.f;
    // The obstacle ring held as "no reading" until armed and prxHoldAltM up
    // (onboard/include/prox_ground_hold.hpp) -- the aircraft's FcLink rule.
    bool prxHold = false;
    float prxHoldAltM = 1.0f;
    // A PASSENGER (`kestrel sitl --gcs-mission`): the ground station gives the
    // mission and ArduPilot flies it in AUTO. This plant then never asks for a
    // mode, never arms, never takes off and sends no setpoint: it connects,
    // reads SITL's truth (the cameras are rendered from it) and is never
    // "flyable" -- FlightShow's own autonomy does not run.
    bool passenger = false;
    // HANDS OFF AFTER THE TAKE-OFF (`kestrel sitl --revisit`): GUIDED, armed
    // and up to takeoffM as usual, then no setpoint from FlightShow and its
    // autonomy idle -- the caller sends ArduPilot position targets itself.
    bool handsOff = false;
    bool verbose = true;
};

class SitlPlant : public kshow::Plant {
public:
    explicit SitlPlant(const SitlParams& p);
    ~SitlPlant() override;

    const char* name() const override { return "ArduPilot SITL"; }
    bool connect();                         // false: nothing at p.connect
    void start(const sim::CamPose& spawn, float floorZ) override;
    bool ready(sim::CamPose& truth) override;
    void step(const ControlCmd& c, float dt, sim::CamPose& truth, float& speed) override;
    void handOff(WorldState::FcRequest r) override;
    void vision(const VisionOdom& v) override;
    long visionSent() const { return visSent_; }
    // OBSTACLE_DISTANCE from the module's frame, at most 10 Hz of SITL time:
    // ArduPilot's own avoidance (GUIDED adjusts velocity on it) then sees the
    // virtual walls through kestrel's depth, as it would aboard. Needs
    // PRX1_TYPE 2 (nav-sim/sitl/kestrel_sitl.parm).
    void proximity(const float* distM, int n) override;
    // A FAULT ON ARDUPILOT'S SIDE (kestrel sitl --fault): gps-lost (SITL's GPS
    // switched off), gust (an 8 m/s wind with turbulence), companion-crash /
    // link-stall (nothing this companion sends reaches the FC).
    void fault(const std::string& kind, bool on);

    // THE WIND, AS A FORECAST GIVES IT: at 10 m, and by the square root of the
    // height below that. SITL's own default takes SIM_WIND_SPD as the wind at
    // 60 m, so "12 m/s" was 6.9 at 20 m and 2.2 at the dock (until 2026-12-25).
    // AND IT GUSTS. SITL's turbulence turns to a new direction every step of its
    // clock and averages out within a second: at SIM_WIND_TURB 1 the lean stood as
    // still as in a tunnel. Here the wind itself goes up and down by 18 % (sd) over
    // some 8 s and swings 10 deg over 15, by SIM_WIND_SPD and _DIR twice a second.
    void setWind(float mps, float fromDeg, float turb, unsigned seed = 1);
    bool fcEkf(float& velVar, float& posVar, uint16_t& flags) const;
    bool telemetry(double nowS, WorldState& s) override;
    long proximitySent() const { return proxSent_; }
    bool moduleWhileIdle() const override { return !p_.passenger && !p_.handsOff; }
    long proximityHeld() const { return proxHeld_; }
    // SITL's simulated clock (ATTITUDE time_boot_ms), -1 before it is known.
    double timeS() const override;
    // ArduPilot's HIGHRES_IMU, body FRD -> the camera's axes (it looks along
    // the nose: x right = body y, y down = body z, z forward = body x).
    // Requested only with SitlParams::imu.
    void takeImu(std::vector<sim::ImuRaw>& out) override;
    // CONTACT: motors off in the air, so the airframe falls as a real one
    // would after hitting a wall SITL cannot see.
    void crash();

    // LAND, and service the link until the FC is down and disarmed (or the
    // timeout). For the end of a run.
    void land(double timeoutS = 30.0);

    enum class Stage { LINK, GUIDED, ARM, TAKEOFF, FLYING, FAILED, PASSENGER };
    Stage stage() const { return stage_; }
    const char* stageName() const;
    const std::string& failure() const { return failure_; }
    MavlinkBackend& fc() { return fc_; }
    // --oa: a new leg on this world bearing (0 = N, cw). From the run loop,
    // when the mission commits one.
    void oaLeg(float bearingDeg) { oaPending_ = true; oaBearing_ = bearingDeg; }
    int oaTargets() const { return oaTargets_; }
    int oaReached() const { return oaReached_; }
    int oaStalled() const { return oaStalled_; }

private:
    void service();                         // tick the link, echo FC text
    void gusts();
    float windMps_ = 0, windFrom_ = 0;
    double gustT_ = -1, gustS_ = 0, gustD_ = 0;
    std::mt19937 gustRng_{1};
    void truthToPose(sim::CamPose& out) const;

    SitlParams p_;
    MavlinkBackend fc_;
    Stage stage_ = Stage::LINK;
    std::string failure_;
    double t0_ = 0, stageT_ = 0, lastAskS_ = -1e9;
    double simT0_ = -1.0;                  // SITL's clock when first seen
    long textSeen_ = 0;
    long visSent_ = 0, proxSent_ = 0, proxHeld_ = 0;
    ProxGroundHold prxHold_;
    double lastProxT_ = -1e9;
    // telemetry(): the Pi's estimator, and which of the two local positions
    // it uses without one; when each stamp was first seen, on SITL's clock.
    StateEstimator est_;
    LocalSource src_ = LocalSource::NONE;
    struct Heard { double stamp = -1.0, simT = 0.0; };
    Heard heardLocal_, heardBaro_, heardVio_;
    double lastTelT_ = -1.0;
    // --oa
    bool oaPending_ = false, oaActive_ = false;
    float oaBearing_ = 0, oaN_ = 0, oaE_ = 0, oaD_ = 0, oaBest_ = 1e9f;
    double oaBestT_ = 0, oaSentT_ = -1e9;
    int oaTargets_ = 0, oaReached_ = 0, oaStalled_ = 0;
    // Truth origin (the first fix) and where it lands in the world.
    bool originSet_ = false;
    double lat0_ = 0, lon0_ = 0;
    float alt0_ = 0;
    float spawnE_ = 0, spawnN_ = 0, floorZ_ = 0;
};

}  // namespace ksitl
