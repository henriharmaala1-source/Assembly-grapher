#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "control_types.hpp"
#include "nav_map.hpp"
#include "position_health.hpp"
#include "world_model.hpp"

// Move-stop-sense autonomous cycle — the paradigm for a compute-limited drone:
// THINK WHILE STILL, then move a committed leg, then stop and think again.
//
//   SETTLE : command a HOVER and hold it until ground speed has died down and a
//            minimum think-time has passed. THE AIRCRAFT MUST ACTUALLY HOVER
//            here (see note) — this is the stable vantage the deliberative tier
//            (SLAM / map / plan) needs.
//   THINK  : read the plan the think tier produced (for now: the open-corridor
//            direction) and COMMIT a waypoint one step ahead, in the local ENU
//            frame. If nothing is open, drop back to SETTLE and keep thinking.
//   MOVE   : fly to the committed waypoint using the estimator's position +
//            heading; slow/stop and re-plan if the corridor ahead closes.
//   ARRIVE : within the arrival radius (or the leg timed out) -> back to SETTLE.
//
// NOTE ON HOVER: the ControlCmd for SETTLE is all-zero, which on the real FC
// means "hold current sticks". For it to truly hold POSITION (not just level
// attitude and drift), the FC must be in an altitude+position-hold-capable mode
// (iNAV NAV POSHOLD / ArduPilot LOITER). With that, zero override = stationary
// hover, which is exactly what THINK needs. The controller here does not fight
// the FC's hold; it just refrains from commanding motion during SETTLE/THINK.
class MissionController {
public:
    // SCAN — cornered: nothing ahead is open enough to move into, so rotate in
    // place (yaw only, no translation) to bring open space into the camera FoV,
    // then re-plan. A forward-facing narrow-FoV camera cannot see a lateral
    // escape around an obstacle wider than its FoV without first turning to look.
    //
    // STUCK — boxed in for real: the aircraft has made stuckSweeps navigation
    // attempts without escaping a small radius of where the trouble began. It
    // cannot self-recover in a static world (a deterministic controller re-derives
    // the same "no opening" forever), so it stops thrashing, holds a stationary
    // hover, raises STUCK on telemetry, and waits for the world/operator to change.
    enum class Phase { SETTLE, THINK, SCAN, MOVE, ARRIVE, STUCK };

    struct Params {
        float settleSec      = 1.5f;   // min hover time before committing a leg
        float settleSpeedMs  = 0.4f;   // "stopped" below this ground speed
        float stepM          = 4.0f;   // distance flown per leg before re-SLAM
        float moveTimeoutSec = 12.f;   // abort a leg that stalls
        float cruise         = 0.25f;  // forward pitch while moving
        float kpYaw          = 1.2f;   // heading error -> yaw
        // Cap on the yaw stick when TURNING ONTO a leg ([0,1]). 1 = none. A
        // visual tracker (VIO, SLAM) loses its features in a fast turn --
        // measured in test_voxel_nav's closed loop with ORB-SLAM3 -- and the
        // turn-in-place is where the mission turns fastest. main sets 0.4 when
        // VIO or SLAM is on (measured: half the lost frames) unless the config
        // chose a cap of its own.
        float maxYawStick    = 1.0f;
        float hFovDeg        = 60.f;   // camera h-FoV: corridor offset -> bearing
        float corridorStaleSec = 0.8f; // corridor older than this = blind (stop)
        // THE FC CANNOT HOLD POSITION: its EKF's velocity or horizontal
        // position test ratio over this, or no horizontal position at all
        // (EKF_STATUS flags POS_HORIZ_REL / ABS both clear) -- no legs, a
        // hover command, and ArduPilot's own EKF failsafe does the rest.
        // Measured in SITL (kestrel sitl --fault vio-lost): the VIO stopped
        // reaching the FC and the aircraft flew two more legs on a drifting
        // estimate before ArduPilot landed it, touching a wall on the way.
        float maxFcEkfVar    = 0.6f;
        // Nothing has reached the FC's EKF for this long (FcTelemetry::ekfStarvedS;
        // it reports twice a second): stand still. Healthy flights in SITL reached
        // 1.5 s; ArduPilot gives up at 8. 0: off.
        float maxStarvedS    = 2.5f;
        float maxEphM        = 3.0f;   // est 1σ above this = degraded (hover) —
                                       // estValid stays true while coasting
                                       // GPS-denied, so uncertainty is the gate
        float minOpenToMove  = 0.12f;  // openness needed to START a leg
        float minOpenToKeep  = 0.06f;  // openness needed to CONTINUE a leg
                                       // (hysteresis: start > keep, no chatter).
                                       // Low because obstacles are already
                                       // inflated by the vehicle+margin radius,
                                       // so skimming the inflated edge is safe.
        float scanYawRate    = 0.4f;   // yaw stick while scanning ([-1,1])
        float scanTimeoutSec = 9.f;    // give up scanning after ~a full rotation
        int   stuckSweeps    = 4;      // failed attempts within stuckEscapeM -> STUCK
        float stuckEscapeM   = 1.5f;   // net move (m) that counts as escaping a dead
                                       // spot and clears the stuck tally

        // P5b — local occupancy grid + wavefront planner. When enabled and a
        // route exists, the grid gives the GLOBAL direction (routing around
        // obstacles it has seen but the live FoV has forgotten); the live
        // corridor still governs speed and the stop reflex. Disabled → pure
        // reactive (the goal+corridor blend).
        bool           useMap = true;
        // Plan berth — the planner inflates obstacles by MORE than the live
        // safety margin so the routed path stands off the obstacle and the drone
        // flows around it at high openness instead of skimming the edge (which
        // crawls). Applied to map.robotR in enable().
        float          planBerthM = 3.5f;
        LocalMap::Params map;

        // D435i VOXEL PLAN (VoxelNavModule). When on, THINK and SCAN decide on
        // the voxel layer instead of the monocular corridor, and a leg is only
        // as long as the straight line the voxel map has CONFIRMED free on the
        // chosen bearing, less a stopping margin. Off by default: which planner
        // flies is a flight-test decision, and turning it on is one config key
        // (nav.use_voxel) or --voxel.
        //
        // WHY IT FITS THIS CYCLE AND NOTHING ELSE. The voxel module has no
        // position estimate, so its map is valid only while the aircraft is
        // not translating -- SETTLE, THINK and SCAN. That is exactly when this
        // cycle decides. MOVE then flies a leg that was certified before it
        // began, and the next SETTLE starts a new map from the new vantage.
        bool  useVoxel        = false;
        float voxStaleSec     = 0.8f;  // older than this = blind
        // A LEG is committed only on a result this fresh. The stale window
        // above decides when the camera is dead; this one decides what a
        // decision may be made on. Found by `kestrel sitl --fault camera-stop`
        // landing while the aircraft hovered: THINK committed a new leg on a
        // map 0.8 s old -- after the camera had died -- and flew it.
        float voxCommitSec    = 0.35f;
        int   voxMinFrames    = 6;     // the map needs several hits per cell
                                       // before a surface is OCCUPIED; acting
                                       // on one frame acts on a map that has
                                       // not yet had the chance to see anything
        // THE LEG ENDS STANDING, NOT AT CRUISE. The certificate covers the leg and
        // nothing past it, and a leg flown at cruise to its last metre ran on: 0.9
        // to 1.1 m at 1.0-1.2 m/s with the dock's gentle 1 m/s^2 (kestrel sitl
        // --tour, world 1: into a tree 0.9 m past the end). Over the last voxSlowM
        // the speed falls as a steady braking would; voxSlowMin of cruise is left,
        // so it arrives. 0: the old way.
        float voxSlowM       = 1.2f;
        float voxSlowMin     = 0.25f;
        float voxStopMarginM  = 0.5f;  // leg ends this short of confirmed-free
        float voxMinLegM      = 0.75f; // a shorter certified leg is not worth
                                       // flying -- turn to look instead
        // Measured stereo noise for the D435i's map (d435i_probe.py
        // sigma_d_px); sets the voxel map's honest range. Carried here only so
        // config can reach it -- main copies it into VoxelNavModule.
        float voxSubpixelPx   = 0.25f;
        // ARCHITECTURE B for the voxel layer (VoxelNavModule::persistMap): one
        // map kept across stops, placed by the displacement estimate -- only
        // meaningful with an ego-motion source (flow into EKF3). Measured in
        // test_voxel_nav: with position hold on the estimate, 0 collisions at
        // up to 10 % odometry drift; mapping during legs too (voxIntegrateMoving)
        // roughly doubled stereo coverage. Off by default: needs the sensor.
        bool  voxPersistMap   = false;
        bool  voxIntegrateMoving = false;
        // VISUAL ODOMETRY in the voxel layer (VoxelNavModule::Params::vio):
        // DepthVio on the D435i's dark IR frames, emitter strobing. Becomes the
        // displacement estimate when there is neither a Pi estimate nor FC
        // flow -- which is what makes voxPersistMap usable without a flow
        // sensor. Off by default: unflown.
        bool  voxVio          = false;
        // ...and FEED it to the FC's EKF3 as ExternalNav (VISION_POSITION_
        // ESTIMATE), so the FC can HOLD POSITION on it -- the hover-drift fix
        // that otherwise needs a flow sensor. Needs VISO_TYPE=1 and the EK3
        // source params; off by default.
        bool  voxVioToFc      = false;
        // The obstacle ring held as "no reading" until armed and this high
        // (prox_ground_hold.hpp): ArduPilot's proximity pre-arm check otherwise
        // refuses to arm on rough ground. Off: it costs that check.
        bool  prxGroundHold   = false;
        float prxHoldAltM     = 1.0f;
        // ORB-SLAM3 through the kestrel-orbslam bridge instead of DepthVio
        // (VoxelNavModule::Params::slam; onboard/orbslam/README.md). Its poses
        // go where DepthVio's do, so voxVioToFc feeds them to EKF3 the same way.
        bool        voxSlam          = false;
        std::string voxSlamSocket    = "/tmp/kestrel-slam.sock";
        bool        voxSlamInertial  = false;
        // The projector while tracking: "strobe" (default), "off", "on".
        std::string voxEmitter       = "strobe";
        // THE librealsense VERSION THIS AIRCRAFT WAS BROUGHT UP ON ("2.58.2";
        // empty = none recorded). The SDK does not support or test the Pi, so
        // the version that passed bring-up is the only one known to work on
        // it; any other loaded is warned about on every start.
        std::string realsensePin     = "";
        float voxAlignDeg     = 10.f;  // no forward pitch until the nose is
                                       // within this of the leg bearing: the
                                       // leg is certified on ITS line only
    };

    MissionController() = default;
    explicit MissionController(Params p) : p_(p) {}

    void  enable(bool on);
    bool  enabled() const { return enabled_; }
    Phase phase()   const { return phase_; }
    static const char* phaseName(Phase p);

    // One fly-loop tick. Reads the world state, advances the cycle, and returns
    // the control command for this tick (hover during SETTLE/THINK, move toward
    // the waypoint during MOVE). Also fills the mission fields in `s` for
    // telemetry/display via the caller.
    ControlCmd update(WorldState& s, float dt);

private:
    bool landing_ = false;      // GNSS lost in flight: LAND asked for, kept until disarmed
    double mapStampS_ = -1e9;   // the scan the grid last took, and the plan made of it
    float  mapGoal_ = 0.f, mapPlan_ = 0.f;
    bool   mapPlanOk_ = false;
    PositionHealth health_;     // can it say where it is (position_health.hpp)
    // Absolute heading (deg, 0=N) to steer this tick: the operator's goal bearing
    // blended with the vetted-open corridor. Used both to commit a leg target and
    // to RE-STEER live while moving (reactive avoidance, not a blind waypoint run).
    float desiredBearing_(const WorldState& s) const;
    // How far one leg may go: stepM, or less when whoever set the goal also
    // capped the leg (WorldState::missionLegCapM -- a SCRIPT goto, so the
    // aircraft stops ON its target instead of a step past it).
    float stepFor_(const WorldState& s) const {
        return s.missionLegCapM > 0.f ? std::min(p_.stepM, s.missionLegCapM) : p_.stepM;
    }
    // A certified leg is worth flying if it is at least voxMinLegM -- or if
    // it is as long as the cap someone set on purpose (a script's `move left
    // 0.5 m` is short because it was asked to be, not because the way is shut).
    // GOING SOMEWHERE, a leg that points more than 100 deg off the goal flies
    // AWAY from it. Taken only once a scan has looked for half its time and
    // found nothing better (awayOk_) -- otherwise the first certified leg in a
    // sweep that started the wrong way won, and a goto 3 m south-east ended
    // boxed in to the north-west.
    bool legTowardGoal_(const WorldState& s) const {
        const bool planned = s.missionLegOffDeg > 0.f;
        if (!s.missionGoalValid || (awayOk_ && !planned)) return true;
        float d = s.voxLegBearingDeg - s.missionGoalBearing;
        while (d > 180.f) d -= 360.f;
        while (d <= -180.f) d += 360.f;
        return std::fabs(d) <= (planned ? s.missionLegOffDeg : 100.f);
    }
    bool legWorthIt_(const WorldState& s, float len) const {
        if (len >= p_.voxMinLegM) return true;
        return s.missionLegCapM > 0.f && len > 0.2f && len >= s.missionLegCapM - 1e-3f;
    }
    void  commitWaypoint_(const WorldState& s);
    bool  tallyStuck_(float e, float n);   // net-displacement stuck detector

    void  updateMap_(WorldState& s);   // integrate the scan + (re)plan (P5b)

    // Voxel-layer versions of THINK / SCAN / MOVE (Params::useVoxel).
    void  thinkVoxel_(const WorldState& s);
    void  scanVoxel_(const WorldState& s, ControlCmd& c);
    void  moveVoxel_(const WorldState& s, ControlCmd& c);

    Params  p_;
    LocalMap map_;
    bool   enabled_ = false;
    Phase  phase_   = Phase::SETTLE;
    float  tPhase_  = 0.f;
    float  wpE_ = 0.f, wpN_ = 0.f;      // committed leg target (ENU, for display)
    float  legE_ = 0.f, legN_ = 0.f;    // leg start position (ENU) — leg length gate
    float  roundSign_ = 0.f;            // which way we're rounding an obstacle
                                        // (-1 left / +1 right / 0 none) — steers
                                        // the scan out of a concave dead-end
    float  scanDir_   = 0.f;            // sweep direction latched for the current
                                        // SCAN (0 = pick one on entry) — a whole-
                                        // episode commit so the nose sweeps instead
                                        // of jittering on a blocked plan bearing
    int    scanFails_ = 0;             // failed attempts near the current anchor
    float  stuckAnchorE_ = 0.f;        // where the current run of trouble began
    float  stuckAnchorN_ = 0.f;        // (ENU) — net-displacement stuck detector
    bool   haveAnchor_ = false;
    bool   haveWp_  = false;
    float  legBearing_ = 0.f;           // voxel leg: certified bearing (deg, 0=N)
    float  legLenM_    = 0.f;           // voxel leg: certified length (m)
    bool   awayOk_     = false;         // this scan may take a leg away from the goal
    float  legGlideDeg_ = 0.f;          // the leg's certified slope (0 = level)
    float  legAlt0_     = 0.f;          // height where it began
};
