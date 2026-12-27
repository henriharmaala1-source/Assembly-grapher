#pragma once
// ---------------------------------------------------------------------------
// FlightShow -- the AIRCRAFT'S OWN autonomy, flown in a simulated world.
//
// Not a model of it and not a copy: onboard's VoxelNavModule and
// MissionController, compiled from onboard/src into this binary, fed exactly
// what they get aboard --
//
//   depth    a simulated D435i (navcore's stereo failure model: holes,
//            speckle, range-dependent disparity noise), at a real D435i mode
//   attitude roll/pitch from the camera, heading from the "FC"
//   speed    ground speed, and the altitude the FC holds
//
// and NO POSITION to map with, which is architecture C as it flies: the module
// maps only while the aircraft is still, one fresh map per stop, and the
// mission moves in certified straight legs between stops (move-stop-sense).
// The mission's leg-length gate gets the true position, as it does in
// test_voxel_nav's closed loop -- UNLESS A REAL AUTOPILOT FLIES (`kestrel
// sitl`): then the mission and the script steer by what the aircraft itself
// would have, its FC's telemetry and estimate (Plant::telemetry). They used to
// get the truth there too, so a "no GPS" flight found its way on a position it
// did not have.
//
// What is simulated is only what cannot run here: the world, the camera's
// pixels, and the airframe -- yaw rate = stick x 90 deg/s, forward speed
// lagging the pitch stick with tau 0.35 s, altitude held. That plant and the
// wiring are test_voxel_nav's, so a flight seen here is a flight that test
// would score. Collisions are counted against the TRUE world (clearance under
// the airframe's 0.3 m radius), never against the map.
//
// Everything a viewer sees is drawn FROM this object by flight_view.cpp; none
// of it feeds back. The showcase can be as pretty as it likes without being
// able to change a single decision.
// ---------------------------------------------------------------------------

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "depth_camera.hpp"
#include "frame_source.hpp"
#include "voxel_map.hpp"
#include "voxel_world.hpp"

#include "fc_odometry.hpp"  // onboard: visionOdomFromWorld
#include "mission.hpp"      // onboard
#include "mission_program.hpp"  // onboard
#include "script_mode.hpp"  // onboard
#include "voxel_nav.hpp"    // onboard
#include "world_model.hpp"  // onboard

namespace kshow {

// THE AIRFRAME: what turns a ControlCmd into motion. Without one (the
// default) FlightShow flies its own kinematic plant -- test_voxel_nav's, below.
// `kestrel sitl` puts ArduPilot here (sitl_plant.hpp): the same commands go to
// a real flight stack over MAVLink and the true pose comes back from its
// simulator, so the camera is rendered from where ArduPilot's physics put the
// aircraft. Everything above the plant -- the module, the mission, the script,
// the collision count -- is the one implementation either way.
class Plant {
public:
    virtual ~Plant() = default;
    virtual const char* name() const = 0;
    // Once, with the spawn pose in the world frame and the floor under it.
    virtual void start(const sim::CamPose& spawn, float floorZ) = 0;
    // Before each tick. False: not flyable yet (taking off) -- the autonomy
    // does not run this tick; `truth` may still move.
    virtual bool ready(sim::CamPose& truth) = 0;
    // One tick of `c`: the true pose and forward speed afterwards.
    virtual void step(const ControlCmd& c, float dt, sim::CamPose& truth, float& speed) = 0;
    // The script handed the flight to the FC (LAND / RTL).
    virtual void handOff(WorldState::FcRequest r) = 0;
    // A fresh VIO pose, as the aircraft would send it to its FC (FlightParams
    // vio). The kinematic plant has no estimator to feed.
    virtual void vision(const VisionOdom& v) { (void)v; }
    // The module's 72-bearing obstacle distances (OBSTACLE_DISTANCE aboard,
    // ArduPilot's own avoidance consumes them). Nothing to feed by default.
    virtual void proximity(const float* distM, int n) { (void)distM; (void)n; }
    // The plant's clock, seconds: the time stamped on IR frames for a SLAM.
    // SITL's is SIMULATED time; the kinematic plant has none (-1: tick time).
    virtual double timeS() const { return -1.0; }
    // IMU samples since the last call, in the CAMERA's axes (x right, y down,
    // z forward -- librealsense's, which the SLAM bridge's extrinsics assume)
    // and on timeS()'s clock, for a stereo-inertial SLAM. None by default.
    virtual void takeImu(std::vector<sim::ImuRaw>& out) { out.clear(); }
    // WHAT THE AIRCRAFT KNOWS OF ITSELF: its FC's telemetry and its own
    // position estimate, put into the world model as main.cpp does -- the
    // estimate in the WORLD's frame (it starts at the spawn, which is where the
    // FC's origin is), and as wrong as it really is. False, and `s` untouched:
    // this plant has no estimator, and FlightShow gives it the truth.
    virtual bool telemetry(double nowS, WorldState& s) { (void)nowS; (void)s; return false; }
    // Whether the aircraft's module (the depth camera, the map, the VIO) runs
    // while the plant is not flyable -- aboard it does, for the FC's pre-arm
    // proximity and a GNSS-denied FC's position. A plant whose flight is the
    // FC's own (kestrel sitl --gcs-mission, --revisit) says no: nothing of it
    // is sent, and it is most of the cost of a tick.
    virtual bool moduleWhileIdle() const { return true; }
};

// WORLD "place" (kestrel sitl --place DIR) is built from a map folder by
// place_world.cpp, which brings the map stack with it; kestrel registers it
// here, and a program that does not (a test) cannot fly a place.
using PlaceBuilder = std::shared_ptr<sim::VoxelWorld> (*)(const std::string& dir, sim::WorldSpawn* spawn,
                                                         std::string& why);
void setPlaceBuilder(PlaceBuilder b);

struct FlightParams {
    std::string world = "gallery";   // gallery | hall | town | woodland | region | place
    std::string placeDir;            // world "place": the map folder it is built from (place_world.hpp)
    unsigned    seed  = 101;
    // 848x480, the mode the aircraft flies (main.cpp --voxel-width/height).
    // The map derives its honest marking range from THIS camera
    // (fineMapParams), so resolution is not cosmetic: at 424x240 the leg
    // certificate tops out near 1.9 m and the same 60 s covers ~35 % less
    // ground. Measured: 120 s of flight in 81 s on a desktop core, so the
    // real configuration costs the showcase nothing.
    int   camW = 848, camH = 480;
    float altM = 1.5f;               // above the floor, as test_voxel_nav flies
    // THE LAYOUT: room pitch drawn from [pitchMinM, pitchMaxM] per seed
    // (< 0: the world's own, below), and the fraction of room edges with no
    // doorway (< 0: the world's own).
    //
    // GALLERY FLIES 10-12 m ROOMS, hall 12-16. Measured, the aircraft's stack,
    // 150 s, seeds 201-204, 848x480 (flight_show_check FLIGHT_PITCH):
    //   gallery 12-16  net 12.6 m  cells 72.0      10-12  net 18.6  cells 84.8
    //   hall    12-16  net 13.2 m  cells 69.5      10-12  net  5.9  cells 74.5
    // 0 collisions in all 40 runs of the sweep, clearance 0.51 m or more. At
    // four seeds a side these are weak differences, not findings; the gallery
    // change is the one that held in both columns, hall's did not.
    float pitchMinM = -1.f, pitchMaxM = -1.f;
    float wallFrac = -1.f;
    bool  stereo = true;             // false: perfect depth (a control)
    // A COMPILED MISSION to fly instead of AUTONOMY's wandering: the
    // aircraft's own SCRIPT mode (script_mode.hpp) on the same stack. GO is
    // pressed at the first tick. `kestrel mission sim`.
    std::shared_ptr<const kms::Program> script;
    // Null: the kinematic plant. Otherwise this flies (`kestrel sitl`).
    std::shared_ptr<Plant> plant;
    // VIO: navcore's DepthVio on the simulated LEFT IR image, inside the
    // module as aboard (VoxelNavModule::Params::vio), run on EVERY tick, and
    // its valid poses handed to the plant as ODOMETRY would be -- including
    // on the ground: a GNSS-denied FC will not take GUIDED or arm until it
    // has a position, and that position is this. Emitter off (no dots to
    // track as zero motion).
    bool vio = false;
    // ORB-SLAM3 instead (VoxelNavModule::Params::slam): the simulated stereo
    // IR PAIR goes to a running kestrel-orbslam over `slamSocket`, its poses
    // come back as vio*, and everything above -- the ODOMETRY to the plant
    // included -- is unchanged. Start onboard/orbslam's bridge first.
    bool slam = false;
    std::string slamSocket = "/tmp/kestrel-slam.sock";
    // ...stereo-INERTIAL, on the plant's IMU (SITL: ArduPilot's HIGHRES_IMU).
    bool slamInertial = false;
    // A DOCK at the spawn (`kestrel sitl --dock`): a box whose walls stand
    // dockWallM high round an opening 2 * dockHalfM across, its floor -- the
    // landing pad -- flush with the ground. The aircraft takes off from it and
    // comes back to it; the walls are real voxels, so the forward camera, the
    // map and the collision check all see them.
    bool  dock = false;
    float dockHalfM = 0.8f, dockWallM = 0.5f;
    // ONE MAP for the whole flight, integrated during legs too
    // (VoxelNavModule::Params::persistMap / integrateMoving), instead of a new
    // map at every stop: what a patrol flown in straight legs needs, and what
    // the dock sortie's video shows.
    bool  persistMap = false;
};

struct FlightStats {
    float timeS = 0, travelM = 0, netM = 0, minClearM = 1e9f;
    // The closest approach: where, how high over the floor, and -- in a world
    // with materials -- what it was to (a sim::Material; -1 none).
    float minClearE = 0, minClearN = 0, minClearUp = 0;
    int   minClearMaterial = -1;
    int   cells = 0, legs = 0, stops = 0, collisions = 0;
    bool  stuck = false;
};

// One straight leg as the mission committed it.
struct Leg {
    float e0 = 0, n0 = 0, bearingDeg = 0, lengthM = 0;
};

class FlightShow {
public:
    explicit FlightShow(const FlightParams& p);
    ~FlightShow();

    // One 0.05 s tick: telemetry in, the module (when the mission is at a
    // vantage, and occasionally otherwise), the mission, the airframe.
    void tick();
    static constexpr float kDt = 0.05f;

    const FlightParams&   params() const { return p_; }
    const sim::VoxelWorld& world() const { return *world_; }
    // Shared, so a picture of this flight can outlive it (the tour moves on).
    std::shared_ptr<const sim::VoxelWorld> worldPtr() const { return world_; }
    // The TRUE world, writable: for things that move in it (kvid::Intruder).
    // Every sensor renders from this one object, so all of them see the change.
    sim::VoxelWorld& worldMut() { return *world_; }
    const sim::CamPose&   truth()  const { return truth_; }  // the airframe
    float                 speed()  const { return v_; }
    float                 floorZ() const { return floorZ_; }
    WorldState            state()  const { return wm_.snapshot(); }
    std::string           phase()  const { return phase_; }
    const FlightStats&    stats()  const { return stats_; }
    const std::vector<cv::Point3f>& trail() const { return trail_; }
    const std::vector<Leg>& legs() const { return legs_; }
    float spawnE() const { return spawnE_; }
    float spawnN() const { return spawnN_; }

    // FAULTS, for `kestrel sitl --fault` (the suite in nav-sim/sitl/ci_faults.sh):
    // the camera stops delivering frames (1), or keeps delivering the SAME
    // depth frame (2) -- a stalled driver; 0 is healthy. And the VIO's poses
    // stop reaching the flight controller.
    void cameraFault(int mode);
    // The forward depth camera's ring now (obstacleDistanceFromFrame), for a flight
    // the FC flies itself (a passenger: tick() runs no module). False: no frame.
    bool aheadRing(std::vector<float>& ring);
    void visionMuted(bool on) { visionMuted_ = on; }

    // The module and what it is working from. The map is in the VANTAGE
    // frame (origin where the aircraft stood when the stop began, altitude
    // 0 at the camera); vantage() says where that was in the world.
    const VoxelNavModule& module() const { return *mod_; }
    const sim::CamPose&   vantage() const { return vantage_; }
    const sim::DepthCamera& camera() const;
    // The depth frame the module was last given, and the true pose it was
    // taken from. Empty until the first frame.
    // THE DISPLAY LADDER (persistMap only): two coarser maps fed the same
    // depth frames at the same pose as the aircraft's own -- 0.5 m and 1 m
    // cells, each marking only out to its OWN honest range (fineMapParams:
    // ~6.5 m and ~9 m on the D435i), scrolling with the aircraft over 120 m.
    // For the pictures only; nothing flies on them. The aircraft's fine map
    // marks to ~3.5 m, and a route kept 2 m clear of everything puts almost
    // nothing inside that: its voxel pane was the far tier and little else.
    int                     displayRungs() const { return disp_[0] ? 2 : 0; }
    const sim::VoxelMap&    displayRung(int i) const { return *disp_[i]; }
    long                    displayFrames() const { return dispCount_; }
    const cv::Mat&        lastDepth() const;
    const sim::CamPose&   lastDepthPose() const;
    long                  depthFrames() const;   // frames the module has taken

    // The script flying, if one is (null otherwise), and whether it has
    // ended: finished, stopped, or handed LAND/RTL to the flight controller
    // (which the sim takes as the end of the flight).
    const ScriptMode* script() const { return script_.get(); }
    bool scriptEnded() const { return scriptEnded_; }

    // Distance from (x,y,z) to the nearest solid voxel of the TRUE world,
    // up to `upTo`.
    float clearance(float x, float y, float z, float upTo) const;

private:
    class Source;

    FlightParams p_;
    std::shared_ptr<sim::VoxelWorld> world_;
    float floorZ_ = 0.f, spawnE_ = 0.f, spawnN_ = 0.f;
    sim::CamPose truth_;
    Source* src_ = nullptr;                // owned by mod_
    bool visionMuted_ = false;
    std::unique_ptr<VoxelNavModule> mod_;
    std::unique_ptr<MissionController> mission_;
    std::unique_ptr<ScriptMode> script_;
    bool scriptEnded_ = false;
    WorldModel wm_;
    float v_ = 0.f, vr_ = 0.f;     // forward, and to the right
    int   ticks_ = 0, lastResets_ = -1;
    std::string phase_;
    bool  inContact_ = false;
    double lastVisionS_ = -1e9;            // vioStampS last handed to the plant
    double lastProxS_ = -1e9;              // ...and voxProxStampS
    void  telemetry();
    void  feedVision();
    void score(bool counted, bool ground, float dt);
    bool  scoredSet_ = false;              // where score() last had it
    sim::CamPose scoredAt_;
    sim::CamPose vantage_;
    std::unique_ptr<sim::VoxelMap> disp_[2];
    long dispCount_ = -1, dispSeen_ = -1;
    FlightStats stats_;
    std::vector<char> visited_;
    std::vector<cv::Point3f> trail_;
    bool missionHandedOff_ = false;    // the mission asked the FC for LAND / RTL
    std::vector<Leg> legs_;
};

}  // namespace kshow
