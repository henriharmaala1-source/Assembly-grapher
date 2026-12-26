#pragma once
// ---------------------------------------------------------------------------
// SCRIPT -- the control mode that flies a compiled mission (mission_program.hpp).
//
// It interprets a program the compiler already checked; it never sees text.
// Each tick it runs instructions until one takes time (a goto, a hold, a
// search), and returns that one's command. It invents no flying of its own:
//
//   goto / over / orbit / survey / explore / approach
//            the move-stop-sense MissionController, the same one AUTONOMY
//            runs, with a GOAL (WorldState::missionGoalBearing +
//            missionGoalValid) and a leg cap so it stops on the target. Every
//            leg is still certified by whichever planner the aircraft has --
//            voxel map, corridor, occupancy grid -- exactly as in AUTONOMY.
//   run MODE for T
//            any other registered mode (FOLLOW_ROAD, AUTONOMY, ...), driven
//            for T seconds -- the manager's safety layers wrap it as usual.
//   land / rtl
//            the flight controller's own LAND / RTL (WorldState::fcRequest).
//   turn / search / face / climb / hold
//            in place: yaw, a climb, a hover.
//
// It STOPS -- hovers and says why on scriptStatus -- rather than guess: a
// failure with no `else` (a goto that timed out, an object it could not
// range), the fence, the mission timeout, or a lost position estimate for too
// long. The ModeManager's failsafe (low battery, operator abort -> RTH) sits
// above all of it, unchanged.
//
// Nothing happens before GO (WorldState::missionGo), like AUTONOMY: select
// SCRIPT, check the status line, then GO. GO off pauses it in a hover.
// ---------------------------------------------------------------------------

#include <array>
#include <bitset>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "control_mode.hpp"
#include "mission.hpp"
#include "mission_program.hpp"
#include "local_route.hpp"
#include "near_guard.hpp"
#include "pid.hpp"

class ScriptMode : public IControlMode {
public:
    struct Params {
        MissionController::Params mission;   // the cycle every goto flies
        // THE DETECTION CAMERA, for turning a box into a bearing and, with no
        // measured range, a ground-plane range: its horizontal FoV and its
        // pitch on the airframe (negative = looking down).
        float detHfovDeg   = 60.f;
        float detTiltDeg   = 0.f;
        float detStaleSec  = 1.0f;     // a detection older than this is not "seen"
        float maxRangeM    = 60.f;     // a ground-plane range beyond this is a guess
        float yawKp        = 1.2f;     // heading error -> yaw stick, per 90 deg
        float maxYaw       = 0.5f;     // yaw stick cap for turns, faces, searches
        float searchYaw    = 0.3f;
        float climbThrottle = 0.4f;
        float noPositionMaxS = 20.f;   // stop if the estimate is gone this long mid-goto
        // `nav direct`: forward stick at full speed, eased off over the last
        // few metres so it stops near the target rather than through it.
        float directPitch  = 0.35f;
        float directSlowM  = 4.f;
        // ...and its ONE check: a DEPTH BRAKE on the live proximity scan
        // (WorldState::voxProx, valid while moving). Anything inside the
        // corridor the aircraft is about to sweep -- directHalfWidthM either
        // side of the track, nearer than directBrakeM along it, and no farther
        // than directStopM past where it is going -- stops it
        // where it is; it goes on once that corridor has been clear for
        // directClearS. A stale scan brakes nothing (there is nothing to go
        // on), as the ModeManager's reflex does.
        float directBrakeM     = 4.f;
        float directHalfWidthM = 0.8f;
        float directStopM      = 1.2f;   // the corridor's end: this far past the place it is going to
        float directClearS     = 1.0f;
        LocalRoute::Params route; // the small remembered map a way round is looked for on
        NearGuard::Params guard;   // keep off a wall beside it (only with useVoxel)
        float directProxStaleS = 0.5f;
        // THE WAY ROUND. A brake alone stands behind a tree for ever: all four
        // no-GPS tours ended so (nav-sim/docs/dock.md), a metre's sidestep from
        // an open way. Held for roundAfterS (a person or a car gets that long to
        // pass), a DIRECT goto is flown by the certified cycle instead -- the
        // voxel map, which finds a way past -- until it is a little way off and
        // the straight line is seen clear.
        // BOXED IN, it goes back along ITS OWN TRACK to the last place from which
        // it SAW ANOTHER WAY and has not taken it, and takes that; boxed in
        // again, to the one before -- as one walks a maze. Each point of the
        // track (a metre apart) keeps how far was seen open in each direction
        // from there and which directions have been tried, so nothing is tried
        // twice and it knows when nothing is left. The track it came back along is
        // a dead end from then on: touched again, it turns to the next way at once
        // instead of flying it to the end. With no such place known it goes back
        // backM, then farther, and looks round.
        // That needs no map of the world and no SLAM: over the last tens of
        // metres the estimate is good to decimetres, and where it has just flown
        // is known to be open.
        bool  wayRound    = true;
        float roundAfterS = 8.f;
        // A POINT ON THE WAY IS PASSED, NOT TOUCHED. With another goto after it, one
        // that something stands in the way of counts as reached this near: on a
        // VIO 3 m off, the point itself is in the tree (world 1's tour: 1.1 m from
        // it, and 5 minutes of looking for a way to it).
        float passNearM   = 2.5f;
        float roundOffM   = 0.8f;      // this far from where it stood, before the straight line is tried
        float backM       = 5.f;
        int   backTries   = 8;
        int   blindTries  = 3;         // ...of those, with no other way remembered
        float backSideDeg = 50.f;      // the first leg after such a one: this far to one side, then the other
        float branchM     = 3.5f;      // a way: seen open this far, as wide as the brake's corridor
        float newGroundM  = 2.2f;      // ...and ending this far from anywhere it has been
        float boxedS      = 30.f;      // looking this long, and no nearer the place: boxed in
        float backHalfWidthM = 0.35f;  // going back the brake looks this wide (the airframe): it has just flown there
        float roundMaxS   = 420.f;     // a goto's own clock stands still for at most this long
        float creepAfterS   = 0.8f;    // nothing certified only for want of seeing: this long, then on the brake...
        float creepMaxM     = 3.f;     // ...this far at a time
        float routeOffDeg   = 50.f;    // on a way the small map found: no leg farther off it than this
        float refusedAfterS = 0.6f;    // looking the way the small map says and no leg certified: another way
        float backStuckS  = 45.f;      // giving up: this long at one point of the track, on to the next
        int   backSkips   = 12;        // ...and after so many, hovering where it is
        float trailStepM  = 1.f;       // the track: a point a metre, the last trailMax of them
        int   trailMax    = 500;
        int   lookBack    = 80;        // of those, how far back another way is looked for
        // GIVING UP IS NOT LANDING, and not hovering in the wood it gave up in
        // either: a script that ends in failure flies back along its own track --
        // the one way known to be open -- to where it began, and hovers there.
        // What it cannot do: without a position (it holds, and waits for one).
        bool  giveUpHome  = true;
        float newRadiusM   = 3.f;      // `new`: farther than this from anything visited
        // A path's anchor follows each new measurement of its object by this
        // fraction per tick it is in view (a smoothed re-grounding, not a jump).
        float anchorGain   = 0.15f;
        // OBJECT MEMORY: how long a watched object's last measured position is
        // trusted once it is out of view (it goes under the camera as the
        // aircraft flies over it).
        float memoryS      = 30.f;
        // STEER: metres per second for a full forward stick (the airframe's
        // own number; the sim's is 4), and the roll stick per degree of aim
        // error when strafing.
        float mpsPerStick  = 4.f;
        // FOLLOWING THE TARGET POINT: PD loops (pid.hpp), errors in
        // fractions of 90 deg for angles and metres for range, outputs in
        // stick. Defaults; a script's `gains AXIS kp .. ki .. kd ..` changes
        // them from that point on.
        //   yaw     aim point's horizontal angle -> yaw stick
        //   strafe  the same angle -> roll stick (steer/follow ... strafe)
        //   dive    the aim point's angle below centre -> throttle (dive)
        //   range   follow's range error -> forward m/s (on top of the
        //           object's own speed, fed forward)
        PidGains yawPid    {1.2f, 0.f, 0.15f, 0.3f, 0.1f, 0.5f};
        PidGains strafePid {1.8f, 0.f, 0.20f, 0.3f, 0.1f, 0.5f};
        PidGains divePid   {7.2f, 0.f, 0.60f, 0.3f, 0.1f, 0.6f};
        PidGains rangePid  {0.8f, 0.f, 0.30f, 1.0f, 0.2f, 15.f};
        //   track   metres off the line through the object -> roll stick
        //           (pass over): holds the ground track against a crosswind;
        //           the one loop with I on by default -- a steady wind is a
        //           steady error P and D alone leave behind
        PidGains trackPid  {0.35f, 0.12f, 0.45f, 0.45f, 0.2f, 0.7f};
        // HEIGHT. Never commanded below minAltM (only `land` goes lower --
        // the forward camera cannot see what is under the aircraft); a
        // certified glide no steeper than maxGlideDeg; vertical stick per
        // metre of height error, capped at maxVert.
        float minAltM      = 1.0f;
        float maxGlideDeg  = 25.f;
        // NEVER STRAIGHT UP WHERE IT HAS NOT BEEN. Nothing on the aircraft looks up:
        // a sweep on the level sees 29 degrees up, and proves nothing about what is
        // overhead -- a bridge. So with the voxel map a climb is a RAMP: legs no
        // steeper than rampDeg, inside the camera's view, each confirmed free along
        // its slope before it is flown, on a circle of rampRadiusM round where the
        // climb began; then level, back over that place. Under a deck every slope
        // that would meet it is refused, and it comes out past the edge or not at
        // all. Straight up only in a column of its own track, or for rampFromM.
        bool  rampClimb    = true;
        bool  openSky      = false;    // the script said `open sky`: straight up, on its author's word
        float rampDeg      = 22.f;
        float rampRadiusM  = 5.f;
        float rampFromM    = 0.6f;
        float rampTightM   = 2.5f;     // ...and in a small clearing
        float rampShiftM   = 10.f;     // boxed in there: from this far off, up to four ways
        float rampBoxedS   = 13.f;     // no leg found in a whole turn of looking: boxed in
        float rampSPerM    = 30.f;     // the climb's clock is stretched by this for each metre
        float altKp        = 0.8f;
        float maxVert      = 0.6f;
        // THE CROSSHAIR LAW: vertical metres per second at full stick (the
        // airframe's own; ArduPilot PILOT_SPEED_UP/DN), for turning the
        // ray's climb into a stick.
        float vertMpsPerStick = 1.5f;
    };
    using ModeLookup = std::function<IControlMode*(const std::string&)>;

    ScriptMode();
    explicit ScriptMode(Params p, ModeLookup lookup = {});

    // Load a compiled program (the Pi: from a .kmb). Refuses a program that
    // names a mode this aircraft does not have, so the gap shows on the
    // ground, not at the `run` line.
    bool load(const kms::Program& prog, std::string* err);
    bool loadFile(const std::string& kmbPath, std::string* err);
    bool loaded() const { return loaded_; }
    const kms::Program& program() const { return prog_; }

    const char* name() const override { return "SCRIPT"; }
    bool isMotion() const override { return true; }
    // Its legs are the MissionController's, which keeps its own standoff; a
    // delegated mode decides for itself.
    bool ownsObstacleAvoidance() const override {
        return delegate_ ? delegate_->ownsObstacleAvoidance() : true;
    }
    // The delegate's own while one runs: FOLLOW_ROAD needs its road looked at.
    Behavior heatBehavior() const override {
        return delegate_ ? delegate_->heatBehavior() : Behavior::NAVIGATE;
    }
    void onEnter(WorldState& s) override;
    void onExit(WorldState& s) override;
    ControlCmd update(WorldState& s, const ControlCtx& ctx) override;

    // For tests and the sim.
    bool finished() const { return finished_; }
    // Where a watched object is remembered to be (world e/n, its top's
    // height), if it has been measured within Params::memoryS.
    bool memory(const std::string& label, double& e, double& n, double& u) const;
    // WHERE IT IS STEERING, for drawing: the aim point it used this tick, in
    // pixels from the image centre (+ right, + down), when a step had one.
    bool aimPoint(double& px, double& py) const {
        if (!aimValid_) return false;
        px = aimPx_; py = aimPy_;
        return true;
    }
    bool failed() const { return failed_; }
    int  pc() const { return pc_; }
    // The current state's name, or "" outside the state machine.
    std::string stateName() const {
        return state_ >= 0 ? prog_.strings[size_t(prog_.states[size_t(state_)].name)] : std::string();
    }
    const std::string& status() const { return status_; }
    // Where a target is now, if it can be said (the sim draws them).
    bool targetPos(int i, double& e, double& n) const;

private:
    // u: HEIGHT above the ground (the vehAltM frame) -- for a place marked
    // from the camera, the top of the object; for `here`, where it was flown.
    struct Place { bool set = false; double e = 0, n = 0, refYaw = 0, u = 0; };

    void reset_();
    void start_(const WorldState& s);
    bool resolve_(int i, Place& out) const;
    bool cond_(int c, const WorldState& s) const;
    ControlCmd hover_() const { ControlCmd c; c.valid = true; return c; }
    void finish_(WorldState& s, bool failed, const std::string& why);
    void next_(int pc);
    void endOp_(WorldState& s);
    // The best fresh detection of `label`, its bearing off the nose (deg, +
    // right) and, if it can be had, its horizontal distance.
    // The tracker's box is preferred when it is locked on `label` (every
    // frame, cheap); the detector's otherwise.
    // onlyNew: skip objects whose ground position is within newRadiusM of a
    // place already marked for this label (`new`).
    bool seen_(const WorldState& s, const std::string& label, const ControlCtx& ctx,
               float* offDeg, float* distM, float* fill, bool onlyNew = false,
               cv::Rect* boxOut = nullptr, float* losM = nullptr) const;
    bool tracking_(const WorldState& s, const std::string& label) const;
    // Metres tall, or -1; *assumed says the compiler filled it in.
    float sizeOf_(const std::string& label, bool* assumed = nullptr) const;

    // RANGE THROUGH THE TRACKER. A detection gives an absolute range (depth,
    // or its known height over its box height); the tracker's box is square
    // and its own, so its SIZE means nothing absolute -- but its CHANGE does:
    // range = range0 * size0 / size. Anchored whenever a fresh detection lands
    // on the tracked box, so tracker scale drift is reset each time YOLO runs.
    struct TrackRef { bool valid = false; double losM = 0; float size0 = 0; };
    mutable TrackRef tref_;
    ControlCtx ctx_;          // the last tick's frame size, for conditions
    float yawTo_(float errDeg) const;
    // One tick of a mission-cycle leg toward `bearing` capped at `capM`
    // (capM <= 0, goal off: explore).
    // `endM` > 0: the leg ENDS there (a goto's place), so DIRECT's brake looks
    // no farther; a leg cap that is not a destination leaves it at 0.
    ControlCmd fly_(WorldState& s, float dt, bool goal, float bearing, float capM, float endM = 0.f);
    float corridorAt_(const WorldState& s, float bearing, float endM, float halfWidthM) const;
    // Turn onto `bearing` first, if it is outside what the camera can certify
    // -- but only BETWEEN legs (op start, or the cycle settling after one),
    // never mid-leg and never while the cycle is looking round (THINK/SCAN):
    // fighting its scan reset it every few seconds and flew nothing.
    bool faceFirst_(const WorldState& s, float bearing, ControlCmd& c);

    Params p_;
    Params p0_;               // as configured: `param` changes p_, a new run restores it
    // stamp: the measurement it was last updated from, so one detection is one update.
    struct Memory { std::string label; bool valid = false; double e = 0, n = 0, u = 0, t = -1e9, stamp = -1e9; };
    std::vector<Memory> mem_;   // one per watched label
    ModeLookup lookup_;
    kms::Program prog_;
    bool loaded_ = false;
    MissionController mission_;
    bool missionOn_ = false;
    IControlMode* delegate_ = nullptr;

    bool started_ = false, finished_ = false, failed_ = false;
    int pc_ = 0, savedPc_ = -1;
    int state_ = -1;          // current state, -1 = none (top level)
    double trackReqT_ = -1;   // when this TRACK asked for a lock
    bool inHandler_ = false;
    std::vector<bool> fired_;
    std::vector<double> regs_;
    std::vector<Place> places_;
    struct Visited { std::string label; double e, n; };
    std::vector<Visited> visited_;   // every object a `seen` marked, for `new`
    // THE ACTIVE PATH ANCHOR: which place, and what object re-grounds it.
    int anchorT_ = -1;
    std::string anchorLabel_;
    // Where the anchor's object is now (e/n), measured from the camera: for
    // re-grounding, and for a path's first point.
    bool measureObject_(const WorldState& s, const std::string& label, const ControlCtx& ctx,
                        double& e, double& n, double& bearing, double* topU = nullptr) const;
    // Height of a box's top edge above the ground, `distM` away.
    double topHeight_(const WorldState& s, const ControlCtx& ctx, const cv::Rect& box,
                      double distM) const;
    // Vertical stick toward a height, the floor applied.
    float vertTo_(const WorldState& s, double heightM) const;
    // THE CROSSHAIR LAW, shared by `fly crosshair` and `steer ... aim up`:
    // a point in the image at (px, py) pixels from the centre (+ right,
    // + down) and a throttle 0..1 -> fly along the 3D ray through it.
    ControlCmd crosshair_(const WorldState& s, const ControlCtx& ctx, double px, double py,
                          float throttle);
    // The PD loops onto the target point (angles in degrees).
    float aimYaw_(float errDeg, float dt)    { return pidYaw_.step(errDeg / 90.f, -errDeg / 90.f, dt, gYaw_); }
    float aimStrafe_(float errDeg, float dt) { return pidStrafe_.step(errDeg / 90.f, -errDeg / 90.f, dt, gStrafe_); }
    float aimVert_(float upDeg, float dt)    { return pidVert_.step(upDeg / 90.f, -upDeg / 90.f, dt, gVert_); }
    Pid pidYaw_, pidStrafe_, pidVert_, pidRange_, pidTrack_;
    bool aimValid_ = false;
    double aimPx_ = 0, aimPy_ = 0;
    PidGains gYaw_, gStrafe_, gVert_, gRange_, gTrack_;   // the gains in force now
    double t_ = 0;           // mission seconds since GO (paused time excluded)
    double opT_ = 0;         // seconds in the current instruction
    double opAux_ = 0;       // per-op scratch (a turn's goal heading, last-seen time)
    double rampClockS_ = 0;           // a ramp's extra seconds
    double opAux2_ = 0;      // ...and a second (last time a range was had)
    double lastRange_ = -1, rangeRate_ = 0;   // FOLLOW: the object's own closing speed
    double lastE_ = 0, lastN_ = 0;
    bool opBegun_ = false;
    bool facing_ = false;     // turning onto a goal, until within 5 deg
    bool direct_ = false;     // `nav direct`: no certified legs
    bool braked_ = false;     // `nav direct`'s depth brake is holding it
    double brakeClearT_ = 0;  // ...and how long the corridor has been clear
    float brakeAtM_ = -1.f;   // nearest return in the corridor, this tick (-1 none)
    // The way round (Params::wayRound).
    enum class Way { DIRECT, ROUND, BACK };
    Way way_ = Way::DIRECT;
    double heldT_ = 0;            // held by the brake, without a break
    double roundT_ = 0;           // ...and spent on ways round, in this goto
    double stoodE_ = 0, stoodN_ = 0;     // where it was held
    double backLeft_ = 0;         // metres of track still to go back along
    int backs_ = 0;               // times it has
    double nearest_ = 0, nearestT_ = 0;  // the nearest it has been to the place on this way round, and when
    bool  backCert_ = false;      // held on the way back too: certified legs to the next point of the track
    bool  taking_ = false;        // a way remembered (or a side) is being taken, on takeBrg_
    float takeBrg_ = 0.f, takeM_ = 0.f;
    int   blind_ = 0;             // times it went back with no way remembered
    int   branches_ = 0;          // ...and to one that was
    static constexpr int kDirs = 72;             // 5 degrees each, clockwise from north
    struct TrailPt {
        double e, n;
        float  u;                                // the height it was at
        std::array<float, kDirs> seen;           // metres to the nearest return; < 0 never seen
        std::bitset<kDirs> tried;
    };
    // A CLIMB THE CAMERA CHECKS (Params::rampClimb). One tick toward wantU.
    enum class Ramp { FLYING, DONE, BLOCKED, NOT_NEEDED };
    Ramp ramp_(WorldState& s, float dt, double wantU, ControlCmd& c);
    bool beenUp_(const WorldState& s, double u) const;      // its own track, within 1 m of here, at that height
    bool rampOn_ = false, rampBack_ = false;
    double rampE_ = 0, rampN_ = 0, rampU_ = 0, rampT_ = 0, rampBackT_ = 0;
    float rampSide_ = 1.f;
    double rampCe_ = 0, rampCn_ = 0, rampR_ = 0, rampBase_ = 0;      // the circle being flown
    int   rampWay_ = 0;
    int   rampTry_ = 0;           // what has been tried where it was boxed in
    bool  rampShift_ = false;     // on the way to another centre
    double rampPe_ = 0, rampPn_ = 0, rampPt_ = 0;    // where it last got anywhere, and when
    struct DeadPt { double e, n; };
    std::deque<DeadPt> dead_;
    bool inDeadEnd_(const WorldState& s) const;
    // One tick back along the track, `backLeft_` metres of it. True: there.
    bool backAlong_(WorldState& s, float dt, ControlCmd& c);
    bool retreat_ = false;        // the script has failed: on the way back to where it began
    std::string gaveUp_;          // ...and why
    void giveUp_(WorldState& s, const std::string& why);
    static void markTried_(TrailPt& p, double brgDeg);
    // The way nearest `goalBrg` seen open from p and not tried; false: none.
    bool branchAt_(const TrailPt& p, float goalBrg, float& brg, float& openM) const;
    std::deque<TrailPt> trail_;
    void track_(const WorldState& s);
    // A DIRECT goto's tick. False: boxed in, and nothing left to try.
    bool openAhead_(const WorldState& s, float brg, float m, float& way) const;
    bool goAround_(WorldState& s, float dt, float bearing, float dist, ControlCmd& c);
    double noPosT_ = 0;
    ControlCmd step_(WorldState& s, const ControlCtx& ctx);
    int            retreatSkips_ = 0;
    float          creepM_ = 0.f, creepBrg_ = 0.f;
    double         creepE_ = 0, creepN_ = 0, creepT_ = 0, openT_ = 0;
    LocalRoute     route_;    // the walls it remembers, and the way through them
    double         onE_ = 1e9, onN_ = 1e9, refusedT_ = 0;
    NearGuard      near_;     // off what is right beside it, seen or remembered (near_guard.hpp)
    PositionHealth health_;   // the same checks MissionController runs (position_health.hpp)
    double anchorStamp_ = -1e9;   // the measurement the anchor last moved on
    // THE STEP A HANDLER INTERRUPTED, as it stood, for `resume`: started
    // again from nothing, `up 5 m` climbed its 5 m twice.
    struct Saved { double opT = 0, aux = 0, aux2 = 0; bool begun = false; } savedOp_;
    double objectStamp_(const WorldState& s, const std::string& label) const {
        return tracking_(s, label) ? s.targetStampS : s.detStampS;
    }
    // Does this step move the aircraft with no MissionController in the way?
    bool uncheckedMotion_(const kms::Instr& in) const;
    std::string status_;
};
