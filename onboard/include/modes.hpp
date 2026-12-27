#pragma once

#include "control_mode.hpp"
#include "mission.hpp"
#include "script_mode.hpp"

// The standard control modes for the demonstrator. Each is a small, independent
// IControlMode — a template for writing your own: implement update() (+ a couple
// of trivial overrides) and register it with ModeManager::add(). See
// register_standard_modes() at the bottom.

// FLY — pure pilot passthrough; the OS never overrides control.
class FlyMode : public IControlMode {
public:
    const char* name() const override { return "FLY"; }
    ControlCmd  update(WorldState&, const ControlCtx&) override { return {}; }
};

// ASSIST — the pilot flies; the OS's only intervention is the obstacle reflex
// (handled by the manager), so this mode itself releases control.
class AssistMode : public IControlMode {
public:
    const char* name() const override { return "ASSIST"; }
    bool        isMotion() const override { return true; }   // let the reflex help
    ControlCmd  update(WorldState&, const ControlCtx&) override { return {}; }
};

// LOCK_ON — designate + track a subject (SENSING only; the tracker runs in
// perception). The airframe is the pilot's; this mode adds no motion.
class LockOnMode : public IControlMode {
public:
    const char* name() const override { return "LOCK_ON"; }
    Behavior    heatBehavior() const override { return Behavior::TRACK; }
    ControlCmd  update(WorldState&, const ControlCtx&) override { return {}; }
};

// HOLD — position hold / hover.
class HoldMode : public IControlMode {
public:
    const char* name() const override { return "HOLD"; }
    Behavior    heatBehavior() const override { return Behavior::HOLD; }
    ControlCmd  update(WorldState& s, const ControlCtx& c) override {
        return c.controller->compute(s, Behavior::HOLD, c.frameW, c.frameH);
    }
};

// FOLLOW_ROAD — steer along the detected road/line centreline.
class RoadFollowMode : public IControlMode {
public:
    const char* name() const override { return "FOLLOW_ROAD"; }
    bool        isMotion() const override { return true; }
    Behavior    heatBehavior() const override { return Behavior::ROAD_FOLLOW; }
    ControlCmd  update(WorldState& s, const ControlCtx& c) override {
        // Nobody has looked for the road lately (the camera is gone, or this
        // mode was only just entered): hover, never steer by an old picture.
        if (s.tickMonoS - s.roadStampS > 1.0)
            return c.controller->compute(s, Behavior::HOLD, c.frameW, c.frameH);
        return c.controller->compute(s, Behavior::ROAD_FOLLOW, c.frameW, c.frameH);
    }
};

// WAYPOINT — iNAV flies the GPS route; the OS supervises. It releases control
// (so iNAV commands the airframe) but is a motion mode, so the obstacle reflex
// still pre-empts it to HOLD. Detection runs independently in the deliberator.
class WaypointMode : public IControlMode {
public:
    const char* name() const override { return "WAYPOINT"; }
    bool        isMotion() const override { return true; }
    Behavior    heatBehavior() const override { return Behavior::NAVIGATE; }
    ControlCmd  update(WorldState&, const ControlCtx&) override { return {}; }
};

// AUTONOMY — the move-stop-sense cycle. Owns its MissionController; enabling and
// disabling it is tied to entering/leaving the mode.
class AutonomyMode : public IControlMode {
public:
    explicit AutonomyMode(MissionController::Params p = {}) : mission_(p) {}
    const char* name() const override { return "AUTONOMY"; }
    bool        isMotion() const override { return true; }
    bool        ownsObstacleAvoidance() const override { return true; }  // stop/scan/round
    Behavior    heatBehavior() const override { return Behavior::NAVIGATE; }
    void onEnter(WorldState& s) override {
        mission_.enable(true);
        s.missionGoalBearing = s.vehYawDeg;   // default: straight ahead
        s.missionGo = false;                  // armed, waiting for GO
    }
    void onExit(WorldState& s) override { mission_.enable(false); s.missionGo = false; }
    ControlCmd  update(WorldState& s, const ControlCtx& c) override {
        return mission_.update(s, c.dt);
    }
private:
    MissionController mission_;
};

// SHADOW — advisory autonomy. The OPERATOR flies (this mode releases control,
// like FLY); underneath, the full AUTONOMY cycle runs in dry-run and publishes
// what it WOULD command into the world model for the HUD to draw. Zero-risk
// in-flight validation of the autonomy before ever trusting it live. Not a
// motion mode (it commands nothing), so no obstacle reflex applies to it.
class ShadowMode : public IControlMode {
public:
    explicit ShadowMode(MissionController::Params p = {}) : mission_(p) {}
    const char* name() const override { return "SHADOW"; }
    Behavior    heatBehavior() const override { return Behavior::NAVIGATE; }
    void onEnter(WorldState& s) override {
        mission_.enable(true);
        s.missionGoalBearing = s.vehYawDeg;   // same operator inputs as AUTONOMY
        s.missionGo = false;
        s.shadowActive = true;
    }
    void onExit(WorldState& s) override {
        mission_.enable(false);
        s.missionGo = false; s.missionActive = false; s.shadowActive = false;
    }
    ControlCmd update(WorldState& s, const ControlCtx& c) override {
        const WorldState::FcRequest asked = s.fcRequest;
        s.shadowCmd    = mission_.update(s, c.dt);   // compute what we WOULD do…
        s.fcRequest    = asked;                      // (a LAND it would ask for included)
        s.shadowActive = true;
        return {};                                   // …but never take control
    }
private:
    MissionController mission_;
};

// FOLLOW_SUBJECT — standoff-follow a tracked subject. Control not built yet
// (standoff-keeping only); releases for now so it's a safe placeholder.
class FollowSubjectMode : public IControlMode {
public:
    const char* name() const override { return "FOLLOW_SUBJECT"; }
    Behavior    heatBehavior() const override { return Behavior::TRACK; }
    ControlCmd  update(WorldState&, const ControlCtx&) override { return {}; }
};

// Register the standard demonstrator set. The FIRST added (FLY) is the default.
// missionParams tunes the AUTONOMY cycle (from the config file; defaults if none).
inline void register_standard_modes(ModeManager& mgr,
                                    const MissionController::Params& missionParams = {},
                                    ScriptMode::Params scriptParams = ScriptMode::Params()) {
    mgr.add(std::make_unique<FlyMode>());
    mgr.add(std::make_unique<AssistMode>());
    mgr.add(std::make_unique<LockOnMode>());
    mgr.add(std::make_unique<HoldMode>());
    mgr.add(std::make_unique<RoadFollowMode>());
    mgr.add(std::make_unique<WaypointMode>());
    mgr.add(std::make_unique<AutonomyMode>(missionParams));
    mgr.add(std::make_unique<ShadowMode>(missionParams));
    mgr.add(std::make_unique<FollowSubjectMode>());
    // SCRIPT: a compiled mission (.kmb). Its `run MODE for T` drives the
    // modes above, looked up by name in this manager.
    scriptParams.mission = missionParams;
    mgr.add(std::make_unique<ScriptMode>(
        scriptParams, [&mgr](const std::string& n) { return mgr.find(n); }));
}
