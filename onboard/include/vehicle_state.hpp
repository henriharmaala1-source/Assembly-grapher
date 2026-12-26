#pragma once
// ---------------------------------------------------------------------------
// FC TELEMETRY -> WORLD MODEL, and THE FLY LOOP'S ORDER TO THE FC. The two
// seams main.cpp used to spell out in place, where no test could reach them:
// the tests filled WorldState by hand, and so did not notice that the
// aircraft's own mapping gave scripts the height above SEA LEVEL.
// ---------------------------------------------------------------------------

#include "control_types.hpp"
#include "fc_link.hpp"
#include "state_estimator.hpp"
#include "world_model.hpp"

inline void vehicleFromTelemetry(const FcTelemetry& t, double nowS, WorldState& s) {
    s.vehArmed = t.armed; s.vehBattery = t.battPct; s.vehBattV = t.battV;
    // HEIGHT ABOVE HOME (MAVLink relative_alt, MSP's estimated altitude), what
    // `climb 12 m`, the 1 m floor and the ground-plane ranges all mean. t.altM
    // is above mean sea level: at a field 300 m up, "climb 12 m" descended
    // into the ground.
    s.vehAltM = t.baroAltM;
    s.vehAltAgeS = float(nowS - t.baroStampS);
    s.vehRollDeg = t.rollDeg; s.vehPitchDeg = t.pitchDeg;
    s.vehYawDeg = t.yawDeg; s.vehLat = t.lat; s.vehLon = t.lon;
    s.vehSats = t.sats; s.vehFix = t.fixType; s.fcPosSource = t.posSource;
    s.vehGroundspeed = t.groundspeedMs; s.vehLink = t.linkUp;
    s.fcEkfStarvedS = t.ekfStarvedS;
    s.fcEkfValid = t.ekfValid; s.fcEkfVelVar = t.ekfVelVar;
    s.fcEkfPosVar = t.ekfPosHorizVar; s.fcEkfFlags = t.ekfFlags;
    s.vehMode = "FC";
}

// The Pi's own estimate, likewise: main.cpp and the simulator both.
inline void estimateToWorld(const StateEstimator::State& es, bool feeding, WorldState& s) {
    s.estValid = es.valid;
    s.estPe = es.pe; s.estPn = es.pn; s.estPu = es.pu;
    s.estVe = es.ve; s.estVn = es.vn; s.estVu = es.vu;
    s.estSpeed = es.speedMs; s.estEphM = es.ephM;
    s.estGpsDenied = es.gpsDenied; s.estFeedingFc = feeding;
}

// What this tick asks of the FC: a return, a landing, or the command -- live
// only when control is allowed AND the mode is commanding (FLY and SHADOW
// release, and then nothing is sent). True if something live went out.
inline bool orderFc(FcLink& link, const ControlCmd& cmd, bool rth, bool land, bool allowControl) {
    if (!link.haveFc()) return false;
    if (rth)       link.commandRth(allowControl);
    else if (land) link.commandLand(allowControl);
    else           link.command(cmd, allowControl && cmd.valid);
    return allowControl && link.linkUp() && (rth || land || cmd.valid);
}
