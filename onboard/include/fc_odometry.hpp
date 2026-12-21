#pragma once
// ---------------------------------------------------------------------------
// The FC's own local position -- or, failing that, visual odometry -- as the
// mission's DISPLACEMENT source, when -- and only when -- its source vouches for it.
//
// Why this exists: the Pi-side StateEstimator initialises from a GPS fix and
// nothing else, so GNSS-denied it never starts, estValid stays false, and the
// move-stop-sense mission hovers in SETTLE(no-est) for ever. Architecture C
// removed the position ESTIMATE; the mission still needs a DISPLACEMENT to fly
// a leg of a given length. With an optical-flow sensor (EK3_SRC1_VELXY=5) EKF3
// has one, and says so in EKF_STATUS_REPORT.
//
// READ, NEVER FED BACK: one filter. The retired design sent a Pi estimate into
// the FC as a fake GPS -- two filters in series; this is the opposite direction.
// ---------------------------------------------------------------------------

#include <cmath>

#include "control_types.hpp"
#include "world_model.hpp"

// MAVLink ESTIMATOR_STATUS_FLAGS used here.
constexpr unsigned kEkfPosHorizRel = 8u;     // relative horizontal position OK
constexpr unsigned kEkfConstPosMode = 128u;  // "constant position" = no source

// Fill the estimate fields from FC telemetry. Returns false -- and touches
// nothing -- unless the FC's local position is fresh (< maxAgeS), an EKF report
// has been seen, it claims a relative horizontal position, and it is NOT in
// constant-position mode (what EKF3 does when it has no horizontal source).
inline bool fcLocalEstimate(const FcTelemetry& t, double nowS, WorldState& s,
                            double maxAgeS = 0.5) {
    if (!t.localValid || !t.ekfValid) return false;
    if (nowS - t.localStampS > maxAgeS) return false;
    if (!(t.ekfFlags & kEkfPosHorizRel)) return false;
    if (t.ekfFlags & kEkfConstPosMode) return false;
    s.estValid = true;
    s.estPe = t.localE; s.estPn = t.localN; s.estPu = -t.localD;
    s.estVe = t.localVe; s.estVn = t.localVn;
    s.estSpeed = std::hypot(t.localVe, t.localVn);
    // EKF3 reports a normalised test ratio, not metres; the mission's maxEphM
    // gate is in metres. Publish a nominal flow-aided figure rather than
    // mislabel a ratio as a distance.
    s.estEphM = 0.5f;
    s.estGpsDenied = true;
    s.estFeedingFc = false;
    return true;
}

// VIO as the displacement source -- the THIRD choice, after the Pi's own
// estimate and the FC's flow-aided local position: those two are what the FC
// itself flies on, and the mission's legs should be measured in the same
// frame the aircraft holds position in. Without a flow sensor there is
// neither, and this is what is left. Needs a fresh, VALID frame: a coasting
// VIO is a guess, and the mission hovering on "no estimate" is the honest
// response to it.
inline bool vioLocalEstimate(double nowS, WorldState& s, double maxAgeS = 0.5) {
    if (!s.vioValid || nowS - s.vioStampS > maxAgeS) return false;
    s.estValid = true;
    s.estPe = s.vioPe; s.estPn = s.vioPn; s.estPu = s.vioPu;
    s.estVe = s.vioVe; s.estVn = s.vioVn;
    s.estSpeed = std::hypot(s.vioVe, s.vioVn);
    // No covariance comes out of DepthVio. Its drift is RELATIVE -- about 1 %
    // of distance in the sim, unmeasured in the air -- and the mission uses
    // the estimate for leg length, a local quantity. The same nominal figure
    // as the flow path, for the same reason: not a ratio or a guess mislabelled
    // as metres.
    s.estEphM = 0.5f;
    s.estGpsDenied = true;
    s.estFeedingFc = false;
    return true;
}

// WHICH OF THE TWO, when the Pi's own estimator is not running (it is not,
// unless the FC flies on GPS): the FC's local position, else the raw VIO.
// ONE FRAME PER FLIGHT. They have different origins and headings, and the
// mission's leg starts and a script's places are kept in whichever it was
// given: swapping when one goes stale for half a second would move them all.
// So the choice is free on the ground and kept from arming on; if the chosen
// one goes, there is no estimate, and the mission hovers.
enum class LocalSource { NONE, FC, VIO };
inline bool localEstimate(const FcTelemetry& t, bool haveTel, double nowS, WorldState& s,
                          LocalSource& src) {
    if (!s.vehArmed) src = LocalSource::NONE;
    if (src != LocalSource::VIO && haveTel && fcLocalEstimate(t, nowS, s)) {
        src = LocalSource::FC;
        return true;
    }
    if (src != LocalSource::FC && vioLocalEstimate(nowS, s)) {
        src = LocalSource::VIO;
        return true;
    }
    return false;
}

// VIO as the FC gets it (ODOMETRY via sendVisionOdometry): WorldState's
// vio* -> VisionOdom. VALID frames only -- a coasting pose is a guess, and an
// EKF fed guesses as measurements is the failure this avoids -- so false, and
// `v` untouched, when the VIO has nothing. Quality from the tracked count:
// ArduPilot's VISO_QUAL_MIN and the source-switching scripts act on it. ONE
// implementation: the aircraft (main.cpp) and `kestrel sitl` both send this.
inline bool visionOdomFromWorld(const WorldState& ps, VisionOdom& v) {
    if (!ps.vioValid) return false;
    v.e = ps.vioPe; v.n = ps.vioPn; v.u = ps.vioPu;
    v.ve = ps.vioVe; v.vn = ps.vioVn;
    v.rollDeg = ps.vehRollDeg; v.pitchDeg = ps.vehPitchDeg;
    v.yawDeg = ps.vioYawDeg;
    v.resets = ps.vioResets;
    v.stampS = ps.vioStampS;
    vioQualityFromTracked(ps.vioTracked, v);
    return true;
}
