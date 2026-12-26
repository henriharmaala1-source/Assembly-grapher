#pragma once
// ---------------------------------------------------------------------------
// CAN THIS AIRCRAFT SAY WHERE IT IS? One answer, for everything that moves it.
//
// These checks lived inside MissionController::update, so every script step
// that does not fly the mission cycle -- `nav direct`, `cruise`, `fly`,
// `steer`, `follow`, `hold` -- had none of them: ten seconds after losing GNSS
// with a failed EKF, `cruise` was still flying forward.
// ---------------------------------------------------------------------------

#include "control_types.hpp"
#include "world_model.hpp"

struct PositionHealth {
    enum State {
        OK,
        GNSS_LOST,     // it flew on GNSS and the fix is gone: DOWN, not a hover
        NO_ESTIMATE,
        FC_STARVED,    // the FC is being given nothing: stop while it still knows where it is
        FC_EKF,        // the flight controller's own estimator is failing
        DEGRADED,      // coasting: valid, and too uncertain to fly legs on
    };

    // Whether a GNSS fix has ever been flown on, kept by the caller for a flight.
    bool hadGnss = false;

    State check(const WorldState& s, float maxFcEkfVar, float maxEphM, float maxStarvedS = 0.f) {
        const bool onGnss = fcFliesOnGps(s.fcPosSource);
        hadGnss = hadGnss || (onGnss && s.vehFix >= 3);
        if (onGnss && hadGnss && s.vehFix < 3) return GNSS_LOST;
        if (!s.estValid) return NO_ESTIMATE;
        // STOP, NOT LAND: on its inertia the FC is good to decimetres for some
        // seconds. Standing still when they run out, it comes down (ArduPilot's
        // failsafe, the last resort) without the 1 m/s it used to slide into
        // things with; and if the VIO comes back first, it just flies on.
        if (maxStarvedS > 0.f && s.vehArmed && !fcFliesOnGps(s.fcPosSource) && s.fcEkfValid &&
            s.fcEkfStarvedS > maxStarvedS)
            return FC_STARVED;
        if (s.fcEkfValid && (s.fcEkfVelVar > maxFcEkfVar || s.fcEkfPosVar > maxFcEkfVar ||
                             (s.fcEkfFlags & (8 | 16)) == 0))
            return FC_EKF;
        if (s.estEphM > maxEphM) return DEGRADED;
        return OK;
    }

    static const char* words(State st) {
        switch (st) {
            case OK:          return "";
            case GNSS_LOST:   return "GNSS lost";
            case NO_ESTIMATE: return "no position estimate";
            case FC_STARVED:  return "nothing reaches the flight controller's estimator";
            case FC_EKF:      return "the flight controller's estimator is failing";
            case DEGRADED:    return "position too uncertain";
        }
        return "";
    }
};

// NO POSITION BECAUSE THE CAMERA HAS NOTHING TO HOLD ON TO: LOOK ELSEWHERE.
// A metre from a bare wall the front VIO fell from 77 corners to 1, and the
// aircraft stood there facing it, as told, until ArduPilot's EKF gave up 8 s
// later and landed it (kestrel sitl --vio, 1 flight in 4). Turning on the spot
// needs no position and moves nothing; what is behind it was good enough a moment
// ago. The yaw stick to hover with: 0 unless the VIO is what is missing.
inline float lookAwayYaw(const WorldState& s, PositionHealth::State st, float stick) {
    const bool noPosition = st == PositionHealth::FC_STARVED || st == PositionHealth::NO_ESTIMATE;
    const bool visionFlown = s.fcPosSource == 6;                    // EK3_SRC1_POSXY: ExternalNav
    return noPosition && visionFlown && s.vehArmed && !s.vioValid ? stick : 0.f;
}
