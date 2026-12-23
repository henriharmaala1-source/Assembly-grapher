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
        FC_EKF,        // the flight controller's own estimator is failing
        DEGRADED,      // coasting: valid, and too uncertain to fly legs on
    };

    // Whether a GNSS fix has ever been flown on, kept by the caller for a flight.
    bool hadGnss = false;

    State check(const WorldState& s, float maxFcEkfVar, float maxEphM) {
        const bool onGnss = fcFliesOnGps(s.fcPosSource);
        hadGnss = hadGnss || (onGnss && s.vehFix >= 3);
        if (onGnss && hadGnss && s.vehFix < 3) return GNSS_LOST;
        if (!s.estValid) return NO_ESTIMATE;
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
            case FC_EKF:      return "the flight controller's estimator is failing";
            case DEGRADED:    return "position too uncertain";
        }
        return "";
    }
};
