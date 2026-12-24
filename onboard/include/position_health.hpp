#pragma once
// ---------------------------------------------------------------------------
// CAN THIS AIRCRAFT SAY WHERE IT IS? One answer, for everything that moves it.
//
// These checks lived inside MissionController::update, so every script step
// that does not fly the mission cycle -- `nav direct`, `cruise`, `fly`,
// `steer`, `follow`, `hold` -- had none of them: ten seconds after losing GNSS
// with a failed EKF, `cruise` was still flying forward.
// ---------------------------------------------------------------------------

#include <cmath>
#include <deque>

#include "control_types.hpp"
#include "world_model.hpp"

// DOES THE FC STILL FOLLOW THE VIO IT FLIES ON? The Pi's VIO and the FC's
// position move together, a few decimetres apart, while the FC gets that VIO.
// When it stops reaching the FC they part -- and the FC says nothing: its
// variances stay at 0.01 and its flags good for some 8 s, while it "holds
// still" at up to 1.2 m/s over the ground (kestrel sitl --fault vio-lost: 5-6 m
// of it, one time in a few dozen into something). Only the Pi can see it.
// So: by how much the gap between the two has changed over the last `kFrames`
// VIO frames. Slow drift is in both and cancels.
struct VisionAgreement {
    static constexpr size_t kFrames = 45;
    float apartM = 0.f;               // now
    void update(const WorldState& s) {
        if (s.fcPosSource != kExternalNav || !s.estValid || !s.vioValid || s.vioResets != resets_) {
            gap_.clear(); apartM = 0.f;
            resets_ = s.vioResets;
            return;
        }
        if (s.vioStampS == stamp_) return;
        stamp_ = s.vioStampS;
        gap_.push_back({double(s.estPe) - s.vioPe, double(s.estPn) - s.vioPn});
        while (gap_.size() > kFrames) gap_.pop_front();
        apartM = float(std::hypot(gap_.back().e - gap_.front().e, gap_.back().n - gap_.front().n));
    }
private:
    static constexpr int kExternalNav = 6;        // EK3_SRC1_POSXY
    struct Gap { double e, n; };
    std::deque<Gap> gap_;
    double stamp_ = -1e9;
    int resets_ = 0;
};

struct PositionHealth {
    enum State {
        OK,
        GNSS_LOST,     // it flew on GNSS and the fix is gone: DOWN, not a hover
        FC_ADRIFT,     // it flies on the VIO and no longer follows it: DOWN too
        NO_ESTIMATE,
        FC_EKF,        // the flight controller's own estimator is failing
        DEGRADED,      // coasting: valid, and too uncertain to fly legs on
    };

    // Whether a GNSS fix has ever been flown on, kept by the caller for a flight.
    bool hadGnss = false;
    VisionAgreement vision;

    State check(const WorldState& s, float maxFcEkfVar, float maxEphM, float maxApartM = 0.f) {
        const bool onGnss = fcFliesOnGps(s.fcPosSource);
        hadGnss = hadGnss || (onGnss && s.vehFix >= 3);
        if (onGnss && hadGnss && s.vehFix < 3) return GNSS_LOST;
        vision.update(s);
        if (maxApartM > 0.f && vision.apartM > maxApartM) return FC_ADRIFT;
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
            case FC_ADRIFT:   return "the flight controller no longer follows the VIO";
            case NO_ESTIMATE: return "no position estimate";
            case FC_EKF:      return "the flight controller's estimator is failing";
            case DEGRADED:    return "position too uncertain";
        }
        return "";
    }
};
