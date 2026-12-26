#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>

// Shared control/telemetry value types — used by the controller, the world
// model, and (P-FC) the flight-controller backends. Kept dependency-free so
// neither the perception layer nor the FC layer has to include the other.

// Normalised control command. All axes in [-1, 1].
// A backend maps these to RC microseconds (MSP) or attitude/velocity setpoints
// (MAVLink). valid=false means "do not override" — the pilot keeps control.
struct ControlCmd {
    float roll     = 0.f;   // + = right
    float pitch    = 0.f;   // + = forward / nose-down translate
    float yaw      = 0.f;   // + = clockwise (turn right)
    // VERTICAL, around hover-hold: 0 = hold altitude (the FC's ALT_HOLD /
    // LOITER), +1 = full climb, -1 = full DESCENT. In those modes a stick
    // below mid IS a commanded descent rate on ArduPilot and iNAV alike. It
    // used to stop at 0, so nothing above the FC could ever bring the
    // aircraft down except LAND.
    float throttle = 0.f;
    bool  valid    = false;
};

// A visual-odometry pose for the FC's estimator (IFlightController::
// sendVisionOdometry). LOCAL ENU metres from where VIO started, velocity in
// the same frame, heading clockwise from North. roll/pitch are the BODY's --
// VIO's own are the camera's, mount tilt included.
struct VisionOdom {
    float e = 0.f, n = 0.f, u = 0.f;
    float ve = 0.f, vn = 0.f, vu = 0.f;
    float rollDeg = 0.f, pitchDeg = 0.f, yawDeg = 0.f;
    // Re-anchors of the VIO/SLAM frame. NOT forwarded as-is: the MAVLink
    // backend makes the pose continuous across them itself (VioFrameAligner),
    // because ArduPilot reads a reset_counter change as "snap to this pose".
    int   resets = 0;
    // HOW MUCH TO TRUST IT. quality 1..100 (100 best), 0 unknown -- ArduPilot's
    // ODOMETRY convention; a lost frame is not sent at all. posSigmaM: 1-sigma
    // position error, NaN = unknown (the FC then uses VISO_POS_M_NSE).
    int   quality = 0;
    float posSigmaM = std::numeric_limits<float>::quiet_NaN();
    double stampS = -1.0;        // monoNowS of the frame it describes
};

// VIO health -> quality and sigma, from the tracked-feature count: below
// `minTracked` the VIO calls the frame lost; `goodTracked` and up is full
// marks. Deliberately simple and monotone -- it only has to rank frames, and
// the FC floors sigma at VISO_POS_M_NSE anyway.
inline void vioQualityFromTracked(int tracked, VisionOdom& v, int minTracked = 20,
                                  int goodTracked = 120) {
    const float f = float(tracked - minTracked) / float(std::max(1, goodTracked - minTracked));
    const float c = f < 0.f ? 0.f : (f > 1.f ? 1.f : f);
    v.quality   = 1 + int(c * 99.f + 0.5f);
    v.posSigmaM = 0.05f + 0.45f * (1.f - c);   // 5 cm well-tracked, 0.5 m barely
}

// Telemetry read back from the flight controller.
// Does the FC NAVIGATE on GPS? (FcTelemetry::posSource, EK3_SRC1_POSXY.) ONE
// rule for everything that would act on a GPS: a receiver fitted only to be
// LOGGED must steer nothing. UNKNOWN IS NOT GPS: with the parameter unread, a
// VIO aircraft must not start following its logger, and a GPS aircraft loses
// nothing -- the mission falls back to the FC's own position (fc_odometry.hpp)
// and the FC's EKF failsafe still lands it.
inline bool fcFliesOnGps(int posSource) { return posSource == 3; }

struct FcTelemetry {
    bool   armed        = false;
    float  battV        = 0.f;     // volts
    float  battPct      = 1.f;     // [0,1]
    float  rollDeg      = 0.f;
    float  pitchDeg     = 0.f;
    float  yawDeg       = 0.f;     // heading, 0 = North
    double lat          = 0.0;
    double lon          = 0.0;
    float  altM         = 0.f;     // altitude above MEAN SEA LEVEL, m (GPS datum)
    float  baroAltM     = 0.f;     // height above HOME, m (relative_alt / MSP_ALTITUDE)
    double baroStampS   = -1e9;    // steady seconds when baroAltM was last heard
    int    sats         = 0;
    int    fixType      = 0;       // 0 none, 2 = 2D, 3 = 3D
    double gpsStampS    = -1.0;    // steady seconds when lat/lon were last heard; -1 = not told
    // WHAT THE FC NAVIGATES ON, horizontally: ArduPilot's EK3_SRC1_POSXY
    // (3 GPS, 6 ExternalNav = our VIO, 0 none), -1 not read. iNAV flies on
    // GPS and its backend says 3. A GPS fitted only to be LOGGED is not 3.
    int    posSource    = -1;
    float  groundspeedMs = 0.f;
    float  groundCourseDeg = 0.f;  // GPS course over ground, deg (0 = North)
    uint16_t rc[18]{};             // current RC channel values, µs (from MSP_RC)
    int    rcCount      = 0;       // number of valid channels in rc[]
    // ATTITUDE RATES, from MSG_ATTITUDE. Free with the angles and worth having:
    // a large rate with a small angle is the signature of a disturbance rather
    // than a commanded manoeuvre.
    float  rollRateDps  = 0.f, pitchRateDps = 0.f, yawRateDps = 0.f;
    bool   attFresh     = false;  // an ATTITUDE frame has been decoded within the last 2 s

    // THE FC'S OWN OPINION OF ITSELF, from EKF_STATUS_REPORT.
    //
    // Every safety mechanism in this project assumes the MAP might be wrong and
    // none assumes the SYSTEM might be. This is a free, independent second
    // opinion from a different estimator, and it should gate the speed budget:
    // an EKF that does not trust its own velocity is not one to fly fast on.
    bool   ekfValid     = false;  // a report has been seen
    // HOW LONG THE EKF HAS BEEN GIVEN NOTHING. Its velocity and position test
    // ratios are worked out when a measurement is fused, and keep their last
    // value to the bit when none is. While they move it is being fed; both
    // standing still is the one sign that the VIO's poses no longer arrive -- the
    // values themselves stay excellent and the flags good for 8 s more, until
    // ArduPilot's failsafe lands it with no position at all. Seconds, on the FC's
    // clock; 0 with every report that brings new ones.
    float  ekfStarvedS  = 0.f;
    float  ekfVelVar    = 0.f;    // >1.0 is ArduPilot's own "unhealthy" line
    float  ekfPosHorizVar = 0.f, ekfPosVertVar = 0.f, ekfCompassVar = 0.f;
    uint16_t ekfFlags   = 0;
    // LOCAL_POSITION_NED: the FC's OWN estimate, local NED metres. Only as good
    // as EKF3's horizontal source -- with an optical-flow sensor it is a
    // drift-bounded-per-leg ODOMETRY, with nothing it is dead reckoning and
    // EKF_STATUS will not set POS_HORIZ_REL. Read, never fed back: one filter.
    bool   localValid   = false;
    float  localN = 0.f, localE = 0.f, localD = 0.f;
    int    missionSeq = -1, missionTotal = 0;     // MISSION_CURRENT: the item AUTO is on, of how many (0: not told)
    float  localVn = 0.f, localVe = 0.f;
    double localStampS  = -1e9;    // monoNowS-compatible steady seconds
    // THE RANGEFINDER LOOKING DOWN (DISTANCE_SENSOR, orientation 25), along its beam.
    // rangeOk: this reading was a return, inside what the sensor can do.
    bool   rangeOk = false;
    float  rangeM  = 0.f, rangeMaxM = 0.f;
    double rangeStampS = -1e9;
    bool   linkUp       = false;   // FC serial link alive
};

// A synthetic GPS fix produced by the Pi-side estimator and injected into iNAV
// as MSP2_SENSOR_GPS (gps_provider = MSP). This is how a Pi running SLAM gives
// the FC a position when there is no real GPS — iNAV's nav uses it like a real
// fix, subject to its glitch radius (2.5 m), accel limit (10 m/s²), 1.5 s
// timeout and 3D-fix/accuracy gating, so the values must be smooth and honest.
struct ExtGps {
    double lat      = 0.0;   // deg
    double lon      = 0.0;   // deg
    float  altMslM  = 0.f;   // m (MSL-ish; FC cares about deltas, not datum)
    float  velN     = 0.f;   // m/s, North
    float  velE     = 0.f;   // m/s, East
    float  velD     = 0.f;   // m/s, Down
    float  ephM     = 1.0f;  // horizontal 1σ accuracy, m
    float  epvM     = 1.5f;  // vertical 1σ accuracy, m
    float  hdop     = 1.0f;  // dilution of precision
    float  yawDeg   = -1.f;  // course/heading, deg; <0 = unknown
    int    fixType  = 3;     // 3 = 3D (iNAV needs ≥3 to use it)
    int    sats     = 12;    // synthetic sat count (report healthy)
};
