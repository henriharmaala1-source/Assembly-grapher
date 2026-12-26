// Standalone checks for the ENU Kalman estimator: origin + ENU round-trip,
// the iNAV-style glitch gate, the forced re-acquire after persistent glitches,
// and uncertainty growth while coasting (the input to the F3 mission gate).
// Compiles against the real state_estimator.cpp — no hardware, CI-safe.

#include <cmath>
#include <cstdio>

#include "state_estimator.hpp"

static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++fails; } } while (0)

int main() {
    constexpr double kLat0 = 60.0, kLon0 = 25.0;
    constexpr double kR    = 6378137.0;                    // matches estimator
    constexpr double kD2R  = 3.14159265358979323846 / 180.0;
    const double mLat = 1.0 / (kR * kD2R);                 // deg per metre north
    const double mLon = mLat / std::cos(kLat0 * kD2R);     // deg per metre east

    { // origin on first 3-D fix, then track a 10 m eastward walk
        StateEstimator est;
        CHECK(!est.state().valid);
        est.updateGps(kLat0, kLon0, 100.f, 3, false, 0, 0, 0, 1.f, 1.5f);
        CHECK(est.hasOrigin());
        CHECK(est.state().valid);

        for (int i = 1; i <= 50; ++i) {                    // 5 s, 2 m/s east
            est.predict(0.1f);
            est.updateGps(kLat0, kLon0 + (i * 0.2) * mLon, 100.f, 3,
                          true, 0.f, 2.f, 0.f, 1.f, 1.5f);
        }
        const auto s = est.state();
        CHECK(std::fabs(s.pe - 10.f) < 1.0f);
        CHECK(std::fabs(s.pn) < 0.5f);
        CHECK(std::fabs(s.ve - 2.f) < 0.5f);
        CHECK(s.ephM < 1.5f);
        // Round-trip: reprojected geodetic ≈ the fix we fed
        CHECK(std::fabs(s.lon - (kLon0 + 10.0 * mLon)) < 2.0 * mLon);
    }

    { // glitch gate: a 30 m jump while GPS is continuous must be rejected
        StateEstimator est;
        est.updateGps(kLat0, kLon0, 100.f, 3, false, 0, 0, 0, 1.f, 1.5f);
        for (int i = 0; i < 20; ++i) {
            est.predict(0.1f);
            est.updateGps(kLat0, kLon0, 100.f, 3, true, 0, 0, 0, 1.f, 1.5f);
        }
        est.predict(0.1f);
        est.updateGps(kLat0, kLon0 + 30.0 * mLon, 100.f, 3, false, 0, 0, 0, 1.f, 1.5f);
        CHECK(std::fabs(est.state().pe) < 2.0f);           // did not follow the jump
    }

    { // re-acquire: 5 consecutive glitching fixes mean WE are wrong — snap
        StateEstimator est;
        est.updateGps(kLat0, kLon0, 100.f, 3, false, 0, 0, 0, 1.f, 1.5f);
        for (int i = 0; i < 20; ++i) {
            est.predict(0.05f);
            est.updateGps(kLat0, kLon0, 100.f, 3, true, 0, 0, 0, 1.f, 1.5f);
        }
        for (int i = 0; i < 5; ++i) {
            est.predict(0.05f);
            est.updateGps(kLat0, kLon0 + 30.0 * mLon, 100.f, 3, false, 0, 0, 0, 1.f, 1.5f);
        }
        CHECK(std::fabs(est.state().pe - 30.f) < 2.0f);    // snapped to the GPS
    }

    { // coasting: no measurements → gpsDenied + eph inflates past the F3 gate
        StateEstimator est;
        est.updateGps(kLat0, kLon0, 100.f, 3, false, 0, 0, 0, 1.f, 1.5f);
        for (int i = 0; i < 20; ++i) {
            est.predict(0.1f);
            est.updateGps(kLat0, kLon0, 100.f, 3, true, 0, 0, 0, 1.f, 1.5f);
        }
        const float eph0 = est.state().ephM;
        for (int i = 0; i < 100; ++i) est.predict(0.1f);   // 10 s blind
        const auto s = est.state();
        CHECK(s.gpsDenied);
        CHECK(s.ephM > eph0);
        CHECK(s.ephM > 3.0f);                              // crosses maxEphM in 10 s
    }

    { // THE FC'S GPS IS FUSED ONLY IF THE FC FLIES ON IT: a receiver fitted to
      // be logged (6: the VIO), or a source not read (-1), never starts the
      // estimator -- which would then hide the VIO's position for good.
        for (int src : {6, 0, -1, 3}) {
            StateEstimator est;
            FcTelemetry t;
            t.posSource = src; t.fixType = 3; t.lat = kLat0; t.lon = kLon0; t.altM = 100.f;
            for (int i = 0; i < 50; ++i) {
                est.predict(0.02f);
                t.lon = kLon0 + i * 0.1 * mLon; t.groundspeedMs = 5.f; t.groundCourseDeg = 90.f;
                fuseFcGps(est, t);
                est.updateBaro(100.f);
            }
            CHECK(est.state().valid == (src == 3));
            CHECK(est.hasOrigin() == (src == 3));
            if (src == 3) CHECK(std::fabs(est.state().ve - 5.f) < 0.5f);   // course 90 = east
        }
    }

    {   // ONE BAD FIX, seen on six ticks of the loop, moves nothing.
        StateEstimator est;
        FcTelemetry t;
        t.posSource = 3; t.fixType = 3; t.altM = 100.f; t.lat = 45.0; t.lon = 5.0;
        double worst = 0;
        for (int i = 0; i < 30 * 12; ++i) {                    // 30 Hz, fixes at 5 Hz
            const int fix = i / 6;
            t.gpsStampS = 100.0 + fix * 0.2;
            t.lat = 45.0 + (fix == 50 ? 15.0 / 111320.0 : 0.0);   // 15 m north, once
            est.predict(1.f / 30.f);
            fuseFcGps(est, t);
            if (i > 60) worst = std::max(worst, double(std::fabs(est.state().pn)));
        }
        std::printf("one bad fix of 15 m: the estimate moved %.2f m\n", worst);
        CHECK(worst < 1.0);
    }

    {   // GPS height above the SEA, the FC's above HOME: the same aircraft.
        StateEstimator est;
        FcTelemetry t;
        t.posSource = 3; t.fixType = 3; t.lat = 46.5; t.lon = 7.9;
        for (int i = 0; i < 300; ++i) {
            const float h = 0.02f * i;                          // climbing 6 m from a field 1500 m up
            t.altM = 1500.f + h; t.gpsStampS = 1.0 + i / 6;
            est.predict(1.f / 30.f);
            fuseFcGps(est, t);
            est.updateBaro(h);
        }
        CHECK(std::fabs(est.state().pu - 6.f) < 0.5f);
    }

    std::printf("test_estimator: %s (%d failures)\n", fails ? "FAIL" : "OK", fails);
    return fails ? 1 : 0;
}
