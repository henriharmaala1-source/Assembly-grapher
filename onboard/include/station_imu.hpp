#pragma once
// ---------------------------------------------------------------------------
// WHAT THE FC'S IMU TELLS A STATION TRIP: the attitude each picture was taken at
// (navcore/own_attitude.hpp, not the FC's own: read there why), and the acceleration over
// the ground. HIGHRES_IMU on the FC's clock. The Pi (station_app.cpp) and the simulator
// (nav-sim) both come through here.
// ---------------------------------------------------------------------------
#include <cmath>
#include <vector>

#include "attitude_history.hpp"      // navcore
#include "own_attitude.hpp"

#include "control_types.hpp"
#include "mavlink_backend.hpp"
#include "station_trip.hpp"

class StationImu {
public:
    // Every new ATTITUDE, tS on the FC's clock.
    void fc(double tS, const FcTelemetry& tel) {
        tel_ = tel;
        fc_.push(tS * 1e3, tel.rollDeg, tel.pitchDeg, tel.yawDeg);
        heard_ = true;
    }
    void samples(const std::vector<MavlinkBackend::ImuSample>& s, StationTrip& trip) {
        if (!heard_) return;
        for (const MavlinkBackend::ImuSample& q : s) {
            if (!own_.ready() && tel_.armed) own_.start(tel_.rollDeg, tel_.pitchDeg, tel_.yawDeg);      // begun in the air
            own_.step(q.tS, q.gyro, q.acc, q.magOk ? q.mag : nullptr, !tel_.armed, tel_.yawDeg);
            if (!own_.ready()) continue;
            const double r = own_.rollDeg(), p = own_.pitchDeg(), y = own_.yawDeg();
            mine_.push(q.tS * 1e3, float(r), float(p), float(y));
            lastS_ = q.tS;
            // Specific force into the world: over the ground, gravity is all in the vertical.
            const double k = 0.017453292519943295, cr = std::cos(r * k), sr = std::sin(r * k), cp = std::cos(p * k), sp = std::sin(p * k),
                         cy = std::cos(y * k), sy = std::sin(y * k);
            const double x = q.acc[0], v = q.acc[1], z = q.acc[2];
            trip.imuAccel(cp * sy * x + (sr * sp * sy + cr * cy) * v + (cr * sp * sy - sr * cy) * z,
                          cp * cy * x + (sr * sp * cy - cr * sy) * v + (cr * sp * cy + sr * sy) * z, q.tS);
        }
    }
    // The attitude at tS. False: nothing is known. The FC's own where the IMU's samples do not come.
    bool at(double tS, nav::DownOdometry::Sense& s) const {
        const bool own = own_.ready() && tS - lastS_ < 0.3;
        return (own ? mine_ : fc_).at(tS * 1e3, s.rollDeg, s.pitchDeg, s.yawDeg) != sim::AttitudeHistory::EMPTY;
    }
    bool own() const { return own_.ready(); }
    void clear() { *this = StationImu(); }

private:
    nav::OwnAttitude own_;
    sim::AttitudeHistory mine_{2000.0}, fc_{2000.0};
    FcTelemetry tel_;
    bool heard_ = false;
    double lastS_ = -1e9;
};
