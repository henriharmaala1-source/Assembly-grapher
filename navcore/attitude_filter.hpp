#pragma once

#include <algorithm>
#include <cmath>

namespace sim {

// ---------------------------------------------------------------------------
// ATTITUDE FROM AN IMU. Gravity levels; the gyro carries between levellings.
//
// WHY ROLL AND PITCH ARE FREE AND YAW IS NOT. An accelerometer at rest measures
// the gravity vector, and gravity is an ABSOLUTE reference for two of the three
// angles: it says which way is down, and nothing whatever about which way is
// north. So roll and pitch can be corrected forever and yaw cannot -- it is
// gyro integration alone, and it drifts. That asymmetry is not a limitation of
// this filter, it is a property of the measurement, and it is the reason the
// aircraft carries a compass and this file does not pretend to replace one.
//
// THE ACCELEROMETER IS ONLY A LEVEL WHEN NOT ACCELERATING. Under any sustained
// translational acceleration it reads gravity PLUS that acceleration and levels
// to the wrong vertical -- worst exactly when the vehicle is manoeuvring, which
// is when attitude matters most. So the correction is GATED on the magnitude
// looking like gravity, and during a manoeuvre the filter coasts on the gyro.
// Coasting briefly is a small error; levelling to a lie is a large one.
//
// FRAME. Camera convention throughout: +x right, +y down, +z forward, matching
// DepthCamera. Level means gravity along +y.
//
// THE D435i'S OWN AXES ARE NOT VERIFIED HERE. Intel's motion frames do not
// necessarily arrive in this convention, and the sign of each axis is a thing
// to CHECK ON THE BENCH rather than assume: point the camera at a wall, tilt it
// by hand, and confirm the reported angle moves the way the camera did. The
// mapping belongs at the call site for exactly that reason.
// ---------------------------------------------------------------------------

struct AttitudeParams {
    // Weight on the gyro per update. 0.98 at 200 Hz is a ~0.25 s time constant:
    // long enough that a footstep does not tip the horizon, short enough that
    // gyro bias cannot walk away.
    float alpha = 0.98f;
    // How far |a| may sit from g and still be believed, m/s^2.
    //
    // MAGNITUDE ALONE IS A WEAK GATE AND THE NUMBERS SAY SO. Adding a
    // PERPENDICULAR acceleration changes the magnitude only to second order:
    // 4 m/s^2 sideways against 9.81 of gravity gives |a| = 10.59, a deviation
    // of 0.78 -- under any sane threshold -- while tilting the apparent horizon
    // by 22 degrees. Measured in attitude_check, which fails against a
    // magnitude-only gate. So magnitude is kept as a cheap first filter and the
    // real work is done by disagreement, below.
    float accelGateMs2 = 1.5f;
    // DISAGREEMENT GATE. The gyro-propagated attitude is an independent
    // opinion, and lateral acceleration shows up here at FIRST order: the
    // accelerometer claims a tilt the gyro never saw. Trust falls off linearly
    // between these, rather than cutting off, because a hard cut lets a slow
    // gyro-bias walk lock the correction out permanently -- the estimate drifts
    // away, the disagreement grows, and the only thing that could fix it is
    // switched off by its own error.
    float disagreeFullDeg = 5.f;    // believed entirely below this
    float disagreeNoneDeg = 15.f;   // ignored entirely above it
    float gMs2 = 9.81f;
    // GYRO BIAS, LEARNED AT REST. A MEMS gyro reads a small constant rate
    // with the camera perfectly still (the D435i's BMI055: up to ~1 deg/s).
    // Roll and pitch shrug it off -- gravity pulls them back -- but yaw has no
    // such reference, so it walks: a camera on a desk turned its map by
    // degrees a minute, voxels painted at each new heading on top of the old.
    // While the body looks still (gyro under `stillRadS`, accelerometer
    // agreeing with gravity) the reading IS the bias, and it is followed with
    // time constant `biasTauS`. Slow enough that a deliberate slow pan is
    // barely absorbed; 0 turns it off.
    float biasTauS = 4.f;
    float stillRadS = 0.03f;          // ~1.7 deg/s
    float stillTrustS = 0.5f;         // still this long: gravity is believed outright
};

class AttitudeFilter {
public:
    void init(const AttitudeParams& p) {
        p_ = p; gx_ = gz_ = yaw_ = 0.f; gy_ = 1.f; bx_ = by_ = bz_ = 0.f; seeded_ = false; stillS_ = 0.f;
    }

    // Level the filter from one accelerometer sample, with no blending. Use it
    // once at startup: a complementary filter started at zero in a tilted
    // vehicle takes its whole time constant to walk to the truth, and that walk
    // is indistinguishable from a real rotation to everything downstream.
    void seed(float ax, float ay, float az) {
        float x = ax, y = ay, z = az;
        if (normalise(x, y, z)) { gx_ = x; gy_ = y; gz_ = z; }
        seeded_ = true;
    }

    // `w*` rad/s in camera axes, `a*` m/s^2 in the same axes, dt seconds.
    void update(float wx, float wy, float wz,
                float ax, float ay, float az, float dt) {
        if (dt <= 0.f || dt > 0.5f) return;      // a gap is not an integration
        if (!seeded_) { seed(ax, ay, az); return; }

        const float mag0 = std::sqrt(ax*ax + ay*ay + az*az);
        wx -= bx_; wy -= by_; wz -= bz_;
        const bool still = std::fabs(mag0 - p_.gMs2) < 0.3f &&
                           std::sqrt(wx*wx + wy*wy + wz*wz) < p_.stillRadS;
        stillS_ = still ? stillS_ + dt : 0.f;
        if (p_.biasTauS > 0.f && still) {
            const float k = std::min(1.f, dt / p_.biasTauS);
            bx_ += k * wx; by_ += k * wy; bz_ += k * wz;
        }
        // GRAVITY'S DIRECTION, TURNED BY THE GYRO, as a vector: d(down)/dt =
        // -w x down in the body's own axes. The three rates used to be summed
        // straight into roll, pitch and yaw, which is right only when level: a
        // 40 deg/s SCAN with the nose 10 deg down read as a roll that grew
        // past 100 deg, and by then the accelerometer was no longer believed.
        // With gravity as a vector a turn about the vertical leaves it where
        // it is, at any tilt.
        // Heading: the rate about the VERTICAL, less what is roll about the
        // forward axis -- before gravity is moved, all at one instant.
        const float hx = gx_, hy = gy_;
        const float c2 = hx*hx + hy*hy;                       // cos^2(pitch)
        if (c2 > 1e-4f) yaw_ += (wx * hx + wy * hy) / c2 * dt * kRad2Deg;
        const float tx = wx * dt, ty = wy * dt, tz = wz * dt;
        const float c1x = gy_ * tz - gz_ * ty, c1y = gz_ * tx - gx_ * tz, c1z = gx_ * ty - gy_ * tx;   // g x t
        const float c2x = c1y * tz - c1z * ty, c2y = c1z * tx - c1x * tz, c2z = c1x * ty - c1y * tx;   // (g x t) x t
        gx_ += c1x + 0.5f * c2x; gy_ += c1y + 0.5f * c2y; gz_ += c1z + 0.5f * c2z;
        normalise(gx_, gy_, gz_);

        const float mag = mag0;
        float trust = (std::fabs(mag - p_.gMs2) <= p_.accelGateMs2) ? 1.f : 0.f;
        float ux = ax, uy = ay, uz = az;
        if (!normalise(ux, uy, uz)) trust = 0.f;
        if (trust > 0.f) {
            const float cosA = std::max(-1.f, std::min(1.f, gx_*ux + gy_*uy + gz_*uz));
            const float disagree = std::acos(cosA) * kRad2Deg;
            const float lo = p_.disagreeFullDeg, hi = p_.disagreeNoneDeg;
            trust = (disagree <= lo) ? 1.f
                  : (disagree >= hi) ? 0.f
                  : (hi - disagree) / std::max(1e-3f, hi - lo);
            // LYING STILL, IT IS A LEVEL, however far off the estimate has
            // got: |a| is g to within 0.3 and nothing is turning. Without
            // this, 16 deg of tilt missed in one gap was never put right.
            if (stillS_ > p_.stillTrustS) trust = 1.f;
        }
        accelTrusted_ = trust > 0.f;
        if (trust > 0.f) {
            const float k = (1.f - p_.alpha) * trust;
            gx_ += k * (ux - gx_); gy_ += k * (uy - gy_); gz_ += k * (uz - gz_);
            if (!normalise(gx_, gy_, gz_)) { gx_ = ux; gy_ = uy; gz_ = uz; }     // exactly opposed
        }
        yaw_ = wrap360(yaw_);
    }

    float rollDeg()  const { return std::atan2(gx_, gy_) * kRad2Deg; }
    float pitchDeg() const { return std::atan2(-gz_, std::sqrt(gx_*gx_ + gy_*gy_)) * kRad2Deg; }
    float yawDeg()   const { return yaw_; }        // DRIFTS. No absolute reference.
    bool  accelTrusted() const { return accelTrusted_; }
    bool  seeded() const { return seeded_; }
    float gyroBiasDegS(int axis) const {             // 0 x, 1 y (yaw), 2 z
        return (axis == 0 ? bx_ : axis == 1 ? by_ : bz_) * kRad2Deg;
    }
    void  setYawDeg(float y) { yaw_ = wrap360(y); }   // from a compass, if there is one

private:
    static constexpr float kRad2Deg = 57.2957795f;

    static bool normalise(float& x, float& y, float& z) {
        const float n = std::sqrt(x*x + y*y + z*z);
        if (!(n > 1e-6f)) return false;
        x /= n; y /= n; z /= n;
        return true;
    }
    static float wrap360(float d) {
        while (d >= 360.f) d -= 360.f;
        while (d < 0.f) d += 360.f;
        return d;
    }

    AttitudeParams p_;
    float gx_ = 0, gy_ = 1, gz_ = 0;                 // unit gravity in camera axes; level is +y
    float yaw_ = 0;
    float stillS_ = 0;                               // how long it has lain still
    float bx_ = 0, by_ = 0, bz_ = 0;                 // learned gyro bias, rad/s
    bool  seeded_ = false, accelTrusted_ = true;
};

}  // namespace sim
