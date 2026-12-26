#pragma once
// ---------------------------------------------------------------------------
// WHICH WAY IS UP AND WHERE THE NOSE POINTS, from the gyro, the accelerometer and the
// compass alone -- and from nothing the camera has said.
//
// The downward odometry needs the attitude of every picture, and the flight controller
// has one. But without a GPS that filter is fed this very odometry: while the camera
// counts a metre and a half for every one over trees, ArduPilot leans its attitude to
// make the two agree, the odometry takes the ground at that lean, and is off by more.
// On a trip flown by the Pi's own program (region 5, 6 m/s): ArduPilot's tilt 2.5 deg
// off (rms, 8 at worst), its heading 8.5; and the position twice as far off as the same
// trip was with a clean attitude.
//
// A Mahony filter: the gyro carries, the accelerometer levels over tauS -- long, for it
// is a level only when the speed does not change, and a leg's start is 5 s of 6 degrees --
// and the compass turns the heading over headTauS, longer still: the field dips 66 deg, so a
// degree of tilt is two of heading.
// THE NUMBERS, on seven station trips' logged IMUs (2026-12-26), rms: tilt 1.65 deg, as
// ArduPilot's own (1.71); heading 2.6 against 6.0. It is the heading that is won. (20 and
// 5 s, chosen on two synthetic flights, were worse in tilt than ArduPilot: 2.0.)
// AT REST, in the box, it learns what
// the gyro reads standing still and what the field shows when the FC's heading is right
// (its declination, and the box's own iron).
//
// Body axes forward, right, down; angles in degrees, roll right, nose up, clockwise from north.
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>

namespace nav {

class OwnAttitude {
public:
    double tauS = 10, headTauS = 20, biasGain = 0.005, accGate = 3.0;     // m/s^2 from g: not a level at all

    bool ready() const { return ready_; }
    double rollDeg() const { return std::atan2(R_[2][1], R_[2][2]) / kDeg; }
    double pitchDeg() const { return -std::asin(std::clamp(R_[2][0], -1.0, 1.0)) / kDeg; }
    double yawDeg() const { const double y = std::atan2(R_[1][0], R_[0][0]) / kDeg; return y < 0 ? y + 360 : y; }

    // Taken up where another attitude has it (started in the air).
    void start(double rollDeg, double pitchDeg, double yawDeg) { set_(rollDeg * kDeg, pitchDeg * kDeg, yawDeg * kDeg); ready_ = true; haveHead_ = false; }

    // One sample: rad/s, m/s^2 (specific force: -9.8 down at rest), the field in any unit (null: none).
    // rest: standing in the box, disarmed; fcYawDeg: the heading the FC has there.
    void step(double t, const float gyro[3], const float acc[3], const float* mag, bool rest, double fcYawDeg) {
        const double dt = last_ < 0 ? 0 : std::clamp(t - last_, 0.0, 0.1);
        last_ = t;
        const double g[3] = {gyro[0], gyro[1], gyro[2]}, a[3] = {acc[0], acc[1], acc[2]};
        const double n = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        const double rate = std::sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
        const bool still = rate < 0.05 && std::fabs(n - kG) < 1.0;
        // One loud sample is noise; half a second of them is somebody carrying it: learned anew after.
        // (It used to throw all it had learned away, and three flights in twenty began with nothing.)
        if (rest && !still) {
            movedS_ += dt;
            if (movedS_ > 0.5) restS_ = 0;
            if (movedS_ <= 0.5 || !ready_) return;
        }
        if (rest && still) {
            movedS_ = std::max(0.0, movedS_ - 5 * dt);
            const double k = restS_ < 0.01 ? 1.0 : std::min(1.0, dt / std::min(restS_, 3.0));
            restS_ += std::max(dt, 1e-3);
            for (int i = 0; i < 3; ++i) { b_[i] += k * (g[i] - b_[i]); aRest_[i] += k * (a[i] - aRest_[i]); }
            set_(std::atan2(-aRest_[1], -aRest_[2]), std::atan2(aRest_[0], std::hypot(aRest_[1], aRest_[2])), fcYawDeg * kDeg);
            if (field_(mag)) learnHead_(mag);
            ready_ = ready_ || restS_ > 2.0;
            return;
        }
        if (!rest) restS_ = movedS_ = 0;
        if (!ready_) return;
        double c[3] = {0, 0, 0};
        if (std::fabs(n - kG) < accGate) {                    // where the force says down is, against where the filter has it
            const double u[3] = {-a[0] / n, -a[1] / n, -a[2] / n};
            const double* d = R_[2];
            c[0] += (u[1] * d[2] - u[2] * d[1]) / tauS; c[1] += (u[2] * d[0] - u[0] * d[2]) / tauS; c[2] += (u[0] * d[1] - u[1] * d[0]) / tauS;
        }
        if (field_(mag)) {
            if (!haveHead_) learnHead_(mag);
            const double e = std::remainder(head_ - bearing_(mag), 2 * kPi) / headTauS;
            for (int i = 0; i < 3; ++i) c[i] += R_[2][i] * e;       // about the vertical
        }
        double w[3];
        for (int i = 0; i < 3; ++i) { b_[i] -= biasGain * c[i] * dt; w[i] = (g[i] - b_[i] + c[i]) * dt; }
        turn_(w);
    }

private:
    static constexpr double kPi = 3.14159265358979323846, kDeg = kPi / 180, kG = 9.80665;
    double R_[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};      // body -> north, east, down
    double b_[3] = {0, 0, 0}, aRest_[3] = {0, 0, -kG}, last_ = -1, restS_ = 0, movedS_ = 0, head_ = 0;
    bool ready_ = false, haveHead_ = false;

    static bool field_(const float* m) { return m && (m[0] != 0 || m[1] != 0 || m[2] != 0); }
    double bearing_(const float* m) const {
        return std::atan2(R_[1][0] * m[0] + R_[1][1] * m[1] + R_[1][2] * m[2], R_[0][0] * m[0] + R_[0][1] * m[1] + R_[0][2] * m[2]);
    }
    void learnHead_(const float* m) { head_ = bearing_(m); haveHead_ = true; }
    void set_(double r, double p, double y) {
        const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
        const double M[3][3] = {{cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy}, {cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy}, {-sp, sr * cp, cr * cp}};
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) R_[i][j] = M[i][j];
    }
    // R <- R exp([w]x), and square again: the third row made upright to the first.
    void turn_(const double w[3]) {
        const double th = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
        const double A = th > 1e-9 ? std::sin(th) / th : 1.0, B = th > 1e-9 ? (1 - std::cos(th)) / (th * th) : 0.5;
        const double E[3][3] = {{1 - B * (w[1] * w[1] + w[2] * w[2]), B * w[0] * w[1] - A * w[2], B * w[0] * w[2] + A * w[1]},
                                {B * w[0] * w[1] + A * w[2], 1 - B * (w[0] * w[0] + w[2] * w[2]), B * w[1] * w[2] - A * w[0]},
                                {B * w[0] * w[2] - A * w[1], B * w[1] * w[2] + A * w[0], 1 - B * (w[0] * w[0] + w[1] * w[1])}};
        double M[3][3];
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) M[i][j] = R_[i][0] * E[0][j] + R_[i][1] * E[1][j] + R_[i][2] * E[2][j];
        auto unit = [](double* v) { const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); for (int i = 0; i < 3; ++i) v[i] /= l; };
        unit(M[2]);
        const double d = M[0][0] * M[2][0] + M[0][1] * M[2][1] + M[0][2] * M[2][2];
        for (int i = 0; i < 3; ++i) M[0][i] -= d * M[2][i];
        unit(M[0]);
        M[1][0] = M[2][1] * M[0][2] - M[2][2] * M[0][1]; M[1][1] = M[2][2] * M[0][0] - M[2][0] * M[0][2]; M[1][2] = M[2][0] * M[0][1] - M[2][1] * M[0][0];
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) R_[i][j] = M[i][j];
    }
};

}  // namespace nav
