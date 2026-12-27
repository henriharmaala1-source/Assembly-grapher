#pragma once
// ---------------------------------------------------------------------------
// HOW FAST IT IS REALLY GOING, by the camera AND by the lean.
//
// A camera looking down measures angles; metres come from the height over what it
// looks at. Over trees that is the crowns, and the rangefinder's one beam finds the
// ground between them: for 5 to 15 s at a time every metre is counted 1.4 to 1.6
// times, and at 19 m over a wood 2.5 (91 station trips' logs, 2026-12-25). That is
// most of what the position is off by, and no camera can tell by itself.
//
// The aircraft can: it leans against its drag. dv/dt = push - drag(v - wind), the
// push known from the lean. So speed, wind, drag and THE CAMERA'S SCALE are one
// estimate: a camera that suddenly says 5 m/s where the lean says 3 is off by its
// scale; a wind that has changed says so on every heading. An extended Kalman filter,
// six states: v (2), wind (2), ln scale, ln drag.
//
// WHAT IT IS WORTH, off-line on station trips' logs, rms over the way:
//   81 trips in SITL's steady wind      17.6 m by the camera, 13.4 with the lean
//   9 trips in wind that gusts (18 %)   18.1 m,               13.7 (better by 4.4 +- 2.1,
//                                       on 7 of 9; 5 % off the camera's metres: +0.3 +- 1.1)
// On lean_speed_check's aircraft, whose gusts are 1 m/s in 6 whatever the drag, it is
// hardly better than that constant. FLOWN, on the same nine trips, 16.0 m -> 14.6, better
// by 1.4 +- 2.8, on 5 of 9: not shown to help. So it is off unless asked for (kestrel sitl
// --lean-speed on). The drag is SITL's quad; `ln drag` starts there and learns.
//
// East / north, metres, seconds. No link, no clock, no camera of its own.
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>

namespace nav {

class LeanSpeed {
public:
    struct Params {
        double accSd = 0.9;       // m/s^2 per root second: gusts, and what the lean leaves out
        double windSd = 0.24;     // m/s per root second: the wind changes
        double scaleSd = 0.035;   // per root second...
        double scaleS = 19;       // ...and back to its mean in this long
        double scaleMean = 0.05;  // ln: it over-reads more often than under
        double dragSd = 0.003;
        double camSd = 0.63;      // m/s, over everyS
        double linM = 4.0;        // drag = k (linM + |u|) u
        double drag0 = 0.032, dragSd0 = 0.15;
        double windSd0 = 10;
        double everyS = 0.45;     // the camera's motion summed over this before it is compared
        double maxLn = 1.3;
        double softLn = 0.05;     // the camera is let be within this: over open ground it is right
        double gate = 16;         // chi-squared: beyond it, believed less
    };
    LeanSpeed() { restart(); }
    explicit LeanSpeed(const Params& p) : p_(p) { restart(); }

    void restart() {
        for (double& v : x_) v = 0;
        x_[4] = p_.scaleMean; x_[5] = std::log(p_.drag0);
        const double d[6] = {1, 1, p_.windSd0 * p_.windSd0, p_.windSd0 * p_.windSd0, 0.02, p_.dragSd0 * p_.dragSd0};
        for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) P_[i][j] = i == j ? d[i] : 0;
        sE_ = sN_ = sT_ = 0;
    }
    // One frame: dt since the last, the lean as a push (WindHold::push), the camera's motion in it (seen: it has one).
    void step(double dt, double aE, double aN, bool seen, double dE, double dN) {
        if (dt <= 0 || dt > 2) { sE_ = sN_ = sT_ = 0; return; }
        double y[6], J[6][6];
        go_(x_, dt, aE, aN, y);
        for (int k = 0; k < 6; ++k) {
            double q[6], z[6];
            for (int i = 0; i < 6; ++i) q[i] = x_[i];
            q[k] += 1e-4;
            go_(q, dt, aE, aN, z);
            for (int i = 0; i < 6; ++i) J[i][k] = (z[i] - y[i]) / 1e-4;
        }
        double A[6][6] = {}, B[6][6] = {};
        for (int i = 0; i < 6; ++i) for (int k = 0; k < 6; ++k) for (int j = 0; j < 6; ++j) A[i][j] += J[i][k] * P_[k][j];
        for (int i = 0; i < 6; ++i) for (int k = 0; k < 6; ++k) for (int j = 0; j < 6; ++j) B[i][j] += A[i][k] * J[j][k];
        const double Q[6] = {p_.accSd, p_.accSd, p_.windSd, p_.windSd, p_.scaleSd, p_.dragSd};
        for (int i = 0; i < 6; ++i) { x_[i] = y[i]; for (int j = 0; j < 6; ++j) P_[i][j] = B[i][j] + (i == j ? Q[i] * Q[i] * dt : 0); }
        if (!seen) { sE_ = sN_ = sT_ = 0; return; }
        sE_ += dE; sN_ += dN; sT_ += dt;
        if (sT_ < p_.everyS) return;
        measure_(sE_ / sT_, sN_ / sT_);
        sE_ = sN_ = sT_ = 0;
    }
    // The camera's motion in this frame as it should have been: divided by its scale, where that
    // is more than softLn off; where the camera saw nothing, the lean's own.
    void motion(double dt, bool seen, double dE, double dN, double& oE, double& oN) const {
        const double l = x_[4], k = std::exp(-std::copysign(std::max(0.0, std::fabs(l) - p_.softLn), l));
        oE = seen ? dE * k : x_[0] * dt; oN = seen ? dN * k : x_[1] * dt;
    }
    double vE() const { return x_[0]; }
    double vN() const { return x_[1]; }
    double windE() const { return x_[2]; }
    double windN() const { return x_[3]; }
    double scale() const { return std::exp(x_[4]); }      // what the camera makes of a metre
    double drag() const { return std::exp(x_[5]); }

private:
    Params p_;
    double x_[6], P_[6][6], sE_ = 0, sN_ = 0, sT_ = 0;

    void go_(const double* x, double h, double aE, double aN, double* y) const {
        const double uE = x[0] - x[2], uN = x[1] - x[3], k = std::exp(x[5]) * (p_.linM + std::hypot(uE, uN));
        y[0] = x[0] + h * (aE - k * uE); y[1] = x[1] + h * (aN - k * uN);
        y[2] = x[2]; y[3] = x[3]; y[5] = x[5];
        y[4] = p_.scaleMean + (x[4] - p_.scaleMean) * std::exp(-h / p_.scaleS);
    }
    void measure_(double zE, double zN) {
        const double s = std::exp(x_[4]), rr = p_.camSd * p_.camSd;
        double H[2][6] = {{s, 0, 0, 0, s * x_[0], 0}, {0, s, 0, 0, s * x_[1], 0}}, PH[6][2] = {}, S[2][2] = {};
        const double r[2] = {zE - s * x_[0], zN - s * x_[1]};
        for (int i = 0; i < 6; ++i) for (int j = 0; j < 2; ++j) for (int k = 0; k < 6; ++k) PH[i][j] += P_[i][k] * H[j][k];
        for (int i = 0; i < 2; ++i) for (int j = 0; j < 2; ++j) { for (int k = 0; k < 6; ++k) S[i][j] += H[i][k] * PH[k][j]; if (i == j) S[i][j] += rr; }
        const double d0 = S[0][0] * S[1][1] - S[0][1] * S[1][0];
        const double g = (r[0] * (S[1][1] * r[0] - S[0][1] * r[1]) + r[1] * (S[0][0] * r[1] - S[1][0] * r[0])) / d0;
        if (g > p_.gate) { const double add = rr * (g / p_.gate - 1) * 4; S[0][0] += add; S[1][1] += add; }
        const double d = S[0][0] * S[1][1] - S[0][1] * S[1][0];
        const double I[2][2] = {{S[1][1] / d, -S[0][1] / d}, {-S[1][0] / d, S[0][0] / d}};
        double G[6][2] = {};
        for (int i = 0; i < 6; ++i) for (int j = 0; j < 2; ++j) G[i][j] = PH[i][0] * I[0][j] + PH[i][1] * I[1][j];
        for (int i = 0; i < 6; ++i) x_[i] += G[i][0] * r[0] + G[i][1] * r[1];
        x_[4] = std::clamp(x_[4], -p_.maxLn, p_.maxLn);
        double N[6][6];
        for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) N[i][j] = P_[i][j] - G[i][0] * PH[j][0] - G[i][1] * PH[j][1];
        for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) P_[i][j] = 0.5 * (N[i][j] + N[j][i]);
    }
};

}  // namespace nav
