#pragma once
// ---------------------------------------------------------------------------
// HOLDING STILL WITH NO EYES.
//
// Level is not still: a level aircraft goes where the wind goes, at close to the
// wind's speed. While the position is measured, the lean that keeps it says what
// the wind is doing: lean less acceleration = drag through the air,
//       y = (a + b |v - w|) (v - w)
// The wind w and the drag a, b fitted over the last minute or two of flight
// (legs in several directions tell them apart). When the camera goes, y at v = 0
// is the lean that stands still, and the same law run forward is the speed it
// still carries, to brake. (A straight line, y = D v + c, was tried first: right
// for rotor drag, 29-98 m off after a minute where drag goes as the square.)
// It cannot see a wind that changes afterwards; that much it drifts.
//
// THE WIND IS LESS LOWER DOWN, and the lean with it. One lean kept from 20 m to
// the ground flew it into the wind at 3 m/s and into a house (2026-12-25). So the
// wind fitted is the wind at refM, and at any height it is that by the log law
// over rough ground: 0.8 of it at 10 m, 0.4 at 2.
//
// East / north, m/s and m/s^2. No link, no clock of its own.
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>
#include <deque>

namespace nav {

class WindHold {
public:
    struct Params {
        double windowS = 1.0;       // lean and speed averaged over this before they are compared
        double memoryS = 90;        // older flight counts less
        double a = 0.12, b = 0.02;  // 1/s, 1/m: the drag, until the flight has said otherwise...
        double priorW = 3;          // ...as much as this many looks
        double maxWind = 18;        // m/s
        double brake = 0.8;         // 1/s: how fast the carried speed is taken out
        double maxA = 4.4;          // m/s^2, 24 deg: the FC's own limit is 25
        double minS = 8;            // of flight before it is believed
        double useS = 2;            // ...before use() is
        double refM = 20, roughM = 0.5, openM = 0.1;   // the wind is the wind at refM; hedges, houses, wood edges
    };
    WindHold() = default;
    explicit WindHold(const Params& p) : p_(p) {}

    // The lean as a push on the aircraft: roll right and nose UP positive, heading clockwise from north.
    static void push(double rollDeg, double pitchDeg, double yawDeg, double& aE, double& aN) {
        const double k = 0.017453292519943295, f = -kG * std::tan(pitchDeg * k), r = kG * std::tan(rollDeg * k);
        const double c = std::cos(yawDeg * k), s = std::sin(yawDeg * k);
        aE = f * s + r * c; aN = f * c - r * s;
    }

    // Every tick in the air. `seen`: vE, vN are measured now.
    void step(double t, bool seen, double aE, double aN, double vE, double vN, double heightM) {
        s_ = shear_(heightM); h_ = heightM;
        const double dt = lastT_ < 0 ? 0 : t - lastT_;
        lastT_ = t;
        if (dt <= 0 || dt > 1.0) { n_ = 0; if (seen) { vE_ = vE; vN_ = vN; } return; }
        if (!seen) {
            n_ = 0;
            if (!ready()) return;
            const double d = at_(vE_, vN_);
            vE_ += dt * (aE - d * (vE_ - s_ * wE_)); vN_ += dt * (aN - d * (vN_ - s_ * wN_));
            return;
        }
        vE_ = vE; vN_ = vN;
        if (n_ == 0) { v0E_ = vE; v0N_ = vN; t0_ = t; sA_[0] = sA_[1] = sV_[0] = sV_[1] = sS_ = 0; }
        sA_[0] += aE; sA_[1] += aN; sV_[0] += vE; sV_[1] += vN; sS_ += s_; ++n_;
        const double T = t - t0_;
        if (T < p_.windowS) return;
        const double yE = sA_[0] / n_ - (vE - v0E_) / T, yN = sA_[1] / n_ - (vN - v0N_) / T, uE = sV_[0] / n_, uN = sV_[1] / n_, us = sS_ / n_;
        n_ = 0;
        seenS_ += T;
        q_.push_back({t, uE, uN, yE, yN, us});
        while (q_.size() > 140 || t - q_.front().t > 1.5 * p_.memoryS) q_.pop_front();
        if (seenS_ >= p_.useS) fit_(t);
    }

    bool   ready() const { return seenS_ >= p_.minS; }
    double windE() const { return s_ * wE_; }      // at this height
    double windN() const { return s_ * wN_; }
    double pushE() const { return at_(0, 0) * -s_ * wE_; }      // what stands against the wind
    double pushN() const { return at_(0, 0) * -s_ * wN_; }
    // The FC's own limit on the lean: a degree inside it.
    void maxLean(double deg) { p_.maxA = kG * std::tan((deg - 1) * 0.017453292519943295); }
    // Of the push it may lean for, how much of it standing still takes here; -1: not known yet.
    // Sooner than the rest is believed: standing still is what a climb out of the box measures.
    // atRef: at refM, if that is higher than here, by the law over open ground (a box stands in the open;
    // over rough ground's a trip in 7 m/s was turned back for 10).
    double use(double maxLeanDeg, bool atRef = false) const {
        if (seenS_ < p_.useS) return -1;
        const double up = std::log1p(p_.refM / p_.openM) / std::log1p(std::max(0.5, h_) / p_.openM);
        const double w = s_ * (atRef ? std::max(1.0, up) : 1.0) * std::hypot(wE_, wN_);
        return (a_ + b_ * w) * w / (kG * std::tan(maxLeanDeg * 0.017453292519943295));
    }
    double vE() const { return vE_; }          // measured, or carried on since it was
    double vN() const { return vN_; }

    // The lean to stand still with, on this heading: roll right, nose DOWN, degrees.
    void lean(double yawDeg, double& rollDeg, double& noseDownDeg) const {
        rollDeg = noseDownDeg = 0;
        if (!ready()) return;
        double aE = pushE() - p_.brake * vE_, aN = pushN() - p_.brake * vN_;
        const double a = std::hypot(aE, aN);
        if (a > p_.maxA) { aE *= p_.maxA / a; aN *= p_.maxA / a; }
        const double k = 0.017453292519943295, c = std::cos(yawDeg * k), s = std::sin(yawDeg * k);
        noseDownDeg = std::atan((aE * s + aN * c) / kG) / k;
        rollDeg = std::atan((aE * c - aN * s) / kG) / k;
    }

private:
    static constexpr double kG = 9.80665;
    Params p_;
    double lastT_ = -1, vE_ = 0, vN_ = 0, t0_ = 0, v0E_ = 0, v0N_ = 0, sA_[2] = {0, 0}, sV_[2] = {0, 0}, sS_ = 0, s_ = 1, h_ = 20;
    int    n_ = 0;
    struct Q { double t, vE, vN, yE, yN, s; };
    std::deque<Q> q_;
    double seenS_ = 0, wE_ = 0, wN_ = 0, a_ = 0.12, b_ = 0.02;

    double shear_(double h) const { return std::log1p(std::max(0.0, h) / p_.roughM) / std::log1p(p_.refM / p_.roughM); }
    double at_(double vE, double vN) const { return a_ + b_ * std::hypot(vE - s_ * wE_, vN - s_ * wN_); }
    // Standing still is what is asked for, and what a slow look has measured.
    static double slow_(const Q& q) { return 1.0 / (0.1 + 0.1 * (q.vE * q.vE + q.vN * q.vN)); }
    // For one wind, the drag that fits best and what is left over.
    double cost_(double wE, double wN, double t, double& a, double& b) const {
        // Least squares in a and b, the prior as a pull towards its own numbers (at 6 m/s of air).
        const double pa = p_.priorW * 36, pb = pa * 36;
        double A = pa, B = 0, C = pb, D = pa * p_.a, E = pb * p_.b, Y = pa * p_.a * p_.a + pb * p_.b * p_.b;
        for (const Q& q : q_) {
            const double k = std::exp((q.t - t) / p_.memoryS) * slow_(q), rE = q.vE - q.s * wE, rN = q.vN - q.s * wN, s2 = rE * rE + rN * rN, s = std::sqrt(s2);
            const double ry = rE * q.yE + rN * q.yN;
            A += k * s2; B += k * s2 * s; C += k * s2 * s2; D += k * ry; E += k * ry * s; Y += k * (q.yE * q.yE + q.yN * q.yN);
        }
        const double det = A * C - B * B;
        a = (D * C - E * B) / det; b = (A * E - B * D) / det;
        if (a < 0.02) { a = 0.02; b = (E - B * a) / C; }
        if (b < 0) { b = 0; a = std::max(0.02, D / A); }
        return Y - 2 * (a * D + b * E) + a * a * A + 2 * a * b * B + b * b * C;
    }
    // From the last answer and from calm, in shrinking steps.
    void fit_(double t) {
        double bestE = 0, bestN = 0, ba, bb, best = cost_(0, 0, t, ba, bb);
        for (int start = 0; start < 9; ++start) {
            double e = start == 0 ? wE_ : 8 * std::sin(start * 0.7853981634), n = start == 0 ? wN_ : 8 * std::cos(start * 0.7853981634);
            double a, b, c = cost_(e, n, t, a, b);
            for (double st = 3; st > 0.1; st *= 0.5)
                for (bool moved = true; moved;) {
                    moved = false;
                    for (int k = 0; k < 4; ++k) {
                        const double e2 = e + (k == 0 ? st : k == 1 ? -st : 0), n2 = n + (k == 2 ? st : k == 3 ? -st : 0);
                        double a2, b2;
                        if (std::hypot(e2, n2) > p_.maxWind) continue;
                        const double c2 = cost_(e2, n2, t, a2, b2);
                        if (c2 < c - 1e-9) { c = c2; e = e2; n = n2; a = a2; b = b2; moved = true; }
                    }
                }
            if (c < best - 1e-9) { best = c; bestE = e; bestN = n; ba = a; bb = b; }
        }
        wE_ = bestE; wN_ = bestN; a_ = ba; b_ = bb;
    }
};

}  // namespace nav
