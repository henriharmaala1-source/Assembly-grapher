#pragma once
// ---------------------------------------------------------------------------
// AttitudeHistory -- the attitude AT A DEPTH FRAME'S OWN TIME.
//
// The D435i's IMU (200 Hz gyro) and its depth (30 Hz) share one clock, but a
// frameset is assembled when it is DELIVERED: the motion samples that ride
// with a depth frame run up to the moment of delivery, which is after the
// exposure the depth came from. The live source used to tag each depth frame
// with the attitude after the NEWEST of those samples -- i.e. where the
// camera pointed when the frame arrived, not when it was taken. Turning at
// w deg/s with an offset of dt, every return is placed w*dt degrees off: at
// 90 deg/s and 30 ms that is 2.7 deg, 24 cm at 5 m, a wall smeared into a
// bowl as the SCAN rotation paints it from successive headings.
//
// This keeps the last second of filter outputs, stamped with their IMU
// times, and interpolates to the frame's timestamp. It never extrapolates:
// a frame newer than the newest sample gets the newest (HELD_NEWEST, and the
// caller can count how often that happens -- it should be rare).
// ---------------------------------------------------------------------------

#include <cmath>
#include <deque>

namespace sim {

class AttitudeHistory {
public:
    enum Result { EMPTY, INTERPOLATED, HELD_NEWEST, HELD_OLDEST };
    struct Sample { double tMs; float roll, pitch, yaw; };

    explicit AttitudeHistory(double spanMs = 1000.0) : spanMs_(spanMs) {}
    void clear() { q_.clear(); }

    // Monotonic time; a sample older than the newest is dropped.
    void push(double tMs, float rollDeg, float pitchDeg, float yawDeg) {
        if (!q_.empty() && !(tMs > q_.back().tMs)) return;
        q_.push_back({tMs, rollDeg, pitchDeg, yawDeg});
        while (q_.size() > 2 && q_.back().tMs - q_.front().tMs > spanMs_) q_.pop_front();
    }

    double newestMs() const { return q_.empty() ? -1.0 : q_.back().tMs; }

    Result at(double tMs, float& rollDeg, float& pitchDeg, float& yawDeg) const {
        if (q_.empty()) return EMPTY;
        if (tMs >= q_.back().tMs) { set(q_.back(), rollDeg, pitchDeg, yawDeg); return HELD_NEWEST; }
        if (tMs <= q_.front().tMs) { set(q_.front(), rollDeg, pitchDeg, yawDeg); return HELD_OLDEST; }
        // binary search for the bracketing pair
        size_t lo = 0, hi = q_.size() - 1;
        while (hi - lo > 1) {
            const size_t mid = (lo + hi) / 2;
            (q_[mid].tMs <= tMs ? lo : hi) = mid;
        }
        const Sample& a = q_[lo];
        const Sample& b = q_[hi];
        const float k = float((tMs - a.tMs) / (b.tMs - a.tMs));
        rollDeg = a.roll + k * wrap180(b.roll - a.roll);
        pitchDeg = a.pitch + k * wrap180(b.pitch - a.pitch);
        yawDeg = wrap360(a.yaw + k * wrap180(b.yaw - a.yaw));   // the short way round 0/360
        return INTERPOLATED;
    }

private:
    static float wrap180(float d) {
        while (d > 180.f) d -= 360.f;
        while (d < -180.f) d += 360.f;
        return d;
    }
    static float wrap360(float d) {
        while (d >= 360.f) d -= 360.f;
        while (d < 0.f) d += 360.f;
        return d;
    }
    static void set(const Sample& s, float& r, float& p, float& y) { r = s.roll; p = s.pitch; y = s.yaw; }
    double spanMs_;
    std::deque<Sample> q_;
};

}  // namespace sim
