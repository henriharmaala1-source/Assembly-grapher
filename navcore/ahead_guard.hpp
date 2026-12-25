#pragma once
// ---------------------------------------------------------------------------
// WHAT STANDS IN THE WAY OF SOMEONE ELSE'S FLYING.
//
// On a trip ArduPilot flies the line and looks at nothing. 20 m up over a wood
// that is a treetop away from a crash, and without GPS the line is not where it
// was drawn: a trip 17 m off its own flew into a spruce at 19 m (region 4,
// 2026-12-25). The forward depth camera is aboard; this is what it is asked:
//   threat   is something nearer, along the course, than it takes to stop
//   pick     which way past it: the nearest to where it was going
//   away     from what it is too near to
// From the ring of one frame (obstacleDistanceFromFrame): sectors clockwise from
// the nose, metres, < 0 nothing came back. High up nothing coming back is the
// sky, and it is taken as open: this only ever stops a flight that would have
// gone on regardless, it does not certify one.
//
// WHAT IT HAS SEEN STAYS SEEN, for a while: the camera looks 43 deg to each side,
// and without this it drifted sideways into the tree it had just turned from
// (a fifth of the contacts, test/trip_ahead_mass). Points in the odometry's own
// metres; it does not drift far in half a minute.
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

namespace nav {

class AheadGuard {
public:
    double halfWidthM = 1.6;    // the body, and a good metre for the drift while passing
    double tightM = 0.9;        // ...the least of it, once on a way that was picked
    double reactS = 1.0;        // two frames, the link, the lean
    double decel = 2.5;         // m/s^2, what braking makes of it
    double marginM = 4.0;       // left over, stopped
    double tightMarginM = 1.5;
    double openM = 9;           // a way past is open this far
    double viewDeg = 38;        // the camera sees 43 deg to each side
    double nearM = 1.8;         // nearer than this: away from it
    double keepS = 40, keepM = 15;

    static double wrap(double d) { return std::remainder(d, 360.0); }

    // One frame, taken at e, n with the nose on headingDeg.
    void see(double t, double e, double n, double headingDeg, const std::vector<float>& ring) {
        const int N = int(ring.size());
        for (int i = 0; i < N; ++i) {
            const double d = ring[size_t(i)];
            if (d < 0 || d > keepM) continue;
            const double a = (headingDeg + i * 360.0 / N) * kDeg;
            const P q{t, e + d * std::sin(a), n + d * std::cos(a), 0.4 + d * std::sin(180.0 / N * kDeg)};
            bool had = false;
            for (P& o : pts_) if (std::hypot(o.e - q.e, o.n - q.n) < 0.4) { o.t = t; o.r = std::min(o.r, q.r); had = true; break; }
            if (!had) pts_.push_back(q);
        }
        pts_.erase(std::remove_if(pts_.begin(), pts_.end(), [&](const P& o) {
            return t - o.t > keepS || std::hypot(o.e - e, o.n - n) > 2 * keepM; }), pts_.end());
        while (pts_.size() > 600) pts_.pop_front();
    }
    void forget() { pts_.clear(); }

    // Metres free from e, n on that bearing, at most capM.
    double freeAlong(double e, double n, double bearingDeg, double capM, double halfM) const {
        const double sE = std::sin(bearingDeg * kDeg), sN = std::cos(bearingDeg * kDeg);
        double free = capM;
        for (const P& o : pts_) {
            const double x = (o.e - e) * sE + (o.n - n) * sN, y = std::fabs((o.e - e) * sN - (o.n - n) * sE);
            if (x > 0 && y - o.r + 0.4 < halfM) free = std::min(free, x);
        }
        return free;
    }
    bool threat(double e, double n, double courseDeg, double speed, bool onPicked) const {
        const double stop = speed * reactS + speed * speed / (2 * decel) + (onPicked ? tightMarginM : marginM);
        return freeAlong(e, n, courseDeg, 40, onPicked ? tightM : halfWidthM) < stop;
    }
    // The open bearing, in view, nearest to goalDeg: wide if there is one, else tight. False: none.
    // side: -1 left, 1 right of the goal, the last step's; the other one costs, or it goes
    // to and fro before the same tree. 0: either.
    bool pick(double e, double n, double headingDeg, double goalDeg, int side, double& bearingDeg) const {
        for (const double half : {halfWidthM, 0.5 * (halfWidthM + tightM)}) {
            double best = 1e9;
            for (double r = -viewDeg; r <= viewDeg + 0.1; r += 4) {
                const double b = headingDeg + r;
                if (freeAlong(e, n, b, openM, half) < openM - 0.01) continue;
                const double w = wrap(b - goalDeg), c = std::fabs(w) + (side && w * side < -2 ? 45 : 0);
                if (c < best) { best = c; bearingDeg = b; }
            }
            if (best < 1e8) return true;
        }
        return false;
    }
    // Too near to something seen: how far to move, and which way. False: not.
    bool away(double e, double n, double& dE, double& dN) const {
        dE = dN = 0;
        for (const P& o : pts_) {
            const double x = e - o.e, y = n - o.n, d = std::max(0.05, std::hypot(x, y));
            if (d < nearM && nearM - d > std::hypot(dE, dN)) { dE = x / d * (nearM - d); dN = y / d * (nearM - d); }
        }
        return dE != 0 || dN != 0;
    }

private:
    static constexpr double kDeg = 0.017453292519943295;
    struct P { double t, e, n, r; };
    std::deque<P> pts_;
};

}  // namespace nav
