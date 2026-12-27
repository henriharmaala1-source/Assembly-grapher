#pragma once
// WHAT IT HAS JUST SEEN BESIDE IT. The ring of distances is the current depth
// frame's: 87 degrees ahead. A careful leg is flown along a line certified before
// it began, and a hover is flown on nothing at all; the wind's push off either was
// answered by nobody, and a wall beside the nose was out of sight. A mass run of
// random obstacle routes in 0-9 m/s of gusts touched something on 1 in 10, nearly
// always slowly or standing still (onboard/test/route_mass.cpp).
//
// So the ring's returns within keepM_ of memory are remembered where they were, in
// the position estimate's frame, for as long as the aircraft is near them; and when
// the nearest is inside nearM the command loses what takes it closer and gains a
// slow step away. Between two walls it goes to the middle.
//
// Short memory on purpose: over the few metres it covers, the estimate's drift is
// centimetres. A jump of the estimate empties it.
#include <algorithm>
#include <cmath>
#include <vector>

#include "control_types.hpp"
#include "world_model.hpp"

class NearGuard {
public:
    struct Params {
        bool  on       = true;
        float nearM    = 0.55f;   // a surface this near the centre: away from it...
        float clearM   = 0.70f;   // ...until it is this far
        float gain     = 1.2f;    // m/s per metre too near
        float maxMps   = 0.3f;
        float memoryM  = 2.5f;    // returns farther than this are not kept
        float forgetM  = 4.f;
        double staleS  = 0.5;     // a ring older than this is not read
        double keepS   = 90;
        float jumpM    = 0.5f;    // the estimate moved this much in one tick: start over
    };
    NearGuard() = default;
    explicit NearGuard(const Params& p) : p_(p) {}

    void reset() { pts_.clear(); had_ = false; active_ = false; nearest_ = 1e9f; }
    bool active() const { return active_; }
    float nearestM() const { return nearest_; }

    // The command, kept off what is near. mpsPerStick: what a full stick does.
    ControlCmd step(const WorldState& s, ControlCmd c, float mpsPerStick) {
        if (!p_.on || !s.estValid) { reset(); return c; }
        if (had_ && std::hypot(s.estPe - lastE_, s.estPn - lastN_) > p_.jumpM) pts_.clear();
        had_ = true; lastE_ = s.estPe; lastN_ = s.estPn;
        remember_(s);

        // Nearest, and nearest on the other side of the aircraft.
        const P* a = nullptr;
        float da = 1e9f;
        for (const P& q : pts_) {
            const float d = std::hypot(q.e - float(s.estPe), q.n - float(s.estPn));
            if (d < da) { da = d; a = &q; }
        }
        nearest_ = da;
        if (!a || da > (active_ ? p_.clearM : p_.nearM) || da < 1e-3f) { active_ = false; return c; }
        active_ = true;
        const float ue = (float(s.estPe) - a->e) / da, un = (float(s.estPn) - a->n) / da;   // away
        float db = 1e9f;
        for (const P& q : pts_) {
            const float e = q.e - float(s.estPe), n = q.n - float(s.estPn), d = std::hypot(e, n);
            if (d < db && d > 1e-3f && (e * ue + n * un) / d > 0.5f) db = d;
        }
        const float push = std::min(p_.maxMps, p_.gain * std::max(0.f, (p_.clearM - da) - std::max(0.f, p_.clearM - db)));

        const float yaw = s.vehYawDeg * 3.14159265f / 180.f, sy = std::sin(yaw), cy = std::cos(yaw);
        const float k = std::max(0.1f, mpsPerStick);
        const float f = c.pitch * k, r = c.roll * k;
        float ve = sy * f + cy * r, vn = cy * f - sy * r;
        const float in = ve * ue + vn * un;            // < 0: the command goes at it
        if (in < 0) { ve -= in * ue; vn -= in * un; }
        ve += push * ue; vn += push * un;
        c.pitch = std::clamp((sy * ve + cy * vn) / k, -1.f, 1.f);
        c.roll  = std::clamp((cy * ve - sy * vn) / k, -1.f, 1.f);
        return c;
    }

private:
    struct P { float e, n; double t; };
    void remember_(const WorldState& s) {
        pts_.erase(std::remove_if(pts_.begin(), pts_.end(), [&](const P& q) {
            return s.tickMonoS - q.t > p_.keepS || std::hypot(q.e - s.estPe, q.n - s.estPn) > p_.forgetM;
        }), pts_.end());
        if (s.voxProxN <= 0 || s.voxProxStampS == ringT_ || s.tickMonoS - s.voxProxStampS > p_.staleS) return;
        ringT_ = s.voxProxStampS;
        const float bin = 360.f / float(s.voxProxN);
        const int N = std::min(s.voxProxN, int(WorldState::kProxBins));
        // SEEN PAST: a remembered point the ring now looks through is not there.
        pts_.erase(std::remove_if(pts_.begin(), pts_.end(), [&](const P& q) {
            const float e = q.e - float(s.estPe), n = q.n - float(s.estPn), d = std::hypot(e, n);
            const float b = std::atan2(e, n) * 180.f / 3.14159265f - s.vehYawDeg;
            const int i = ((int(std::lround(b / bin)) % N) + N) % N;
            const auto past = [&](int j) { const float x = s.voxProx[(j + N) % N]; return x > d + 0.4f; };
            return d > 0.3f && past(i - 1) && past(i) && past(i + 1);
        }), pts_.end());
        for (int i = 0; i < N; ++i) {
            const float d = s.voxProx[i];
            if (d <= 0.f || d > p_.memoryM) continue;
            const float b = (s.vehYawDeg + float(i) * bin) * 3.14159265f / 180.f;
            const P q{float(s.estPe) + d * std::sin(b), float(s.estPn) + d * std::cos(b), s.tickMonoS};
            bool known = false;
            for (P& o : pts_)
                if (std::hypot(o.e - q.e, o.n - q.n) < 0.10f) { o = q; known = true; break; }
            if (!known && pts_.size() < 600) pts_.push_back(q);
        }
    }
    Params p_;
    std::vector<P> pts_;
    double lastE_ = 0, lastN_ = 0, ringT_ = -1e9;
    bool had_ = false, active_ = false;
    float nearest_ = 1e9f;
};
