#pragma once
// ---------------------------------------------------------------------------
// ProxGroundHold -- the obstacle ring held back while the aircraft is on the
// ground, so ArduPilot's proximity pre-arm check does not refuse to arm on
// the terrain at the edge of a low camera's view.
//
// THE PROBLEM, measured (nav-sim/docs/hd_worlds_testing.md): in the woodland,
// SITL refused to arm for 120 s -- "Arm: Proximity 320 deg, 0.45m (want >
// 0.6m)". Sitting on the ground the D435i is ~0.3 m up, and rolling ground at
// the edge of its 87 deg view lands in the ring at 0.45 m. On the aircraft
// that is no take-off from rough ground or undergrowth.
//
// WHY NOT ARMING_SKIPCHK. ArduPilot 4.7 made arming checks skippable one by
// one, but this check has no bit of its own: it is filed under PARAMETERS
// (AP_Arming_Copter::proximity_checks, Check::PARAMETERS), so skipping it
// skips every parameter sanity check too. And the ring cannot just stop:
// with no OBSTACLE_DISTANCE for 500 ms the proximity sensor reports "No Data"
// and THAT refuses to arm.
//
// SO: keep sending, with every bearing "no reading" (65535 on the wire --
// unknown, never "clear", the same rule as everywhere here), until the
// aircraft is armed AND `releaseAltM` above its take-off point. Then the real
// ring, latched until it disarms, so it never blanks again near the ground on
// the way down or over a dip.
//
// WHAT IT COSTS: ArduPilot's "something within 0.6 m" refusal at arming time
// -- a hand on the frame, a wall beside the props. It is OFF unless asked for
// (kestrel --prx-ground-hold, nav.prx_ground_hold; kestrel sitl --prx-hold),
// because whether to trade that for taking off from rough ground is the
// operator's decision, not this code's.
// ---------------------------------------------------------------------------

class ProxGroundHold {
public:
    void configure(bool on, float releaseAltM) {
        on_ = on;
        releaseAltM_ = releaseAltM;
        released_ = false;
    }
    bool enabled() const { return on_; }
    bool released() const { return released_; }

    // Each ring, before it is sent. While held, every bearing becomes "no
    // reading" (<= 0, which the sender writes as 65535). `relAltM` is height
    // above the take-off point (GLOBAL_POSITION_INT relative_alt). Returns
    // true when this ring was blanked.
    bool apply(float* distM, int n, bool armed, float relAltM) {
        if (!on_) return false;
        if (!armed) released_ = false;
        else if (relAltM >= releaseAltM_) released_ = true;
        if (released_) return false;
        for (int i = 0; i < n; ++i) distM[i] = -1.f;
        return true;
    }

private:
    bool  on_ = false;
    float releaseAltM_ = 1.0f;
    bool  released_ = false;
};
