#include "mission.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kPi = 3.14159265358979323846f;
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float wrap180(float d) {                        // -> (-180, 180]
    while (d > 180.f)  d -= 360.f;
    while (d <= -180.f) d += 360.f;
    return d;
}
}  // namespace

const char* MissionController::phaseName(Phase p) {
    switch (p) {
        case Phase::SETTLE: return "SETTLE";
        case Phase::THINK:  return "THINK";
        case Phase::SCAN:   return "SCAN";
        case Phase::MOVE:   return "MOVE";
        case Phase::ARRIVE: return "ARRIVE";
        case Phase::STUCK:  return "STUCK";
    }
    return "?";
}

// Record one failed navigation attempt and report whether the aircraft is now
// stuck. "Stuck" is defined by NET displacement, not by any single phase timing:
// an anchor is dropped where the trouble starts, and every attempt that ends
// still within stuckEscapeM of it increments the tally. The instant the aircraft
// gets farther than that from the anchor it has genuinely relocated, so the
// anchor jumps forward and the tally clears. Only a true limit cycle — pinned
// within a small radius across stuckSweeps attempts — trips it. Robust to the
// funnel failure where the corridor momentarily reads "open" and the aircraft
// twitches back and forth without ever escaping.
bool MissionController::tallyStuck_(float e, float n) {
    if (!haveAnchor_) { stuckAnchorE_ = e; stuckAnchorN_ = n; haveAnchor_ = true; }
    if (std::hypot(e - stuckAnchorE_, n - stuckAnchorN_) > p_.stuckEscapeM) {
        stuckAnchorE_ = e; stuckAnchorN_ = n; scanFails_ = 0;   // real progress
        return false;
    }
    return ++scanFails_ >= p_.stuckSweeps;
}

void MissionController::enable(bool on) {
    enabled_ = on;
    phase_   = Phase::SETTLE;    // always (re)start stopped — think before moving
    tPhase_  = 0.f;
    haveWp_  = false;
    roundSign_ = 0.f;
    scanDir_ = 0.f;
    scanFails_ = 0;
    haveAnchor_ = false;
    landing_ = false;            // (health_.hadGnss stays: a script enables this per step)
    if (on) {                          // fresh occupancy grid per mission (P5b)
        p_.map.robotR = p_.planBerthM; // route with a wider berth than live safety
        map_ = LocalMap(p_.map);
        mapStampS_ = -1e9; mapPlanOk_ = false;
    }
}

// P5b — integrate the live corridor scan into the occupancy grid and (re)plan a
// global route toward the goal bearing. The grid remembers obstacles the live
// FoV has forgotten, so the planner routes AROUND one sitting on the direct
// path (the reactive layer's local-minimum failure). Only runs on a fresh
// scan; a stale scan would pollute the map with observations from a dead
// perception tier. Sets s.planValid / s.planBearing for the steering + display.
void MissionController::updateMap_(WorldState& s) {
    s.planValid = false;
    if (!p_.useMap || s.corridorScanN < 1) return;
    if (!s.corridorFresh(p_.corridorStaleSec)) return;
    // ONCE PER SCAN. A scan stays fresh for up to 0.8 s, and was integrated
    // again on every tick of it -- at the heading of the moment, which smears
    // a wall while turning -- with a search of the whole grid each time.
    if (s.corridorStampS != mapStampS_ || s.missionGoalBearing != mapGoal_) {
        if (s.corridorStampS != mapStampS_)
            map_.integrate(s.estPe, s.estPn, s.vehYawDeg, s.corridorScan,
                           s.corridorScanN, s.corridorScanFovDeg, s.corridorScanMaxM);
        mapStampS_ = s.corridorStampS;
        mapGoal_ = s.missionGoalBearing;
        mapPlanOk_ = map_.plan(s.estPe, s.estPn, s.missionGoalBearing, mapPlan_);
    }
    if (mapPlanOk_) {
        s.planValid   = true;
        s.planBearing = mapPlan_;
    }
}

// Commit a waypoint one step ahead. Head toward the OPERATOR'S GOAL bearing, but
// deflect toward the open corridor when the direct path is blocked, so it goes
// AROUND obstacles while trending toward the goal. The goal is clamped to the
// sensor FoV (can only verify "open" within it) so the drone turns toward a
// side/behind goal gradually, sensing as it goes.
float MissionController::desiredBearing_(const WorldState& s) const {
    // P5b: the occupancy-grid planner supplies a smarter GOAL bearing — routed
    // around obstacles the grid has seen but the live FoV has forgotten, so the
    // goal term no longer pulls back through an obstacle on the direct path (the
    // reactive local-minimum). The live corridor blend below still handles local
    // avoidance around what's actually in front right now.
    const float goalBearing = (p_.useMap && s.planValid) ? s.planBearing
                                                         : s.missionGoalBearing;
    const float goalRel     = wrap180(goalBearing - s.vehYawDeg);
    const float goalClamped = clampf(goalRel, -p_.hFovDeg * 0.5f, p_.hFovDeg * 0.5f);
    const float corridorRel = s.corridorOffset * (p_.hFovDeg * 0.5f);   // vetted-open dir
    const float deflect     = clampf(std::fabs(s.corridorOffset), 0.f, 1.f);

    // The corridor direction is the only heading perception has certified as
    // open. Head to the GOAL only while the way ahead is essentially clear
    // (deflect≈0); as the corridor swings aside to avoid an obstacle, the goal's
    // influence falls off QUADRATICALLY so the heading tracks the vetted-open
    // direction instead of cutting the corner back toward the obstacle.
    float goalW = 1.f - deflect;
    goalW *= goalW;
    float relBearing = goalW * goalClamped + (1.f - goalW) * corridorRel;

    // Hard safety clamp: never steer LESS deflected than the corridor while it is
    // actively avoiding — that region is on the obstacle side and was not
    // certified open. (No effect when the corridor is clear ahead.)
    if (corridorRel < 0.f) relBearing = std::min(relBearing, corridorRel);
    if (corridorRel > 0.f) relBearing = std::max(relBearing, corridorRel);

    return s.vehYawDeg + relBearing;                                  // deg, 0=N
}

void MissionController::commitWaypoint_(const WorldState& s) {
    const float b = desiredBearing_(s) * kPi / 180.f;
    legE_   = s.estPe;                            // leg start — gates leg length
    legN_   = s.estPn;
    wpE_    = s.estPe + stepFor_(s) * std::sin(b);   // ENU east (display target)
    wpN_    = s.estPn + stepFor_(s) * std::cos(b);   // ENU north
    haveWp_ = true;
}

ControlCmd MissionController::update(WorldState& s, float dt) {
    ControlCmd c;
    c.valid = true;                 // we always command something (hover or move)
    tPhase_ += dt;
    s.missionActive = true;

    // GNSS LOST, while flying on it: no new legs, and DOWN. ArduPilot's
    // EKF_STATUS says nothing for 7-8 s after a position source goes
    // (measured in SITL, kestrel sitl --fault gps-lost: variances ~0 and flags
    // unchanged until its own timeout), and in that window the mission
    // committed fresh legs on dead reckoning. GPS_RAW_INT's fix type drops
    // within a second. Only once there HAS been a 3D fix.
    // HOLDING IS NOT HOLDING without a position: it used to hover here and
    // leave the landing to the FC's EKF failsafe, ~14 s later, and in that
    // time the aircraft dead-reckoned 3.5-6 m (SITL truth, 4 runs) -- into a
    // wall of the gallery 2 times in 7 in CI. So it asks the FC to LAND now,
    // what that failsafe would do, without the wait.
    // ONLY IF THE FC FLIES ON IT (fcFliesOnGps): a GPS fitted to be logged
    // loses its fix under trees while the VIO's position is fine.
    // COMMITTED ONCE BEGUN, until disarmed or a mode change (enable()): a fix
    // that flickers back must not turn a landing into a leg. And withdrawn
    // when disarmed: left standing, it would land the NEXT flight.
    // Before the estimate check: losing both at once is still a lost GPS.
    if (landing_ && !s.vehArmed) {
        landing_ = health_.hadGnss = false;
        s.fcRequest = WorldState::FcRequest::NONE;
    }
    // The checks themselves are PositionHealth, which ScriptMode runs for the
    // steps that never come through here.
    const PositionHealth::State ph = health_.check(s, p_.maxFcEkfVar, p_.maxEphM, p_.maxStarvedS);
    const bool lostGnss = ph == PositionHealth::GNSS_LOST;
    landing_ = landing_ || (lostGnss && s.vehArmed);
    if (landing_ || lostGnss) {
        phase_ = Phase::SETTLE; tPhase_ = 0.f;
        s.missionPhase = landing_ ? "LAND(gnss)" : "SETTLE(gnss)";
        if (landing_) s.fcRequest = WorldState::FcRequest::LAND;
        return c;                   // hover until the FC is in LAND
    }

    // Without a position estimate we cannot do waypoint nav — hold a safe hover.
    if (ph == PositionHealth::NO_ESTIMATE) {
        phase_ = Phase::SETTLE; tPhase_ = 0.f;
        s.missionPhase = "SETTLE(no-est)";
        c.yaw = lookAwayYaw(s, ph, p_.scanYawRate);
        return c;                   // all-zero = hover
    }

    // THE FC'S ESTIMATOR IS FAILING (Params::maxFcEkfVar): whatever this
    // aircraft believes, the FC is the one flying the velocity commands, and
    // it cannot hold a position it does not have.
    if (ph == PositionHealth::FC_EKF || ph == PositionHealth::FC_STARVED) {
        phase_ = Phase::SETTLE; tPhase_ = 0.f;
        s.missionPhase = ph == PositionHealth::FC_EKF ? "SETTLE(fc-ekf)" : "SETTLE(fc-starved)";
        c.yaw = lookAwayYaw(s, ph, p_.scanYawRate);
        return c;                   // hover; ArduPilot's EKF failsafe lands it
    }

    // Valid-but-degraded is not flyable either: the filter keeps estValid while
    // coasting GPS-denied and its uncertainty grows without bound. Legs are
    // flown on this position, so gate on the uncertainty itself.
    if (ph == PositionHealth::DEGRADED) {
        phase_ = Phase::SETTLE; tPhase_ = 0.f;
        s.missionPhase = "SETTLE(est-degraded)";
        return c;                   // hover until the estimate recovers
    }

    // Armed but waiting for the operator to press GO — hover in place. Toggling
    // GO off mid-leg drops straight back to a hover here too.
    if (!s.missionGo) {
        phase_ = Phase::SETTLE; tPhase_ = 0.f;
        s.missionPhase = "ARMED";
        return c;                   // hover until GO
    }

    updateMap_(s);   // P5b: accumulate the grid + (re)plan the global route

    switch (phase_) {
        case Phase::SETTLE: {
            // Hover; leave once settled AND a minimum think window has elapsed.
            const bool settled = s.estSpeed < p_.settleSpeedMs;
            if (tPhase_ >= p_.settleSec && settled) {
                phase_ = Phase::THINK; tPhase_ = 0.f;
            }
            break;                  // hover (all-zero)
        }
        case Phase::THINK: {
            if (p_.useVoxel) { thinkVoxel_(s); break; }
            // Read the (think-tier) plan and commit a leg. A FRESH corridor is
            // required to do anything but hover: valid-but-stale is a latched
            // value from a stalled perception tier, not a plan. Fresh + open →
            // move; fresh + blocked → rotate to look around; stale/none → settle.
            const bool fresh = s.corridorFresh(p_.corridorStaleSec);
            if (fresh && s.corridorOpen >= p_.minOpenToMove) {
                commitWaypoint_(s);
                phase_ = Phase::MOVE; tPhase_ = 0.f;
            } else if (fresh) {
                phase_ = Phase::SCAN; tPhase_ = 0.f; scanDir_ = 0.f;  // cornered -> turn to look
            } else {
                phase_ = Phase::SETTLE; tPhase_ = 0.f;   // no live data -> re-settle
            }
            break;                  // hover this tick
        }
        case Phase::SCAN: {
            if (p_.useVoxel) { scanVoxel_(s, c); break; }
            // Rotate in place (no translation) toward the openest side until a
            // corridor opens up ahead, then re-plan. Give up after ~a full turn.
            // Scanning blind is pointless — stale perception drops us to SETTLE.
            if (!s.corridorFresh(p_.corridorStaleSec)) {
                phase_ = Phase::SETTLE; tPhase_ = 0.f; scanDir_ = 0.f;
                break;
            }
            if (s.corridorOpen >= p_.minOpenToMove) {
                phase_ = Phase::THINK; tPhase_ = 0.f; scanDir_ = 0.f;  // opening found -> commit
                break;                                   // hover this tick
            }
            if (tPhase_ >= p_.scanTimeoutSec) {
                // Full sweep found no opening — one failed attempt. If the aircraft
                // has been pinned near the same spot for stuckSweeps attempts it is
                // genuinely boxed in: latch STUCK. Otherwise re-settle and retry.
                scanDir_ = 0.f; tPhase_ = 0.f;
                phase_ = tallyStuck_(s.estPe, s.estPn) ? Phase::STUCK : Phase::SETTLE;
                break;
            }
            // LATCH one sweep direction for the whole SCAN, then hold it. Choosing
            // per-tick was a livelock: when the grid route (planBearing) is itself
            // blocked and lands within the |e|<3 deadband of the nose, `dir` flips
            // every tick and the aircraft just jitters ~+/-3 on a dead bearing,
            // never sweeping to the real opening. Pick the start side ONCE — toward
            // the route if it points clearly off-axis (the planner knows from memory
            // where the opening is), else keep rounding the obstacle the reactive
            // way — then commit, so the nose sweeps across every bearing until one
            // opens ahead. SCAN's job is to find an opening, not to align with a
            // blocked plan.
            if (scanDir_ == 0.f) {
                if (p_.useMap && s.planValid) {
                    const float e = wrap180(s.planBearing - s.vehYawDeg);
                    scanDir_ = (std::fabs(e) < 3.f) ? (roundSign_ != 0.f ? roundSign_ : -1.f)
                                                    : (e >= 0.f ? 1.f : -1.f);
                } else {
                    scanDir_ = (roundSign_ != 0.f)         ? roundSign_
                             : (s.corridorOffset > 0.02f)  ?  1.f
                             : (s.corridorOffset < -0.02f) ? -1.f : -1.f;
                }
            }
            c.yaw = scanDir_ * p_.scanYawRate;
            break;                  // yaw only, no pitch
        }
        case Phase::MOVE: {
            if (p_.useVoxel) { moveVoxel_(s, c); break; }
            // Leg ends after stepM travelled (then stop & re-SLAM), on timeout,
            // when the way ahead closes below the keep threshold — or when the
            // corridor goes STALE mid-leg (perception died: flying blind → stop).
            const float legDist = std::hypot(s.estPe - legE_, s.estPn - legN_);
            const bool  fresh   = s.corridorFresh(p_.corridorStaleSec);
            const bool  blocked = fresh && s.corridorOpen < p_.minOpenToKeep;
            const bool  blind   = !fresh;

            if (legDist >= stepFor_(s) || tPhase_ >= p_.moveTimeoutSec || blocked || blind) {
                phase_ = Phase::ARRIVE; tPhase_ = 0.f;
                break;              // hover this tick
            }
            // RE-STEER LIVE toward the current goal+corridor blend (reactive
            // avoidance) — not a blind run at a frozen waypoint. Cruise forward,
            // scaled by how open it is so it slows as clearance tightens.
            const float desired = desiredBearing_(s);                 // deg, 0=N
            const float err     = wrap180(desired - s.vehYawDeg);
            c.yaw   = clampf(p_.kpYaw * (err / 90.f), -p_.maxYawStick, p_.maxYawStick);
            const float openScale = s.corridorValid
                ? clampf(s.corridorOpen, 0.3f, 1.f) : 0.6f;
            c.pitch = p_.cruise * openScale;
            // Remember which way we're rounding the obstacle (the corridor's
            // deflection side); forget it once the way ahead is clearly open
            // again (obstacle passed). This steers the scan out of a dead-end.
            if (std::fabs(s.corridorOffset) > 0.3f)
                roundSign_ = s.corridorOffset < 0.f ? -1.f : 1.f;
            else if (s.corridorOpen > 0.6f && std::fabs(s.corridorOffset) < 0.1f)
                roundSign_ = 0.f;
            // Keep the displayed leg target following the live heading.
            const float b = desired * kPi / 180.f;
            wpE_ = s.estPe + stepFor_(s) * std::sin(b);
            wpN_ = s.estPn + stepFor_(s) * std::cos(b);
            break;
        }
        case Phase::ARRIVE: {
            // A leg (real, or a phantom-open nudge) just ended — count it as an
            // attempt. If the aircraft has been pinned near the same spot for
            // stuckSweeps attempts, latch STUCK instead of thinking again.
            phase_ = tallyStuck_(s.estPe, s.estPn) ? Phase::STUCK : Phase::SETTLE;
            tPhase_ = 0.f;
            break;                  // hover
        }
        case Phase::STUCK: {
            // Boxed in for real — hold a stationary hover and STAY PUT. No sweeping,
            // no translation, no auto-recovery: a deterministic controller in a
            // static world would only re-derive the same "no opening" forever, and a
            // momentary phantom-open reading must not un-stick it. Raises STUCK on
            // the telemetry phase for the operator; cleared only by a fresh mission
            // (enable) or the operator taking over. The honest failure mode.
            break;                  // hover (all-zero command)
        }
    }

    s.missionPhase = phaseName(phase_);
    s.missionWpE   = wpE_;
    s.missionWpN   = wpN_;
    return c;
}

// ------------------------------------------------------------ voxel layer
//
// THINK: act only on a fresh map that has had frames enough to mark anything.
// Fresh and young -> keep hovering (the map is still filling); fresh, mature
// and a certified leg worth flying -> commit it; fresh, mature and nothing ->
// turn to look. Stale -> re-settle, exactly as the corridor path does.
void MissionController::thinkVoxel_(const WorldState& s) {
    if (!s.voxFresh(p_.voxStaleSec)) {
        // The module starts a NEW map on entry to THINK (SETTLE is not a
        // vantage -- voxel_nav.hpp), so the first result of this vantage is
        // up to a frame away. Give it the stale window before calling it dead.
        if (tPhase_ > p_.voxStaleSec) { phase_ = Phase::SETTLE; tPhase_ = 0.f; }
        return;
    }
    if (s.voxFrames < p_.voxMinFrames) return;     // still filling: hover, wait
    if (!s.voxFresh(p_.voxCommitSec)) return;      // no decision on an old result: hover
    // On a glide the certificate is ALONG the slope; legs, caps and the
    // waypoint are horizontal, so convert at the boundary.
    const float ce = std::cos(s.missionGlideDeg * kPi / 180.f);
    const float len = std::min(stepFor_(s), (s.voxLegFreeM - p_.voxStopMarginM) * ce);
    // The certificate alone decides. It is independent evidence: a straight
    // leg the map confirms free is flyable even when no curved primitive at
    // the planner's speeds survived, and `blocked` with no leg means no leg.
    if (legWorthIt_(s, len) && legTowardGoal_(s)) {
        awayOk_ = false;
        legBearing_ = s.voxLegBearingDeg;
        legLenM_    = len;
        legE_ = s.estPe; legN_ = s.estPn;
        legGlideDeg_ = s.missionGlideDeg;
        legAlt0_ = s.vehAltM;
        const float b = legBearing_ * kPi / 180.f;
        wpE_ = s.estPe + legLenM_ * std::sin(b);
        wpN_ = s.estPn + legLenM_ * std::cos(b);
        haveWp_ = true;
        phase_ = Phase::MOVE; tPhase_ = 0.f;
    } else {
        phase_ = Phase::SCAN; tPhase_ = 0.f; scanDir_ = 0.f;
    }
}

// SCAN: yaw in place. Rotation about a fixed point keeps the voxel map honest
// -- attitude describes it completely -- so the map ACCUMULATES through the
// turn rather than restarting, and a leg found mid-sweep is certified against
// everything seen so far. Same timeout and stuck accounting as the corridor.
void MissionController::scanVoxel_(const WorldState& s, ControlCmd& c) {
    if (!s.voxFresh(p_.voxStaleSec)) {
        phase_ = Phase::SETTLE; tPhase_ = 0.f; scanDir_ = 0.f;
        return;
    }
    const float len = std::min(stepFor_(s), (s.voxLegFreeM - p_.voxStopMarginM) *
                                            std::cos(s.missionGlideDeg * kPi / 180.f));
    if (s.missionGoalValid && tPhase_ >= 0.5f * p_.scanTimeoutSec) awayOk_ = true;
    if (s.voxFrames >= p_.voxMinFrames && s.voxFresh(p_.voxCommitSec) && legWorthIt_(s, len) &&
        legTowardGoal_(s)) {
        phase_ = Phase::THINK; tPhase_ = 0.f; scanDir_ = 0.f;   // commit next tick
        return;
    }
    if (tPhase_ >= p_.scanTimeoutSec) {
        scanDir_ = 0.f; tPhase_ = 0.f;
        phase_ = tallyStuck_(s.estPe, s.estPn) ? Phase::STUCK : Phase::SETTLE;
        return;
    }
    if (scanDir_ == 0.f) {
        // Toward the goal's side when there is one: the leg wanted is there.
        if (s.missionGoalValid) {
            float d = s.missionGoalBearing - s.vehYawDeg;
            while (d > 180.f) d -= 360.f;
            while (d <= -180.f) d += 360.f;
            scanDir_ = d >= 0.f ? 1.f : -1.f;
        } else {
            scanDir_ = (roundSign_ != 0.f) ? roundSign_ : -1.f;
        }
    }
    c.yaw = scanDir_ * p_.scanYawRate;
}

// MOVE: fly the certified leg and nothing else. Turn onto its bearing first --
// the certificate covers that line, not the arc a pitching, yawing aircraft
// would sweep while turning -- then go. The leg does NOT re-steer: the voxel
// layer is blind while translating by design, and re-steering off the
// certified line is flying through space nobody checked. The corridor, if one
// is running, can still stop it.
void MissionController::moveVoxel_(const WorldState& s, ControlCmd& c) {
    const float legDist = std::hypot(s.estPe - legE_, s.estPn - legN_);
    const bool  blocked = s.corridorFresh(p_.corridorStaleSec) &&
                          s.corridorOpen < p_.minOpenToKeep;
    if (legDist >= legLenM_ || tPhase_ >= p_.moveTimeoutSec || blocked) {
        phase_ = Phase::ARRIVE; tPhase_ = 0.f;
        return;
    }
    const float err = wrap180(legBearing_ - s.vehYawDeg);
    c.yaw = clampf(p_.kpYaw * (err / 90.f), -p_.maxYawStick, p_.maxYawStick);
    if (std::fabs(err) <= p_.voxAlignDeg) {
        const float left = std::max(0.f, legLenM_ - legDist);
        const float k = p_.voxSlowM > 0.f ? std::sqrt(left / p_.voxSlowM) : 1.f;
        c.pitch = p_.cruise * clampf(k, p_.voxSlowMin, 1.f);
    }
    // ON A GLIDE, the height follows the certified slope: where the leg is
    // along it, that far down (or up) from where it began.
    if (legGlideDeg_ != 0.f) {
        const float want = legAlt0_ + legDist * std::tan(legGlideDeg_ * kPi / 180.f);
        c.throttle = clampf(0.8f * (want - s.vehAltM), -0.6f, 0.6f);
    }
}
