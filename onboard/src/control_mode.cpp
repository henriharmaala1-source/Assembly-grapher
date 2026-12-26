#include "control_mode.hpp"

#include <algorithm>

void ModeManager::add(std::unique_ptr<IControlMode> m) {
    if (!m) return;
    if (!active_) active_ = m.get();     // first registered becomes the default
    modes_.push_back(std::move(m));
}

bool ModeManager::select(const std::string& name, WorldState& s) {
    for (auto& m : modes_) {
        if (name == m->name()) {
            if (active_ == m.get()) return true;
            if (active_) active_->onExit(s);
            // What the old mode asked of the FC goes with it: a LAND left
            // standing would override every mode chosen after it.
            s.fcRequest = WorldState::FcRequest::NONE;
            active_ = m.get();
            active_->onEnter(s);
            if (battRth_) { battRth_ = false; battOverruled_ = true; }
            return true;
        }
    }
    return false;   // unknown mode name — caller keeps the current mode
}

IControlMode* ModeManager::find(const std::string& name) const {
    for (const auto& m : modes_)
        if (name == m->name()) return m.get();
    return nullptr;
}

std::vector<std::string> ModeManager::names() const {
    std::vector<std::string> out;
    out.reserve(modes_.size());
    for (const auto& m : modes_) out.emplace_back(m->name());
    return out;
}

ControlCmd ModeManager::tick(WorldState& s, const ControlCtx& ctx, bool& rthTrigger) {
    rthTrigger = false;

    // ---- safety layer 1: failsafe → iNAV RTH (the OS releases control) ------
    const bool below = s.vehLink && s.vehArmed && s.vehBattery < p_.rtlBattPct;
    battLowS_ = below ? battLowS_ + std::max(0.f, ctx.dt) : 0.f;
    if (s.vehLink && !s.vehArmed) battRth_ = battOverruled_ = false;
    if (battLowS_ >= p_.rtlBattSec && !battOverruled_) battRth_ = true;
    // A LANDING IN PROGRESS IS ALREADY THE ANSWER: replacing it with a return
    // would climb, and fly home, on the pack that is running out.
    const bool landing = s.fcRequest == WorldState::FcRequest::LAND;
    if (abort_ || (battRth_ && !landing)) {
        rthTrigger   = true;
        s.opMode     = "RTH";
        s.behavior   = Behavior::RTL;
        s.modeReason = abort_ ? "operator abort" : "low battery";
        ControlCmd c; c.valid = false;      // hand the aircraft to iNAV's RTH
        return c;
    }

    if (!active_) { s.opMode = "none"; ControlCmd c; c.valid = false; return c; }

    // ---- safety layer 2: obstacle reflex for motion modes → HOLD (stop) ----
    // Freshness, not just validity: a corridor latched by a stalled/dead think
    // thread must not count as perception. Suppressed for modes that run their
    // own avoidance (they keep their own standoff and must be free to move at
    // low openness to round obstacles).
    const bool fresh       = s.corridorFresh(p_.corridorStaleSec);
    const bool obstacle    = fresh && s.corridorOpen < p_.blockedOpen;
    const bool wantsReflex = active_->isMotion() && !active_->ownsObstacleAvoidance();
    if (wantsReflex && obstacle) {
        s.opMode     = active_->name();
        s.behavior   = Behavior::HOLD;
        s.modeReason = "obstacle -> HOLD";
        return ctx.controller->compute(s, Behavior::HOLD, ctx.frameW, ctx.frameH);
    }

    // ---- active mode --------------------------------------------------------
    s.opMode   = active_->name();
    s.behavior = active_->heatBehavior();
    // A motion mode flying with no (or stale) obstacle perception has NO reflex
    // protecting it — surface that instead of failing silent.
    s.modeReason = (wantsReflex && !fresh) ? "no obstacle perception" : "";
    const ControlCmd c = active_->update(s, ctx);
    // A mode that asked for the FC's own return takes the failsafe's path to
    // it -- one RTH mechanism, not two.
    if (s.fcRequest == WorldState::FcRequest::RTL) {
        rthTrigger = true;
        s.behavior = Behavior::RTL;
        ControlCmd r; r.valid = false;
        return r;
    }
    return c;
}
