#include "script_mode.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

using kms::CondOp;
using kms::Instr;
using kms::Op;
using kms::Target;

namespace {
constexpr double kPi = 3.14159265358979;
constexpr double kD2R = kPi / 180.0;
// Instantaneous instructions run back to back within a tick, up to this many:
// a loop of nothing but jumps cannot hold the fly loop.
constexpr int kMaxStepsPerTick = 100;

double wrap180(double d) {
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}
double wrap360(double d) {
    while (d >= 360.0) d -= 360.0;
    while (d < 0.0) d += 360.0;
    return d;
}
std::string fmt(const char* f, double a = 0, double b = 0) {
    char buf[160];
    std::snprintf(buf, sizeof buf, f, a, b);
    return buf;
}
}  // namespace

ScriptMode::ScriptMode() : ScriptMode(Params()) {}

ScriptMode::ScriptMode(Params p, ModeLookup lookup)
    : p_(p), lookup_(std::move(lookup)), mission_(p.mission) { p0_ = p; }

bool ScriptMode::load(const kms::Program& prog, std::string* err) {
    if (!kms::verify(prog, err)) return false;
    for (const Instr& in : prog.code)
        if (in.op == Op::RUN) {
            const std::string& m = prog.strings[size_t(in.text)];
            if (!lookup_ || !lookup_(m)) {
                if (err) *err = "line " + std::to_string(in.line) + ": this aircraft has no mode '" +
                                m + "'";
                return false;
            }
        }
    prog_ = prog;
    loaded_ = true;
    // WATCHED LABELS: every object the program names, remembered once seen.
    mem_.clear();
    auto watch = [&](int si) {
        if (si < 0) return;
        const std::string& l = prog_.strings[size_t(si)];
        for (const Memory& m : mem_) if (m.label == l) return;
        Memory m; m.label = l; mem_.push_back(m);
    };
    for (const kms::CondOp& c : prog_.condOps)
        if (c.kind == CondOp::SEEN || c.kind == CondOp::TRACKING || c.kind == CondOp::RANGE ||
            c.kind == CondOp::OBJDIST)
            watch(c.arg);
    for (const Instr& in : prog_.code)
        switch (in.op) {
            case Op::SEARCH: case Op::FACE: case Op::APPROACH: case Op::APPROACH_TO: case Op::TRACK:
            case Op::MARK_SEEN: case Op::ANCHOR: case Op::STEER: case Op::FOLLOW: case Op::PASS_OVER:
                watch(in.text); break;
            default: break;
        }
    reset_();
    status_ = "loaded \"" + prog_.name + "\"";
    return true;
}

bool ScriptMode::loadFile(const std::string& path, std::string* err) {
    kms::Program p;
    if (!kms::loadProgram(path, p, err)) return false;
    return load(p, err);
}

void ScriptMode::reset_() {
    p_ = p0_;
    for (Memory& m : mem_) { m.valid = false; m.stamp = -1e9; }
    started_ = finished_ = failed_ = false;
    pc_ = 0; savedPc_ = -1; inHandler_ = false;
    state_ = -1; trackReqT_ = -1;
    direct_ = false;
    braked_ = false; brakeClearT_ = 0; brakeAtM_ = -1.f;
    visited_.clear();
    gYaw_ = p_.yawPid; gStrafe_ = p_.strafePid; gVert_ = p_.divePid; gRange_ = p_.rangePid;
    gTrack_ = p_.trackPid;
    anchorT_ = -1; anchorLabel_.clear();
    fired_.assign(prog_.handlers.size(), false);
    regs_.assign(size_t(std::max(0, prog_.registers)), 0.0);
    places_.assign(prog_.targets.size(), Place());
    t_ = opT_ = opAux_ = noPosT_ = 0;
    near_ = NearGuard(p_.guard);
    route_ = LocalRoute(p_.route);
    creepM_ = 0.f; openT_ = 0;
    health_ = PositionHealth(); anchorStamp_ = -1e9; savedOp_ = Saved();
    opBegun_ = false;
    delegate_ = nullptr;
    missionOn_ = false;
}

void ScriptMode::onEnter(WorldState& s) {
    reset_();
    s.missionGo = false;              // armed: nothing moves before GO
    s.missionGoalValid = false; s.missionLegCapM = 0.f;
    s.fcRequest = WorldState::FcRequest::NONE;
    s.scriptActive = loaded_;
    status_ = loaded_ ? "armed: \"" + prog_.name + "\" -- waiting for GO"
                      : "no mission loaded (kestrel --script FILE.kmb)";
}

void ScriptMode::onExit(WorldState& s) {
    endOp_(s);
    mission_.enable(false);
    s.missionGo = false;
    s.missionGoalValid = false; s.missionLegCapM = 0.f;
    s.fcRequest = WorldState::FcRequest::NONE;
    s.scriptActive = false;
}

// --------------------------------------------------------------- places
void ScriptMode::start_(const WorldState& s) {
    started_ = true;
    trail_.clear();
    dead_.clear();
    retreat_ = false;
    Place& st = places_[0];
    st.set = true;
    st.e = s.estValid ? s.estPe : 0.0;
    st.n = s.estValid ? s.estPn : 0.0;
    st.refYaw = s.vehYawDeg;
    st.u = s.vehAltM;
    for (size_t i = 1; i < prog_.targets.size(); ++i) {
        const Target& t = prog_.targets[i];
        Place& p = places_[i];
        if (t.kind == Target::ENU) {
            p.set = true; p.e = st.e + t.x; p.n = st.n + t.y; p.refYaw = st.refYaw;
        } else if (t.kind == Target::GPS && s.vehFix >= 3) {
            // Equirectangular about the start: exact enough inside a fence of
            // a few hundred metres, and the frame estPe/estPn are in.
            const double dn = (t.x - s.vehLat) * 111320.0;
            const double de = (t.y - s.vehLon) * 111320.0 * std::cos(s.vehLat * kD2R);
            p.set = true; p.e = st.e + de; p.n = st.n + dn; p.refYaw = st.refYaw;
        } else if (t.kind == Target::START) {
            p = st;
        }
    }
}

bool ScriptMode::resolve_(int i, Place& out) const {
    if (i < 0 || i >= int(places_.size())) return false;
    const Target& t = prog_.targets[size_t(i)];
    if (t.kind == Target::OFFSET || t.kind == Target::REL) {
        Place b;
        if (!resolve_(t.base, b)) return false;      // bases point backwards: terminates
        out = b;
        if (t.kind == Target::OFFSET) { out.e += t.x; out.n += t.y; }
        else {
            const double h = b.refYaw * kD2R;        // x ahead, y right of the base's heading
            out.e += t.x * std::sin(h) + t.y * std::cos(h);
            out.n += t.x * std::cos(h) - t.y * std::sin(h);
        }
        return true;
    }
    out = places_[size_t(i)];
    return out.set;
}

bool ScriptMode::targetPos(int i, double& e, double& n) const {
    Place p;
    if (!started_ || !resolve_(i, p)) return false;
    e = p.e; n = p.n;
    return true;
}

// ------------------------------------------------------------ conditions
bool ScriptMode::cond_(int c, const WorldState& s) const {
    const kms::CondRange& r = prog_.conds[size_t(c)];
    bool st[64]; int sp = 0;
    auto cmp = [](uint8_t k, double a, double b) {
        switch (k) {
            case CondOp::LT: return a < b;
            case CondOp::LE: return a <= b;
            case CondOp::GT: return a > b;
            default:         return a >= b;
        }
    };
    for (int j = r.start; j < r.start + r.count && sp < 64; ++j) {
        const CondOp& o = prog_.condOps[size_t(j)];
        switch (o.kind) {
            case CondOp::TRUE_: st[sp++] = true; break;
            case CondOp::POSITIONED: st[sp++] = s.estValid; break;
            case CondOp::SEEN: {
                bool any = false;
                if (o.var & kms::FLAG_NEW) {
                    any = seen_(s, prog_.strings[size_t(o.arg)], ctx_, nullptr, nullptr, nullptr, true);
                } else if (s.tickMonoS - s.detStampS <= p_.detStaleSec) {
                    for (const Detection& d : s.detections)
                        any |= d.label == prog_.strings[size_t(o.arg)];
                }
                st[sp++] = any;
                break;
            }
            case CondOp::VAR: {
                double v = 0;
                switch (o.var) {
                    case CondOp::BATTERY: v = s.vehBattery * 100.0; break;
                    case CondOp::ALT:     v = s.vehAltM; break;
                    case CondOp::TIME:    v = t_; break;
                    case CondOp::SPEED:   v = s.vehGroundspeed; break;
                    default:              v = s.vehYawDeg; break;
                }
                st[sp++] = cmp(o.cmp, v, o.value);
                break;
            }
            case CondOp::DIST: {
                Place p;
                // An unknown place, or no position: the comparison is FALSE --
                // a distance nobody can measure satisfies nothing.
                st[sp++] = s.estValid && resolve_(o.arg, p) &&
                           cmp(o.cmp, std::hypot(p.e - s.estPe, p.n - s.estPn), o.value);
                break;
            }
            case CondOp::TRACKING: st[sp++] = tracking_(s, prog_.strings[size_t(o.arg)]); break;
            case CondOp::OBJDIST: {
                double e, n, u;
                st[sp++] = s.estValid && memory(prog_.strings[size_t(o.arg)], e, n, u) &&
                           cmp(o.cmp, std::hypot(e - s.estPe, n - s.estPn), o.value);
                break;
            }
            case CondOp::RANGE: {
                float d = -1.f;
                // Unseen, or seen with no range: FALSE either way -- a range
                // nobody can measure is not below anything.
                const bool vis = seen_(s, prog_.strings[size_t(o.arg)], ctx_, nullptr, nullptr, nullptr,
                                       false, nullptr, &d);
                st[sp++] = vis && d > 0.f && (o.cmp == CondOp::LT ? d < o.value
                                            : o.cmp == CondOp::LE ? d <= o.value
                                            : o.cmp == CondOp::GT ? d > o.value : d >= o.value);
                break;
            }
            case CondOp::NOT: st[sp - 1] = !st[sp - 1]; break;
            case CondOp::AND: --sp; st[sp - 1] = st[sp - 1] && st[sp]; break;
            case CondOp::OR:  --sp; st[sp - 1] = st[sp - 1] || st[sp]; break;
        }
    }
    return sp > 0 && st[sp - 1];
}

// ------------------------------------------------------------ detections
bool ScriptMode::seen_(const WorldState& s, const std::string& label, const ControlCtx& ctx,
                       float* offDeg, float* distM, float* fill, bool onlyNew,
                       cv::Rect* boxOut, float* losM) const {
    if (ctx.frameW <= 0 || ctx.frameH <= 0) return false;
    const bool detFresh = s.tickMonoS - s.detStampS <= p_.detStaleSec;
    const double f = (ctx.frameW * 0.5) / std::tan(p_.detHfovDeg * 0.5 * kD2R);
    // A detection's own line-of-sight range: MEASURED (depth in the box), else
    // its known height over its box height -- refused when the box is cut by
    // the frame edge, where its height is not the object's.
    //   1 measured depth   2 a DECLARED size   3 the ground plane (below)
    //   4 a typical size the compiler assumed -- a guess never beats geometry
    auto losOf = [&](const Detection& d, bool allowAssumed) -> double {
        if (d.rangeM > 0.f) return d.rangeM;
        bool assumed = false;
        const float hM = sizeOf_(d.label, &assumed);
        if (assumed && !allowAssumed) return -1.0;
        const bool cut = d.box.y <= 2 || d.box.y + d.box.height >= ctx.frameH - 2;
        if (hM > 0.f && !cut && d.box.height >= 8) {
            const double r = f * hM / d.box.height;
            if (r <= p_.maxRangeM) return r;
        }
        return -1.0;
    };
    float usedLos = -1.f;
    // Bearing off the nose, horizontal distance (< 0 unknown) and fill, for a
    // box with a known line-of-sight range or none.
    auto measure = [&](const cv::Rect& box, const Detection* det, double los, float& off,
                       float& dist, float& fl) {
        const double cx = box.x + box.width * 0.5 - ctx.frameW * 0.5;
        off = float(std::atan(cx / f) / kD2R);
        fl = float(box.height) / float(ctx.frameH);
        dist = -1.f;
        const double cy = box.y + box.height * 0.5 - ctx.frameH * 0.5;
        const double elCentre = p_.detTiltDeg - std::atan(cy / f) / kD2R;
        // RANGE is straight-line, to the box's centre -- what "4 m from it"
        // means from above; dist is its horizontal part, for positions.
        if (los > 0.0) { dist = float(los * std::cos(elCentre * kD2R)); usedLos = float(los); return; }
        // THE GROUND PLANE, for something standing on it: the box's bottom
        // edge is where it meets the ground, so its depression below the
        // horizon and the altitude give the distance. Refused near the
        // horizon, where it explodes, and without an altitude.
        const double yb = box.y + box.height - ctx.frameH * 0.5;
        const double dep = -(p_.detTiltDeg - std::atan(yb / f) / kD2R);   // + below
        if (s.vehAltM > 0.5f && dep > 3.0) {
            const double d = s.vehAltM / std::tan(dep * kD2R);
            if (d <= p_.maxRangeM) dist = float(d);
        }
        if (dist < 0.f && det) {                       // 4: the typical size, last
            const double la = losOf(*det, true);
            if (la > 0.0) dist = float(la * std::cos(elCentre * kD2R));
        }
        usedLos = dist > 0.f ? float(dist / std::max(0.05, std::cos(elCentre * kD2R))) : -1.f;
    };
    cv::Rect used;
    auto give = [&](float off, float dist, float fl) {
        if (boxOut) *boxOut = used;
        if (losM) *losM = usedLos;
        if (offDeg) *offDeg = off;
        if (distM) *distM = dist;
        if (fill) *fill = fl;
        return true;
    };

    if (onlyNew) {
        // ONLY WHAT HAS NOT BEEN VISITED: every fresh detection of the label,
        // most confident first, placed on the ground; the first whose place is
        // not within newRadiusM of one already marked for this label. One
        // whose place cannot be had counts as new -- nothing says otherwise.
        if (!detFresh) return false;
        std::vector<const Detection*> c;
        for (const Detection& d : s.detections) if (d.label == label) c.push_back(&d);
        std::sort(c.begin(), c.end(), [](const Detection* a, const Detection* b) {
            return a->confidence > b->confidence; });
        for (const Detection* d : c) {
            float off, dist, fl;
            measure(d->box, d, losOf(*d, false), off, dist, fl);
            used = d->box;
            bool visited = false;
            if (dist > 0.f && s.estValid) {
                const double b = (s.vehYawDeg + off) * kD2R;
                const double e = s.estPe + dist * std::sin(b), n = s.estPn + dist * std::cos(b);
                for (const auto& v : visited_)
                    if (v.label == label && std::hypot(v.e - e, v.n - n) < p_.newRadiusM) visited = true;
            }
            if (!visited) return give(off, dist, fl);
        }
        return false;
    }

    const Detection* best = nullptr;
    if (detFresh)
        for (const Detection& d : s.detections)
            if (d.label == label && (!best || d.confidence > best->confidence)) best = &d;
    float off, dist, fl;
    if (tracking_(s, label)) {
        // THE TRACKER'S BOX, fresh every frame, for the bearing. Range through
        // its scale change, anchored on the detector (TrackRef).
        const bool anchor = best && (best->box & s.targetBox).area() > 0;
        // The tracker has no ground contact point, so an assumed size is
        // better than nothing for anchoring it.
        const double dl = anchor ? losOf(*best, true) : -1.0;
        if (dl > 0.0) { tref_.valid = true; tref_.losM = dl; tref_.size0 = float(s.targetBox.height); }
        // Only cores that estimate SCALE can carry it between detections;
        // a fixed-size box would freeze the range at its anchor, silently.
        const std::string core = s.targetCore ? s.targetCore : "";
        const bool scales = core == "fused" || core == "csrt";
        double los = -1.0;
        if (dl > 0.0) los = dl;
        else if (tref_.valid && scales && s.targetBox.height > 0)
            los = tref_.losM * tref_.size0 / double(s.targetBox.height);
        measure(s.targetBox, anchor ? best : nullptr, los, off, dist, fl);
        used = s.targetBox;
        return give(off, dist, fl);
    }
    if (!best) return false;
    measure(best->box, best, losOf(*best, false), off, dist, fl);
    used = best->box;
    return give(off, dist, fl);
}

bool ScriptMode::measureObject_(const WorldState& s, const std::string& label,
                                const ControlCtx& ctx, double& e, double& n,
                                double& bearing, double* topU) const {
    float off = 0, d = -1;
    cv::Rect box;
    if (!s.estValid || !seen_(s, label, ctx, &off, &d, nullptr, false, &box) || !(d > 0.f))
        return false;
    bearing = wrap360(s.vehYawDeg + off);
    e = s.estPe + d * std::sin(bearing * kD2R);
    n = s.estPn + d * std::cos(bearing * kD2R);
    if (topU) {
        *topU = topHeight_(s, ctx, box, d);
        // STANDING ON THE GROUND, WITH A DECLARED HEIGHT: that height is its
        // top. From high above the box's top edge is the far edge of its
        // top face, not its top, and the geometric estimate runs high.
        bool assumed = true;
        const float hM = sizeOf_(label, &assumed);
        const double f = (ctx.frameW * 0.5) / std::tan(p_.detHfovDeg * 0.5 * kD2R);
        const double yb = box.y + box.height - ctx.frameH * 0.5;
        const double depBottom = -(p_.detTiltDeg - std::atan(yb / f) / kD2R);   // + below the horizon
        if (hM > 0.f && !assumed && depBottom > 3.0) *topU = hM;
    }
    return true;
}

double ScriptMode::topHeight_(const WorldState& s, const ControlCtx& ctx, const cv::Rect& box,
                              double distM) const {
    const double f = (ctx.frameW * 0.5) / std::tan(p_.detHfovDeg * 0.5 * kD2R);
    const double elTop = p_.detTiltDeg - std::atan((box.y - ctx.frameH * 0.5) / f) / kD2R;
    return std::max(0.0, double(s.vehAltM) + distM * std::tan(elTop * kD2R));
}

ControlCmd ScriptMode::crosshair_(const WorldState& s, const ControlCtx& ctx, double px,
                                  double py, float throttle) {
    // Horizontal angle of the crosshair off the nose, and the ELEVATION of
    // the ray through it: the camera's tilt plus its angle above centre.
    const double f = (ctx.frameW * 0.5) / std::tan(p_.detHfovDeg * 0.5 * kD2R);
    const double az = std::atan(px / f) / kD2R;
    const double el = p_.detTiltDeg - std::atan(py / f) / kD2R;
    aimValid_ = true; aimPx_ = px; aimPy_ = py;
    ControlCmd c = hover_();
    c.yaw = aimYaw_(float(az), ctx.dt);
    const float t = std::max(0.f, std::min(1.f, throttle));
    // Along the ray: its horizontal part forward (eased while turning onto
    // it), its vertical part up or down -- the floor still holds.
    c.pitch = t * float(std::cos(el * kD2R)) * std::max(0.f, 1.f - float(std::fabs(az)) / 30.f);
    float v = t * p_.mpsPerStick * float(std::sin(el * kD2R)) / std::max(0.1f, p_.vertMpsPerStick);
    v = std::max(-1.f, std::min(1.f, v));
    if (v < 0.f && (s.vehAltM <= p_.minAltM || !s.vehAltFresh())) v = 0.f;
    c.throttle = v;
    return c;
}

float ScriptMode::vertTo_(const WorldState& s, double heightM) const {
    if (!s.vehAltFresh()) return 0.f;      // a height nobody has measured lately is not a height
    const double target = std::max(double(p_.minAltM), heightM);
    float v = float(p_.altKp * (target - s.vehAltM));
    v = std::max(-p_.maxVert, std::min(p_.maxVert, v));
    if (v < 0.f && s.vehAltM <= p_.minAltM) v = 0.f;      // the floor
    return v;
}

bool ScriptMode::memory(const std::string& label, double& e, double& n, double& u) const {
    for (const Memory& m : mem_)
        if (m.label == label && m.valid && ctx_.dt >= 0.f) {
            e = m.e; n = m.n; u = m.u;
            return true;
        }
    return false;
}

float ScriptMode::sizeOf_(const std::string& label, bool* assumed) const {
    for (const kms::ObjectSize& z : prog_.sizes)
        if (prog_.strings[size_t(z.label)] == label) {
            if (assumed) *assumed = z.assumed != 0;
            return z.heightM;
        }
    return -1.f;
}

bool ScriptMode::tracking_(const WorldState& s, const std::string& label) const {
    return s.trackLabel == label && s.targetValid && s.targetLocked &&
           s.tickMonoS - s.targetStampS <= p_.detStaleSec &&
           s.targetFixAgeS >= 0.f && s.targetFixAgeS < 1.0f;
}

float ScriptMode::yawTo_(float errDeg) const {
    return std::max(-p_.maxYaw, std::min(p_.maxYaw, p_.yawKp * errDeg / 90.f));
}

// The nearest return inside the corridor a DIRECT leg would sweep, or -1. Each
// proximity bin is a direction (5 deg, clockwise from the nose) and a range;
// split it along the track and across it.
float ScriptMode::corridorAt_(const WorldState& s, float bearing, float endM, float halfWidthM) const {
    float at = -1.f;
    if (s.voxProxN <= 0 || s.tickMonoS - s.voxProxStampS > p_.directProxStaleS) return at;
    const float track = float(wrap180(bearing - s.vehYawDeg));
    const float binDeg = 360.f / float(s.voxProxN);
    // Only as far as it is going: past the place (and the room to stop
    // there) is not swept. A tree 3 m beyond a turn held it short of
    // that turn for good -- nothing it could do would clear it.
    const float reach = endM > 0.f ? std::min(p_.directBrakeM, endM + p_.directStopM) : p_.directBrakeM;
    for (int i = 0; i < s.voxProxN && i < WorldState::kProxBins; ++i) {
        const float d = s.voxProx[i];
        if (!(d > 0.f)) continue;
        const float rel = float(wrap180(i * binDeg - track)) * float(kD2R);
        const float along = d * std::cos(rel), across = std::fabs(d * std::sin(rel));
        if (along > 0.f && along < reach && across < halfWidthM && (at < 0.f || along < at)) at = along;
    }
    return at;
}

ControlCmd ScriptMode::fly_(WorldState& s, float dt, bool goal, float bearing, float capM, float endM) {
    if (direct_ && goal) {
        // DIRECT: no cycle, no certificate -- turn onto the bearing and fly
        // at it, slowing over the last directSlowM metres. Only the
        // ModeManager's failsafes and the fence stand between this and
        // whatever is in the way; the compiler said so when it was written.
        if (missionOn_) { mission_.enable(false); missionOn_ = false; }
        const float err = float(wrap180(bearing - s.vehYawDeg));
        ControlCmd c = hover_();
        c.yaw = yawTo_(err);
        // THE DEPTH BRAKE: the nearest return inside the corridor ahead.
        brakeAtM_ = corridorAt_(s, bearing, endM, p_.directHalfWidthM);
        if (brakeAtM_ >= 0.f) { braked_ = true; brakeClearT_ = 0; }
        else if (braked_ && (brakeClearT_ += dt) >= p_.directClearS) braked_ = false;
        if (braked_) {
            // Stop, keep facing the way: the depth camera looks where the
            // aircraft looks, and the corridor must be SEEN clear to go on.
            s.missionActive = true;
            s.missionPhase = "BRAKE";
            status_ += brakeAtM_ >= 0.f ? fmt(" -- BRAKE: something %.1f m ahead", double(brakeAtM_))
                                        : fmt(" -- BRAKE: clear %.1f of %.1f s", brakeClearT_, double(p_.directClearS));
            return c;
        }
        if (std::fabs(err) < 25.f) {
            const float ease = capM > 0.f ? std::max(0.25f, std::min(1.f, capM / p_.directSlowM)) : 1.f;
            c.pitch = p_.directPitch * ease * (1.f - std::fabs(err) / 25.f * 0.5f);
        }
        s.missionActive = true;
        s.missionPhase = "DIRECT";
        return c;
    }
    if (!missionOn_) { mission_.enable(true); missionOn_ = true; }
    s.missionGoalValid = goal;
    s.missionGoalBearing = bearing;
    s.missionLegCapM = goal ? capM : 0.f;
    s.missionGo = true;
    return mission_.update(s, dt);
}

void ScriptMode::markTried_(TrailPt& p, double brgDeg) {
    const int c = int(std::lround(wrap360(brgDeg) / (360.0 / kDirs)));
    for (int k = -5; k <= 5; ++k) p.tried.set(size_t((c + k + 2 * kDirs) % kDirs));      // 25 deg either side
}

// Where it has been: a point a metre, the last trailMax, each with what was
// seen from it. Back at an earlier point, the loop between is dropped and that
// point carries on, with what had been tried from it.
void ScriptMode::track_(const WorldState& s) {
    if (!s.estValid || way_ == Way::BACK) return;
    const auto distTo = [&](const TrailPt& p) { return std::hypot(s.estPe - p.e, s.estPn - p.n); };
    const auto brgOf = [&](const TrailPt& from, double e, double n) { return std::atan2(e - from.e, n - from.n) / kD2R; };
    if (trail_.empty() || distTo(trail_.back()) >= p_.trailStepM) {
        bool again = false;
        for (size_t i = 0; i + 2 < trail_.size(); ++i)
            if (distTo(trail_[i]) < 0.6 * p_.trailStepM) { trail_.resize(i + 1); again = true; break; }
        if (!again) {
            TrailPt q;
            q.e = s.estPe; q.n = s.estPn; q.u = s.vehAltM;
            q.seen.fill(-1.f);
            if (!trail_.empty()) {
                markTried_(trail_.back(), brgOf(trail_.back(), q.e, q.n));     // the way it went from there
                markTried_(q, brgOf(q, trail_.back().e, trail_.back().n));     // ...and came by
            }
            trail_.push_back(q);
            while (int(trail_.size()) > p_.trailMax) trail_.pop_front();
        }
    }
    // WHAT IS SEEN FROM HERE: the camera's 87 degrees now, all round once it has
    // turned to look. No return is not "open": it stays unknown.
    TrailPt& p = trail_.back();
    if (distTo(p) > 0.6 * p_.trailStepM || s.voxProxN <= 0 || s.tickMonoS - s.voxProxStampS > p_.directProxStaleS) return;
    const double bin = 360.0 / s.voxProxN;
    for (int i = 0; i < s.voxProxN && i < WorldState::kProxBins; ++i)
        if (s.voxProx[i] > 0.f)
            p.seen[size_t(std::lround(wrap360(s.vehYawDeg + i * bin) / (360.0 / kDirs))) % kDirs] = s.voxProx[i];
}

bool ScriptMode::inDeadEnd_(const WorldState& s) const {
    for (const DeadPt& d : dead_)
        if (std::hypot(s.estPe - d.e, s.estPn - d.n) < 0.9 * p_.trailStepM) return true;
    return false;
}

bool ScriptMode::branchAt_(const TrailPt& p, float goalBrg, float& brg, float& openM) const {
    double best = 1e9;
    for (int c = 0; c < kDirs; ++c) {
        if (p.tried.test(size_t(c))) continue;
        // The corridor the brake would look along: every direction it crosses
        // seen, and nothing in it for branchM.
        bool open = true;
        for (int k = -17; k <= 17 && open; ++k) {
            const float d = p.seen[size_t((c + k + kDirs) % kDirs)];
            const double a = k * (360.0 / kDirs) * kD2R;
            if (d < 0.f) open = std::abs(k) > 2;
            else open = !(d * std::cos(a) < p_.branchM && std::fabs(d * std::sin(a)) < p_.directHalfWidthM);
        }
        // ...and it leads somewhere NEW: not back along the track, not slantwise
        // across the corridor it is in, not into a dead end.
        if (open) {
            const double far = std::max(double(p_.branchM), std::min(8.0, double(p.seen[size_t(c)])) - 0.5);
            const double a = c * (360.0 / kDirs) * kD2R, e = p.e + far * std::sin(a), n = p.n + far * std::cos(a);
            for (const TrailPt& t : trail_) open = open && std::hypot(t.e - e, t.n - n) >= p_.newGroundM;
            for (const DeadPt& t : dead_) open = open && std::hypot(t.e - e, t.n - n) >= p_.newGroundM;
        }
        const double off = std::fabs(wrap180(c * (360.0 / kDirs) - goalBrg));
        if (open && off < best) { best = off; brg = float(c * (360.0 / kDirs)); openM = p.seen[size_t(c)]; }
    }
    return best < 1e8;
}

bool ScriptMode::backAlong_(WorldState& s, float dt, ControlCmd& c) {
    // Back along its own track, facing the way it goes.
    while (trail_.size() > 1 && std::hypot(s.estPe - trail_.back().e, s.estPn - trail_.back().n) < 0.7 && backLeft_ > 0) {
        const TrailPt& a = trail_[trail_.size() - 1];
        const TrailPt& b = trail_[trail_.size() - 2];
        backLeft_ -= std::hypot(a.e - b.e, a.n - b.n);
        dead_.push_back({a.e, a.n});
        while (dead_.size() > 400) dead_.pop_front();
        trail_.pop_back();
        heldT_ = 0;
        if (backCert_) { backCert_ = false; mission_.enable(false); missionOn_ = false; }
    }
    const double de = trail_.back().e - s.estPe, dn = trail_.back().n - s.estPn, d = std::hypot(de, dn);
    const bool giveIn = !retreat_ && heldT_ >= 4.0 * p_.roundAfterS;      // cannot: look from here
    if (((backLeft_ > 0 && trail_.size() > 1) || d > 0.7) && !giveIn) {
        const float b = float(wrap360(std::atan2(de, dn) / kD2R));
        if (!retreat_) status_ += fmt(" -- BOXED IN: back along its track, %.0f m to go", std::max(0.0, backLeft_));
        if (backCert_ || heldT_ >= p_.roundAfterS) {
            backCert_ = true;
            heldT_ += dt;
            direct_ = false;
            if (!faceFirst_(s, b, c)) c = fly_(s, dt, true, b, float(d), 0.f);
            direct_ = true;
            return false;
        }
        const float err = float(wrap180(b - s.vehYawDeg));
        const float at = corridorAt_(s, b, float(d), p_.backHalfWidthM);
        const bool blocked = at >= 0.f && at < 1.0f;
        c = hover_();
        c.yaw = yawTo_(err);
        if (std::fabs(err) < 15.f && !blocked) c.pitch = 0.6f * p_.directPitch;
        heldT_ = blocked ? heldT_ + dt : 0;
        s.missionActive = true;
        s.missionPhase = "DIRECT";
        return false;
    }
    return true;
}

// The end of a script that failed: back to where it began, if there is a way
// back and a position to fly it on.
void ScriptMode::giveUp_(WorldState& s, const std::string& why) {
    endOp_(s);
    if (!p_.giveUpHome || retreat_ || trail_.empty() || !s.estValid) { finish_(s, true, why); return; }
    if (trail_.size() < 2) { finish_(s, true, why + " -- back where it began, hovering"); return; }
    retreat_ = true; retreatSkips_ = 0;
    gaveUp_ = why;
    way_ = Way::BACK;
    heldT_ = 0; backCert_ = false; taking_ = false;
    backLeft_ = 1e9;
}

// Toward brg, or a little to a side of it, a way with nothing SEEN in it for `m`, on
// which no careful leg is certified only for want of anything to see.
bool ScriptMode::openAhead_(const WorldState& s, float brg, float m, float& way) const {
    if (s.voxFanN <= 0 || !s.voxValid || s.voxMoving || s.tickMonoS - s.voxStampS > p_.directProxStaleS) return false;
    const float bin = 360.f / float(s.voxFanN), need = std::min(m, s.voxFanCapM) - 0.1f;
    const auto at = [&](int i) { return ((i % s.voxFanN) + s.voxFanN) % s.voxFanN; };
    const int mid = int(std::lround(brg / bin));
    for (int off = 0; off <= 5; ++off)                      // 25 deg to either side
        for (const int side : {1, -1}) {
            const int c = mid + side * off;
            bool ok = true;
            for (int k = -1; k <= 1 && ok; ++k) ok = s.voxFan[at(c + k)] >= 0.f && s.voxFanSeenM[at(c + k)] >= need;
            if (ok && s.voxFan[at(c)] < p_.mission.voxMinLegM + p_.mission.voxStopMarginM) {
                way = float(at(c)) * bin;
                return true;
            }
        }
    return false;
}

bool ScriptMode::goAround_(WorldState& s, float dt, float bearing, float dist, ControlCmd& c) {
    double off = std::hypot(s.estPe - stoodE_, s.estPn - stoodN_);     // from where it was held, or began to look
    if (way_ != Way::DIRECT) roundT_ += dt;
    const auto look = [&] {                      // start looking for a way from here
        way_ = Way::ROUND; heldT_ = 0; braked_ = false;
        stoodE_ = s.estPe; stoodN_ = s.estPn;
        nearest_ = dist; nearestT_ = roundT_;
        off = 0;
    };
    if (way_ == Way::DIRECT) {
        c = fly_(s, dt, true, bearing, dist, dist);
        // Held, or creeping up to it and held again: the same place.
        if (braked_) heldT_ += dt;
        else if (off > 2.0 * p_.roundOffM) heldT_ = 0;
        if (braked_ && heldT_ <= dt + 1e-6) { stoodE_ = s.estPe; stoodN_ = s.estPn; }
        const bool dead = p_.wayRound && inDeadEnd_(s);
        if (!dead) {
            if (p_.wayRound && heldT_ >= p_.roundAfterS && roundT_ < p_.roundMaxS) look();
            return true;
        }
        look();
    }
    if (way_ == Way::BACK) {
        if (!backAlong_(s, dt, c)) return true;
        if (backCert_) { backCert_ = false; mission_.enable(false); missionOn_ = false; }
        look();
        if (taking_) markTried_(trail_.back(), takeBrg_);
    }
    // ROUND: the certified cycle, toward the place -- or along the way being
    // taken, until it is well into it (it would turn back into the same pocket).
    if (taking_ && off >= takeM_) { taking_ = false; nearest_ = dist; nearestT_ = roundT_; }
    // THE SHORTEST WAY NOT KNOWN TO BE BLOCKED, over what it remembers of the walls
    // here (local_route.hpp): when there is one, that is the way looked at.
    const double gb = bearing * kD2R;
    const LocalRoute::Way w = route_.to(s, s.estPe + dist * std::sin(gb), s.estPn + dist * std::cos(gb));
    if (w.ok) taking_ = false;
    // ACROSS OPEN GROUND, on the brake alone. A careful leg wants the air at its own
    // height confirmed, and 4 m over a field nothing confirms it: the ground beyond is
    // out of the camera's range and the sky gives no return. This is `nav direct`,
    // whose author took the brake's word for the straight line; the same word is taken
    // for a few metres of the way round -- never toward anything SEEN, by the voxel
    // map (a hedge under the body's margin) or by the ring.
    if (creepM_ > 0.f) {
        const float left = creepM_ - float(std::hypot(s.estPe - creepE_, s.estPn - creepN_));
        creepT_ += dt;
        if (left > 0.3f && creepT_ < 12.0) c = fly_(s, dt, true, creepBrg_, left, left);
        if (left <= 0.3f || creepT_ >= 12.0 || (braked_ && !facing_)) {
            // Held before it had gone anywhere: not that way again.
            if (braked_ && creepM_ - left < 0.5f) route_.refuse(s, creepBrg_);
            creepM_ = 0.f; braked_ = false; brakeClearT_ = 0;
            c = hover_();
        }
        status_ += fmt(" -- finding a way round: %.0f m, over open ground on the brake", w.lenM);
        if (std::hypot(s.estPe - onE_, s.estPn - onN_) > 1.5) { onE_ = s.estPe; onN_ = s.estPn; nearestT_ = roundT_; }
        return true;
    }
    {
        const MissionController::Phase p = mission_.phase();
        // Looking round for a careful leg and none found, though that way has been
        // looked at from here. It turns onto it first: then the ring sees it too, and
        // the brake holds before it moves if anything is there.
        const float m = std::min({p_.creepMaxM, s.voxFanCapM, std::max(1.2f, w.legM)});
        float way = 0.f;
        if (w.ok && missionOn_ && p == MissionController::Phase::SCAN && s.voxFrames >= p_.mission.voxMinFrames &&
            openAhead_(s, w.brgDeg, m, way))
            openT_ += dt;
        else if (p != MissionController::Phase::SCAN) openT_ = 0;
        if (openT_ >= p_.creepAfterS) {
            openT_ = 0; creepT_ = 0;
            creepBrg_ = way; creepM_ = m;
            creepE_ = s.estPe; creepN_ = s.estPn;
            mission_.enable(false); missionOn_ = false; facing_ = false;
            braked_ = false; brakeClearT_ = 0;
            c = hover_();
            return true;
        }
    }
    const float want = taking_ ? takeBrg_ : w.ok ? w.brgDeg : bearing;
    direct_ = false;
    s.missionLegOffDeg = w.ok ? p_.routeOffDeg : 0.f;
    if (!faceFirst_(s, want, c)) c = fly_(s, dt, true, want, taking_ ? 0.f : w.ok ? std::max(1.2f, w.legM) : dist, 0.f);
    direct_ = true;
    if (w.ok) status_ += fmt(" -- finding a way round: %.0f m by what it remembers, first to %03.0f", w.lenM, w.brgDeg);
    else status_ += taking_ ? fmt(" -- finding a way round: the one seen to %03.0f", takeBrg_) : " -- finding a way round";
    if (dist < nearest_ - 1.0) { nearest_ = dist; nearestT_ = roundT_; }
    // Facing the way it was told, and nothing certified there: not asked again.
    const MissionController::Phase ph = mission_.phase();
    if (w.ok && missionOn_ && ph == MissionController::Phase::SCAN && std::fabs(wrap180(w.brgDeg - s.vehYawDeg)) < 20.0) {
        if ((refusedT_ += dt) > p_.refusedAfterS) { route_.refuse(s, w.brgDeg); refusedT_ = 0; }
    } else if (ph != MissionController::Phase::SCAN) refusedT_ = 0;
    // On a way it knows, going away from the place is no sign of being boxed in;
    // not getting on is.
    if (w.ok && std::hypot(s.estPe - onE_, s.estPn - onN_) > 1.5) { onE_ = s.estPe; onN_ = s.estPn; nearestT_ = roundT_; }
    // Boxed in: the cycle says so, or it goes to and fro and comes no nearer
    // (in a pocket each short leg counts as progress to it, for minutes).
    if ((missionOn_ && (ph == MissionController::Phase::STUCK || roundT_ - nearestT_ > p_.boxedS)) ||
        (!taking_ && !w.ok && inDeadEnd_(s))) {
        if (backs_ >= p_.backTries || roundT_ >= p_.roundMaxS) return false;
        // THE LAST PLACE WITH ANOTHER WAY, from here back.
        float brg = 0.f, openM = 0.f;
        int at = int(trail_.size()) - 1;
        const int oldest = std::max(0, at - p_.lookBack);
        while (at >= oldest && !branchAt_(trail_[size_t(at)], bearing, brg, openM)) --at;
        if (at < oldest) at = -1;
        backLeft_ = 0;
        if (at >= 0) {
            for (int i = int(trail_.size()) - 1; i > at; --i)
                backLeft_ += std::hypot(trail_[size_t(i)].e - trail_[size_t(i) - 1].e,
                                        trail_[size_t(i)].n - trail_[size_t(i) - 1].n);
            takeBrg_ = brg;
            takeM_ = std::max(2.5f, std::min(8.f, 0.7f * openM));
            ++branches_;
        } else {
            if (blind_ >= p_.blindTries || trail_.size() < 2) return false;
            takeBrg_ = float(wrap360(bearing + (blind_ % 2 == 0 ? 1.f : -1.f) * p_.backSideDeg));
            backLeft_ = p_.backM * ++blind_;
            takeM_ = float(std::max(2.0, 0.8 * backLeft_));
        }
        ++backs_;
        taking_ = true;
        way_ = Way::BACK; heldT_ = 0;
        mission_.enable(false); missionOn_ = false;
        return true;
    }
    // Between legs, off the spot, and the straight line SEEN clear: direct again.
    const bool between = !missionOn_ || ph == MissionController::Phase::SETTLE || ph == MissionController::Phase::THINK;
    const bool seen = s.voxProxN > 0 && s.tickMonoS - s.voxProxStampS <= p_.directProxStaleS;
    if (!taking_ && between && off >= p_.roundOffM && seen && (!w.ok || std::fabs(wrap180(w.brgDeg - bearing)) < 25.0) && std::fabs(wrap180(bearing - s.vehYawDeg)) < 20.0 &&
        corridorAt_(s, bearing, dist, p_.directHalfWidthM) < 0.f) {
        way_ = Way::DIRECT; heldT_ = 0; braked_ = false; brakeClearT_ = 0;
    }
    return true;
}

bool ScriptMode::beenUp_(const WorldState& s, double u) const {
    for (const TrailPt& p : trail_)
        if (std::hypot(p.e - s.estPe, p.n - s.estPn) < 1.0 && p.u >= u - 0.4) return true;
    return false;
}

ScriptMode::Ramp ScriptMode::ramp_(WorldState& s, float dt, double wantU, ControlCmd& c) {
    const double up = wantU - s.vehAltM;
    if (!rampOn_) {
        if (p_.openSky || !p_.rampClimb || !p_.mission.useVoxel || !s.estValid || up <= p_.rampFromM || beenUp_(s, wantU))
            return Ramp::NOT_NEEDED;
        endOp_(s);
        rampOn_ = true; rampBack_ = false;
        rampE_ = s.estPe; rampN_ = s.estPn; rampT_ = rampBackT_ = 0;
        rampU_ = s.vehAltM;
        rampCe_ = rampE_; rampCn_ = rampN_; rampR_ = p_.rampRadiusM;
        rampTry_ = rampWay_ = 0; rampShift_ = false;
        rampPe_ = s.estPe; rampPn_ = s.estPn; rampPt_ = 0;
        facing_ = false;
    }
    rampT_ += dt;
    if (std::hypot(s.estPe - rampPe_, s.estPn - rampPn_) > 0.7) { rampPe_ = s.estPe; rampPn_ = s.estPn; rampPt_ = rampT_; }
    const bool boxed = missionOn_ && (mission_.phase() == MissionController::Phase::STUCK || rampT_ - rampPt_ > p_.rampBoxedS);
    const double de = s.estPe - rampE_, dn = s.estPn - rampN_, r = std::hypot(de, dn);
    const bool there = std::fabs(up) < 0.3;
    if (there) rampBack_ = true;
    s.missionGlideDeg = 0.f;                           // level, unless a slope is asked for below
    float brg = s.vehYawDeg, cap = rampBack_ ? float(r) : 0.f;
    if (rampBack_) {
        // At its height: level, back over where the climb began -- as far as that
        // is seen clear. What cannot be is said, not forced.
        rampBackT_ += dt;
        if (r < 1.0 || rampBackT_ > 45.0 || boxed) {
            const bool over = r < 1.0;
            endOp_(s);
            rampOn_ = false;
            if (!over) status_ += fmt(" -- up, %.1f m from where it began", r);
            return Ramp::DONE;
        }
        brg = float(wrap360(std::atan2(-de, -dn) / kD2R));
    } else {
        const double ce = s.estPe - rampCe_, cn = s.estPn - rampCn_, cr = std::hypot(ce, cn);
        if (boxed) {
            rampPt_ = rampT_;
            // BOXED IN THERE: the other way round, a tighter circle, then a place
            // farther out -- from under a bridge the way up begins past its edge.
            mission_.enable(false); missionOn_ = false;
            facing_ = false;
            const int k = rampTry_++;
            if (k == 0) rampBase_ = r > 0.7 ? std::atan2(de, dn) : double(s.vehYawDeg) * kD2R;
            // Not a metre gained from here nor from either side: open sky, which
            // gives no echo, or a roof. Say so now, not after six minutes.
            if (k >= (s.vehAltM > rampU_ + 1.0 ? 10 : 6)) { endOp_(s); rampOn_ = false; return Ramp::BLOCKED; }
            if (k == 0) rampSide_ = -rampSide_;
            else if (k == 1) rampR_ = p_.rampTightM;
            else if (rampShift_) {
                rampShift_ = false;                    // no farther that way: from here, then
                rampCe_ = s.estPe; rampCn_ = s.estPn;
            } else {
                // Out to the sides of the way it had come, first.
                static const double way[4] = {90, -90, 0, 180};
                const double a = rampBase_ + way[rampWay_++ % 4] * kD2R;
                rampCe_ = rampE_ + p_.rampShiftM * std::sin(a);
                rampCn_ = rampN_ + p_.rampShiftM * std::cos(a);
                rampR_ = p_.rampRadiusM;
                rampShift_ = true;
            }
            c = hover_();
            return Ramp::FLYING;
        }
        if (rampShift_) {                              // level, to the new centre
            if (cr < 1.5) rampShift_ = false;
            brg = float(wrap360(std::atan2(-ce, -cn) / kD2R));
        } else {
            // Round the place, a turn at a time: along the circle, in when outside it.
            if (cr > 0.7) {
                const double k = std::max(-1.0, std::min(1.0, (cr - rampR_) / rampR_));
                brg = float(wrap360(std::atan2(ce, cn) / kD2R + rampSide_ * (90.0 + 60.0 * k)));
            }
            s.missionGlideDeg = float(std::min(double(p_.rampDeg), std::atan2(up, 2.0) / kD2R));
            cap = float(std::max(1.2, up / std::tan(double(s.missionGlideDeg) * kD2R)));      // no higher than asked
        }
    }
    const bool was = direct_;
    direct_ = false;                                   // the certified cycle, whatever `nav` says
    if (!faceFirst_(s, brg, c)) c = fly_(s, dt, true, brg, cap, 0.f);
    direct_ = was;
    status_ += rampBack_ ? fmt(" -- up: back over the place, %.1f m", r)
                         : fmt(" -- a ramp the camera sees, %.1f m to go up", up);
    return Ramp::FLYING;
}

bool ScriptMode::faceFirst_(const WorldState& s, float bearing, ControlCmd& c) {
    if (direct_) return false;
    const double err = wrap180(bearing - s.vehYawDeg);
    const MissionController::Phase ph = mission_.phase();
    const bool between = !missionOn_ || ph == MissionController::Phase::SETTLE;
    if (!facing_ && !(between && std::fabs(err) > p_.mission.hFovDeg * 0.5 - 10.0)) return false;
    if (std::fabs(err) < 5.0) { facing_ = false; return false; }
    facing_ = true;
    c = hover_();
    c.yaw = yawTo_(float(err));
    return true;
}

bool ScriptMode::uncheckedMotion_(const Instr& in) const {
    switch (in.op) {
        case Op::CRUISE: case Op::FLY: case Op::STEER: case Op::FOLLOW: case Op::PASS_OVER:
            return true;
        case Op::GOTO: case Op::APPROACH: case Op::APPROACH_TO:
            return direct_;                    // else MissionController flies it, and checks
        case Op::RUN: {
            const IControlMode* m = lookup_ ? lookup_(prog_.strings[size_t(in.text)]) : nullptr;
            return m && m->isMotion() && !m->ownsObstacleAvoidance();
        }
        default: return false;
    }
}

// ------------------------------------------------------------ control flow
void ScriptMode::endOp_(WorldState& s) {
    if (missionOn_) { mission_.enable(false); missionOn_ = false; }
    if (delegate_) {
        // The delegate's exit switches GO off, which is right when the PILOT
        // leaves that mode. Here it is one step of a script ending: `run
        // AUTONOMY for 20 s; land` used to pause itself before the land.
        const bool go = s.missionGo;
        delegate_->onExit(s);
        delegate_ = nullptr;
        s.missionGo = go;
    }
    s.missionGoalValid = false;
    s.missionLegCapM = 0.f;
    s.missionGlideDeg = 0.f;
}

void ScriptMode::next_(int pc) {
    pc_ = pc;
    opT_ = 0; opAux_ = 0; opAux2_ = 0; opBegun_ = false; facing_ = false;
    // Each step starts its loops from rest: no integral carried over, no
    // derivative kick from where the last one left the target point.
    pidYaw_.reset(); pidStrafe_.reset(); pidVert_.reset(); pidRange_.reset(); pidTrack_.reset();
    way_ = Way::DIRECT; heldT_ = roundT_ = backLeft_ = 0; backs_ = blind_ = branches_ = 0; taking_ = backCert_ = false; rampOn_ = rampBack_ = false;
}

void ScriptMode::finish_(WorldState& s, bool failed, const std::string& why) {
    endOp_(s);
    finished_ = true;
    failed_ = failed;
    status_ = why;
}

ControlCmd ScriptMode::update(WorldState& s, const ControlCtx& ctx) {
    if (p_.mission.useVoxel) {
        route_.see(s);
        route_.seeFan(s, p_.mission.voxMinFrames);
    }
    s.missionLegOffDeg = 0.f;                      // set below, when the way is a planned one
    ControlCmd c = step_(s, ctx);
    // KEPT OFF WHAT IS BESIDE IT, whatever the step: a careful leg's line and a
    // hover alike are pushed off by the wind, and nothing else answers that.
    // Not once the flight controller has been asked to land or to go home.
    if (!p_.mission.useVoxel || !c.valid || !s.vehArmed || s.fcRequest != WorldState::FcRequest::NONE) {
        near_.reset();
        return c;
    }
    c = near_.step(s, c, p_.mpsPerStick);
    // Moving away is not standing still: the map of this stop starts over.
    if (near_.active() && std::hypot(c.pitch, c.roll) * p_.mpsPerStick > 0.12f &&
        (s.missionPhase == "THINK" || s.missionPhase == "SCAN"))
        s.missionPhase += "(off a wall)";
    return c;
}

ControlCmd ScriptMode::step_(WorldState& s, const ControlCtx& ctx) {
    ctx_ = ctx;
    aimValid_ = false;
    s.scriptActive = loaded_;
    if (!loaded_) {
        s.scriptStatus = status_;
        return {};                                   // nothing to fly: release
    }
    auto out = [&](ControlCmd c) {
        s.scriptStatus = status_;
        s.scriptLine = (pc_ >= 0 && pc_ < int(prog_.code.size())) ? prog_.code[size_t(pc_)].line : 0;
        s.scriptState = stateName();
        return c;
    };
    // POSITION HEALTH, for every step, whatever flies it. GNSS gone while
    // flying on it: DOWN, committed, as MissionController does -- a hover
    // without a position is a drift, and that is true of `hold` as well.
    const PositionHealth::State health = health_.check(s, p_.mission.maxFcEkfVar, p_.mission.maxEphM, p_.mission.maxStarvedS);
    if (health == PositionHealth::GNSS_LOST && started_ && s.vehArmed &&
        s.fcRequest == WorldState::FcRequest::NONE) {
        finish_(s, true, "STOPPED: GNSS lost -- LAND handed to the flight controller");
        s.fcRequest = WorldState::FcRequest::LAND;
        return out({});
    }
    if (finished_) {
        // LAND/RTL keep asking; anything else ends in a hover.
        if (s.fcRequest != WorldState::FcRequest::NONE) return out({});
        s.missionActive = true; s.missionPhase = "ARMED";
        return out(hover_());
    }
    if (!s.missionGo) {
        if (started_) {
            endOp_(s);
            status_ = "paused (GO is off) at line " +
                      std::to_string(prog_.code[size_t(pc_)].line);
        }
        s.missionActive = true; s.missionPhase = "ARMED";
        return out(hover_());
    }
    if (!started_) {
        if ((prog_.caps & kms::Program::NEEDS_POSITION) && !s.estValid) {
            status_ = "waiting for a position estimate before starting";
            s.missionActive = true; s.missionPhase = "ARMED";
            return out(hover_());
        }
        if ((prog_.caps & kms::Program::NEEDS_GPS) && s.vehFix < 3) {
            status_ = "waiting for a 3D GPS fix before starting (a gps() place)";
            s.missionActive = true; s.missionPhase = "ARMED";
            return out(hover_());
        }
        start_(s);
        status_ = "started \"" + prog_.name + "\"";
    }

    const double dt = std::max(0.f, ctx.dt);
    t_ += dt;
    if (!retreat_ && t_ > prog_.timeoutS) {
        giveUp_(s, fmt("STOPPED: the mission timeout (%.0f s) ran out", prog_.timeoutS));
        return out(hover_());
    }
    if (!retreat_ && s.estValid && places_[0].set &&
        std::hypot(s.estPe - places_[0].e, s.estPn - places_[0].n) > prog_.fenceM) {
        giveUp_(s, fmt("STOPPED: outside the %.0f m fence", prog_.fenceM));
        return out(hover_());
    }
    track_(s);
    // OBJECT MEMORY: every watched object measured this tick is remembered
    // where it was seen -- and stays remembered, for memoryS, once it leaves
    // the view (under the aircraft, behind it).
    for (Memory& mm : mem_) {
        double e, n, b, u = 0;
        // ONCE PER MEASUREMENT. A detection stays valid for up to a second, and
        // was placed again every tick from wherever the aircraft had got to:
        // the remembered object followed it along.
        const double stamp = objectStamp_(s, mm.label);
        if (mm.valid && stamp == mm.stamp) {
            // nothing new seen of it; what is remembered stands
        } else if (measureObject_(s, mm.label, ctx, e, n, b, &u)) {
            mm.stamp = stamp;
            if (!mm.valid) { mm.e = e; mm.n = n; mm.u = u; }
            else { mm.e += 0.5 * (e - mm.e); mm.n += 0.5 * (n - mm.n); mm.u += 0.5 * (u - mm.u); }
            mm.valid = true; mm.t = s.tickMonoS;
        } else if (mm.valid && s.tickMonoS - mm.t > p_.memoryS) {
            mm.valid = false;
        }
    }

    // HANDLERS: each fires once, and not while another is running.
    if (!inHandler_)
        for (size_t h = 0; h < prog_.handlers.size(); ++h)
            if (!fired_[h] && cond_(prog_.handlers[h].cond, s)) {
                fired_[h] = true;
                endOp_(s);
                savedPc_ = pc_;
                savedOp_ = {opT_, opAux_, opAux2_, opBegun_};
                inHandler_ = true;
                retreat_ = false;              // `on battery ...` outranks the way back
                next_(prog_.handlers[h].pc);
                status_ = "handler (line " + std::to_string(prog_.handlers[h].line) + ") fired";
                break;
            }

    // THE STATE'S TRIGGERS: the first that holds switches state, abandoning
    // whatever the state was in the middle of. Not while a handler runs, and
    // never into the state it is already in (that would restart it each tick).
    if (!inHandler_ && !retreat_ && state_ >= 0) {
        const kms::State& st = prog_.states[size_t(state_)];
        for (int k = st.transStart; k < st.transStart + st.transCount; ++k) {
            const kms::Transition& tr = prog_.transitions[size_t(k)];
            if (tr.to != state_ && cond_(tr.cond, s)) {
                endOp_(s);
                anchorT_ = -1; anchorLabel_.clear();       // an abandoned path lets go
                state_ = tr.to;
                next_(prog_.states[size_t(tr.to)].pc);
                status_ = "-> state " + stateName() + " (line " + std::to_string(tr.line) + ")";
                std::printf("[script] %s\n", status_.c_str());
                break;
            }
        }
    }

    // RE-GROUNDING: while a path is anchored on an object, every tick that
    // object is measured moves the anchor toward the new measurement -- and
    // with it every point of the path. Its reference heading does not move.
    if (anchorT_ >= 0) {
        double e, n, b, u = 0;
        const double stamp = objectStamp_(s, anchorLabel_);
        if (stamp != anchorStamp_ && measureObject_(s, anchorLabel_, ctx, e, n, b, &u)) {
            anchorStamp_ = stamp;
            Place& a = places_[size_t(anchorT_)];
            a.e += p_.anchorGain * (e - a.e);
            a.n += p_.anchorGain * (n - a.n);
            a.u += p_.anchorGain * (u - a.u);
        }
    }

    auto fail = [&](const Instr& in, const std::string& why) -> bool {
        endOp_(s);
        if (in.jump >= 0) { status_ = why + " -- taking the else"; next_(in.jump); return true; }
        giveUp_(s, "STOPPED at line " + std::to_string(in.line) + ": " + why);
        return false;
    };

    if (retreat_) {
        status_ = gaveUp_ + " -- going back the way it came";
        if (health != PositionHealth::OK) {
            s.missionActive = true; s.missionPhase = "SETTLE";
            status_ += std::string("; holding: ") + PositionHealth::words(health);
            return out(hover_());
        }
        ControlCmd c;
        // THE WAY BACK IS BLOCKED (on an estimate that has drifted, a point of its
        // own track can lie in a wall): the next one along. It used to stand there,
        // "going back", until the battery ended it.
        if (backCert_ && (mission_.phase() == MissionController::Phase::STUCK || heldT_ > p_.backStuckS)) {
            mission_.enable(false); missionOn_ = false;
            heldT_ = p_.roundAfterS; facing_ = false;
            if (trail_.size() < 2 || ++retreatSkips_ > p_.backSkips) {
                retreat_ = false;
                const double off = std::hypot(s.estPe - trail_.front().e, s.estPn - trail_.front().n);
                finish_(s, true, gaveUp_ + (trail_.size() < 2 && off < 2.0 ? std::string(" -- back where it began, hovering")
                                                                          : fmt(" -- and no way back: hovering %.0f m from where it began", off)));
                return out(hover_());
            }
            trail_.pop_back();
        }
        if (backAlong_(s, float(dt), c)) {
            retreat_ = false;
            finish_(s, true, gaveUp_ + " -- back where it began, hovering");
            return out(hover_());
        }
        c.throttle = vertTo_(s, std::max(p_.minAltM, trail_.back().u));
        return out(c);
    }

    for (int steps = 0; steps < kMaxStepsPerTick; ++steps) {
        if (finished_) return out(s.fcRequest != WorldState::FcRequest::NONE ? ControlCmd{} : hover_());
        const Instr& in = prog_.code[size_t(pc_)];
        const std::string text = in.text >= 0 ? prog_.strings[size_t(in.text)] : std::string();
        // NO MOTION WITHOUT A POSITION, and so without a fence. The step waits
        // where it is, its own clock stopped, and gives up after a while.
        if (health != PositionHealth::OK && uncheckedMotion_(in)) {
            noPosT_ += steps == 0 ? dt : 0.0;
            s.missionActive = true;
            s.missionPhase = "SETTLE";
            if (noPosT_ > p_.noPositionMaxS) {
                noPosT_ = 0;
                if (!fail(in, PositionHealth::words(health))) return out(hover_());
                continue;
            }
            status_ = std::string("holding: ") + PositionHealth::words(health);
            ControlCmd c = hover_();
            c.yaw = lookAwayYaw(s, health, p_.mission.scanYawRate);
            return out(c);
        }
        if (health == PositionHealth::OK) noPosT_ = 0;
        const bool first = !opBegun_;
        opBegun_ = true;
        if (!first) opT_ += dt;
        s.missionActive = true;

        switch (in.op) {
            // ---------------------------------------------- instantaneous
            case Op::JUMP: next_(in.jump); continue;
            case Op::JUMP_IFNOT: next_(cond_(in.cond, s) ? pc_ + 1 : in.jump); continue;
            case Op::SET_REG: regs_[size_t(in.target)] = in.a; next_(pc_ + 1); continue;
            case Op::LOOP:
                regs_[size_t(in.target)] -= 1.0;
                next_(regs_[size_t(in.target)] > 0.5 ? in.jump : pc_ + 1);
                continue;
            case Op::TIMER: regs_[size_t(in.target)] = t_; next_(pc_ + 1); continue;
            case Op::JUMP_TIMEUP:
                next_(t_ - regs_[size_t(in.target)] >= in.a ? in.jump : pc_ + 1);
                continue;
            case Op::SAY:
                status_ = "\"" + text + "\"";
                std::printf("[script] line %d: %s\n", in.line, text.c_str());
                next_(pc_ + 1);
                continue;
            case Op::MARK: {
                if (!s.estValid) { if (!fail(in, "no position to mark")) return out(hover_()); continue; }
                Place& p = places_[size_t(in.target)];
                p.set = true; p.e = s.estPe; p.n = s.estPn; p.refYaw = s.vehYawDeg; p.u = s.vehAltM;
                next_(pc_ + 1);
                continue;
            }
            case Op::MARK_SEEN: {
                float off = 0, d = -1;
                if (!s.estValid) { if (!fail(in, "no position to place it from")) return out(hover_()); continue; }
                const bool onlyNew = (in.flags & kms::FLAG_NEW) != 0;
                cv::Rect mbox;
                if (!seen_(s, text, ctx, &off, &d, nullptr, onlyNew, &mbox)) {
                    if (!fail(in, onlyNew ? "no NEW '" + text + "' in view" : "'" + text + "' is not in view"))
                        return out(hover_());
                    continue;
                }
                if (!(d > 0.f)) {
                    if (!fail(in, "'" + text + "' seen but no range (no depth, and not on the ground below)"))
                        return out(hover_());
                    continue;
                }
                // THE OBJECT'S POSITION: along the bearing it is seen on, at
                // its range; its reference heading is that line of sight.
                const double brg = wrap360(s.vehYawDeg + off);
                Place& p = places_[size_t(in.target)];
                p.set = true;
                p.e = s.estPe + d * std::sin(brg * kD2R);
                p.n = s.estPn + d * std::cos(brg * kD2R);
                p.refYaw = brg;
                p.u = topHeight_(s, ctx, mbox, d);             // its top
                visited_.push_back({text, p.e, p.n});         // for `new` from now on
                status_ = fmt("marked it %.1f m away on %03.0f", d, brg);
                next_(pc_ + 1);
                continue;
            }
            case Op::GO_STATE:
                endOp_(s);
                anchorT_ = -1; anchorLabel_.clear();
                inHandler_ = false;              // a handler that goes somewhere is done
                state_ = in.target;
                next_(prog_.states[size_t(state_)].pc);
                status_ = "-> state " + stateName();
                continue;
            case Op::NAV:
                endOp_(s);
                direct_ = in.a > 0.5f;
                next_(pc_ + 1);
                continue;
            case Op::STEER: {
                if (in.cond >= 0 && cond_(in.cond, s)) { status_ = "steer: done"; next_(pc_ + 1); continue; }
                if ((in.flags & kms::FLAG_FOR) && opT_ >= in.c) { status_ = "steer: done"; next_(pc_ + 1); continue; }
                if (opT_ > in.c) {
                    if (!fail(in, "steer: its until never came true")) return out(hover_());
                    continue;
                }
                cv::Rect box;
                if (seen_(s, text, ctx, nullptr, nullptr, nullptr, false, &box)) {
                    opAux_ = opT_;
                    // The aim point: `a` box widths right of the box's centre,
                    // as a bearing off the nose.
                    const double f = (ctx.frameW * 0.5) / std::tan(p_.detHfovDeg * 0.5 * kD2R);
                    const double ax = box.x + box.width * (0.5 + double(in.a)) - ctx.frameW * 0.5;
                    const float aimDeg = float(std::atan(ax / f) / kD2R);
                    aimValid_ = true; aimPx_ = ax; aimPy_ = box.y + box.height * 0.5 - ctx.frameH * 0.5;
                    if (in.flags & kms::FLAG_RAY) {
                        // THE CROSSHAIR, PINNED TO THE LOCK: a box widths
                        // right and d box heights up of its centre.
                        const double ay = box.y + box.height * (0.5 - double(in.d)) - ctx.frameH * 0.5;
                        ControlCmd c = crosshair_(s, ctx, ax, ay, in.b);
                        s.missionActive = true;
                        s.missionPhase = "DIRECT";
                        status_ = "steer on '" + text + "' along the crosshair";
                        return out(c);
                    }
                    ControlCmd c = hover_();
                    if (in.flags & kms::FLAG_DIVE) {
                        // DOWN THE LINE OF SIGHT: keep the aim point centred
                        // vertically too, so flying forward also descends
                        // toward it (or climbs). The floor still holds.
                        const double ay = box.y + box.height * 0.5 - ctx.frameH * 0.5;
                        const float below = float(std::atan(ay / f) / kD2R);   // + = below centre
                        c.throttle = std::max(-p_.maxVert, std::min(p_.maxVert, aimVert_(-below, ctx.dt)));
                        if (c.throttle < 0.f && (s.vehAltM <= p_.minAltM || !s.vehAltFresh())) c.throttle = 0.f;
                    }
                    const float fwd = std::min(1.f, in.b / std::max(0.1f, p_.mpsPerStick));
                    if (in.flags & kms::FLAG_STRAFE) {
                        c.roll = aimStrafe_(aimDeg, ctx.dt);
                        c.pitch = fwd;
                    } else {
                        c.yaw = aimYaw_(aimDeg, ctx.dt);
                        // Ease off while far off the aim: turn first, then go.
                        c.pitch = fwd * std::max(0.f, 1.f - std::fabs(aimDeg) / 30.f);
                    }
                    s.missionActive = true;
                    s.missionPhase = "DIRECT";
                    status_ = "steer on '" + text + "'" + fmt(" aim %+.0f deg", aimDeg);
                    return out(c);
                }
                if (opT_ - opAux_ > 2.0) {
                    if (!fail(in, "steer: lost '" + text + "'")) return out(hover_());
                    continue;
                }
                return out(hover_());                    // a moment out of view: hold still
            }
            case Op::GAINS: {
                PidGains* g = in.target == 0 ? &gYaw_ : in.target == 1 ? &gStrafe_
                            : in.target == 2 ? &gVert_ : in.target == 3 ? &gRange_ : &gTrack_;
                if (in.flags & 1) g->kp = in.a;
                if (in.flags & 2) g->ki = in.b;
                if (in.flags & 4) g->kd = in.c;
                if (in.flags & 8) g->dTau = in.d;
                next_(pc_ + 1);
                continue;
            }
            case Op::PARAM: {
                const float v = in.a;
                switch (in.target) {
                    case kms::P_MIN_ALT:      p_.minAltM = v; break;
                    case kms::P_MAX_VERT:     p_.maxVert = v; break;
                    case kms::P_MAX_GLIDE:    p_.maxGlideDeg = v; break;
                    case kms::P_TOP_SPEED:    p_.mpsPerStick = v; break;
                    case kms::P_CLIMB_RATE:   p_.vertMpsPerStick = v; break;
                    case kms::P_DETECT_STALE: p_.detStaleSec = v; break;
                    case kms::P_NEW_RADIUS:   p_.newRadiusM = v; break;
                    case kms::P_ANCHOR_GAIN:  p_.anchorGain = std::min(1.f, v); break;
                    case kms::P_MAX_YAW:      p_.maxYaw = v; gYaw_.outMax = v; break;
                    case kms::P_MEMORY:       p_.memoryS = v; break;
                    case kms::P_OPEN_SKY:     p_.openSky = v > 0.f; break;
                    default: break;
                }
                next_(pc_ + 1);
                continue;
            }
            case Op::PASS_OVER: {
                double me, mn, mu;
                if (!memory(text, me, mn, mu)) {
                    if (!fail(in, "pass over: '" + text + "' was never seen")) return out(hover_());
                    continue;
                }
                if (!s.estValid) { status_ = "pass over: no position -- hovering"; return out(hover_()); }
                if (first) {
                    // The line it flies: from here through the object.
                    const double L = std::max(0.1, std::hypot(me - s.estPe, mn - s.estPn));
                    opAux_ = (me - s.estPe) / L; opAux2_ = (mn - s.estPn) / L;
                    lastE_ = s.vehAltM;                     // the height to hold if none is asked
                }
                if (opT_ > in.c) {
                    if (!fail(in, "pass over timed out")) return out(hover_());
                    continue;
                }
                const double de = me - s.estPe, dn = mn - s.estPn;
                const double along = de * opAux_ + dn * opAux2_;   // still to go along the line
                if (along < -in.a) { status_ = "passed over '" + text + "'"; next_(pc_ + 1); continue; }
                ControlCmd c = hover_();
                // Point along the line (its direction, not at the object, so
                // nothing spins right above it) ...
                const double lineBrg = std::atan2(opAux_, opAux2_) / kD2R;
                c.yaw = aimYaw_(float(wrap180(lineBrg - s.vehYawDeg)), ctx.dt);
                // ... and HOLD THE GROUND TRACK: metres off the line through
                // the object (+ = right of it) -> roll back onto it. A crosswind
                // the heading alone cannot see is what this exists for.
                const double cross = -(de * opAux2_ - dn * opAux_);
                {
                    const double hr = (s.vehYawDeg - lineBrg) * kD2R;   // roll acts across the NOSE
                    const float r = pidTrack_.step(float(-cross), float(cross), ctx.dt, gTrack_);
                    c.roll = float(r * std::cos(hr));
                }
                // ARRIVE AT THE HEIGHT: if the descent (or climb) cannot be
                // done by the time it is over the object at this speed, slow
                // down until it can.
                const bool hasAlt = (in.flags & (kms::FLAG_ALT_ABS | kms::FLAG_ALT_REL)) != 0;
                const double wantU = hasAlt ? std::max(double(p_.minAltM), (in.flags & kms::FLAG_ALT_ABS)
                                                           ? double(in.e) : mu + in.e)
                                            : lastE_;
                double v = in.b;
                const double dz = std::fabs(wantU - s.vehAltM);
                const double vertRate = std::max(0.05, double(p_.maxVert) * p_.vertMpsPerStick);
                if (along > 0.5 && dz > 0.3 && dz / vertRate > along / v)
                    v = std::max(0.3, along * vertRate / dz);
                c.pitch = float(std::min(1.0, v / std::max(0.1f, p_.mpsPerStick)));
                c.throttle = vertTo_(s, wantU);
                s.missionActive = true;
                s.missionPhase = "DIRECT";
                status_ = "passing over '" + text + "'" +
                          fmt(": %.1f m across, %.1f m to go", std::hypot(de, dn), along);
                return out(c);
            }
            case Op::CRUISE: {
                const bool forT = (in.flags & kms::FLAG_FOR) != 0;
                if (first) opAux_ = s.vehAltM;              // the height to hold
                if (forT && opT_ >= in.c) { next_(pc_ + 1); continue; }
                if (!forT && in.cond >= 0 && cond_(in.cond, s)) { next_(pc_ + 1); continue; }
                if (!forT && opT_ > in.c) {
                    if (!fail(in, "cruise: its until never came true")) return out(hover_());
                    continue;
                }
                ControlCmd c = hover_();
                c.pitch = std::min(1.f, in.a / std::max(0.1f, p_.mpsPerStick));
                c.throttle = vertTo_(s, opAux_);
                s.missionActive = true;
                s.missionPhase = "DIRECT";
                status_ = fmt("cruising %.1f m/s at %.1f m", in.a, opAux_);
                return out(c);
            }
            case Op::FLY: {
                const bool forT = (in.flags & kms::FLAG_FOR) != 0;
                if (forT && opT_ >= in.c) { next_(pc_ + 1); continue; }
                if (!forT && in.cond >= 0 && cond_(in.cond, s)) { next_(pc_ + 1); continue; }
                if (!forT && opT_ > in.c) {
                    if (!fail(in, "fly: its until never came true")) return out(hover_());
                    continue;
                }
                const double px = double(in.a) * ctx.frameW * 0.5;
                const double py = -double(in.d) * ctx.frameH * 0.5;
                ControlCmd c = crosshair_(s, ctx, px, py, in.b);
                s.missionActive = true;
                s.missionPhase = "DIRECT";
                status_ = fmt("fly at the crosshair, throttle %.2f", in.b);
                return out(c);
            }
            case Op::FOLLOW: {
                const bool forT = (in.flags & kms::FLAG_FOR) != 0;
                if (forT && opT_ >= in.c) { status_ = "followed for the time asked"; next_(pc_ + 1); continue; }
                if (!forT && in.cond >= 0 && cond_(in.cond, s)) { status_ = "follow: done"; next_(pc_ + 1); continue; }
                if (!forT && opT_ > in.c) {
                    if (!fail(in, "follow: its until never came true")) return out(hover_());
                    continue;
                }
                float off = 0, d = -1, dh = -1;
                cv::Rect box;
                if (first) { lastRange_ = -1; rangeRate_ = 0; }
                if (seen_(s, text, ctx, &off, &dh, nullptr, false, &box, &d)) {
                    opAux_ = opT_;
                    const double f = (ctx.frameW * 0.5) / std::tan(p_.detHfovDeg * 0.5 * kD2R);
                    const double ax = box.x + box.width * (0.5 + double(in.d)) - ctx.frameW * 0.5;
                    const float aimDeg = float(std::atan(ax / f) / kD2R);
                    aimValid_ = true; aimPx_ = ax; aimPy_ = box.y + box.height * 0.5 - ctx.frameH * 0.5;
                    ControlCmd c = hover_();
                    // Range error -> forward speed, BOTH ways: it backs off
                    // when the object comes closer. No range: hold the
                    // distance, keep it centred.
                    if (d > 0.f) {
                        // How fast the range itself is changing, minus our own
                        // part in it: the OBJECT's speed away, fed forward so
                        // a walking target is not trailed by a fixed lag.
                        const double ub = (s.vehYawDeg + off) * kD2R;
                        if (lastRange_ > 0.0 && dt > 0.0) {
                            // Our own motion toward it, from the estimate.
                            const double own = ((s.estPe - lastE_) * std::sin(ub) +
                                                (s.estPn - lastN_) * std::cos(ub)) / dt;
                            const double objRate = (d - lastRange_) / dt + own;
                            rangeRate_ += 0.15 * (objRate - rangeRate_);
                        }
                        lastRange_ = d; lastE_ = s.estPe; lastN_ = s.estPn;
                        // PD on the range (derivative on it, so closing fast
                        // brakes), on top of the object's own speed.
                        PidGains rg = gRange_;
                        rg.outMax = in.b;
                        const float vWant = std::max(-in.b, std::min(in.b,
                            float(rangeRate_) + pidRange_.step(d - in.a, -d, float(dt), rg)));
                        c.pitch = std::max(-1.f, std::min(1.f, vWant / std::max(0.1f, p_.mpsPerStick)));
                        if (std::fabs(aimDeg) > 30.f) c.pitch *= 0.3f;   // turn first
                    }
                    if (in.flags & kms::FLAG_STRAFE)
                        c.roll = aimStrafe_(aimDeg, ctx.dt);
                    else
                        c.yaw = aimYaw_(aimDeg, ctx.dt);
                    if (in.flags & (kms::FLAG_ALT_ABS | kms::FLAG_ALT_REL)) {
                        const double top = dh > 0.f ? topHeight_(s, ctx, box, dh) : double(s.vehAltM);
                        c.throttle = vertTo_(s, (in.flags & kms::FLAG_ALT_ABS) ? double(in.e)
                                                                                : top + in.e);
                    }
                    s.missionActive = true;
                    s.missionPhase = "DIRECT";
                    status_ = "following '" + text + "'" +
                              (d > 0.f ? fmt(" at %.1f m (want %.1f)", d, in.a) : std::string(" (no range)"));
                    return out(c);
                }
                if (opT_ - opAux_ > 2.0) {
                    if (!fail(in, "follow: lost '" + text + "'")) return out(hover_());
                    continue;
                }
                return out(hover_());
            }
            case Op::ANCHOR: {
                double e, n, b, u = 0;
                if (!measureObject_(s, text, ctx, e, n, b, &u)) {
                    if (!fail(in, "'" + text + "' not in view with a range to anchor the path on"))
                        return out(hover_());
                    continue;
                }
                Place& p = places_[size_t(in.target)];
                p.set = true; p.e = e; p.n = n; p.refYaw = b; p.u = u;   // line of sight: the path's frame
                anchorT_ = in.target; anchorLabel_ = text;
                visited_.push_back({text, e, n});
                status_ = "path anchored on '" + text + "'";
                next_(pc_ + 1);
                continue;
            }
            case Op::UNANCHOR:
                anchorT_ = -1; anchorLabel_.clear();
                next_(pc_ + 1);
                continue;
            case Op::TURN_TO_PLACE: {
                Place tp;
                if (!resolve_(in.target, tp) || !s.estValid) { next_(pc_ + 1); continue; }
                const double brg = wrap360(std::atan2(tp.e - s.estPe, tp.n - s.estPn) / kD2R);
                const double err = wrap180(brg - s.vehYawDeg);
                if (std::fabs(err) < 5.0) { next_(pc_ + 1); continue; }
                if (opT_ > in.b) { next_(pc_ + 1); continue; }   // best effort: never stops the path
                ControlCmd c = hover_();
                c.yaw = yawTo_(float(err));
                status_ = "facing it";
                s.missionPhase = "SCAN";
                return out(c);
            }
            case Op::UNTRACK:
                ++s.trackReleaseSeq;
                s.trackLabel.clear();
                tref_ = TrackRef();
                next_(pc_ + 1);
                continue;
            case Op::RESUME:
                inHandler_ = false;
                if (savedPc_ < 0) { next_(pc_ + 1); continue; }
                next_(savedPc_);
                opT_ = savedOp_.opT; opAux_ = savedOp_.aux; opAux2_ = savedOp_.aux2;
                opBegun_ = savedOp_.begun;       // carries on; `run` re-enters its mode below
                continue;
            case Op::END:
                // A STATE WHOSE STEPS HAVE RUN OUT hovers with its triggers and
                // the mission's handlers live, as the compiler tells the author.
                // It used to end the mission, and `on battery < 30 % { rtl }`
                // with it.
                if (state_ >= 0 && !inHandler_) {
                    bool more = prog_.states[size_t(state_)].transCount > 0;
                    for (size_t h = 0; h < prog_.handlers.size(); ++h) more = more || !fired_[h];
                    if (more) {
                        s.missionPhase = "SCAN";
                        status_ = "state " + stateName() + " is done: hovering, waiting for its triggers";
                        return out(hover_());
                    }
                }
                finish_(s, false, inHandler_ ? "finished (in a handler): hovering"
                                             : "finished: hovering");
                return out(hover_());
            case Op::LAND:
            case Op::RTL:
                finish_(s, false, in.op == Op::LAND ? "LAND handed to the flight controller"
                                                   : "RTL handed to the flight controller");
                s.fcRequest = in.op == Op::LAND ? WorldState::FcRequest::LAND
                                                : WorldState::FcRequest::RTL;
                return out({});

            // ---------------------------------------------- takes time
            case Op::HOLD:
                if (opT_ >= in.a) { next_(pc_ + 1); continue; }
                status_ = fmt("hold %.0f of %.0f s", opT_, in.a);
                s.missionPhase = "SCAN";             // still: a vantage for the map
                return out(hover_());

            case Op::TURN_TO:
            case Op::TURN_BY: {
                if (first) opAux_ = in.op == Op::TURN_TO ? in.a : wrap360(s.vehYawDeg + in.a);
                const double err = wrap180(opAux_ - s.vehYawDeg);
                if (std::fabs(err) < 4.0) { next_(pc_ + 1); continue; }
                if (opT_ > in.b) { if (!fail(in, "turn timed out")) return out(hover_()); continue; }
                ControlCmd c = hover_();
                c.yaw = yawTo_(float(err));
                status_ = fmt("turning to %03.0f", opAux_);
                s.missionPhase = "SCAN";
                return out(c);
            }

            case Op::TURN_REF: {
                Place ref;
                if (!resolve_(in.target, ref)) { next_(pc_ + 1); continue; }
                const double err = wrap180(ref.refYaw - s.vehYawDeg);
                if (std::fabs(err) < 4.0) { next_(pc_ + 1); continue; }
                if (opT_ > in.b) { if (!fail(in, "turn timed out")) return out(hover_()); continue; }
                ControlCmd c = hover_();
                c.yaw = yawTo_(float(err));
                status_ = fmt("turning back to %03.0f", ref.refYaw);
                s.missionPhase = "SCAN";
                return out(c);
            }

            case Op::CLIMB_BY: {
                if (first) opAux_ = std::max(double(p_.minAltM), double(s.vehAltM) + in.a);
                if (!rampOn_ && s.vehAltFresh() && std::fabs(s.vehAltM - opAux_) < 0.15) { next_(pc_ + 1); continue; }
                if (first) rampClockS_ = p_.rampClimb && p_.mission.useVoxel ? p_.rampSPerM * std::max(0.0, opAux_ - s.vehAltM) : 0.0;
                {
                    ControlCmd c;
                    status_ = fmt("up to %.1f m (%.1f)", opAux_, s.vehAltM);
                    const Ramp k = opT_ > in.b + rampClockS_ ? Ramp::NOT_NEEDED : ramp_(s, float(dt), opAux_, c);
                    if (k == Ramp::FLYING) return out(c);
                    if (k == Ramp::DONE) { next_(pc_ + 1); continue; }
                    if (k == Ramp::BLOCKED) { if (!fail(in, "no way up: nothing seen open above (if you know it is, say `open sky`)")) return out(hover_()); continue; }
                }
                if (opT_ > in.b + rampClockS_) { if (!fail(in, "height not reached in time")) return out(hover_()); continue; }
                ControlCmd c = hover_();
                c.throttle = vertTo_(s, opAux_);
                status_ = std::string(in.a >= 0 ? "up" : "down") +
                          fmt(" to %.1f m (%.1f)", opAux_, s.vehAltM);
                s.missionPhase = "CLIMB";
                return out(c);
            }

            case Op::TRACK: {
                if (first) trackReqT_ = -1;
                // Locked on it since the request: the tracker has it.
                if (trackReqT_ >= 0 && tracking_(s, text) && s.targetStampS >= trackReqT_) {
                    status_ = "tracking '" + text + "'";
                    next_(pc_ + 1); continue;
                }
                if (opT_ > in.a) {
                    if (!fail(in, trackReqT_ < 0 ? "'" + text + "' never seen to track"
                                                 : "the tracker did not lock on '" + text + "'"))
                        return out(hover_());
                    continue;
                }
                if (trackReqT_ < 0 && s.tickMonoS - s.detStampS <= p_.detStaleSec) {
                    const Detection* best = nullptr;
                    for (const Detection& d : s.detections)
                        if (d.label == text && (!best || d.confidence > best->confidence)) best = &d;
                    if (best) {
                        s.trackRequestBox = best->box;
                        ++s.trackRequestSeq;
                        s.trackLabel = text;
                        trackReqT_ = s.tickMonoS;
                        tref_ = TrackRef();
                    }
                }
                status_ = trackReqT_ < 0 ? "waiting to see '" + text + "' to track it"
                                         : "handing '" + text + "' to the tracker";
                s.missionPhase = "SCAN";
                return out(hover_());
            }

            case Op::CLIMB: {
                // To a height, up or down -- never below the floor.
                const double want = std::max(double(p_.minAltM), double(in.a));
                if (!rampOn_ && s.vehAltFresh() && std::fabs(s.vehAltM - want) < 0.2) { next_(pc_ + 1); continue; }
                if (first) rampClockS_ = p_.rampClimb && p_.mission.useVoxel ? p_.rampSPerM * std::max(0.0, want - s.vehAltM) : 0.0;
                {
                    ControlCmd c;
                    status_ = fmt("to %.1f m (%.1f)", want, s.vehAltM);
                    const Ramp k = opT_ > in.b + rampClockS_ ? Ramp::NOT_NEEDED : ramp_(s, float(dt), want, c);
                    if (k == Ramp::FLYING) return out(c);
                    if (k == Ramp::DONE) { next_(pc_ + 1); continue; }
                    if (k == Ramp::BLOCKED) { if (!fail(in, "no way up: nothing seen open above (if you know it is, say `open sky`)")) return out(hover_()); continue; }
                }
                if (opT_ > in.b + rampClockS_) { if (!fail(in, "height not reached in time")) return out(hover_()); continue; }
                ControlCmd c = hover_();
                c.throttle = vertTo_(s, want);
                status_ = fmt("to %.1f m (%.1f)", want, s.vehAltM);
                s.missionPhase = "CLIMB";
                return out(c);
            }

            case Op::GOTO: {
                Place tg;
                if (!resolve_(in.target, tg)) {
                    if (!fail(in, "that place was never marked")) return out(hover_());
                    continue;
                }
                if (opT_ > in.b) {
                    if (!fail(in, fmt("goto timed out after %.0f s", in.b))) return out(hover_());
                    continue;
                }
                if (!s.estValid) {
                    noPosT_ += dt;
                    if (noPosT_ > p_.noPositionMaxS) {
                        if (!fail(in, "position estimate lost")) return out(hover_());
                        continue;
                    }
                    status_ = "goto: no position estimate -- hovering";
                    return out(hover_());
                }
                noPosT_ = 0;
                const double de = tg.e - s.estPe, dn = tg.n - s.estPn;
                const double dist = std::hypot(de, dn);
                // A HEIGHT too: above the ground, or above the place's own.
                const bool hasAlt = (in.flags & (kms::FLAG_ALT_ABS | kms::FLAG_ALT_REL)) != 0;
                const double wantU = !hasAlt ? 0.0
                    : std::max(double(p_.minAltM), (in.flags & kms::FLAG_ALT_ABS) ? double(in.c)
                                                                                    : tg.u + in.c);
                const double ev = hasAlt ? wantU - s.vehAltM : 0.0;
                if (dist <= in.a && std::fabs(ev) < 0.3) { endOp_(s); next_(pc_ + 1); continue; }
                if (direct_ && !rampOn_ && dist <= p_.passNearM && std::fabs(ev) < 1.0 &&
                    (way_ != Way::DIRECT || (braked_ && heldT_ >= 3.0)) && size_t(pc_ + 1) < prog_.code.size() &&
                    prog_.code[size_t(pc_ + 1)].op == Op::GOTO) {
                    status_ = fmt("goto: %.1f m from it, and it is blocked: passed, on to the next", dist);
                    endOp_(s); next_(pc_ + 1); continue;
                }
                if (dist <= in.a) {
                    // There across, not yet at height: the rest of the way is
                    // VERTICAL -- in certified mode, what the glide could not
                    // cover, and nothing checks it (the floor still holds).
                    {
                        ControlCmd c;
                        status_ = fmt("at it; height %.1f -> %.1f m", s.vehAltM, wantU);
                        const Ramp k = ramp_(s, float(dt), wantU, c);
                        if (k == Ramp::FLYING) { opT_ = std::max(0.0, opT_ - dt); return out(c); }
                        if (k == Ramp::DONE) { endOp_(s); next_(pc_ + 1); continue; }
                        if (k == Ramp::BLOCKED) { if (!fail(in, "no way up: nothing seen open above (if you know it is, say `open sky`)")) return out(hover_()); continue; }
                    }
                    if (missionOn_) { mission_.enable(false); missionOn_ = false; }
                    ControlCmd c = hover_();
                    c.throttle = vertTo_(s, wantU);
                    status_ = fmt("at it; height %.1f -> %.1f m (vertical, unchecked)", s.vehAltM, wantU);
                    s.missionPhase = "CLIMB";
                    return out(c);
                }
                if (!direct_ && mission_.phase() == MissionController::Phase::STUCK) {
                    if (!fail(in, "boxed in on the way (STUCK)")) return out(hover_());
                    continue;
                }
                // FLYING STRAIGHT (`nav direct`) IT LOOKS ALONG THE LEVEL: up first,
                // on a ramp it can see, then across. (The certified goto glides.)
                if (direct_ && (rampOn_ || ev > p_.rampFromM)) {
                    ControlCmd c;
                    status_ = fmt("goto: first up, %.1f -> %.1f m", s.vehAltM, wantU);
                    const Ramp k = ramp_(s, float(dt), wantU, c);
                    if (k == Ramp::FLYING) { opT_ = std::max(0.0, opT_ - dt); return out(c); }
                    if (k == Ramp::BLOCKED) { if (!fail(in, "no way up: nothing seen open above (if you know it is, say `open sky`)")) return out(hover_()); continue; }
                }
                const double brg = wrap360(std::atan2(de, dn) / kD2R);
                const double err = wrap180(brg - s.vehYawDeg);
                status_ = fmt("goto: %.1f m to go, bearing %03.0f", dist, brg);
                (void)err;
                // A target outside what the camera can certify: turn to face
                // it first (rotation keeps the map honest) -- between legs only.
                ControlCmd turn;
                if (faceFirst_(s, float(brg), turn)) { s.missionPhase = "SCAN"; return out(turn); }
                if (hasAlt && !direct_) {
                    // CERTIFIED: a glide toward the height, no steeper than
                    // maxGlideDeg -- certified along its slope by the map.
                    const double g = std::atan2(ev, dist) / kD2R;
                    s.missionGlideDeg = float(std::max(-double(p_.maxGlideDeg),
                                                       std::min(double(p_.maxGlideDeg), g)));
                }
                ControlCmd c;
                if (direct_) {
                    if (!goAround_(s, float(dt), float(brg), float(dist), c)) {
                        if (!fail(in, "boxed in on the way: no way round, and none left to try from further back")) return out(hover_());
                        continue;
                    }
                    // Looking for a way is not flying there: the goto's clock waits.
                    if (way_ != Way::DIRECT && roundT_ < p_.roundMaxS) opT_ = std::max(0.0, opT_ - dt);
                    if (hasAlt) c.throttle = vertTo_(s, wantU);          // together
                } else {
                    c = fly_(s, float(dt), true, float(brg), float(dist), float(dist));
                }
                if (hasAlt) status_ += fmt(", height %.1f -> %.1f m", s.vehAltM, wantU);
                return out(c);
            }

            case Op::EXPLORE:
                if (opT_ >= in.a) { endOp_(s); next_(pc_ + 1); continue; }
                status_ = fmt("exploring %.0f of %.0f s", opT_, in.a);
                return out(fly_(s, float(dt), false, s.vehYawDeg, 0.f));

            case Op::SEARCH: {
                if (seen_(s, text, ctx, nullptr, nullptr, nullptr, (in.flags & kms::FLAG_NEW) != 0)) {
                    status_ = "found '" + text + "'";
                    next_(pc_ + 1); continue;
                }
                if (opT_ > in.a) {
                    if (!fail(in, "'" + text + "' not found")) return out(hover_());
                    continue;
                }
                ControlCmd c = hover_();
                c.yaw = float(in.b) * p_.searchYaw;
                status_ = "searching for '" + text + "'";
                s.missionPhase = "SCAN";
                return out(c);
            }

            case Op::FACE: {
                float off = 0;
                if (seen_(s, text, ctx, &off, nullptr, nullptr)) {
                    opAux_ = opT_;                   // last time it was seen
                    if (std::fabs(off) < 4.f) { next_(pc_ + 1); continue; }
                    ControlCmd c = hover_();
                    c.yaw = yawTo_(off);
                    status_ = "facing '" + text + "'" + fmt(" (%+.0f deg)", off);
                    s.missionPhase = "SCAN";
                    return out(c);
                }
                if (opT_ - opAux_ > 2.0 || opT_ > in.a) {
                    if (!fail(in, "lost '" + text + "'")) return out(hover_());
                    continue;
                }
                s.missionPhase = "SCAN";
                return out(hover_());
            }

            case Op::APPROACH: {
                float off = 0, fill = 0;
                if (opT_ > in.b) { if (!fail(in, "approach timed out")) return out(hover_()); continue; }
                if (seen_(s, text, ctx, &off, nullptr, &fill)) {
                    opAux_ = opT_;
                    if (fill >= in.a) { endOp_(s); status_ = "close to '" + text + "'"; next_(pc_ + 1); continue; }
                    // Onto it before each leg, as a goto turns onto its place.
                    const bool between = !missionOn_ ||
                                         mission_.phase() == MissionController::Phase::SETTLE;
                    if (between && std::fabs(off) > 12.f) {
                        ControlCmd c = hover_();
                        c.yaw = yawTo_(off);
                        s.missionPhase = "SCAN";
                        status_ = "approach: turning onto '" + text + "'";
                        return out(c);
                    }
                    status_ = "approaching '" + text + "'";
                    // Short certified legs, re-aimed at it after every one.
                    return out(fly_(s, float(dt), true, float(wrap360(s.vehYawDeg + off)), 1.5f));
                }
                if (opT_ - opAux_ > 3.0) {
                    if (!fail(in, "lost '" + text + "'")) return out(hover_());
                    continue;
                }
                return out(missionOn_ ? fly_(s, float(dt), s.missionGoalValid, s.missionGoalBearing,
                                             s.missionLegCapM)
                                      : hover_());
            }

            case Op::APPROACH_TO: {
                float off = 0, d = -1;
                if (opT_ > in.b) { if (!fail(in, "approach timed out")) return out(hover_()); continue; }
                if (seen_(s, text, ctx, &off, nullptr, nullptr, false, nullptr, &d)) {
                    opAux_ = opT_;
                    if (d > 0.f && d <= in.a + 0.15f) {
                        endOp_(s);
                        status_ = fmt("at %.1f m from '", d) + text + "'";
                        next_(pc_ + 1); continue;
                    }
                    const bool between = !missionOn_ ||
                                         mission_.phase() == MissionController::Phase::SETTLE;
                    if (between && std::fabs(off) > 12.f) {
                        ControlCmd c = hover_();
                        c.yaw = yawTo_(off);
                        s.missionPhase = "SCAN";
                        status_ = "approach: turning onto '" + text + "'";
                        return out(c);
                    }
                    if (!(d > 0.f)) {
                        // Seen, no range: nothing says when to stop, so it
                        // does not move -- and gives up after a while.
                        if (opT_ - opAux2_ > 3.0) {
                            if (!fail(in, "no range to '" + text + "' (no depth, no size)"))
                                return out(hover_());
                            continue;
                        }
                        status_ = "approach: '" + text + "' has no range yet";
                        return out(hover_());
                    }
                    opAux2_ = opT_;
                    status_ = "approaching '" + text + "'" + fmt(" %.1f m, stop at %.1f", d, in.a);
                    // A leg never longer than what is left to the stop.
                    const float cap = std::max(0.3f, std::min(1.5f, d - in.a));
                    return out(fly_(s, float(dt), true, float(wrap360(s.vehYawDeg + off)), cap));
                }
                if (opT_ - opAux_ > 3.0) {
                    if (!fail(in, "lost '" + text + "'")) return out(hover_());
                    continue;
                }
                return out(missionOn_ ? fly_(s, float(dt), s.missionGoalValid, s.missionGoalBearing,
                                             s.missionLegCapM)
                                      : hover_());
            }

            case Op::RUN: {
                // `!delegate_`: a pause (GO off) or a handler ended it mid-step,
                // and carrying on without one was a null call in the air.
                if (first || !delegate_) {
                    delegate_ = lookup_ ? lookup_(text) : nullptr;
                    if (!delegate_) { if (!fail(in, "no mode '" + text + "'")) return out(hover_()); continue; }
                    delegate_->onEnter(s);
                    s.missionGo = true;            // a mission-like delegate is past GO already
                }
                if (opT_ >= in.a) { endOp_(s); next_(pc_ + 1); continue; }
                status_ = "running " + text + fmt(" (%.0f of %.0f s)", opT_, in.a);
                s.missionActive = false;            // its own phases, or none
                return out(delegate_->update(s, ctx));
            }

            case Op::WAIT:
                if (cond_(in.cond, s)) { next_(pc_ + 1); continue; }
                if (opT_ > in.a) {
                    if (in.jump >= 0) { next_(in.jump); continue; }
                    next_(pc_ + 1); continue;       // no else: carry on
                }
                status_ = fmt("waiting (%.0f of %.0f s)", opT_, in.a);
                s.missionPhase = "SCAN";
                return out(hover_());

            default:
                finish_(s, true, "STOPPED: unknown instruction");
                return out(hover_());
        }
    }
    status_ = "yielding (many instant steps)";
    return out(hover_());
}
