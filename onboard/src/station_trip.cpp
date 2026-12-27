#include "station_trip.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <opencv2/imgproc.hpp>

#include "mavlink_v2.hpp"         // ArduCopter's mode numbers

namespace {
constexpr double kPi = 3.14159265358979323846;
using Phase = nav::HomeSearch::Phase;
using Mode = nav::HomeSearch::Mode;
using FM = nav::HomeSearch::FcMode;
FM fcModeOf(uint32_t m) {
    switch (m) {
    case mav::COPTER_AUTO: case mav::COPTER_RTL: return FM::MISSION;
    case mav::COPTER_GUIDED: return FM::GUIDED;
    case mav::COPTER_ALT_HOLD: return FM::ALT_HOLD;
    case mav::COPTER_LAND: return FM::LAND;
    case mav::COPTER_BRAKE: return FM::BRAKE;
    default: return FM::OTHER;
    }
}
FcMode fcModeFor(Mode m) {
    switch (m) {
    case Mode::GUIDED: return FcMode::OFFBOARD;
    case Mode::LAND: return FcMode::LAND;
    case Mode::MISSION: return FcMode::MISSION;
    case Mode::BRAKE: return FcMode::BRAKE;
    default: return FcMode::ALT_HOLD;
    }
}
template <class... A> std::string fmt(const char* f, A... a) {
    char b[240];
    std::snprintf(b, sizeof b, f, a...);
    return b;
}
}  // namespace

StationTrip::~StationTrip() {
    { std::lock_guard<std::mutex> lk(m_); quit_ = true; }
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
}

void StationTrip::init(const geo::Pinhole& cam, const Params& p) {
    p_ = p;
    cam_ = cam;
    lookP_ = geo::LocaliseParams();
    lookP_.flatLevelsUp = 2;
    // HOW MANY POINTS MUST AGREE. Of 86 answers logged on 13 trips against the truth, the 84 with 20
    // and more were right (1-2 m); the two with 12 and 15 were 87 and 102 m wrong, and lost a drone.
    lookP_.minInliers = 20;
    dark_ = cv::Mat::zeros(cam.h, cam.w, CV_8U);
    restart_();
    if (p_.async && !worker_.joinable()) worker_ = std::thread([this] {
        std::unique_lock<std::mutex> lk(m_);
        while (true) {
            cv_.wait(lk, [this] { return quit_ || !jobs_.empty(); });
            if (quit_) return;
            Job j = std::move(jobs_.front());
            jobs_.pop_front();
            busy_ = true;
            lk.unlock();
            run_(j);
            lk.lock();
            busy_ = false;
            cv_.notify_all();
        }
    });
}

// A new flight starts knowing nothing of the last: another day's ground, light and wind.
void StationTrip::restart_() {
    {
        std::unique_lock<std::mutex> lk(m_);
        jobs_.clear();
        cv_.wait(lk, [this] { return !busy_; });
        found_.clear();
        mem_ = std::make_unique<geo::Memory>();
    }
    odo_ = std::make_unique<nav::DownOdometry>();
    odo_->init(cam_);
    odo_->setSurfaceAware(true);
    odo_->setLean(p_.leanSpeed);
    odo_->setCompassHeading(p_.compassHeading);
    nav::DownOdometry::CoastParams cp;
    cp.mode = 3;
    odo_->setCoast(cp);
    nav::DownOdometry::ScaleParams sp;
    sp.on = p_.cameraScale;
    odo_->setScale(sp);
    home_ = std::make_unique<nav::HomeSearch>(p_.home);
    wind_ = std::make_unique<nav::WindHold>();
    armedSeen_ = lifted_ = landed_ = landing_ = late_ = false;
    d0Set_ = markerOdo_ = markerSeen_ = false;
    learnTrip_ = true;
    d0_ = padYaw_ = up_ = flown_ = lastE_ = lastN_ = 0;
    liftT_ = -1;
    mkOffE_ = mkOffN_ = lastOdoE_ = lastOdoN_ = atE_ = atN_ = 0;
    lapFlown_ = seenT_ = 0;
    lastLearnT_ = lastLookT_ = lastSendT_ = lookLogT_ = -1e9;
    shiftE_ = shiftN_ = lastOffE_ = lastOffN_ = 0;
    shiftT_ = -1;
    windUse_ = -1;
    dT_ = -1e9; baroOff_ = 0; lastD_ = lastBaro_ = 0;
    fix_ = fid::PadFix();
    finds_ = findOk_ = 0;
}

// STARTED IN THE AIR: this program died and was started again. Taken for the box, it would
// tell ArduPilot it stands at zero, 100 m from it, and ArduPilot would fly off to put that
// right. So it goes on from where the FC has it, which has reckoned on by its IMU meanwhile:
// the height is over the FC's own zero, the box's. The ground round the box is not known this
// time; the marker still is, from above it.
void StationTrip::lateStart_(double t) {
    const FcTelemetry& tel = fc_.tel;
    late_ = armedSeen_ = lifted_ = d0Set_ = true;
    learnTrip_ = false;
    d0_ = 0;
    up_ = -double(tel.localD);
    liftT_ = t - 60;
    flown_ = 100;
    lastE_ = tel.localE; lastN_ = tel.localN;
    padYaw_ = 0;
    home_->startedInAir();
    tell_(fmt("STARTED IN THE AIR, %.0f E %.0f N of the box by ArduPilot, %.0f m up: on from there", double(tel.localE), double(tel.localN), up_));
}

bool StationTrip::fc(double t, const Fc& f) {
    const bool wasArmed = fc_.tel.armed;
    fc_ = f;
    const FcTelemetry& tel = fc_.tel;
    bool fresh = false;
    // (Armed in the box while it was away is not in the air: below that it is the box.)
    if (!heard_ && tel.linkUp && (!tel.armed || tel.localValid)) {
        heard_ = true;
        if (tel.armed && -double(tel.localD) > 1.5) { lateStart_(t); return true; }
    }
    if (!heard_) return false;
    if (tel.armed && !wasArmed && landed_) { restart_(); fc_ = f; fresh = true; }
    if (tel.armed && !d0Set_) {
        padYaw_ = tel.yawDeg * kPi / 180.0;
        d0_ = tel.localValid ? double(tel.localD) : 0.0;
        d0Set_ = true;
        armedSeen_ = true;
        fresh = true;
    }
    // Armed on the pad and disarmed again: the next arming takes the height and the heading anew.
    if (!tel.armed && armedSeen_ && !lifted_) d0Set_ = armedSeen_ = false;
    // THE HEIGHT. ArduPilot stops sending its local position when it has none -- a camera
    // dead for 10 s -- and the last one stood: 19.9 m, all the way down into a conifer. The
    // barometer goes on, on its own message.
    if (tel.localValid && (tel.localD != lastD_ || dT_ < -1e8)) { lastD_ = tel.localD; dT_ = t; }
    if (d0Set_ && tel.localValid && t - dT_ < 1.0) {
        up_ = -(double(tel.localD) - d0_);
        if (tel.baroAltM != lastBaro_) baroOff_ = double(tel.baroAltM) - up_;
    } else if (d0Set_ && tel.baroAltM != lastBaro_) up_ = double(tel.baroAltM) - baroOff_;
    lastBaro_ = tel.baroAltM;
    if (armedSeen_ && !lifted_ && up_ > 2.0) {
        lifted_ = true;
        liftT_ = t;
        tell_("off the ground, out of the box");
    }
    if (lifted_ && !landed_ && !tel.armed) {
        landed_ = true;
        tell_(fmt("down and disarmed; battery %.0f %%", 100.0 * double(tel.battPct)));
    }
    const bool was = landing_;
    landing_ = lifted_ && tel.armed && flown_ > 20.0 && fc_.mode == mav::COPTER_LAND;
    if (!p_.odometry)      // on a GPS: low over home, by the FC's own word
        landing_ = lifted_ && tel.armed && up_ < 12.0 &&
                   (fc_.mode == mav::COPTER_LAND || fc_.mode == mav::COPTER_RTL || fc_.mode == mav::COPTER_AUTO) &&
                   tel.localValid && std::hypot(double(tel.localE), double(tel.localN)) < 4.0 && t - liftT_ > 20.0;
    if (landing_ && !was && (home_->phase() == Phase::LAND || !home_->steering())) tell_(fmt("coming down, %.1f m up: the marker guides it", up_));
    return fresh;
}

const char* StationTrip::phase() const {
    if (landed_) return "down";
    if (home_->steering()) return nav::HomeSearch::name(home_->phase());
    if (landing_) return "landing";
    if (!lifted_) return armedSeen_ ? "lifting out of the box" : "in the box";
    return fc_.mode == mav::COPTER_AUTO ? "on the mission" : fc_.mode == mav::COPTER_RTL ? "returning to launch" : "flying";
}

// Where the marker puts the AIRCRAFT against the pad's centre: the ray to it, by the
// attitude, down to the pad's plane heightM below the lens.
bool StationTrip::fromPad_(const nav::DownOdometry::Sense& s, double heightM, double& e, double& n) const {
    if (!fix_.ok || heightM <= 0.05) return false;
    const geo::CamPose cp = geo::CamPose::fromAttitude(0, 0, 1.f, s.rollDeg, s.pitchDeg, s.yawDeg);
    const float x = (fix_.centre.x - cam_.cx) / cam_.fx, y = (fix_.centre.y - cam_.cy) / cam_.fy;
    const float* R = cp.R;
    const double d[3] = {R[0] * x + R[1] * y + R[2], R[3] * x + R[4] * y + R[5], R[6] * x + R[7] * y + R[8]};
    if (d[2] > -1e-3) return false;
    const double k = heightM / -d[2];
    e = -k * d[0];
    n = -k * d[1];
    return true;
}

// The picture laid out on the plane THE BOX STANDS ON, not on what the rangefinder hits. Over
// trees that is a crown one second and the ground the next: the same place learned at one size
// and looked for at another, half as big again, and region 1 was not known in 296 looks of 297,
// flying over its own way out. Too big or too small does not matter; the same twice does. (Six
// regions, out along a line and back 0, 3 and 8 m beside it: 92 looks of 144 answered, 71 by the
// rangefinder; better on five of them, worse on one; 3 and 2 of them wrong. Crowns still lean by where they are seen from.)
geo::CamPose StationTrip::pose_() const {
    return geo::CamPose::fromAttitude(odo_->e() + home_->offE(), odo_->n() + home_->offN(),
                                      float(std::max(1.0, up_ + p_.lensUpM)), odo_->imuRoll(), odo_->imuPitch(),
                                      odo_->imuYaw());
}

// ---------------------------------------------------------------------------
// THE GROUND'S MEMORY: touched by one thread only, the worker (Params::async) or this one.
// ---------------------------------------------------------------------------
void StationTrip::run_(const Job& j) {
    const int l0 = geo::levelFor(float(j.pose.agl) / cam_.fx);
    if (!j.look) {
        for (int L = l0; L >= 0 && L <= l0 + j.levels && L < geo::kLevels; ++L) {
            geo::GroundPatch g = geo::orthorectify(j.grey, cam_, j.pose, L);
            if (!g.ok()) continue;
            if (j.holeM > 0) {          // the box's own ground is better known than this
                const cv::Point2f c(float((0.0 - g.e0) / g.gsd), float((g.n0 - 0.0) / g.gsd));
                cv::circle(g.valid, cv::Point(cvRound(c.x), cvRound(c.y)), int(j.holeM / g.gsd), cv::Scalar(0), cv::FILLED);
            }
            mem_->learn(g, j.source, float(j.t));
        }
        return;
    }
    Found r;
    r.t = j.t; r.odoE = j.odoE; r.odoN = j.odoN;
    r.fix = geo::localise(j.grey, cam_, j.pose, 120.0, *mem_, lookP_);
    // FROM THIS HEIGHT TOO: a trip at 10 m learned the ground from 10 m, and matched 3
    // looks of 103 from 25. A strong match says where this frame was taken: learned, the
    // next ones find it.
    if (r.fix.ok && r.fix.inliers >= 40 && j.again) {
        Job k = j;
        k.look = false; k.again = false; k.source = 2; k.levels = 1; k.holeM = 0;
        k.pose.e = r.fix.e; k.pose.n = r.fix.n;
        run_(k);
    }
    std::lock_guard<std::mutex> lk(m_);
    found_.push_back(r);
}

void StationTrip::post_(Job j) {
    if (!p_.async) { run_(j); return; }
    {
        std::lock_guard<std::mutex> lk(m_);
        // Behind: the newest look counts, an older one waiting does not.
        if (j.look) jobs_.erase(std::remove_if(jobs_.begin(), jobs_.end(), [](const Job& q) { return q.look; }), jobs_.end());
        if (jobs_.size() > 6) return;
        j.grey = j.grey.clone();
        jobs_.push_back(std::move(j));
    }
    cv_.notify_all();
}

// LEARNED ON THE WAY UP AND OVER THE BOX, where the marker has just said where it is; and on
// the first of the trip, the drift still small: only what lies outside the box's own ground.
// And round the box once (HomeSearch's lap): from the side the same crowns lean another way, and
// they are learned from there too, all but those right by the box.
// A trip came back 34 m off beside trees and never had known ground in view (region 4). The
// camera blind once, the position is a guess: no more.
void StationTrip::learn_(double t) {
    Job j;
    j.grey = grey_; j.t = t;
    if (up_ > 3.0 && flown_ < 8.0 && t - lastLearnT_ >= 0.7) {
        lastLearnT_ = t;
        j.pose = pose_();
        post_(std::move(j));
    } else if (learnTrip_ && home_->phase() == Phase::LAP && t - lastLearnT_ >= 0.8) {
        lastLearnT_ = t; lapFlown_ = flown_;
        j.pose = pose_();
        j.holeM = 0.5 * up_;
        post_(std::move(j));
    } else if (learnTrip_ && home_->phase() == Phase::IDLE && up_ > 8.0 && flown_ >= 8.0 && flown_ < std::max(70.0, lapFlown_ + 45.0) && t - lastLearnT_ >= 1.0) {
        lastLearnT_ = t;
        j.pose = pose_();
        j.holeM = 1.1 * up_;
        post_(std::move(j));
    }
}

void StationTrip::look_(double t) {
    // On the way too, where the odometry may be wrong enough to be near home: once a second.
    const bool passing = home_->phase() == Phase::IDLE && flown_ > 60.0 &&
                         std::hypot(odo_->e(), odo_->n()) < 40.0 + 0.25 * flown_;
    if (!(home_->steering() || passing) || home_->phase() == Phase::LAND || home_->phase() == Phase::LAP || t - lastLookT_ < (passing ? 1.0 : 0.5)) return;
    lastLookT_ = t;
    Job j;
    j.look = true; j.grey = grey_; j.pose = pose_(); j.t = t; j.odoE = odo_->e(); j.odoN = odo_->n();
    j.again = home_->phase() == Phase::GOTO;
    post_(std::move(j));
}

void StationTrip::home_step_(double t, const Frame& f, Link& link, bool anchored, bool marker, double mkE, double mkN) {
    const FcTelemetry& tel = fc_.tel;
    nav::HomeSearch::In hi;
    hi.t = t;
    hi.fc = fcModeOf(fc_.mode);
    hi.airborne = lifted_;
    hi.e = odo_->e(); hi.n = odo_->n(); hi.up = up_;
    hi.speed = std::hypot(double(tel.localVn), double(tel.localVe));
    // (On the way up, over the marker, the camera's speed takes a while.)
    hi.valid = odo_->valid() || anchored || (t - liftT_ < 8 && flown_ < 5);
    hi.fcHomeM = tel.localValid ? std::hypot(double(tel.localE), double(tel.localN)) : 1e9;
    hi.marker = marker; hi.markerE = mkE; hi.markerN = mkN;
    {
        std::lock_guard<std::mutex> lk(m_);
        while (!found_.empty()) {
            const Found r = found_.front();
            found_.pop_front();
            ++finds_;
            if (r.fix.ok) {
                ++findOk_;
                // What it has flown since that picture was taken goes on top.
                hi.fix = true;
                hi.fixE = r.fix.e + (odo_->e() - r.odoE); hi.fixN = r.fix.n + (odo_->n() - r.odoN);
            }
            if (t - lookLogT_ >= 4.0) {
                lookLogT_ = t;
                tell_(r.fix.ok ? fmt("the camera says %.1f E %.1f N of the box (%d inliers)", hi.fixE, hi.fixN, r.fix.inliers)
                               : fmt("%d of %d looks matched; %s (level %d, %d cells, %d alike, %d inliers)", findOk_, finds_, r.fix.why.c_str(),
                                     r.fix.level, r.fix.cells, r.fix.candidates, r.fix.inliers));
            }
        }
    }
    hi.vE = double(tel.localVe); hi.vN = double(tel.localVn); hi.heading = double(tel.yawDeg);
    if (p_.lookAhead && up_ > 3.0 && !landing_) hi.ring = f.ring;
    hi.homeward = fc_.mode == mav::COPTER_RTL || (tel.missionTotal > 2 && tel.missionSeq >= tel.missionTotal - 2);
    hi.charge = tel.battV > 0.f ? double(tel.battPct) : -1.0;
    hi.agl = odo_->rangefinderOk() ? odo_->rangefinder() : -1.0;
    double pE, pN;
    nav::WindHold::push(double(f.sense.rollDeg), double(f.sense.pitchDeg), double(f.sense.yawDeg), pE, pN);
    // (Climbing out it still stands over the box: the FC's own speed does until the camera's is there.)
    wind_->step(t, (hi.valid || t - liftT_ < 8) && tel.localValid && lifted_, pE, pN, double(tel.localVe),
                double(tel.localVn), hi.agl > 0 ? hi.agl : hi.up);
    const float lim = fc_.maxLeanDeg;
    if (lim > 1.f) {
        wind_->maxLean(double(lim));
        hi.windUse = wind_->use(double(lim));
        hi.windUseUp = wind_->use(double(lim), true);
    }
    windUse_ = hi.windUse;

    const nav::HomeSearch::Out o = home_->step(hi);
    if (!o.say.empty()) tell_(o.say);
    if (o.mode != Mode::NONE && t - lastSendT_ >= 0.3) {
        lastSendT_ = t;
        link.mode(fcModeFor(o.mode));
    }
    if (home_->phase() == Phase::BLIND || o.sink) {
        // STANDING STILL, NOT LEVEL: against the wind as the trip has shown it.
        ControlCmd c;
        c.valid = true;
        double roll, down;
        wind_->lean(double(tel.yawDeg), roll, down);
        if (lim > 1.f) { c.roll = float(roll) / lim; c.pitch = float(down) / lim; }
        if (o.sink) c.throttle = -0.9f;         // some 0.75 m/s (-0.5 was 0.41 in SITL: the pack ended first)
        link.lean(c);
    }
    // TWO FRAMES: the FC's drifts, the target is the box's.
    const double wE = home_->e(hi), wN = home_->n(hi);
    const bool jump = std::hypot(home_->offE() - lastOffE_, home_->offN() - lastOffN_) > 1.0;
    lastOffE_ = home_->offE(); lastOffN_ = home_->offN();
    const double k = shiftT_ < 0 || jump ? 1.0 : std::min(1.0, t - shiftT_);
    shiftE_ += k * ((tel.localE - wE) - shiftE_);
    shiftN_ += k * ((tel.localN - wN) - shiftN_);
    shiftT_ = t;
    if (o.target && hi.fc == FM::GUIDED && t - lastSendT_ >= 0.4) {
        lastSendT_ = t;
        link.goTo(float(o.n + shiftN_), float(o.e + shiftE_), float(d0_ - o.up), float(o.turn ? o.yaw * kPi / 180.0 : padYaw_));
    }
}

void StationTrip::frame(double t, const Frame& f, Link& link) {
    const FcTelemetry& tel = fc_.tel;
    // NOT A WORD before it is known whether this is the box or the air (fc): zero is a position too.
    if (!heard_) return;
    // NO PICTURE IS A BLACK ONE: the odometry then finds nothing in it, and says so.
    grey_ = f.grey.empty() || f.grey.size() != dark_.size() || f.grey.type() != CV_8U ? dark_ : f.grey;
    fix_ = grey_.data == dark_.data ? fid::PadFix() : fid::padFix(fid::detect(grey_, padLayout_), padLayout_, cam_.fx);
    if (p_.odometry && !landed_) {
        // Anchored on the marker on the way up, odometry from there; and on the way back,
        // once it is in view, the marker IS the odometry, offset to where that left off.
        bool anchored = false;
        double ce, cn;
        if (lifted_ && flown_ < 15.0 && fromPad_(f.sense, std::max(0.1, up_ + p_.lensUpM), ce, cn)) {
            odo_->reset(ce, cn, f.sense, up_);
            lastE_ = ce; lastN_ = cn;
            anchored = true;
        }
        if (lifted_ && !odo_->started()) odo_->reset(late_ ? double(tel.localE) : 0.0, late_ ? double(tel.localN) : 0.0, f.sense, up_);
        if (odo_->started() && !anchored) odo_->step(grey_, f.sense, up_, t);
        if (odo_->started() && std::hypot(odo_->e() - lastE_, odo_->n() - lastN_) > 0.5) {
            flown_ += std::hypot(odo_->e() - lastE_, odo_->n() - lastN_);
            lastE_ = odo_->e(); lastN_ = odo_->n();
        }
        double mkE = 0, mkN = 0;
        const bool marker = lifted_ && odo_->started() &&
                            (flown_ > 20.0 || (home_->steering() && home_->phase() != Phase::FEEL)) && home_->phase() != Phase::LAP &&
                            fromPad_(f.sense, std::max(0.3, odo_->rangefinder()), mkE, mkN);
        if (marker && !markerSeen_) {
            markerSeen_ = true;
            tell_(fmt("THE BOX'S MARKER IN VIEW: the odometry had it %.2f m from where it is",
                      std::hypot(odo_->e() - mkE, odo_->n() - mkN)));
        }
        if (marker && !markerOdo_) {
            markerOdo_ = true;
            mkOffE_ = odo_->e() - mkE; mkOffN_ = odo_->n() - mkN;
        }
        VisionOdom vo;
        vo.rollDeg = tel.rollDeg; vo.pitchDeg = tel.pitchDeg; vo.yawDeg = tel.yawDeg;
        vo.quality = 80;
        vo.stampS = f.stampS;
        // In the box with a dead camera: nothing is said, and ArduPilot refuses to arm ("VisOdom: not healthy").
        bool send = lifted_ || grey_.data != dark_.data;
        if (markerOdo_) {
            if (marker) {
                lastOdoE_ = mkE + mkOffE_; lastOdoN_ = mkN + mkOffN_;
                atE_ = odo_->e(); atN_ = odo_->n();
            }
            vo.e = float(lastOdoE_ + (odo_->e() - atE_)); vo.n = float(lastOdoN_ + (odo_->n() - atN_));
            vo.u = float(up_);
        } else if (odo_->started()) {
            if (!odo_->valid() && !anchored) send = false;
            vo.e = float(odo_->e()); vo.n = float(odo_->n()); vo.u = float(up_);
            vo.ve = float(odo_->ve()); vo.vn = float(odo_->vn());
        }
        if (send && link.vision(vo)) ++odomSent_;
        if (p_.homeSearch && odo_->started()) {
            // As far as it may lean (ATC_ANGLE_MAX). It was 12 deg, and 12 m/s of wind takes
            // more than that to stand in. The projection knows the lean.
            const bool level = std::hypot(odo_->imuRoll(), odo_->imuPitch()) < 33.0;
            // (For a second it coasts, good to some decimetres: over trees that happens, and it cost the rest of the lap.)
            if (odo_->valid()) seenT_ = t;
            else if (flown_ >= 8.0 && t - seenT_ > 1.0) learnTrip_ = false;
            if (odo_->valid() && level) { learn_(t); look_(t); }
            home_step_(t, f, link, anchored, marker, mkE, mkN);
        }
    }
    if (fix_.ok && !landed_ && (landing_ || (p_.odometry && markerSeen_ && up_ < 12.0)) &&
        link.landingTarget(std::atan((fix_.centre.x - cam_.cx) / cam_.fx), std::atan((fix_.centre.y - cam_.cy) / cam_.fy), fix_.distM))
        ++targets_;
}
