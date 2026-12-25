#pragma once
// ---------------------------------------------------------------------------
// COMING HOME TO THE BOX WHEN THE POSITION HAS DRIFTED.
//
// The FC flies a mission home on its own estimate and comes down where that says
// home is. Without GPS that is metres to tens of metres off (station trips on
// region worlds, 2026-12-24: 1.2, 7.5, ~40 and ~40 m), and from 8 m up the camera
// sees 7-9 m to each side: past that the box is simply not in the picture, and
// nothing looked for it.
//
// This does. It watches while the FC flies (IDLE); when the FC believes it is
// home it takes over (GUIDED), at the height it is flying at:
//   LOOK    the camera's frame against the ground it learned at take-off
//           (geo_memory); several answers that agree are the position from then on
//   RINGS   no answer: widening circles round where home should have been
//   GOTO    over the box by the camera's position; DOWN to where the marker reads
//   LAND    over the marker: the FC's precision landing
//   HOVER   not found: it stays up and says so. IT NEVER LANDS UNFOUND, but for
//           one case: THE BATTERY AT ITS END. Then the choice is not hovering or
//           landing but falling or landing (EMPTY). Long before that, a trip that
//           has only the charge left to get home breaks off and does (nothing
//           else watched it: ArduPilot's battery failsafe is off until it is set).
// The camera going blind in the air (branches before the lens): stop flying on a
// position that is only guessed, level at that height, and go on with the
// mission when it sees again (a third time: come home). At 25 m, well over
// the trees, one trip lost its camera for 8 s: ArduPilot's EKF failsafe ordered a
// landing 195 m out, and landed there with the camera long back. Out of a mode
// that flies on a position before that, the failsafe has nothing to act on.
// Someone else changing the mode takes it back at once (YIELDED).
//
// NEVER UP WHERE IT HAS NOT BEEN. No camera on this aircraft looks up, so a climb
// is a climb into the unknown: a branch overhead is found by hitting it. It
// searches at the height it came at, and goes higher only in a column it has
// itself flown through (its own track, colM around). Blind, it holds its height;
// low when it sees again, it goes back the way it came, the one way known open.
//
// Decisions only: no camera, no link, no clock of its own. Metres from the box,
// east / north / up over the take-off point.
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>
#include <deque>
#include <string>
#include <vector>

namespace nav {

class HomeSearch {
public:
    struct Params {
        double awayM = 20;          // it has been this far out: a trip, and coming home means something
        double headwayM = 10;       // a mission that gets no farther than this...
        double headwayS = 75;       // ...in this long is held by the wind: home
        double flownM = 40;         // ...or has flown this much, near as it stayed
        double deniedM = 4;         // gone down on a match and no marker: matches within this of it are not believed again
        double homeM = 4;           // the FC believes it is this near home: take over
        double colM = 1.0;          // "it has been here": within this of its own track
        double lookS = 8;           // hovering, before the rings
        double ringStepM = 22;      // the camera sees +-30 x 22 m from 25 m up
        double ringMaxM = 88;
        double giveUpS = 420;
        int    fixes = 7;           // the last looks kept
        int    agree = 3;           // of them, this many...
        double agreeM = 3;          // ...within this of their median: believed
        double fixAgeS = 8;
        double downUpM = 8;         // the marker reads from here
        double markerS = 15;        // at that height without it: up again
        int    maxDowns = 3;
        double lostMarkerS = 3;     // landing without seeing it for this long...
        double lostMarkerUpM = 2;   // ...from higher than this: not landing
        double blindS = 2;          // no position from the camera for this long
        double seeS = 1;            // ...and again for this long
        double homeCharge = 0.25;   // on the mission with this left at most: home...
        double homeReserve = 0.15;  // ...or with this more than the way home takes,
        double wayBack = 1.6;       // ...a metre of it (upwind, and the search) taken as this many flown so far
        double emptyCharge = 0.10;  // off the mission: down, gently, here
        double chargeS = 5;         // for this long, not one sagging reading
        double nearGroundM = 2.5;   // blind and down to this over the ground: LAND does the rest
        int    maxResumes = 2;      // back to the mission after a blind spell, this often
    };
    enum class Phase { IDLE, BLIND, LOOK, RINGS, GOTO, DOWN, LAND, HOVER, YIELDED, RESUME, BACK, EMPTY };
    enum class Mode { NONE, GUIDED, ALT_HOLD, LAND, MISSION };   // what the FC should be in; NONE: leave it
    enum class FcMode { MISSION, GUIDED, ALT_HOLD, LAND, OTHER };   // MISSION: AUTO or RTL

    struct In {
        double t = 0;
        FcMode fc = FcMode::OTHER;
        bool   airborne = false;
        double e = 0, n = 0, up = 0, speed = 0;   // the camera's odometry, uncorrected
        double fcHomeM = 1e9;                     // how far from home the FC thinks it is: ITS belief starts the descent
        bool   valid = true;                      // ...is being measured, not coasted
        bool   marker = false;                    // the box's marker is in view, and by it:
        double markerE = 0, markerN = 0;          // where the aircraft is
        bool   fix = false;                       // a NEW answer from the place memory:
        double fixE = 0, fixN = 0;
        double charge = -1;                       // left in the battery, 0..1; -1: not known
        double agl = -1;                          // over whatever is under it (the rangefinder); -1: not known
    };
    struct Out {
        Mode   mode = Mode::NONE;
        bool   target = false;                    // go to e, n, up (true metres from the box)
        double e = 0, n = 0, up = 0;
        bool   sink = false;                      // ALT_HOLD, blind: come down slowly while holding against the wind
        std::string say;                          // once, when something changes
    };

    HomeSearch() = default;
    explicit HomeSearch(const Params& p) : p_(p) {}

    Phase phase() const { return ph_; }
    static const char* name(Phase p) {
        static const char* k[] = {"watching", "BLIND: holding level", "LOOKING for the box", "CIRCLING for the box",
                                  "going to the box", "down to the marker", "landing on the marker",
                                  "BOX NOT FOUND: hovering", "yielded",
                                  "back to the mission", "back the way it came",
                                  "BATTERY AT ITS END: coming down here"};
        return k[int(p)];
    }
    bool steering() const { return ph_ != Phase::IDLE && ph_ != Phase::YIELDED && ph_ != Phase::RESUME; }
    // Where it is, by everything known: the odometry and the correction.
    double e(const In& s) const { return s.e + offE_; }
    double n(const In& s) const { return s.n + offN_; }
    double offE() const { return offE_; }
    double offN() const { return offN_; }
    bool corrected() const { return corrected_; }

    Out step(const In& s) {
        Out o;
        if (ph_ == Phase::YIELDED) return o;
        const double dt = lastT_ < 0 ? 0 : std::max(0.0, s.t - lastT_);
        lastT_ = s.t;
        if (!s.airborne) return o;
        const double raw = std::hypot(s.e, s.n);
        if (raw > p_.awayM) away_ = true;
        if (hadLast_) flown_ += std::hypot(s.e - lastE_, s.n - lastN_);
        lastE_ = s.e; lastN_ = s.n; hadLast_ = true;
        if (flown_ > p_.flownM) away_ = true;
        tripUp_ = ph_ == Phase::IDLE ? std::max(tripUp_, s.up) : tripUp_;
        // Its own track, a point every half metre: where it is known to be open.
        if (s.valid && (track_.empty() || std::hypot(s.e - track_.back().e, s.n - track_.back().n) > 0.5 ||
                        std::fabs(s.up - track_.back().up) > 0.5)) {
            if (ph_ != Phase::BACK) track_.push_back({s.e, s.n, s.up});
            while (track_.size() > 1200) track_.pop_front();
        }
        if (s.charge >= 0 && charge0_ < 0) charge0_ = s.charge;
        const double perM = flown_ > 60 && s.charge >= 0 ? std::max(0.0, charge0_ - s.charge) / flown_ : 0;
        lowS_ = s.charge >= 0 && s.charge < std::max(p_.homeCharge, p_.homeReserve + p_.wayBack * perM * raw) ? lowS_ + dt : 0;
        emptyS_ = s.charge >= 0 && s.charge < p_.emptyCharge ? emptyS_ + dt : 0;
        blind_ = s.valid || s.marker ? 0 : blind_ + dt;
        sees_ = s.valid || s.marker ? sees_ + dt : 0;

        if (ph_ == Phase::IDLE) {
            if (s.fc != FcMode::MISSION || !away_) return o;
            if (blind_ >= p_.blindS) {
                begin_(s);
                enter_(Phase::BLIND, s.t);
                fromMission_ = true;
                o.say = "the camera is blind: off the mission, holding level";
            } else if (raw > 2 * p_.homeM && lowS_ >= p_.chargeS) {
                begin_(s);
                enter_(Phase::RINGS, s.t);
                rings_(s);
                o.say = "THE CHARGE LEFT IS FOR THE WAY HOME: off the mission, home from here";
            } else if (raw > 2 * p_.homeM && heldByWind_(s)) {
                // THE WIND HOLDS IT. ArduPilot leans as far as it may and gets nowhere (9 m/s
                // against 15 degrees: 0.2 m/s for two minutes and more), and would until the
                // battery ends it. Out is optional, home is not: home, while there is charge.
                begin_(s);
                enter_(Phase::RINGS, s.t);
                rings_(s);
                o.say = "NO HEADWAY against the wind: off the mission, home from here";
            } else if (raw < p_.homeM || s.fcHomeM < p_.homeM) {
                begin_(s);
                enter_(Phase::LOOK, s.t);
                o.say = "home by the odometry: taking over, looking for the box";
            } else {
                return o;
            }
        }
        if (ph_ == Phase::RESUME) {
            if (s.fc == FcMode::MISSION) { ph_ = Phase::IDLE; asked_ = Mode::NONE; had_ = false; return o; }
            if (s.fc != FcMode::ALT_HOLD) { ph_ = Phase::YIELDED; o.say = "the mode was changed: yielding"; return o; }
            o.mode = Mode::MISSION;
            return o;
        }
        // THE BATTERY AT ITS END, and not over the box: down while it can still be
        // flown down. (Over the marker it is landing anyway.)
        if (emptyS_ >= p_.chargeS && ph_ != Phase::EMPTY && ph_ != Phase::LAND && !(ph_ == Phase::DOWN && s.marker)) {
            enter_(Phase::EMPTY, s.t);
            landNow_ = blind_ < p_.blindS;
            o.say = landNow_ ? "THE BATTERY IS AT ITS END and the box not found: landing here, it would fall"
                             : "THE BATTERY IS AT ITS END and the camera blind: down slowly here, it would fall";
        }
        if (ph_ == Phase::EMPTY && !landNow_ && (blind_ <= 0 || (s.agl >= 0 && s.agl < p_.nearGroundM))) landNow_ = true;
        // Taken back by someone: only once the mode asked for had arrived.
        const Mode want = ph_ == Phase::BLIND || (ph_ == Phase::EMPTY && !landNow_) ? Mode::ALT_HOLD
                        : ph_ == Phase::LAND || ph_ == Phase::EMPTY ? Mode::LAND : Mode::GUIDED;
        const bool isIt = (want == Mode::ALT_HOLD && s.fc == FcMode::ALT_HOLD) || (want == Mode::LAND && s.fc == FcMode::LAND) ||
                          (want == Mode::GUIDED && s.fc == FcMode::GUIDED);
        if (want != asked_) { asked_ = want; had_ = false; }
        if (isIt) had_ = true;
        else if (had_) {
            ph_ = Phase::YIELDED;
            o.say = "the mode was changed: yielding";
            return o;
        }
        o.mode = isIt ? Mode::NONE : want;
        if (ph_ == Phase::EMPTY) { o.sink = !landNow_; return o; }

        take_(s);
        const double pe = e(s), pn = n(s);
        if (ph_ != Phase::BLIND && ph_ != Phase::LAND && blind_ >= p_.blindS) {
            enter_(Phase::BLIND, s.t);
            fromMission_ = false;
            o.say = "the camera is blind: holding level";
            o.mode = Mode::ALT_HOLD;
            asked_ = Mode::ALT_HOLD; had_ = false;
            return o;
        }
        // The marker outranks everything: it IS the box.
        if (s.marker && (ph_ == Phase::LOOK || ph_ == Phase::RINGS || ph_ == Phase::GOTO || ph_ == Phase::HOVER)) {
            enter_(Phase::DOWN, s.t);
            o.say = "the box's marker is in view";
        }
        switch (ph_) {
        case Phase::BLIND:
            if (sees_ < p_.seeS) return o;
            o.mode = Mode::GUIDED;
            if (s.up < tripUp_ - 3.0 && track_.size() > 4) {
                // LOW, among whatever blinded it: back along its own track to
                // where it still had its height. Not straight up.
                enter_(Phase::BACK, s.t);
                o.say = "the camera sees again, low: back the way it came";
            } else if (fromMission_ && resumes_ < p_.maxResumes) {
                ++resumes_;
                fromMission_ = false;
                enter_(Phase::RESUME, s.t);
                o.say = "the camera sees again: on with the mission";
                o.mode = Mode::MISSION;
            } else {
                begin_(s);
                enter_(Phase::RINGS, s.t);              // from its middle: home first, then round it
                rings_(s);
                o.say = "the camera sees again: home from here";
            }
            asked_ = o.mode; had_ = false;
            return o;
        case Phase::BACK: {
            while (track_.size() > 1 && std::hypot(track_.back().e - s.e, track_.back().n - s.n) < 1.0 &&
                   std::fabs(track_.back().up - s.up) < 1.0) track_.pop_back();
            to_(o, track_.back().e + offE_, track_.back().n + offN_, track_.back().up);
            if (s.up > tripUp_ - 2.0 || s.t - t0_ > 60.0) {
                begin_(s);
                enter_(Phase::RINGS, s.t);
                rings_(s);
                o.say = "back at its height: home from here";
            }
            break;
        }
        case Phase::LOOK:
            to_(o, holdE_, holdN_, searchUp_);
            if (s.up < searchUp_ - 2.0) { t0_ = s.t; }          // back up its own column first
            if (believed_) found_(o, s.t);
            else if (s.t - t0_ > p_.lookS) { enter_(Phase::RINGS, s.t); rings_(s); o.say = "no match here: widening circles"; }
            break;
        case Phase::RINGS:
            if (believed_) { found_(o, s.t); break; }
            if (wp_ < ring_.size() && std::hypot(pe - ring_[wp_].first, pn - ring_[wp_].second) < 3.0) ++wp_;
            // (The clock is for the search. The way home to its middle may be long, and upwind.)
            if (wp_ >= ring_.size() || s.t - began_ > (wp_ == 0 ? 4.0 : 1.0) * p_.giveUpS) {
                enter_(Phase::HOVER, s.t);
                o.say = "THE BOX WAS NOT FOUND: hovering where home should be, not landing";
                break;
            }
            to_(o, ring_[wp_].first, ring_[wp_].second, searchUp_);
            break;
        case Phase::GOTO: {
            to_(o, 0, 0, searchUp_);
            const bool fresh = !fixes_.empty() && s.t - fixes_.back().t < p_.fixAgeS;
            // Over the box by its last known correction, the match gone quiet: go
            // down and look for the marker, which reads 7 m to each side. (Region
            // 2 at 10 m turned back to circling 8 m from its box.) maxDowns bounds it.
            if (!fresh && s.t - t0_ > 6.0 && std::hypot(pe, pn) < 2.5 && s.speed < 1.0) {
                enter_(Phase::DOWN, s.t);
                o.say = "over the box by the last match: down to look for its marker";
                break;
            }
            if (!fresh && s.t - t0_ > 45.0) { enter_(Phase::RINGS, s.t); rings_(s); o.say = "the match is gone: circling again"; break; }
            if (fresh && std::hypot(pe, pn) < 2.5 && s.speed < 1.0) { enter_(Phase::DOWN, s.t); o.say = "over the box by the camera: down to its marker"; }
            break;
        }
        case Phase::DOWN:
            to_(o, 0, 0, downUp_());
            if (s.marker) { t0_ = s.t; }
            if (s.marker && std::hypot(pe, pn) < 0.8 && s.speed < 0.5 && std::fabs(s.up - downUp_()) < 1.5) {
                enter_(Phase::LAND, s.t);
                o.say = "over the marker: LAND";
                o.mode = Mode::LAND;
                asked_ = Mode::LAND; had_ = false;
                o.target = false;
            } else if (!s.marker && s.up < downUp_() + 1.5 && s.t - t0_ > p_.markerS) {
                // GROUND THAT LOOKS LIKE HOME'S and has no box on it: not believed
                // again. It used to go back to the same place until maxDowns, and
                // from the hover too.
                denied_.push_back({s.t, offE_, offN_});
                if (++downs_ >= p_.maxDowns) { enter_(Phase::HOVER, s.t); o.say = "THE BOX WAS NOT FOUND: hovering, not landing"; }
                else { fixes_.clear(); believed_ = false; begin_(s); enter_(Phase::RINGS, s.t); rings_(s); o.say = "no marker here: not the place; back up the way it came down, and on"; }
            } else if (s.up >= downUp_() + 1.5 && !s.marker) {
                t0_ = s.t;
            }
            break;
        case Phase::LAND:
            // THE MARKER GONE ON THE WAY DOWN, and not because it is too near to
            // read: pushed off it, or blind. Not on down: up its own column to it.
            if (s.marker) lastMarkerT_ = s.t;
            else if (s.t - std::max(lastMarkerT_, t0_) > p_.lostMarkerS && s.up > p_.lostMarkerUpM && landTries_ < p_.maxDowns) {
                ++landTries_;
                enter_(Phase::DOWN, s.t);
                o.say = "the marker is lost on the way down: up to it again";
                o.mode = Mode::GUIDED;
                asked_ = Mode::GUIDED; had_ = false;
                to_(o, 0, 0, downUp_());
            }
            break;
        case Phase::HOVER:
            to_(o, 0, 0, searchUp_);
            if (believed_) found_(o, s.t);
            break;
        default: break;
        }
        return o;
    }

private:
    static constexpr double kTurn = 6.283185307179586;      // (M_PI is not in MSVC)
    struct F { double t, e, n; };
    struct T { double e, n, up; };        // its track, in the odometry
    void enter_(Phase p, double t) { ph_ = p; t0_ = t; }
    void begin_(const In& s) {
        if (began_ <= 0) began_ = s.t;
        searchUp_ = knownUp_(s);
        holdE_ = e(s); holdN_ = n(s);
    }
    // As high as it has itself been within colM of here; at least where it is.
    double knownUp_(const In& s) const {
        double u = s.up;
        for (const T& q : track_) if (std::hypot(q.e - s.e, q.n - s.n) <= p_.colM) u = std::max(u, q.up);
        return u;
    }
    // Down to where the marker reads -- never up to it.
    double downUp_() const { return std::min(p_.downUpM, searchUp_); }
    static void to_(Out& o, double e, double n, double up) { o.target = true; o.e = e; o.n = n; o.up = up; }
    void found_(Out& o, double t) { enter_(Phase::GOTO, t); o.say = "the camera knows this ground: going to the box"; }
    // The correction: the marker's, else the median of the looks that agree.
    void take_(const In& s) {
        if (s.marker) {
            offE_ = s.markerE - s.e; offN_ = s.markerN - s.n;
            corrected_ = believed_ = true;
            fixes_.clear();
            return;
        }
        if (!s.fix) {
            if (!fixes_.empty() && s.t - fixes_.back().t > p_.fixAgeS && ph_ != Phase::DOWN) { fixes_.clear(); believed_ = false; }
            return;
        }
        for (const F& f : denied_)
            if (std::hypot(s.fixE - s.e - f.e, s.fixN - s.n - f.n) < p_.deniedM) return;
        fixes_.push_back({s.t, s.fixE - s.e, s.fixN - s.n});
        while (int(fixes_.size()) > p_.fixes) fixes_.pop_front();
        std::vector<double> a, b;
        for (const F& f : fixes_) { a.push_back(f.e); b.push_back(f.n); }
        std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end());
        const double me = a[a.size() / 2], mn = b[b.size() / 2];
        int near = 0;
        for (const F& f : fixes_) near += std::hypot(f.e - me, f.n - mn) < p_.agreeM;
        // One lone answer in a forest that looks alike is not a position.
        if (near >= p_.agree && 2 * near > int(fixes_.size())) { offE_ = me; offN_ = mn; corrected_ = believed_ = true; }
    }
    // Widening circles round where home should be, from the side it is on.
    void rings_(const In& s) {
        // Broken off (blind, a place that was not it): on from where it was. From
        // the start each time, a drone that kept going blind never left the first.
        if (wp_ > 0 && wp_ < ring_.size()) return;
        ring_.clear(); wp_ = 0;
        const double a0 = std::atan2(e(s), n(s));
        ring_.push_back({0, 0});
        for (double r = p_.ringStepM; r <= p_.ringMaxM + 0.1; r += p_.ringStepM) {
            const int k = std::max(6, int(std::ceil(kTurn * r / p_.ringStepM)));
            for (int i = 0; i <= k; ++i) ring_.push_back({r * std::sin(a0 + kTurn * i / k), r * std::cos(a0 + kTurn * i / k)});
        }
    }

    Params p_;
    Phase ph_ = Phase::IDLE;
    Mode asked_ = Mode::NONE;
    bool had_ = false, away_ = false, corrected_ = false, believed_ = false;
    double lastT_ = -1, t0_ = 0, began_ = 0, blind_ = 0, sees_ = 0, tripUp_ = 0, searchUp_ = 0, holdE_ = 0, holdN_ = 0;
    double offE_ = 0, offN_ = 0;
    // Not once headwayM from where it was, for headwayS.
    bool heldByWind_(const In& s) {
        if (!s.valid || windT_ < 0 || std::hypot(s.e - windE_, s.n - windN_) > p_.headwayM) {
            windE_ = s.e; windN_ = s.n; windT_ = s.t;
            return false;
        }
        return s.t - windT_ > p_.headwayS;
    }
    double windE_ = 0, windN_ = 0, windT_ = -1;
    std::deque<F> fixes_;
    std::vector<F> denied_;               // offsets that led to no marker
    double lastMarkerT_ = -1e9;
    int landTries_ = 0;
    double flown_ = 0, lastE_ = 0, lastN_ = 0;
    bool hadLast_ = false;
    std::deque<T> track_;
    std::vector<std::pair<double, double>> ring_;
    size_t wp_ = 0;
    int downs_ = 0, resumes_ = 0;
    bool fromMission_ = false;
    double charge0_ = -1, lowS_ = 0, emptyS_ = 0;
    bool landNow_ = false;
};

}  // namespace nav
