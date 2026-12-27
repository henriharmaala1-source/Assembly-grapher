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
//   (on the way: the same look. Ground it knows says how far off the position is
//           long before the odometry thinks it is home, and on the last leg it goes
//           straight to the box: a trip 49 m off flew by its box at 4 m, not looking)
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
// SOMETHING IN THE WAY (navcore/ahead_guard.hpp, the forward depth camera's ring):
// brake, step past it the way that is open, on with what it was doing (AROUND).
// No way past: home from there. Going anywhere itself it turns its nose there
// first, so the camera looks where it flies.
// TOO MUCH WIND TO COME BACK AGAINST is known from the lean it takes to stand
// still, seconds into the climb, not from having been carried off: 9 m/s let a trip
// go 170 m downwind and hung it there, 12 m/s took one 280 m and on (2026-12-25).
// Out is optional: home while the box is near. DECIDED ON THE CLIMB, by the wind it
// is climbing into: 15 s later one was 60 m downwind of its box, leaning all it could.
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

#include "ahead_guard.hpp"

namespace nav {

class HomeSearch {
public:
    struct Params {
        double awayM = 20;          // it has been this far out: a trip, and coming home means something
        double headwayM = 10;       // a mission that gets no farther than this...
        double headwayS = 75;       // ...in this long is held by the wind: home
        double windUse = 0.75;      // standing still takes more than this much of all it may lean, on average over
        double windMeanS = 8;       // ...this long: too much wind. A gust is not the wind: judged by 0.8 s, two trips of
                                    // four were turned back in 6 m/s of it.
        double feelUpM = 3;         // on the way up it stops here, over the box, where there is half the wind's push...
        // ...and once more here, where the wind is nearly all there and the way back is 4 s, not 13. (Region 2,
        // 9 m/s, twice: a lull over the box, 52 and 60 %, then 92 and 95 at 24 m, and blown 24-26 m into a
        // tree on the way down from there.) 0: only the once.
        double feelAgainUpM = 12, feelAgainS = 4;      // (no longer: if it is too much it is being blown away meanwhile)
        double feelS = 6;           // ...and feels it for this long before it goes up into it. 0: never.
        // ONE GUST IS NOT THE WIND. In the same 6 m/s 32 trips felt 28 to 79 %, and one in 9 m/s felt
        // 60: up it went, 92 % at 24 m, and 26 m downwind into a tree on the way back down. Between these
        // it feels on, feelMaxS at most, and goes with this much or less.
        double feelUnsure = 0.55, feelSure = 1.0, feelMaxS = 20, feelGo = 0.70;
        // ONCE ROUND THE BOX BEFORE IT GOES. The camera knows ground it has seen, from about where it saw
        // it, and it had seen a strip: of the looks that failed on 49 trips three in four were more than 20 m
        // to the side of that (2026-12-26). A circle this many times its height wide, within these; then the mission.
        double lapPerM = 1.25, lapMinM = 20, lapMaxM = 40;      // lapMaxM 0: never
        double lapCharge = 0.6;     // ...with this much in the pack at least
        double lapMaxS = 150;       // ...and no longer than this
        double windHard = 0.9;      // ...or more than this for windUseS: at once, there may be no way back in a moment.
        double upFromM = 8;         // still over the box, on the way up
        double windDownM = 4;       // ...then the marker is read from here: 0.6 of the wind it was turned back by
        double windUseS = 0.8;       // (At 0.75, 8 m/s for SITL's quad at 30 deg, it still makes 1.7 m/s against it.)
        double flownM = 40;         // ...or has flown this much, near as it stayed
        // No position is this far off (1 km of trip: 58 m at the most); the answer is. But for every
        // second it flew blind, anything it may have flown in it: 20 s blind made one 90 m off, and
        // every answer it then got, all of them right, was thrown away (region 1, 2026-12-26).
        double maxOffM = 80, blindMps = 6;
        double deniedM = 4;         // gone down on a match and no marker: matches within this of it are not believed again
        double nowhereM = 30;       // on the mission among treetops, no farther than this...
        double nowhereS = 100;      // ...in this long: home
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
        double crownM = 5;          // without the marker no nearer than this to a treetop
        int    maxDowns = 3;
        double lostMarkerS = 3;     // landing without seeing it for this long...
        double lostMarkerUpM = 2;   // ...from higher than this: not landing
        double blindS = 2;          // no position from the camera for this long
        double seeS = 1;            // ...and again for this long
        // DARK FOR THIS LONG IT IS NOT COMING BACK: down, slowly, against the wind (Phase::DARK).
        // It used to hold until the battery's end, and in gusts it slides the whole while: in 150 blind
        // spells 62 m off after a minute, 178 after three. It ends away from its box either way.
        double blindDownS = 60;
        double homeCharge = 0.15;   // on the mission with this left at most: home...
        double homeReserve = 0.06;  // ...or with this more than the way home, homeS of looking and coming down take,
        // ...and homeSperM longer for every metre flown, homeSmax at most: the longer the trip the farther
        // off, the longer the looking. (Region 3, a small pack: home by the rule, 33 m off, 35 s to look,
        // into a tree. In home_search_check's world, against a wind, the box 15-25 m beyond where it
        // thinks home is: found 60 times of 60, 40 without this; 30 m: 35 and 12; 40 m: 6 and 0.)
        // THE RISK IS CHOSEN: 0.2 s a metre and 60 at most brought six trips of seven home before their
        // route was flown, with 30-54 % left. Half of that now, by choice of the one who flies it (2026-12-26):
        // more of the route, less time to look.
        double homeS = 25, homeSperM = 0.1, homeSmax = 30;
        double homeMps = 3.0;       // ...the way home at this: 5 m/s, and it may be upwind. (By what a metre had
                                    // taken on the way out a trip turned with 60 % left and docked with 40.)
        double homeTreesMps = 1.2;  // ...and at this where it has had to stop for trees: the way back is the same wood
        double emptyCharge = 0.10;  // off the mission: down, gently, here; sooner if the way down needs more than
        double openFlatM = 0.7;     // coming down for want of charge: where the ground was this even under the trip...
        double openSpanM = 4;       // ...so far each way,
        double openLowM = 1.5;      // ...and no higher than this over the lowest within openLowSpanM: not a crown or a roof
        double openLowSpanM = 15;
        double openGoM = 40;        // no farther off than this
        int    maxTreetops = 10;    // so many stops on one mission: it is flown among the treetops, home
        // ...the box known, and near enough: over it first. Near enough is what the way down leaves
        // over: LAND comes down at downMps, flown it is flyDownMps, and emptyGoS more is in hand
        // (lastCharge). 40 m from 28 m up, 29 from 20, 15 from 10 (at emptyMps, against a wind).
        // It was 25 m from any height: from 28 m up one came down 27 m from its box, knowing it.
        double flyDownMps = 1.5, emptyMps = 1.2, emptyGoS = 10, emptyGoMaxM = 45;
        double lastCharge = 0.06;   // what is above this (region 1: at 10 % from 20 m up the pack died 5 m short)
        double downMps = 0.55, downS = 12;  // LAND's pace, its last metres slower
        double chargeS = 5;         // for this long, not one sagging reading
        double aroundM = 7;         // one step past something in the way
        double onwardM = 14;        // the way is open again: this far
        int    maxSteps = 8;        // so many without getting stepsM on: no way past
        double stepsM = 25;
        double passM = 45;          // on the last leg, this near by what the camera knows: to the box
        double nearGroundM = 2.5;   // blind and down to this over the ground: LAND does the rest
        // (Two, with every blink over a treetop counted as dark, sent six trips of fifteen home early.)
        int    maxResumes = 6;      // back to the mission after a blind spell, this often...
        double blinkS = 1;          // (dark for less than this is a blink: carried over well enough, not counted)
        double resumeBlindS = 15;   // ...and blind for less than this, all told: 20 s of it are 20-40 m off, count
                                    // as one may, and what is left in the battery is for finding the box
    };
    enum class Phase { IDLE, BLIND, LOOK, RINGS, GOTO, DOWN, LAND, HOVER, YIELDED, RESUME, BACK, EMPTY, AROUND, FEEL, DARK, LAP };
    enum class Mode { NONE, GUIDED, ALT_HOLD, LAND, MISSION, BRAKE };   // what the FC should be in; NONE: leave it
    enum class FcMode { MISSION, GUIDED, ALT_HOLD, LAND, OTHER, BRAKE };   // MISSION: AUTO or RTL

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
        bool   homeward = false;                  // the mission is on its last leg, or in RTL
        double charge = -1;                       // left in the battery, 0..1; -1: not known
        double vE = 0, vN = 0;                    // how it moves
        double windUse = -1;                      // of the push it may lean for, what standing still here takes; -1: not known
        double windUseUp = -1;                    // ...and will take at the height trips fly at
        double heading = 0;                       // degrees clockwise from north
        const std::vector<float>* ring = nullptr; // the forward camera's sectors, a NEW frame; null: none now
        double agl = -1;                          // over whatever is under it (the rangefinder); -1: not known
    };
    struct Out {
        Mode   mode = Mode::NONE;
        bool   target = false;                    // go to e, n, up (true metres from the box)
        double e = 0, n = 0, up = 0;
        bool   turn = false;                      // ...with the nose on yaw (else the box's own heading)
        double yaw = 0;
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
                                  "BATTERY AT ITS END: coming down here", "round something in the way", "over the box, feeling the wind",
                                  "CAMERA DEAD: coming down here", "once round the box, learning the ground"};
        return k[int(p)];
    }
    bool steering() const { return ph_ != Phase::IDLE && ph_ != Phase::YIELDED && ph_ != Phase::RESUME; }
    // Where it is, by everything known: the odometry and the correction.
    double e(const In& s) const { return s.e + offE_; }
    double n(const In& s) const { return s.n + offN_; }
    double offE() const { return offE_; }
    double offN() const { return offN_; }
    bool corrected() const { return corrected_; }

    // This program came up with the aircraft already flying. In GUIDED or BRAKE that is where the one
    // before it left it, steering (a lap, a search): nobody else will end it. Home.
    void startedInAir() { inAir_ = lapped_ = true; }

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
            if (ph_ != Phase::BACK) track_.push_back({s.e, s.n, s.up, s.agl});
            while (track_.size() > 1200) track_.pop_front();
        }
        if (s.charge >= 0 && charge0_ < 0) charge0_ = s.charge;
        if (airT_ < 0) airT_ = s.t;
        const double perS = s.t - airT_ > 20 && s.charge >= 0 ? std::max(0.0, charge0_ - s.charge) / (s.t - airT_) : 0;
        const double down = perS * (p_.downS + (seesAhead_ || s.agl >= 0 ? 8 : 0) + std::max(0.0, std::max(s.agl, s.up)) / p_.downMps);
        lowS_ = s.charge >= 0 && s.charge < std::max(p_.homeCharge, p_.homeReserve + down + perS * (p_.homeS + std::min(p_.homeSmax, p_.homeSperM * flown_) + raw / (treetops_ >= 3 ? p_.homeTreesMps : p_.homeMps))) ? lowS_ + dt : 0;
        emptyS_ = s.charge >= 0 && s.charge < std::max(p_.emptyCharge, p_.lastCharge + down) ? emptyS_ + dt : 0;
        blind_ = s.valid || s.marker ? 0 : blind_ + dt;
        if (s.agl >= 0) floor_ = std::min(floor_ + 0.1 * dt, s.up - s.agl);      // (it forgets: 3 m in half a minute)
        if (!s.valid && !s.marker) unseenS_ += dt;
        if (blind_ > p_.blinkS) darkS_ += dt;
        sees_ = s.valid || s.marker ? sees_ + dt : 0;

        // SOMETHING IN THE WAY: two frames that say so, at a height where it is not
        // the ground, and going somewhere. (Not on its own track back, known open.)
        dt_ = dt;
        if (s.ring) {
            seesAhead_ = true;
            guard.see(s.t, s.e, s.n, s.heading, *s.ring);
            const double sp = std::hypot(s.vE, s.vN);
            const bool going = ph_ == Phase::IDLE ? s.fc == FcMode::MISSION
                                                  : ph_ == Phase::RINGS || ph_ == Phase::GOTO || ph_ == Phase::LAP || (ph_ == Phase::HOVER && !stuck_) || (ph_ == Phase::AROUND && step_ == Step::GO);
            // (Setting off on a step it still slides the way it was pushed: the step counts.)
            const double course = ph_ == Phase::AROUND && sp < 1.5 ? goYaw_ : std::atan2(s.vE, s.vN) / kDeg;
            threat_ = going && s.up > 3 && sp > 0.7 && guard.threat(s.e, s.n, course, sp, ph_ == Phase::AROUND) ? threat_ + 1 : 0;
            if (threat_ >= 2) {
                threat_ = 0;
                if (ph_ == Phase::IDLE) ++treetops_;
                if (ph_ != Phase::AROUND) {
                    after_ = ph_; goalDeg_ = course;
                    if (ph_ == Phase::IDLE) { begin_(s); asked_ = Mode::NONE; had_ = false; }
                }
                if (steps_ == 0 || std::hypot(s.e - stepE_, s.n - stepN_) > p_.stepsM) { steps_ = 0; side_ = 0; stepE_ = s.e; stepN_ = s.n; }
                ++steps_; ++rounds_;
                enter_(Phase::AROUND, s.t);
                step_ = Step::STOP; looks_ = 0; stillS_ = 0;
                o.say = "SOMETHING IN THE WAY: braking";
            }
        }
        // (By what is asked of it now, near the box too; on its way home it is on its way home.)
        // (Stepping round a tree does not start the count again: that took one trip 64 m out before it turned.)
        const bool onMission = ph_ == Phase::IDLE && s.fc == FcMode::MISSION;
        if (onMission || (ph_ == Phase::AROUND && after_ == Phase::IDLE))
            windy_ = !s.homeward && blind_ < p_.blindS && s.up > 5 && s.windUse > p_.windHard ? windy_ + dt : 0;
        else if (ph_ != Phase::IDLE && ph_ != Phase::RESUME) windy_ = 0;
        if (s.windUse >= 0 && s.up > 5 && blind_ < p_.blindS) {
            windSeenS_ += dt;
            windMean_ += (s.windUse - windMean_) * std::min(1.0, dt / std::clamp(windSeenS_, 1e-3, p_.windMeanS));
        }
        // FEEL IT BEFORE GOING UP. In 12 m/s with gusts it knew 15 m up, in a gust it could not
        // have stood against anywhere: 5 m/s downwind, 40 m, and into a conifer (region 2).
        const double feelAt = felt_ == 0 ? p_.feelUpM : p_.feelAgainUpM;
        if (onMission && felt_ < (p_.feelAgainUpM > 0 ? 2 : 1) && p_.feelS > 0 && !away_ && s.up >= feelAt) {
            ++felt_;
            if (raw < (felt_ == 1 ? 3 : 5) && s.up < feelAt + 5) {
                begin_(s);
                feelE_ = e(s); feelN_ = n(s); feelUp_ = s.up + 1.0;      // (it is climbing: not down again for this)
                feelSum_ = feelN2_ = 0;
                enter_(Phase::FEEL, s.t);
            }
        }
        if (ph_ == Phase::FEEL) {
            if (s.windUseUp >= 0 && s.t - t0_ > 1.0) { feelSum_ += s.windUseUp * dt; feelN2_ += dt; }
            const double use = feelN2_ > 0 ? feelSum_ / feelN2_ : -1;
            feelHard_ = s.windUse > p_.windHard ? feelHard_ + dt : 0;       // (here already all it can: not a moment longer)
            const bool hard = feelHard_ >= p_.windUseS;
            const double felt = s.t - t0_ - 1.0;
            const bool unsure = felt_ < 2 && use > p_.feelUnsure && use < p_.feelSure && felt < p_.feelMaxS;
            if (hard || (felt >= (felt_ < 2 ? p_.feelS : p_.feelAgainS) && !unsure)) {
                if (hard || use > (felt > p_.feelS + 1 ? p_.feelGo : p_.windUse)) {
                    blown_ = true;
                    enter_(Phase::DOWN, s.t);
                    o.say = "TOO MUCH WIND up there to come back against: standing still would take " + std::to_string(int(std::lround(100 * std::max(use, s.windUse)))) + " % of its lean: back down into the box";
                } else {
                    enter_(Phase::RESUME, s.t);
                    o.say = use < 0 ? "the wind not known: on up" : "the wind is fit to fly in (" + std::to_string(int(std::lround(100 * use))) + " % of its lean): on up";
                    asked_ = Mode::MISSION; had_ = false;
                }
                return o;
            }
        }
        // (On the mission only: asked on the lap too, the height it was to fly at followed the height it flew
        // at, and it came round 5-6 m lower than it had set off, on three laps of three.)
        if (onMission && std::fabs(s.up - lapUp_) > 0.7) { lapUp_ = s.up; lapUpT_ = s.t; }
        // (At its height for a moment, and off: the climb is over, and 8 m from the box any line is clear of it.)
        if (onMission && !lapped_ && p_.lapMaxM > 0 && raw > 8 && s.valid && !s.homeward && s.up > p_.upFromM && s.t - lapUpT_ > 1.0) {
            lapped_ = true;
            const double r = std::clamp(p_.lapPerM * s.up, p_.lapMinM, p_.lapMaxM);
            // (Not by what it has flown: a tree 6 m from the box and 40 m of stepping round it, and two trips of four went without.)
            if (raw < r + 15 && (s.charge < 0 || s.charge >= p_.lapCharge)) {
                begin_(s);
                lap_.clear(); lw_ = 0; lapUp_ = s.up;
                const double a0 = std::atan2(e(s), n(s));
                for (int i = 0; i <= 16; ++i) lap_.push_back({r * std::sin(a0 + kTurn * i / 16), r * std::cos(a0 + kTurn * i / 16)});
                enter_(Phase::LAP, s.t);
                o.say = "once round the box at " + std::to_string(int(std::lround(r))) + " m, learning the ground";
            }
        }
        const bool steady = !s.homeward && windSeenS_ >= 0.8 * p_.windMeanS && windMean_ > p_.windUse;
        if (onMission && (windy_ >= p_.windUseS || steady)) {
            const double use = steady ? windMean_ : s.windUse;
            windy_ = 0;
            begin_(s);
            const std::string what = "TOO MUCH WIND to come back against: standing still takes " + std::to_string(int(std::lround(100 * use))) + " % of its lean: ";
            if (raw < p_.upFromM && !away_) {
                // Still over its box: back down the air it came up through. There is less wind there, and
                // at the top there may be more than it can stand against at all.
                blown_ = true;
                enter_(Phase::DOWN, s.t);
                o.say = what + "back down into the box";
            } else {
                enter_(Phase::RINGS, s.t);
                rings_(s);
                o.say = what + "off the mission, home";
            }
            return o;
        }
        inAirS_ = inAir_ && ph_ == Phase::IDLE && s.valid && (s.fc == FcMode::GUIDED || s.fc == FcMode::BRAKE) ? inAirS_ + dt : 0;
        if (s.fc == FcMode::MISSION) inAir_ = false;
        if (inAirS_ > 2) {
            inAir_ = false;
            begin_(s);
            enter_(Phase::RINGS, s.t);
            rings_(s);
            asked_ = Mode::GUIDED; had_ = false; o.mode = Mode::GUIDED;
            o.say = "in the air and left steering by the one before: home from here";
            return o;
        }
        if (ph_ == Phase::IDLE) {
            if (s.fc != FcMode::MISSION || !away_) return o;
            // KNOWN GROUND ON THE WAY. What it says the drift is must be a drift: not more
            // than a quarter of the way flown.
            const double wasE = offE_, wasN = offN_;
            const bool wasC = corrected_;
            if (s.fix || s.marker) take_(s);
            if (std::hypot(offE_, offN_) > 10 + 0.25 * flown_ + p_.blindMps * unseenS_) { offE_ = wasE; offN_ = wasN; corrected_ = wasC; believed_ = false; fixes_.clear(); }
            else if (believed_ && !fixes_.empty() && s.t - fixes_.back().t < 2.0 && s.homeward && std::hypot(e(s), n(s)) < p_.passM && s.up > 5) {
                begin_(s);
                enter_(Phase::GOTO, s.t);
                o.say = "KNOWN GROUND on the way home, the position " + std::to_string(int(std::lround(std::hypot(offE_, offN_)))) + " m off: to the box";
            }
        }
        if (std::hypot(s.e - nowE_, s.n - nowN_) > p_.nowhereM || nowT_ < 0 || treetops_ == 0) { nowE_ = s.e; nowN_ = s.n; nowT_ = s.t; }
        if (ph_ == Phase::IDLE) {
            if (blind_ >= p_.blindS) {
                begin_(s);
                enter_(Phase::BLIND, s.t);
                fromMission_ = true; fromLap_ = false;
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
            if (s.fc == FcMode::MISSION) { ph_ = Phase::IDLE; asked_ = Mode::NONE; had_ = false; began_ = 0; windT_ = -1; return o; }
            if (s.fc != FcMode::ALT_HOLD && s.fc != FcMode::GUIDED && s.fc != FcMode::BRAKE) { ph_ = Phase::YIELDED; o.say = "the mode was changed: yielding"; return o; }
            o.mode = Mode::MISSION;
            return o;
        }
        // THE BATTERY AT ITS END, and not over the box: down while it can still be
        // flown down. (Over the marker it is landing anyway.)
        // (THE BOX KNOWN AND NEAR IS THE SHORTER WAY DOWN: flown down to its marker at 1.5 m/s and
        // more, where LAND takes 0.55. With 10 s of patience one came down 9.6 m from its box from
        // 30 m up, eight seconds after it knew where it was: region 5, 2026-12-26.)
        const bool toBox = ph_ == Phase::GOTO && corrected_ && std::hypot(e(s), n(s)) < emptyGo_(s);
        // (Asked again on the way it is as high as before, and nearer: what was near enough stays so.)
        // Coming down already when the ground is known after all: the same, once.
        if (downHere_() && landNow_) take_(s);      // (on its way to open ground too)
        if (downHere_() && landNow_ && !late_ && !s.marker && believed_ && !fixes_.empty() && s.t - fixes_.back().t < 2.0 &&
            std::hypot(e(s), n(s)) < emptyGo_(s) && s.up > downUp_() + 4) {
            late_ = true;
            searchUp_ = std::min(searchUp_, s.up);          // (it is on its way down: not up again under what it has not seen)
            going_ = false;
            emptyS_ = 0;
            enter_(Phase::GOTO, s.t);
            o.say = "the camera knows this ground after all: down over the box, " + std::to_string(int(std::hypot(e(s), n(s)))) + " m";
        }
        if (emptyS_ >= p_.chargeS + (toBox ? emptyGo_(s) / p_.emptyMps : 0) && !downHere_() && ph_ != Phase::LAND && (ph_ != Phase::DOWN || (crown_ > 2 && !s.marker))) {      // (DOWN is on its way down, over the box -- unless it is held up over a treetop: that would hover till it fell)
            enter_(Phase::EMPTY, s.t);
            landNow_ = blind_ < p_.blindS;
            going_ = landNow_ && openNear_(s);
            o.say = going_ ? "THE BATTERY IS AT ITS END and the box not found: to open ground it has seen, " + std::to_string(int(std::hypot(openE_ - s.e, openN_ - s.n))) + " m, and down" : landNow_ ? "THE BATTERY IS AT ITS END and the box not found: landing here, it would fall"
                             : "THE BATTERY IS AT ITS END and the camera blind: down slowly here, it would fall";
        }
        if (ph_ == Phase::BLIND && s.t - t0_ >= p_.blindDownS - p_.blindS && sees_ <= 0) {
            enter_(Phase::DARK, s.t);
            landNow_ = false;
            o.say = "THE CAMERA IS NOT COMING BACK, " + std::to_string(int(std::lround(p_.blindDownS))) + " s dark: down slowly here";
        }
        // It does see again: from up here home, as after any blind spell. Lower it is among whatever
        // stands there, and slid on the way down: not up again, it cannot look up. Down here, seeing.
        if (ph_ == Phase::DARK && !landNow_ && sees_ >= p_.seeS) {
            if (s.up >= tripUp_ - 3.0) enter_(Phase::BLIND, s.t);
            else { landNow_ = true; o.say = "the camera sees again, low: landing here"; }
        }
        // SEEING, not just anywhere: over the nearest ground the trip found even (over
        // trees the rangefinder jumps). Straight down it came through a spruce (region 3).
        if (ph_ == Phase::EMPTY && going_) {
            const bool there = std::hypot(s.e - openE_, s.n - openN_) < 1.0;
            // The open ground is known, the straight way to it is not: 28 m of it went into a
            // conifer at 2.7 m/s (region 8). Something ahead: to another, or down here.
            const double sp = std::hypot(s.vE, s.vN);
            shutAhead_ = s.ring && s.up > 3 && sp > 0.7 && guard.threat(s.e, s.n, std::atan2(s.vE, s.vN) / kDeg, sp, true) ? shutAhead_ + 1 : 0;
            if (shutAhead_ >= 2) {
                shutAhead_ = 0;
                shut_.push_back({openE_, openN_});
                if (opens_ < 3 && openNear_(s)) { ++opens_; t0_ = s.t; o.say = "a tree on the way to it: to other open ground"; }
                else { going_ = false; o.say = "a tree on the way to it: down here"; }
            }
            // What is under it now is what was there? (The position drifts on the way: 7 m, and into a tree.)
            if (going_ && there && s.agl >= 0 && s.up - s.agl > openG_ + 2.0 && opens_ < 3) {
                shut_.push_back({s.e, s.n});
                if (openNear_(s)) { ++opens_; t0_ = s.t; o.say = "not open here after all: to the next"; }
                else going_ = false;
            }
            else if (blind_ >= p_.blindS || there || s.t - t0_ > 14 || s.marker) going_ = false;
            else if (going_) {
                if (asked_ != Mode::GUIDED) { asked_ = Mode::GUIDED; had_ = false; }
                if (s.fc == FcMode::GUIDED) had_ = true;
                else if (had_) { ph_ = Phase::YIELDED; o.say = "the mode was changed: yielding"; return o; }
                o.mode = s.fc == FcMode::GUIDED ? Mode::NONE : Mode::GUIDED;
                to_(o, openE_ + offE_, openN_ + offN_, s.up);
                return o;
            }
        }
        // A CROWN 2.5 m UNDER IT IS NOT THE GROUND. Told LAND there, 17 m up, the FC levelled it, and level it
        // went with the wind through the treetops (region 5, 2026-12-26). The ground is what was lowest
        // under it lately; or this near for 5 s: whatever it is, it is sitting on it.
        nearS_ = s.agl >= 0 && s.agl < p_.nearGroundM ? nearS_ + dt : 0;
        if (downHere_() && !landNow_ && (sees_ >= p_.seeS || nearS_ > 5 || (nearS_ > 0 && s.up - floor_ < p_.nearGroundM + 1))) landNow_ = true;
        // Taken back by someone: only once the mode asked for had arrived.
        const Mode want = ph_ == Phase::BLIND || (downHere_() && !landNow_) ? Mode::ALT_HOLD
                        : ph_ == Phase::LAND || downHere_() ? Mode::LAND
                        : ph_ == Phase::AROUND && step_ == Step::STOP ? Mode::BRAKE : Mode::GUIDED;
        const bool isIt = (want == Mode::ALT_HOLD && s.fc == FcMode::ALT_HOLD) || (want == Mode::LAND && s.fc == FcMode::LAND) ||
                          (want == Mode::GUIDED && s.fc == FcMode::GUIDED) || (want == Mode::BRAKE && s.fc == FcMode::BRAKE);
        if (want != asked_) { asked_ = want; had_ = false; }
        if (isIt) had_ = true;
        else if (had_) {
            ph_ = Phase::YIELDED;
            o.say = "the mode was changed: yielding";
            return o;
        }
        o.mode = isIt ? Mode::NONE : want;
        if (downHere_()) { o.sink = !landNow_; return o; }

        take_(s);
        const double pe = e(s), pn = n(s);
        if (ph_ != Phase::BLIND && ph_ != Phase::LAND && blind_ >= p_.blindS) {
            fromLap_ = ph_ == Phase::LAP || (ph_ == Phase::AROUND && after_ == Phase::LAP);
            fromMission_ = ph_ == Phase::LAP || (ph_ == Phase::AROUND && (after_ == Phase::IDLE || after_ == Phase::LAP));
            enter_(Phase::BLIND, s.t);
            o.say = "the camera is blind: holding level";
            o.mode = Mode::ALT_HOLD;
            asked_ = Mode::ALT_HOLD; had_ = false;
            return o;
        }
        // The marker outranks everything: it IS the box.
        if (s.marker && (ph_ == Phase::LOOK || ph_ == Phase::RINGS || ph_ == Phase::GOTO || ph_ == Phase::HOVER ||
                         (ph_ == Phase::AROUND && after_ != Phase::IDLE))) {
            enter_(Phase::DOWN, s.t);
            o.say = "the box's marker is in view";
        }
        switch (ph_) {
        case Phase::FEEL: to_(o, feelE_, feelN_, feelUp_); break;
        case Phase::LAP: {
            while (lw_ < lap_.size() && std::hypot(pe - lap_[lw_].first, pn - lap_[lw_].second) < 5.0) ++lw_;
            const bool low = lowS_ >= p_.chargeS || steady;
            if (lw_ >= lap_.size() || s.t - t0_ > p_.lapMaxS || low) {
                o.say = lw_ >= lap_.size() ? "round the box: on with the mission" : "enough of the lap: on with the mission";
                enter_(Phase::RESUME, s.t);
                o.mode = Mode::MISSION;
                asked_ = Mode::MISSION; had_ = false;
                return o;
            }
            to_(o, lap_[lw_].first, lap_[lw_].second, lapUp_);
            break;
        }
        case Phase::BLIND:
            if (sees_ < p_.seeS) return o;
            o.mode = Mode::GUIDED;
            if (s.up < tripUp_ - 3.0 && track_.size() > 4) {
                // LOW, among whatever blinded it: back along its own track to
                // where it still had its height. Not straight up.
                enter_(Phase::BACK, s.t);
                o.say = "the camera sees again, low: back the way it came";
            } else if (fromLap_ && darkS_ < p_.resumeBlindS) {
                // (2 s dark, 4 s after it had begun, and that was the lap: two trips of twelve.)
                fromLap_ = fromMission_ = false;
                enter_(Phase::LAP, s.t);
                o.say = "the camera sees again: on round the box";
            } else if (fromMission_ && resumes_ < p_.maxResumes && darkS_ < p_.resumeBlindS) {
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
        case Phase::AROUND:
            // STEPPING ROUND TREES IS STILL THE MISSION, and it ends as one does. One trip stepped to
            // and fro 150 m out for three minutes, the charge for the way home long spent, and came
            // down in a crown (region 4, 6 m/s, 2026-12-25).
            if (after_ == Phase::IDLE && step_ != Step::STOP && (lowS_ >= p_.chargeS || nowhere_(s))) {      // (stopped first: one mode change at a time)
                const bool low = lowS_ >= p_.chargeS;
                begin_(s);
                after_ = Phase::RINGS; steps_ = 0; side_ = 0;
                enter_(Phase::RINGS, s.t);
                rings_(s);
                asked_ = Mode::GUIDED; had_ = false; o.mode = Mode::GUIDED;
                o.say = low ? "THE CHARGE LEFT IS FOR THE WAY HOME: off the mission, home from here"
                            : "GETTING NOWHERE AMONG THE TREETOPS: home from here; fly it higher";
                break;
            }
            around_(o, s);
            break;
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
            if (s.marker) { crown_ = 0; crownT_ = s.t; }
            else if (s.agl >= 0 && (s.up - s.agl > crown_ || s.t - crownT_ > 3)) { crown_ = s.up - s.agl; crownT_ = s.t; }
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
                // ...AND NOT SEARCHED ROUND: back to the drift there was before it. (Region 2: an answer 100 m
                // wrong, no marker there, and the rest of the battery flown in circles 110-150 m from the box,
                // the odometry all the while 5-46 m off.)
                denied_.push_back({s.t, offE_, offN_});
                offE_ = wasE_; offN_ = wasN_; corrected_ = wasC_;
                wp_ = 0;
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
            if (stuck_) { to_(o, holdE_, holdN_, searchUp_); break; }
            to_(o, 0, 0, searchUp_);
            if (believed_) found_(o, s.t);
            break;
        default: break;
        }
        look_(o, s);
        return o;
    }

    AheadGuard guard;

private:
    static constexpr double kTurn = 6.283185307179586;      // (M_PI is not in MSVC)
    struct F { double t, e, n; };
    struct T { double e, n, up, agl; };        // its track, in the odometry
    static constexpr double kDeg = 0.017453292519943295;
    enum class Step { STOP, LOOK, GO };
    // Stopped before it: look, turn and look, step past, on with what it was doing.
    void around_(Out& o, const In& s) {
        const double sp = std::hypot(s.vE, s.vN);
        if (step_ == Step::STOP) {
            stillS_ = sp < 0.6 ? stillS_ + dt_ : 0;
            if (s.t - t0_ < 1.0 || (stillS_ < 0.3 && s.t - t0_ < (sp < 1.2 ? 3.0 : 7.0))) return;
            // A corner of the search with a tree in it: the next one, twice; then past it.
            if (after_ == Phase::RINGS && wp_ > 0 && wp_ + 1 < ring_.size()) {
                if (s.t - skipT_ > 40) skips_ = 0;
                skipT_ = s.t;
                if (++skips_ <= 2) {
                    ++wp_;
                    enter_(Phase::RINGS, s.t);
                    asked_ = Mode::GUIDED; had_ = false; o.mode = Mode::GUIDED;
                    o.say = "a tree in that corner of the search: to the next";
                    return;
                }
            }
            // Trees on the lap: past the first ones, on to the next corner; more of them, and that was the lap.
            if (after_ == Phase::LAP) {
                ++lw_;
                if (++lapStops_ > 4 || lw_ >= lap_.size()) {
                    enter_(Phase::RESUME, s.t);
                    asked_ = Mode::MISSION; had_ = false; o.mode = Mode::MISSION;
                    o.say = "trees on the lap: on with the mission";
                    return;
                }
            }
            if (after_ == Phase::IDLE && treetops_ > p_.maxTreetops) {
                begin_(s);
                enter_(Phase::RINGS, s.t);
                rings_(s);
                asked_ = Mode::GUIDED; had_ = false; o.mode = Mode::GUIDED;
                o.say = "THIS TRIP IS FLOWN AMONG THE TREETOPS: home from here; fly it higher";
                return;
            }
            step_ = Step::LOOK; lookT_ = s.t; looks_ = 0; atE_ = s.e; atN_ = s.n; lookYaw_ = s.heading;
            turnT_ = -1; asked_ = Mode::GUIDED; had_ = false; o.mode = Mode::GUIDED;
        }
        o.turn = true;
        if (step_ == Step::LOOK) {
            double aE, aN;
            if (guard.away(s.e, s.n, aE, aN)) { atE_ = s.e + aE; atN_ = s.n + aN; }
            to_(o, atE_ + offE_, atN_ + offN_, searchUp_);
            o.yaw = lookYaw_;
            if (s.fc != FcMode::GUIDED || std::fabs(AheadGuard::wrap(lookYaw_ - s.heading)) > 8) {      // still turning (8 s at most)
                if (turnT_ < 0) turnT_ = s.t;
                if (s.t - turnT_ < 8) { lookT_ = s.t; return; }
            }
            if (s.t - lookT_ < 0.8 || !s.ring) return;
            double rel = 0;
            const bool open = guard.pick(s.e, s.n, s.heading, goalDeg_, side_, rel) && steps_ <= p_.maxSteps && rounds_ <= 60;
            if (!open) {
                // To each side of where it was going, then no.
                static const double kSide[] = {55, -55, 110, -110};
                if (looks_ < 4 && steps_ <= p_.maxSteps) { lookYaw_ = goalDeg_ + kSide[looks_++]; lookT_ = s.t; turnT_ = -1; return; }
                o.turn = false;
                steps_ = 0;
                if (rounds_ > 60) {
                    stuck_ = true; holdE_ = e(s); holdN_ = n(s);
                    enter_(Phase::HOVER, s.t);
                    o.say = "NO WAY PAST IT, sixty times over: hovering here, not landing";
                    return;
                }
                if (after_ == Phase::LAP) {
                    enter_(Phase::RESUME, s.t);
                    asked_ = Mode::MISSION; had_ = false; o.mode = Mode::MISSION;
                    o.say = "no way past it: that was the lap, on with the mission";
                    return;
                }
                if (after_ == Phase::RINGS && wp_ < ring_.size()) ++wp_;          // that corner of the search is in a tree
                if (after_ == Phase::GOTO) { fixes_.clear(); believed_ = false; if (wp_ > 0 && wp_ < ring_.size()) ++wp_; }
                begin_(s);
                enter_(Phase::RINGS, s.t);
                rings_(s);
                o.say = after_ == Phase::IDLE ? "NO WAY PAST IT at this height: home from here" : "no way past it: the search goes on elsewhere";
                return;
            }
            const double b = rel * kDeg;
            goE_ = s.e + p_.aroundM * std::sin(b); goN_ = s.n + p_.aroundM * std::cos(b); goYaw_ = rel;
            step_ = Step::GO; goT_ = s.t;
            const double off = AheadGuard::wrap(rel - goalDeg_);
            if (std::fabs(off) > 6) side_ = off > 0 ? 1 : -1;
            o.say = "past it, " + std::to_string(int(std::lround(AheadGuard::wrap(goYaw_ - goalDeg_)))) + " degrees off the way";
        }
        to_(o, goE_ + offE_, goN_ + offN_, searchUp_);
        o.yaw = goYaw_;
        // Nose first, then go: it flies where the camera looks.
        if (std::fabs(AheadGuard::wrap(goYaw_ - s.heading)) > 15 && s.t - goT_ < 5) { to_(o, atE_ + offE_, atN_ + offN_, searchUp_); return; }
        if (std::hypot(s.e - goE_, s.n - goN_) < 1.5 || s.t - goT_ > 20) {
            // Not back onto the way while what stood in it still does: another step.
            if (guard.freeAlong(s.e, s.n, goalDeg_, p_.onwardM, guard.halfWidthM) < p_.onwardM - 0.1 && steps_ < p_.maxSteps && rounds_ < 60) {
                ++steps_; ++rounds_;
                step_ = Step::LOOK; looks_ = 0; lookT_ = s.t; turnT_ = -1; lookYaw_ = goalDeg_; atE_ = s.e; atN_ = s.n;
                return;
            }
            o.turn = false; o.target = false;
            if (after_ == Phase::IDLE) {
                enter_(Phase::RESUME, s.t);
                o.say = "past it: on with the mission";
                o.mode = Mode::MISSION;
            } else {
                enter_(after_, s.t);
                o.say = "past it: on";
            }
            asked_ = o.mode; had_ = false;
        }
    }
    // Its nose where it is going, before it goes there.
    void look_(Out& o, const In& s) {
        if (!o.target || (ph_ != Phase::RINGS && ph_ != Phase::GOTO && ph_ != Phase::BACK && ph_ != Phase::HOVER && ph_ != Phase::LAP) || !seesAhead_) { aimT_ = -1; return; }
        const double dE = o.e - e(s), dN = o.n - n(s);
        if (std::hypot(dE, dN) < 3) return;
        o.turn = true;
        o.yaw = std::atan2(dE, dN) / kDeg;
        if (std::fabs(AheadGuard::wrap(o.yaw - s.heading)) < (ph_ == Phase::LAP ? 38 : 25)) {      // (round the lap it turns as it goes: the camera sees 43 to each side)
            aimT_ = -1; return; }
        if (aimT_ < 0) { aimT_ = s.t; aimE_ = s.e; aimN_ = s.n; }
        if (s.t - aimT_ < 6) to_(o, aimE_ + offE_, aimN_ + offN_, o.up);
    }
    void enter_(Phase p, double t) { ph_ = p; t0_ = t; }
    void begin_(const In& s) {
        if (began_ <= 0) began_ = s.t;
        searchUp_ = knownUp_(s);
        holdE_ = e(s); holdN_ = n(s);
    }
    // The nearest of its own track where what was under it lay even.
    bool openNear_(const In& s) {
        double best = p_.openGoM;
        bool any = false;
        const int N = int(track_.size());
        for (int i = 0; i < N; ++i) {
            const T& q = track_[size_t(i)];
            const double d = std::hypot(q.e - s.e, q.n - s.n);
            if (d >= best || q.agl < 0) continue;
            bool shut = false;
            for (const auto& h : shut_) shut = shut || std::hypot(q.e - h.first, q.n - h.second) < 6.0;
            if (shut) continue;
            double lo = 1e9, hi = -1e9, span[2] = {0, 0};
            bool ok = true;
            for (int side = 0; side < 2 && ok; ++side)
                for (int j = i; j >= 0 && j < N; j += side ? 1 : -1) {
                    const T& r = track_[size_t(j)];
                    const double x = std::hypot(r.e - q.e, r.n - q.n);
                    if (x > p_.openSpanM) { span[side] = p_.openSpanM; break; }
                    if (r.agl < 0) { ok = false; break; }
                    const double g = r.up - r.agl;          // the ground's height
                    lo = std::min(lo, g); hi = std::max(hi, g);
                }
            if (!ok || span[0] <= 0 || span[1] <= 0 || hi - lo > p_.openFlatM) continue;
            double low = lo;
            for (const T& r : track_) if (r.agl >= 0 && std::hypot(r.e - q.e, r.n - q.n) < p_.openLowSpanM) low = std::min(low, r.up - r.agl);
            if (hi - low > p_.openLowM) continue;
            best = d; openE_ = q.e; openN_ = q.n; openG_ = hi; any = true;
        }
        return any;
    }
    // As high as it has itself been within colM of here; at least where it is.
    double knownUp_(const In& s) const {
        double u = s.up;
        for (const T& q : track_) if (std::hypot(q.e - s.e, q.n - s.n) <= p_.colM) u = std::max(u, q.up);
        return u;
    }
    bool downHere_() const { return ph_ == Phase::EMPTY || ph_ == Phase::DARK; }
    double emptyGo_(const In& s) const {
        const double saved = std::max(0.0, s.up - p_.downUpM) * (1 / p_.downMps - 1 / p_.flyDownMps);
        return std::min(p_.emptyGoMaxM, p_.emptyMps * (p_.emptyGoS + saved));
    }
    // Down to where the marker reads -- never up to it.
    // And not into a tree: its box stands in the open, and without its marker in view what is under
    // it may be anywhere. crownM over what the rangefinder has hit in the last seconds.
    double downUp_() const {
        const double u = blown_ ? p_.windDownM : p_.downUpM;
        return std::min(!blown_ && crown_ > 2 ? std::max(u, crown_ + p_.crownM) : u, searchUp_);
    }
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
        if (std::hypot(s.fixE - s.e, s.fixN - s.n) > p_.maxOffM + p_.blindMps * unseenS_) return;
        for (const F& f : denied_)
            if (std::hypot(s.fixE - s.e - f.e, s.fixN - s.n - f.n) < p_.deniedM) return;
        // OLD ANSWERS ARE ABOUT AN OLD DRIFT. On the mission nobody asks here between two answers, and
        // seven from the way out ("0 m off", and right) outvoted the first ones on the way back: 28 m
        // off, "over the box by the camera", and down into a tree (region 1, 2026-12-26).
        if (!fixes_.empty() && s.t - fixes_.back().t > p_.fixAgeS) { fixes_.clear(); believed_ = false; }
        while (!fixes_.empty() && s.t - fixes_.front().t > 2 * p_.fixAgeS) fixes_.pop_front();
        fixes_.push_back({s.t, s.fixE - s.e, s.fixN - s.n});
        while (int(fixes_.size()) > p_.fixes) fixes_.pop_front();
        std::vector<double> a, b;
        for (const F& f : fixes_) { a.push_back(f.e); b.push_back(f.n); }
        std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end());
        const double me = a[a.size() / 2], mn = b[b.size() / 2];
        int near = 0;
        for (const F& f : fixes_) near += std::hypot(f.e - me, f.n - mn) < p_.agreeM;
        // One lone answer in a forest that looks alike is not a position.
        if (near >= p_.agree && 2 * near > int(fixes_.size())) {
            if (!believed_) { wasE_ = offE_; wasN_ = offN_; wasC_ = corrected_; }
            offE_ = me; offN_ = mn; corrected_ = believed_ = true;
        }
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
    bool blown_ = false;
    int felt_ = 0;                               // stops made on the way up
    double feelE_ = 0, feelN_ = 0, feelUp_ = 0, feelSum_ = 0, feelN2_ = 0, feelHard_ = 0;
    double windMean_ = 0, windSeenS_ = 0;
    double nowE_ = 0, nowN_ = 0, nowT_ = -1;
    std::vector<std::pair<double, double>> lap_;
    size_t lw_ = 0;
    bool lapped_ = false, inAir_ = false;
    double inAirS_ = 0;
    double floor_ = 1e9, nearS_ = 0;             // the lowest ground under it lately, over the box's
    int lapStops_ = 0;
    double lapUp_ = 0, lapUpT_ = 0;
    int shutAhead_ = 0;
    double unseenS_ = 0;                         // flown without the camera, all told
    double darkS_ = 0;                           // ...and that but for the blinks
    double crown_ = 0, crownT_ = -1e9;           // what stood highest under it, going down
    bool late_ = false;                          // EMPTY has gone to the box once already
    bool had_ = false, away_ = false, corrected_ = false, believed_ = false;
    double lastT_ = -1, t0_ = 0, began_ = 0, blind_ = 0, sees_ = 0, tripUp_ = 0, searchUp_ = 0, holdE_ = 0, holdN_ = 0;
    double offE_ = 0, offN_ = 0;
    double wasE_ = 0, wasN_ = 0;                 // ...before the answers believed now
    bool wasC_ = false;
    // Not once headwayM from where it was, for headwayS.
    bool nowhere_(const In& s) const { return treetops_ >= 2 && s.t - nowT_ > p_.nowhereS; }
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
    bool fromMission_ = false, fromLap_ = false;
    bool going_ = false;
    int treetops_ = 0, skips_ = 0;
    int opens_ = 0;
    std::vector<std::pair<double, double>> shut_;      // found not open after all
    double openG_ = 0, openE_ = 0, openN_ = 0, skipT_ = -1e9;
    double airT_ = -1, charge0_ = -1, lowS_ = 0, windy_ = 0, emptyS_ = 0;
    bool landNow_ = false;
    Phase after_ = Phase::IDLE;           // what something in the way interrupted
    Step step_ = Step::STOP;
    int threat_ = 0, steps_ = 0, rounds_ = 0, looks_ = 0, side_ = 0;
    bool stuck_ = false, seesAhead_ = false;
    double dt_ = 0, goalDeg_ = 0, stepE_ = 0, stepN_ = 0, stillS_ = 0, lookT_ = 0, turnT_ = -1, lookYaw_ = 0, atE_ = 0, atN_ = 0;
    double goE_ = 0, goN_ = 0, goYaw_ = 0, goT_ = 0, aimT_ = -1, aimE_ = 0, aimN_ = 0;
};

}  // namespace nav
