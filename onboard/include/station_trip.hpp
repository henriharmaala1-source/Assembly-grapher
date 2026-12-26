#pragma once
// ---------------------------------------------------------------------------
// A TRIP FROM THE BOX AND BACK INTO IT, WITH NO GPS: what the companion does while
// ArduPilot flies the mission. One copy: the Pi's (station_app.cpp, `kestrel --station`)
// and the simulator's (nav-sim, `kestrel sitl --gcs-mission --belly-vio`) are this class.
//
//   WHERE IT IS     the downward camera's odometry (navcore/down_odometry.hpp), sent to
//                   the FC as ODOMETRY; over the box, the pad's marker instead
//   HOME AGAIN      the ground round the box is learned on the way out, known again on
//                   the way back, and the box searched for (navcore/home_search.hpp)
//   WHAT IS AHEAD   the forward depth camera stops AUTO before a treetop
//   THE WIND        felt over the box before going up into it; leaned against when the
//                   camera is blind (navcore/wind_hold.hpp)
//   THE CHARGE      home while it lasts for the way; down under control before it ends
//   THE LANDING     LANDING_TARGET for ArduPilot's precision landing
//
// A PASSENGER: ArduPilot flies, on the ground station's mission. This asks for a mode
// only when it has something to say (HomeSearch), and lets go for good when anyone else
// changes the mode. No clock, no thread, no link of its own (but Params::async, below):
// the caller gives it time, telemetry and pictures, and carries out what it asks.
//
// Metres are east / north / up of the take-off point: the box.
// ---------------------------------------------------------------------------
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "down_odometry.hpp"      // navcore
#include "fiducial.hpp"
#include "geo_memory.hpp"
#include "home_search.hpp"
#include "wind_hold.hpp"

#include "control_types.hpp"
#include "flight_controller.hpp"

class StationTrip {
public:
    struct Params {
        bool odometry = true;          // the FC flies on this camera. Off (it has a GPS): the marker's landing target only
        bool homeSearch = true;
        bool lookAhead = true;
        bool compassHeading = true;    // the odometry's heading from the compass
        bool cameraScale = true;       // ...and its scale against the IMU when slow
        bool leanSpeed = false;        // ...and by the lean (nav-sim/docs/sorties.md: not shown to help)
        // LOOKING FOR KNOWN GROUND ON ITS OWN THREAD: a look takes longer than a frame on a Pi, and
        // the odometry must not wait for it. A simulator that waits for its companion leaves it off.
        bool async = false;
        double lensUpM = 0.07;         // the lens over the pad, standing on it
        nav::HomeSearch::Params home;
    };
    // What it asks of the flight controller. All best effort; false: not sent.
    struct Link {
        virtual ~Link() = default;
        virtual bool vision(const VisionOdom& v) = 0;
        virtual bool mode(FcMode m) = 0;
        virtual bool goTo(float n, float e, float d, float yawRad) = 0;      // the FC's local NED
        virtual bool lean(const ControlCmd& c) = 0;                         // ALT_HOLD: a lean and a climb
        virtual bool landingTarget(float angleX, float angleY, float distM) = 0;
    };
    struct Fc {
        FcTelemetry tel;
        uint32_t mode = 0xFFFFFFFF;    // ArduCopter's number
        float maxLeanDeg = 0.f;        // ATC_ANGLE_MAX; <= 0: not read yet
    };
    struct Frame {
        cv::Mat grey;                               // empty: the camera gave nothing
        nav::DownOdometry::Sense sense;             // the IMU's attitude when it was taken, and the rangefinder
        const std::vector<float>* ring = nullptr;   // the forward camera's sectors, a NEW frame (AheadGuard)
        double stampS = -1;                         // monoNowS of the exposure, for the ODOMETRY message
    };
    // One line, when something happens.
    std::function<void(const std::string&)> say;

    StationTrip() = default;
    ~StationTrip();
    StationTrip(const StationTrip&) = delete;
    StationTrip& operator=(const StationTrip&) = delete;

    void init(const geo::Pinhole& cam, const Params& p);
    // Every pass: armed, off the ground, down again. Returns true when a new flight began.
    bool fc(double t, const Fc& f);
    // The IMU's horizontal acceleration, east / north, m/s^2, gravity out.
    void imuAccel(double aE, double aN, double t) { if (p_.odometry) odo_->imuAccel(aE, aN, t); }
    // Ten times a second. Also when the camera is dead (an empty picture): it must know.
    void frame(double t, const Frame& f, Link& link);

    bool startedInTheAir() const { return late_; }
    bool lifted() const { return lifted_; }
    bool landed() const { return landed_; }        // up, and disarmed since
    bool landing() const { return landing_; }
    double liftT() const { return liftT_; }
    double up() const { return up_; }              // by the FC, over the take-off point
    double flownM() const { return flown_; }       // by the odometry
    const nav::DownOdometry& odometry() const { return *odo_; }
    const nav::HomeSearch& homing() const { return *home_; }
    const nav::WindHold& wind() const { return *wind_; }
    double windUse() const { return windUse_; }
    const fid::PadFix& pad() const { return fix_; }
    bool markerSeen() const { return markerSeen_; }
    bool markerIsOdometry() const { return markerOdo_; }
    long odometrySent() const { return odomSent_; }
    long targetsSent() const { return targets_; }
    int looks() const { return finds_; }
    int looksMatched() const { return findOk_; }
    const char* phase() const;

private:
    void restart_();
    void lateStart_(double t);
    bool fromPad_(const nav::DownOdometry::Sense& s, double heightM, double& e, double& n) const;
    geo::CamPose pose_() const;
    void learn_(double t);
    void look_(double t);
    void home_step_(double t, const Frame& f, Link& link, bool anchored, bool marker, double mkE, double mkN);
    void tell_(const std::string& s) { if (say) say(s); }

    Params p_;
    geo::Pinhole cam_;
    fid::PadLayout padLayout_ = fid::defaultPad();
    std::unique_ptr<nav::DownOdometry> odo_;
    std::unique_ptr<nav::HomeSearch> home_;
    std::unique_ptr<nav::WindHold> wind_;
    geo::LocaliseParams lookP_;

    Fc fc_;
    bool heard_ = false, late_ = false;            // telemetry has come; it was in the air when this began
    bool armedSeen_ = false, lifted_ = false, landed_ = false, landing_ = false;
    bool d0Set_ = false, markerOdo_ = false, markerSeen_ = false, learnTrip_ = true;
    float lastD_ = 0, lastBaro_ = 0;
    double dT_ = -1e9, baroOff_ = 0;               // when the FC's local height last moved; the barometer's against it
    double d0_ = 0, padYaw_ = 0, up_ = 0, liftT_ = -1, flown_ = 0, lastE_ = 0, lastN_ = 0;
    double mkOffE_ = 0, mkOffN_ = 0, lastOdoE_ = 0, lastOdoN_ = 0, atE_ = 0, atN_ = 0;
    double lapFlown_ = 0, seenT_ = 0;
    double lastLearnT_ = -1e9, lastLookT_ = -1e9, lastSendT_ = -1e9, lookLogT_ = -1e9;
    double shiftE_ = 0, shiftN_ = 0, shiftT_ = -1, lastOffE_ = 0, lastOffN_ = 0, windUse_ = -1;
    fid::PadFix fix_;
    cv::Mat grey_, dark_;
    long odomSent_ = 0, targets_ = 0;
    int finds_ = 0, findOk_ = 0;

    // THE GROUND ROUND THE BOX, and what is done to it, in order: here, or on the worker.
    struct Job { bool look = false; cv::Mat grey; geo::CamPose pose; double t = 0, odoE = 0, odoN = 0; double holeM = 0; int source = 1, levels = 2; bool again = false; };
    struct Found { geo::Fix fix; double t = 0, odoE = 0, odoN = 0; };
    void run_(const Job& j);
    void post_(Job j);
    std::unique_ptr<geo::Memory> mem_;
    std::deque<Found> found_;
    std::mutex m_;
    std::condition_variable cv_;
    std::deque<Job> jobs_;
    std::thread worker_;
    bool quit_ = false, busy_ = false;
    int  gen_ = 0;
};
