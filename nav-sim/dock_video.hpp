#pragma once
// ---------------------------------------------------------------------------
// THE DOCK SORTIE, FILMED -- for `kestrel sitl --dock --video FILE`.
//
// What a drone-in-a-box flight looks like from every sensor at once:
//   - the TRUE world from behind the aircraft (FlightView::chase), the dock
//     in it
//   - the forward D435i's STEREO PAIR (left and right IR) and the depth the
//     aircraft maps from
//   - the voxel MAP from the aircraft's eye, and the mission from above
//   - the DOWNWARD camera with its VIO front end drawn on it: every tracked
//     corner and its trail
//   - over the dock: the pad's marker found in that camera, and the
//     positioning it gives -- where the camera puts the aircraft against the
//     box, where GNSS puts it, and where it truly is
// The patrol is chosen from the world's free space round the dock (planPatrol)
// and flown by the aircraft's own SCRIPT mode; the landing is ArduPilot's
// precision landing on the downward camera's fix (LANDING_TARGET).
// ---------------------------------------------------------------------------

#include <deque>
#include <unordered_map>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "down_odometry.hpp"
#include "depth_camera.hpp"
#include "fiducial.hpp"
#include "atr.hpp"
#include "geo_memory.hpp"
#include "voxel_world.hpp"

namespace kshow { class FlightShow; }

namespace kvid {

// A patrol round (sx, sy): two waypoints ~9 m out, every leg (and the way back)
// a straight line with room either side, as a mission script ending in
// `goto home` and `land`.
struct Patrol {
    std::vector<cv::Point2f> wps;   // world metres
    std::string kms;
};
bool planPatrol(const kshow::FlightShow& f, float altM, Patrol& out, std::string& why);

// THE DOWNWARD CAMERA: the true voxel world straight below the airframe (body
// frame, image top towards the nose, exactly as the LANDING_TARGET angles
// assume), the pad's marker on the dock's floor, a sun with shadows, auto
// exposure and noise. Plus the VIO front end on it: corners tracked frame to
// frame (pyramidal LK, forward-backward checked), with their trails.
class DownCam {
public:
    explicit DownCam(int w = 480, int h = 360, float hfovDeg = 100.f);
    void render(const sim::VoxelWorld& world, const sim::CamPose& airframe, float floorZ, float padE, float padN,
                unsigned seed);
    // WHAT A REAL CAMERA ADDS, off by default (the dock films are unchanged):
    //  - ROLLING SHUTTER: each row exposed readoutS later than the one above,
    //    from where the airframe had got to by then (its motion, setMotion);
    //  - MOTION BLUR: two samples across the exposure;
    //  - THE CANOPY SWAYS: a ray that lands in foliage is cast again as if the
    //    tree had moved -- swayM per 10 m of height above the ground at windMps
    //    5 m/s, at ~swayHz, the phase varying tree to tree -- so the crowns the
    //    VIO tracks from high up are not the rigid points a voxel world makes.
    struct Realism {
        bool on = false;
        float readoutS = 0.02f;
        float exposureS = 0.004f;
        float swayM = 0.15f;
        float swayHz = 0.35f;
        float windMps = 5.f;
        float windDirDeg = 240.f;
    };
    void setRealism(const Realism& r) { real_ = r; }
    // SNOW (0..1): every upward face that is not foliage -- fields, meadows,
    // roads, roofs, a frozen lake -- turns this much toward fresh snow:
    // near-white, its surface detail all but gone. Trees, walls and their
    // shadows still show, as they do in winter. What a downward VIO meets
    // over an open field in January: next to nothing to track.
    void setSnow(float s) { snow_ = s; }
    // BLIND: the last render replaced by a featureless frame (mid grey, the
    // sensor's noise) -- what the VIO sees over fresh snow, open water, in
    // fog or with a covered lens. For forcing a blackout of known length.
    void blind(unsigned seed);
    const Realism& realism() const { return real_; }
    // The airframe's motion at the render's instant (ENU m/s, deg/s) and the
    // time (s), for the shutter, the blur and the sway.
    void setMotion(float vE, float vN, float vU, float rollRate, float pitchRate, float yawRate, double t) {
        mv_[0] = vE; mv_[1] = vN; mv_[2] = vU; mr_[0] = rollRate; mr_[1] = pitchRate; mr_[2] = yawRate; mt_ = t;
    }
    void track();                       // the VIO front end, on the last render
    void findPad();                     // the pad's marker, on the last render
    const cv::Mat& grey() const { return grey_; }
    void blackout() { grey_.setTo(0); }        // a dead camera's frame, after render()
    const geo::Pinhole& cam() const { return cam_; }
    int tracked() const;
    // The marker, and the angles to the pad's centre (LANDING_TARGET).
    bool haveFix() const { return fix_.ok; }
    const fid::PadFix& fix() const { return fix_; }
    float angleX() const;
    float angleY() const;
    // Where the camera puts the AIRCRAFT relative to the pad's centre (metres
    // E, N), from the fix, the attitude and the height over the pad.
    bool aircraftFromPad(const sim::CamPose& airframe, float heightM, double& e, double& n) const;
    cv::Mat annotated() const;          // BGR: tracks, the marker, the fix

private:
    geo::Pinhole cam_;
    Realism real_;
    float mv_[3] = {0, 0, 0}, mr_[3] = {0, 0, 0};
    double mt_ = 0;
    fid::PadLayout pad_ = fid::defaultPad();
    float snow_ = 0.f;
    cv::Mat grey_, prev_;
    struct Track { std::deque<cv::Point2f> pts; };
    std::vector<Track> tracks_;
    std::vector<fid::Detection> dets_;
    fid::PadFix fix_;
};

// The dock from above, in the box's frame, 4 m across: the walls, the pad and
// its marker, and three positions -- the truth (with the rotors' reach), the
// camera's fix, GNSS's belief.
struct DockMarks {
    double trueE = 0, trueN = 0;
    bool camOk = false;  double camE = 0, camN = 0;
    bool gnssOk = false; double gnssE = 0, gnssN = 0;
    std::string fcLabel = "GNSS says";   // the FC's own position: from GNSS, or (no GPS) the VIO
    float rotorR = 0.33f, halfM = 0.8f, wallM = 0.125f;
    float height = 0.f;
    std::string status;
};
cv::Mat dockPanel(int size, const DockMarks& m);

// A video file: frames are written as MJPEG; a path ending in .mp4 is
// converted with ffmpeg at the end, if there is one (else the .avi stays).
class Video {
public:
    bool open(const std::string& path, double fps, cv::Size size);
    void add(const cv::Mat& frame);
    std::string finish();               // the file written, "" if none
    bool isOpen() const { return open_; }
    long frames() const { return frames_; }

private:
    bool open_ = false;
    std::string target_, avi_;
    cv::Size size_;
    long frames_ = 0;
    void* writer_ = nullptr;            // cv::VideoWriter, kept out of the header
};

// ---------------------------------------------------------------------------
// THE TOWN TOUR (`--tour`): a loop of ~targetM through the town's streets
// and back to the dock. Planned on the TRUE world at flight height: a 2D
// distance transform of everything solid within 1.6 m of that height, routes
// between far points that keep 2.3 m from it, the routes cut to straight
// segments, and every segment re-checked against the exact 3D clearance
// (2 m). Flown `nav direct`, so the depth brake is the only check in flight.
// The leg it is planned for the CROSSING (`--intruder`): the longest straight
// segment, a point 55 % along it, and a side with 5 m of room to come from.
struct Tour {
    std::vector<cv::Point2f> wps;   // world metres, home excluded
    std::string kms;
    float lengthM = 0.f;
    bool haveCross = false;
    cv::Point2f crossAt, crossFrom;
};
bool planTour(const kshow::FlightShow& f, float altM, float targetM, Tour& out, std::string& why);

// THE WOODS AND THE TOWN (`--tour` in --world region): from the dock in among
// the trees, UNDER the canopy, out at the town's edge, a loop through a few of
// its streets and home. Nothing is cleared for it: the route is found between
// the trees that are there, at whichever height (2 to 5 m) leaves the most
// wood to fly through, keeping `roomWood` from everything in the wood and
// `roomTown` outside it, and every segment is re-checked
// against the exact 3D clearance. The waypoints in the wood are taken within
// 0.6 m, so a corner is not cut into a trunk. `woodM`: how much of it is IN
// the wood, 7 m or more from its edge.
//
// THE ROOM IS THE BRAKE'S CORRIDOR (0.8 m either side) PLUS HOW FAR OFF THE
// ESTIMATE IS BY THEN: at 1.3 m, 0.44 m of drift put a tree in the corridor and
// the aircraft stood in the wood, braked, until the script gave up. So ask for
// the most first (kestrel_sitl.cpp).
bool planWoodsTour(const kshow::FlightShow& f, float maxM, Tour& out, float& woodM, float& altM, std::string& why,
                   float roomWood = 1.3f, float roomTown = 2.f);

// THE INTRUDER: a delivery drone (red airframe, a parcel slung under it)
// written into the TRUE voxel world, so every sensor -- the depth camera,
// the downward camera, the chase view -- sees the same thing. Waits until
// the aircraft is within triggerM of the crossing point and short of it,
// flies in from the side at 2 m/s, hovers in the track for hoverS, and leaves
// the way it came.
class Intruder {
public:
    void setup(cv::Point2f at, cv::Point2f from, float z, float triggerM = 9.f, float hoverS = 6.f);
    // Moves it (rewriting its cells) and says whether it is in the world.
    bool update(sim::VoxelWorld& w, double t, const sim::CamPose& aircraft);
    bool armed() const { return set_; }
    bool present() const { return phase_ == IN || phase_ == HOVER || phase_ == OUT; }
    cv::Point3f pos() const { return pos_; }
    const char* phaseName() const;

private:
    enum Phase { WAIT, IN, HOVER, OUT, GONE };
    void stamp(sim::VoxelWorld& w, bool on);
    bool set_ = false;
    Phase phase_ = WAIT;
    cv::Point2f at_, from_;
    float z_ = 0.f, triggerM_ = 9.f, hoverS_ = 6.f, speed_ = 2.f;
    double t0_ = 0;
    cv::Point3f pos_;
    struct Cell { int x, y, z; };
    std::vector<Cell> cells_;       // what it wrote (each was empty before)
};

// THE DOWNWARD CAMERA'S ODOMETRY (navcore/down_odometry.hpp, the aircraft's own), on
// simulated sensors: the rangefinder is a ray into the TRUE world with 1 % noise, the
// IMU's attitude the truth plus 0.2 deg of tilt noise.
class DownVio : public nav::DownOdometry {
public:
    void init(const DownCam& cam) { nav::DownOdometry::init(cam.cam()); }
    void reset(const sim::CamPose& airframe, double ekfHeightM, const sim::VoxelWorld& w);
    bool step(const DownCam& cam, const sim::CamPose& airframe, double ekfHeightM, const sim::VoxelWorld& w, double t);
    // What those sensors say of this pose: for whoever flies on them itself (onboard's StationTrip).
    Sense sense(const sim::CamPose& airframe, const sim::VoxelWorld& w, double t);
    // WHAT REAL SENSORS ADD, off by default (the dock films are unchanged):
    //  - the RANGEFINDER's beam is a cone (beamHalfDeg): each reading lands
    //    somewhere in it -- over a canopy, crowns and gaps -- and water and
    //    glass give no return most of the time;
    //  - the IMU's tilt has a BIAS, the compass a bias that WANDERS, and the
    //    attitude the VIO is given is imuLatencyS old;
    //  - each frame's timestamp is off by up to frameJitterS.
    struct Sensors {
        bool on = false;
        float beamHalfDeg = 1.5f;
        bool dropouts = true;
        float tiltBiasDeg = 0.3f;
        float compassBiasDeg = 1.5f;
        float compassWalkDegPerMin = 0.5f;
        float imuLatencyS = 0.02f;
        float frameJitterS = 0.003f;
    };
    void setSensors(const Sensors& s) { sens_ = s; }

private:
    double rangeDown(const sim::CamPose& a, const sim::VoxelWorld& w);
    void imuAttitude(const sim::CamPose& a, double t, Sense& s);
    Sensors sens_;
    bool ok_ = true;
    double height_ = 0;
    double compassWalk_ = 0, lastAttT_ = -1;
    float lastRoll_ = 0, lastPitch_ = 0, lastYaw_ = 0;
    unsigned noise_ = 1;
};

// A time plot: series against t, a grid, a legend.
struct Series {
    std::vector<float> t, v;
    cv::Scalar col;
    std::string name;
    int thick = 2;   // the reference series drawn wide, first, so the others on top leave it showing
};
cv::Mat plotPanel(int w, int h, const std::string& title, const std::vector<Series>& s, double t0, double t1,
                  double y0, double y1, const std::string& unit);

// A LANDMARK AT HOME, learned with the lock-on tracker and found again.
//
// Outbound, just after liftoff and still within reach of the dock, the vehicle
// ATR's nearest detection is DESIGNATED to the aircraft's own lock-on tracker
// (onboard lock_tracker_fused: cue fusion, anchor + adaptive templates, a
// keyframe bank). While it holds the lock, the box it reports is the object's
// appearance from a moving viewpoint: up to 12 views are kept (one per frame or
// two) -- a 64x40 grey
// crop and a hue-saturation histogram each -- until the lock is lost.
//
// Inbound, near home again, every ATR detection is scored against those views
// (best NCC of the crop, and the histogram's correlation). A candidate that
// scores >= 0.6, beats the runner-up by 0.1 and does so on 3 frames running
// is the landmark RE-DETECTED, and is handed back to the tracker to hold --
// which must keep agreeing with an ATR box that still matches (>= 0.5): a
// second without one and the lock is dropped and the search resumes. A
// tracker left to itself slid off the car onto the road as the aircraft
// turned.
// Nothing in this is told which object it is: the ATR proposes, the learned
// appearance picks, the tracker follows.
class Landmark {
public:
    enum Phase { WAITING, LEARNING, LEARNED, SEARCHING, FOUND };
    // One forward frame (BGR) and its detections. `outbound`: lifted off,
    // near home, before the first turn; `inbound`: near home on the way back.
    // `headingDeg`: the aircraft's. The landmark is searched for only facing
    // within 25 deg of the way it was learned -- on the first film it was
    // "found" on a dark car at the next junction while the aircraft still
    // faced its approach, the one candidate in view and so unopposed.
    void step(const cv::Mat& bgr, const std::vector<katr::Detection>& dets, double t, bool outbound, bool inbound,
              float headingDeg);
    void draw(cv::Mat& bgr) const;
    Phase phase() const { return phase_; }
    std::string status() const;
    int views() const { return int(views_.size()); }
    float match() const { return match_; }

private:
    struct View { cv::Mat grey; cv::Mat hist; };
    View viewOf(const cv::Mat& bgr, const cv::Rect& r) const;
    float score(const View& v) const;
    Phase phase_ = WAITING;
    void* trk_ = nullptr;            // track::LockTracker, kept out of the header
    std::vector<float> d_, u_, v_;
    std::vector<View> views_;
    double lastView_ = -1e9, t0_ = 0;
    bool locked_ = false;
    cv::Rect box_;
    float match_ = 0.f, runnerUp_ = 0.f;
    int streak_ = 0;
    float learnYaw_ = 0.f;
    double lastConfirm_ = -1e9;
    cv::Rect cand_;
    std::vector<std::pair<cv::Rect, float>> scored_;
public:
    ~Landmark();
};

}  // namespace kvid
