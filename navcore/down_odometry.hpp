#pragma once
// ---------------------------------------------------------------------------
// VIO ON THE DOWNWARD CAMERA: the aircraft's own DepthVio (navcore/vio.hpp)
// on the downward camera's image, depth from a MONO + HEIGHT model -- each pixel's ray cut
// against the ground plane -- the cheap downward option measured in
// docs/downward_vio.md. Attitude from the IMU (the truth plus 0.2 deg of tilt
// noise). Started where the aircraft takes off, which the dock knows; from
// there it is odometry: drift grows.
//
// THE HEIGHT IS THE SCALE. With one camera and a height, every metre the
// camera sees moving is scaled by that height: 4 % wrong height is 4 % wrong
// distance, for the whole flight. The first film took it from the EKF's
// change in height plus the lens's height over the spawn's FLOOR -- but the
// street's surface is a voxel above the floor, and the VIO ran 3-4 % long (the
// speed plot showed it). So: a downward RANGEFINDER (1 % noise, along the
// body's down axis), gated by the EKF -- a reading more than 0.3 m from the
// EKF's height plus the ground offset it has learned is a car or a wall
// passing underneath and is not used; one within it updates that offset.
//
// ONE COPY, the aircraft's (onboard/src/station_trip.cpp) and the simulator's: what
// comes in is a picture, the IMU's attitude, a rangefinder and the FC's height. The
// simulated camera, rangefinder and IMU errors are nav-sim's (dock_video.hpp, DownVio).
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cstdint>
#include <deque>
#include <vector>

#include <opencv2/core.hpp>

#include "depth_camera.hpp"
#include "geo_memory.hpp"
#include "lean_speed.hpp"

namespace nav {

class DownOdometry {
public:
    DownOdometry() = default;
    DownOdometry(const DownOdometry&) = delete;
    DownOdometry& operator=(const DownOdometry&) = delete;
    void init(const geo::Pinhole& cam);
    // THE FRAME'S OWN SENSORS: the AIRFRAME's attitude as the IMU has it (degrees: roll right,
    // nose up, heading), and the rangefinder as the VERTICAL height it implies (its reading
    // times the cosine of the lean); rangeOk false: nothing came back, the last one stands.
    struct Sense { float rollDeg = 0, pitchDeg = 0, yawDeg = 0; double heightM = 0; bool rangeOk = false; };
    // Start here (or: the marker says it is here).
    void reset(double e, double n, const Sense& s, double ekfHeightM);
    bool step(const cv::Mat& grey, const Sense& s, double ekfHeightM, double t);
    bool started() const { return started_; }
    bool valid() const { return valid_; }
    double e() const { return e_; }
    double n() const { return n_; }
    // Velocity, ENU m/s, over the last ~0.5 s of VIO positions.
    double ve() const { return ve_; }
    double vn() const { return vn_; }
    int inliers() const { return inliers_; }
    int tracked() const { return tracked_; }
    int lost() const { return lost_; }
    double heightUsed() const { return hUsed_; }
    double rangefinder() const { return rf_; }          // the last VALID reading
    bool rangefinderOk() const { return rfOk_; }        // this frame's reading was a return
    bool rangefinderGated() const { return gated_; }
    // WHAT THE CAMERA IS LOOKING AT, from high up (kestrel sitl --revisit).
    // The gate above is right at 3 m over a street -- a car passing under is
    // not the ground -- and wrong at 25 m over a FOREST: everything the camera
    // sees is canopy 5 m below it, and scaling it as ground 25 m below makes
    // every metre of motion five (the first --revisit lost 16 m in 10 s
    // crossing the trees round the dock). On, the rangefinder's own surface is
    // used when it has disagreed with the ground for most of the last 2 s by
    // more than a fifth of the height: its median then. Off (the dock films):
    // unchanged.
    void setSurfaceAware(bool on) { surfaceAware_ = on; }
    // HEADING FROM THE COMPASS (measured: downvio_bench's legs). Back at the
    // spot, the VIO's error was its HEADING -- +5 to +10 deg by the last leg,
    // growing leg by leg, the same sign on every seed -- not its scale (within
    // a few %). The VIO solves yaw from the images, relative to the gyro, and
    // nothing ties it to north. On, the difference between the VIO's heading
    // (the camera's nose direction) and the IMU's compass-referenced one is
    // low-passed over tauS and each frame's motion is turned by it: the
    // output's heading is the compass's -- biased (a constant bias cancels on
    // a closed loop) and wandering slowly, but not drifting with the VIO.
    // What ArduPilot's EKF does to an ODOMETRY yaw with a compass.
    void setCompassHeading(bool on, float tauS = 10.f) { hdgOn_ = on; hdgTau_ = tauS; }
    double headingCorrection() const { return hdgF_; }
    // WHEN THE VIO'S FRAME IS BAD, HOLD THE LAST SPEED AND LET THE IMU CHANGE
    // IT (the plane model; fused depth coasts this way already). Off (mode 0),
    // a lost frame is the VIO's own coast: its last velocity decaying 15 % a
    // frame, as if stopping. mode 1: the last good velocity, plus what the
    // accelerometer says changed since. "Bad" is a lost frame, and also, when
    // set, one with fewer than minInliers, or one whose velocity is more than
    // gateMps from the last velocity plus the IMU's change (a jump the IMU did
    // not feel; after resyncAfter such frames in a row the camera is believed
    // again: a long disagreement is the IMU's drift, not the camera's).
    // mode 2: the last good velocity HELD, the IMU not asked (to tell the
    // IMU's part of mode 1 from the holding's).
    // mode 3: the IMU's OFFSET measured while the camera works -- the
    // accelerometer's velocity change against the camera's over 3 s windows
    // (none across a turn), kept in the AIRFRAME's frame (forward, right) and
    // turned into north/east by the heading now: a bias fixed to the airframe
    // follows it round a turn. On a bad frame the IMU less that offset, and
    // under deadbandMps2 nothing at all: in steady flight, the speed held.
    // mode 4: the same, the offset kept in north/east (wrong after a turn).
    struct CoastParams {
        int mode = 0; int minInliers = 0; float gateMps = 0.f; int resyncAfter = 4;
        float deadbandMps2 = 0.15f;
    };
    // The offset measured (modes 3, 4), m/s^2: forward/right (3) or east/north (4).
    double offsetA() const { return off_[0]; }
    double offsetB() const { return off_[1]; }
    void setCoast(const CoastParams& c) { coast_ = c; }
    // THE LEAN'S WORD ON THE SPEED (navcore/lean_speed.hpp; plane mode, with the compass or a
    // coast mode on): what the camera over-reads above trees is taken out by what the lean says.
    void setLean(bool on) { leanOn_ = on; }
    const nav::LeanSpeed& lean() const { return lean_; }
    int badFrames() const { return badFrames_; }
    bool onSurface() const { return onSurface_; }

    // THE CAMERA'S SCALE, MEASURED AGAINST THE IMU (plane mode, with the
    // compass or a coast mode on). The plane model scales every pixel by the
    // ground under the rangefinder's beam -- right over a field, wrong over a
    // CLEARING: the beam sees the ground 40 m down, the camera tracks the
    // canopy round it 25 m down, and every metre the aircraft moves reads as
    // 1.2-1.6 (downvio_bench at the revisit dock: legs x1.19-1.32; SITL's own
    // log of the hover: x1.57). Fed to ArduPilot as ODOMETRY, that is the
    // position loop's gain times 1.5, and the hover over the spot RANG at
    // 10 deg of tilt and never settled.
    // The fix is what a VIO is for: the accelerometer feels the true change of
    // velocity, the camera sees a scaled one. Over 1 s windows the two are
    // compared (the camera's velocity change against the IMU's, both axes,
    // with an intercept so the IMU's offset does not bias the slope),
    // exponentially weighted over tauS; the slope is the camera's scale, and
    // each frame's motion is divided by it. Only while there is something to
    // measure: the IMU's velocity changes must spread at least minExciteMps
    // (a hover's own sway, a leg's start or stop).
    // THE SCALE BELONGS TO THE GROUND, NOT TO THE AIRCRAFT. Held at its last
    // value it was right over the dock and WRONG on the trip: measured x1.4
    // over the clearing, it went on shrinking every metre by a quarter over
    // fields and forest where the plane model was right, at 5 m/s with nothing
    // to measure -- 9.6 m off after 57 m (SITL). So the correction fades back
    // to none with the distance flown since it was last measured, over
    // groundFrac of the height (a footprint): in a hover it all applies, a
    // footprint away none of it does.
    // AND ONLY SLOW. Even faded, measured at each leg's start and stop it
    // spoiled the legs between (downvio_bench, the whole revisit trip, 4
    // seeds: back at the spot 16.0 -> 21.5, 5.9 -> 18.0, 7.0 -> 16.0,
    // 10.2 -> 13.1 m): one number does not describe the ground a leg crosses.
    // Over maxSpeedMps it is neither measured nor applied, and starts afresh
    // when the aircraft slows -- the hover, the approach: where it was proven.
    // TRAVELLING IS SUSTAINED SPEED: the velocity averaged over travelTauS.
    // Gated on the instant speed, a hover already ringing (swings past
    // 2.5 m/s as the VIO reads them, 1.4x too large) reset the estimate on
    // every swing and could never settle: the trip's film arrived 10 m off,
    // swung in, and hovered for a minute without one look. A ringing hover
    // averages to nothing; a cruise does not.
    struct ScaleParams {
        bool on = false;
        float tauS = 6.f;            // the regression's memory
        float minExciteMps = 0.3f;   // the IMU's velocity changes: rms at least this
        float lo = 0.6f, hi = 1.7f;  // the camera's scale (raw / true) believed within
        float slewS = 2.f;           // the correction follows the estimate this fast
        float groundFrac = 0.5f;     // the correction fades over this much of the height, flown
        float maxSpeedMps = 2.5f;    // faster (averaged over travelTauS): none of it
        float travelTauS = 3.f;
    };
    void setScale(const ScaleParams& p) { scp_ = p; }
    double scaleRaw() const { return scK_; }          // the camera's scale (raw / true), last measured
    double scaleCorr() const { return scApplied_; }   // what each frame's motion is multiplied by now
    int scaleUpdates() const { return scN_; }

    // FUSED DEPTH AND MOTION (kestrel sitl --vio-depth fused; measured by
    // test/downvio_bench against the plane model above). Three things:
    //  1. THE SURFACE UNDER THE BEAM, filtered: the baro's height minus the
    //     rangefinder's is the surface's elevation; small changes are tracked,
    //     a STEP (a canopy's or a roof's edge) is believed only once three
    //     readings in a row agree on it -- and until then the VIO's scale is in
    //     doubt, so the motion COASTS ON THE IMU ("wait for the rangefinder").
    //  2. THE BEAM'S TRACK, remembered: every reading is a measured elevation
    //     where the beam hit (1 m cells). A pixel's depth is its ray cut against
    //     that remembered surface where there is one near, else the current
    //     surface's plane -- but only within beamRadiusM of where the beam is
    //     now: farther, the depth is a guess, and the pixel is not anchored.
    //  3. THE IMU'S WORD on every frame: the velocity the frame implies against
    //     the one the accelerometer predicts. A jump it did not feel is a
    //     glitch (a scale slip, a bad track), and that frame coasts on the IMU.
    // The output position is this fusion's, not the VIO's own: a rejected
    // frame's displacement never enters it.
    struct FusedParams {
        bool on = false;
        bool beamMap = true;
        bool imuGate = false;        // measured worse (docs/sorties.md): off unless asked for
        float beamRadiusM = 15.f;
        float gateMps = 1.2f;        // a frame's velocity this far from the IMU's: rejected
        float coastMaxS = 1.5f;      // longer without an accepted frame: not valid
        bool coastOnStep = false;    // coast while a surface step is unconfirmed: measured worse, off
        // HOW A BEAM CELL'S READINGS ARE COMBINED. The beam is a cone (Sensors):
        // over a canopy its readings land on crowns AND in the gaps between
        // them, and their MEAN is a surface that is neither -- the camera sees
        // the crowns. 0 = mean (as first built), 1 = median of the last 8,
        // 2 = their upper quartile: the surface seen FROM ABOVE.
        int beamStat = 0;
        // DEPTH FROM PARALLAX (motion stereo). The beam measures one metre of
        // ground a frame; everything else in the picture was the surface's
        // plane. On, every frame's corners are tracked back to a frame ~2 m of
        // flight ago and TRIANGULATED: the two rays meet where the point is.
        // The baseline between the frames -- the scale -- is solved from the
        // corners that land on cells the beam has measured, so the rangefinder
        // still sets the scale; the parallax spreads it across the image.
        // Each triangulated point updates an elevation map (1 m cells, a
        // variance per cell), and a pixel's depth is cut against it where the
        // beam has not been.
        bool parallax = false;
        float pxBaselineM = 2.f;     // aim for this much flight between the two frames
        float pxMaxSigmaM = 1.5f;    // a cell this uncertain is not used for depth
    };
    void setFused(const FusedParams& p) { fp_ = p; }
    const FusedParams& fused() const { return fp_; }
    // The IMU: the horizontal acceleration, world frame (E, N), m/s^2, at t.
    // Without it the gate is off and coasting holds the last velocity.
    void imuAccel(double aE, double aN, double t);
    double surface() const { return S_; }
    bool surfacePending() const { return pendN_ > 0; }
    int imuRejects() const { return imuRejects_; }
    int coasts() const { return coasts_; }
    int resyncs() const { return resyncs_; }
    int surfaceSteps() const { return steps_; }
    size_t beamCells() const { return beamCount_; }
    size_t parallaxCells() const { return pxCount_; }
    // The depth image the last step gave the VIO (range along the ray, 0 =
    // none): for measuring it against the truth (test/downvio_bench).
    const cv::Mat& lastDepth() const { return lastDepth_; }
    // The camera pose that depth image was cut with (the IMU's attitude).
    const sim::CamPose& lastImuPose() const { return lastImu_; }
    // The IMU's AIRFRAME attitude at the last step (degrees: roll, pitch,
    // compass yaw), errors and all -- what the frame was taken at, as the
    // companion knows it (the FC's ATTITUDE telemetry arrives late).
    float imuRoll() const { return imuRoll_; }
    float imuPitch() const { return imuPitch_; }
    float imuYaw() const { return imuYaw_; }
    long parallaxPoints() const { return pxPoints_; }
    int parallaxSolves() const { return pxSolves_; }

private:
    void* vio_ = nullptr;           // sim::DepthVio (vio.hpp), kept out of the header
    void* cam_ = nullptr;           // sim::DepthCamera
    bool started_ = false, valid_ = false, gated_ = false;
    double e_ = 0, n_ = 0, ve_ = 0, vn_ = 0;
    double offset_ = 0, hUsed_ = 0, rf_ = 0;
    bool rfOk_ = true;
    bool surfaceAware_ = false, onSurface_ = false;
    // fused
    bool stepFused(const cv::Mat& grey, const Sense& s, double ekfHeightM, double t);
    void sense(const Sense& s);
    FusedParams fp_;
    double S_ = 0, pendS_ = 0;               // the surface's elevation (EKF frame), a step pending
    int pendN_ = 0, steps_ = 0;
    bool sInit_ = false;
    // THE BEAM'S TRACK, in a fixed 256 x 256 grid of 1 m cells that wraps
    // round as the aircraft flies (~0.8 MB, bounded): a cell is valid only if
    // its tag is the world cell asked for. A hit writes its cell (MEASURED) and
    // fills its empty neighbours within 2 m (NEAR), so a lookup is one read.
    struct BeamCell {
        int32_t cx = INT32_MIN, cy = INT32_MIN; float sum = 0.f; uint16_t n = 0; uint8_t kind = 0;
        float last[8] = {0, 0, 0, 0, 0, 0, 0, 0};   // the last 8 readings (beamStat 1 and 2)
    };
    std::vector<BeamCell> beam_ = std::vector<BeamCell>(256 * 256);
    size_t beamCount_ = 0;
    void beamPut(double e, double n, float elev);
    bool beamGet(double e, double n, float& elev, int* kind = nullptr) const;
    // THE PARALLAX ELEVATION MAP: the same wrapping 256 x 256 grid of 1 m
    // cells, a mean and a variance each.
    struct PxCell { int32_t cx = INT32_MIN, cy = INT32_MIN; float m = 0.f, var = 0.f; uint16_t n = 0; };
    std::vector<PxCell> px_;
    size_t pxCount_ = 0;
    long pxPoints_ = 0;
    int pxSolves_ = 0;
    struct PxFrame { cv::Mat grey; sim::CamPose imu; double e, n, h, t; };
    std::deque<PxFrame> pxHist_;
    cv::Mat lastDepth_;
    float imuRoll_ = 0, imuPitch_ = 0, imuYaw_ = 0;
    sim::CamPose lastImu_;
    bool pxGet(double e, double n, float& elev, float& sigma) const;
    void parallaxUpdate(const cv::Mat& grey, const sim::CamPose& imu, double ekfH, double t);
    double outE_ = 0, outN_ = 0;             // the fused position
    bool hdgOn_ = false, hdgInit_ = false;
    float hdgTau_ = 10.f;
    double hdgF_ = 0, hdgT_ = -1;            // the filtered heading correction (deg), its time
    bool   leanOn_ = false;
    nav::LeanSpeed lean_;
    double leanT_ = -1, leanE_ = 0, leanN_ = 0;
    double plE_ = 0, plN_ = 0;               // plane mode with the compass: the VIO's last position
    CoastParams coast_;
    int badFrames_ = 0, badRun_ = 0;
    double cvE_ = 0, cvN_ = 0, cT_ = -1;     // the coast's velocity (ENU m/s) and its time
    bool cvInit_ = false;
    // the IMU's offset (modes 3, 4)
    double imuIntE_ = 0, imuIntN_ = 0, imuLastT_ = -1;   // the raw accelerometer, integrated (world)
    double camE_ = 0, camN_ = 0;                          // the camera's own track (good frames)
    struct Calib { double t, camE, camN, iE, iN, hdg; };
    std::deque<Calib> calib_;
    double off_[2] = {0, 0};
    int offN_ = 0;
    // the camera's scale (ScaleParams)
    ScaleParams scp_;
    double sc_ = 1.0, scK_ = 1.0, scLastT_ = -1;
    double scApplied_ = 1.0, scSinceM_ = 0.0;            // the faded correction; metres since measured
    double scVe_ = 0, scVn_ = 0, scVt_ = -1;              // the velocity, averaged over travelTauS
    int scN_ = 0;
    double scRawE_ = 0, scRawN_ = 0;                      // the camera's raw track (good frames, unscaled)
    struct ScS { double t, cE, cN, iE, iN; };
    std::deque<ScS> scH_;
    double scW_ = 0, scX_[2] = {0, 0}, scY_[2] = {0, 0}, scXX_ = 0, scXY_ = 0;   // the weighted sums
    void scaleUpdate(double rawE, double rawN, bool good, double t);
    void headingUpdate(const sim::CamPose& imu, const sim::CamPose& vio, double t);
    void turn(double& dE, double& dN) const;
    double vfE_ = 0, vfN_ = 0;               // the fused velocity
    double prevVE_ = 0, prevVN_ = 0, prevT_ = -1;   // the VIO's own position last frame
    bool prevValid_ = false;
    int warm_ = 0;
    double accE_ = 0, accN_ = 0, accT_ = -1; int accK_ = 0;   // IMU since the last frame
    bool haveImu_ = false;
    double lastGoodT_ = -1e9;
    int imuRejects_ = 0, coasts_ = 0, refusedRun_ = 0, resyncs_ = 0;
    std::deque<cv::Point3d> rfHist_;    // (t, rangefinder, ground prediction)
    std::deque<cv::Point3d> evenHist_;  // (t, rangefinder less the EKF's height, speed): the ground is even here
    int inliers_ = 0, tracked_ = 0, lost_ = 0;
    std::deque<cv::Point3d> hist_;  // (t, e, n)
public:
    ~DownOdometry();
};

}  // namespace nav
