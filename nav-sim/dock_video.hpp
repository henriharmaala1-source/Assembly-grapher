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
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "depth_camera.hpp"
#include "fiducial.hpp"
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
    void track();                       // the VIO front end, on the last render
    void findPad();                     // the pad's marker, on the last render
    const cv::Mat& grey() const { return grey_; }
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
    fid::PadLayout pad_ = fid::defaultPad();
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

}  // namespace kvid
