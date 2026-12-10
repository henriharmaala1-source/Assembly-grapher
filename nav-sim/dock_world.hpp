#pragma once
// ---------------------------------------------------------------------------
// THE DOCK, AS ONE DOWNWARD CAMERA SEES IT -- for `kestrel dock`.
//
// A drone-in-a-box: a square box whose lid has slid away, walls `wallH` high
// round an opening `2 * openHalf` across, and on its floor (flush with the
// ground) the landing pad with its nested marker (navcore/fiducial.hpp).
// Around it, gravel and grass.
//
// What makes the last metres hard is drawn: the WALLS' SHADOWS fall across
// the marker for most of the day, the AIRCRAFT'S OWN SHADOW lands on the pad
// as it comes down, and the camera auto-exposes on a white pad. Every ray is
// intersected exactly (four wall boxes and a plane), so a frame costs a few
// milliseconds and the camera keeps up with SITL in real time.
//
// World frame: ENU metres, the pad's centre at (0, 0), ground at z = 0.
// ---------------------------------------------------------------------------

#include <opencv2/core.hpp>

#include "fiducial.hpp"
#include "geo_memory.hpp"

namespace kdock {

struct DockGeom {
    float openHalf = 0.8f;    // the opening's half-width, m (the pad sits inside)
    float wallT = 0.12f;      // wall thickness
    float wallH = 0.45f;      // wall height above the pad
    float yawDeg = 0.f;       // the box's rotation, clockwise from north
};

class DockScene {
public:
    DockGeom geom;
    fid::PadLayout pad = fid::defaultPad();
    float sunElevDeg = 45.f, sunAzDeg = 150.f;
    unsigned groundSeed = 1;
    float droneRadiusM = 0.3f;     // its shadow on the pad (0: none)

    // A frame from the camera at `pose` (pose.agl = the camera's height above
    // the ground). CV_8U, auto-exposed, vignetted, noisy (kgeo::exposeFrame).
    cv::Mat render(const geo::Pinhole& cam, const geo::CamPose& pose, unsigned noiseSeed) const;

    // Where a world point is in the box's own frame (x along its east wall
    // normal, y along its north).
    void toBox(double e, double n, double& x, double& y) const;
};

}  // namespace kdock
