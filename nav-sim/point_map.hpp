#pragma once
// ---------------------------------------------------------------------------
// kpm -- THE AIRCRAFT'S OWN MAP OF WHAT IT FLEW OVER, from the downward camera
// alone, and the views that draw it (the revisit film; docs/place_and_vio.md
// section 9).
//
// MOTION STEREO. A downward camera that has moved B metres sideways is a
// stereo pair with a B-metre baseline. When the aircraft has gone baselineFrac
// of its height since the last keyframe, the two frames are turned (by the
// IMU's attitude, a pure-rotation homography) to look straight down with the
// image x axis along the move -- a rectified pair -- and semi-global matching
// gives a disparity d per pixel: depth f*B/d. Every gridPx'th pixel is put in
// the world with its grey level. 40 m up, a 4.8 m baseline: the ground ~24 px,
// a 15 m crown ~38 px.
//
// HONEST BY CONSTRUCTION: the poses it is given are the aircraft's ESTIMATE
// (the VIO's position, the IMU's attitude, the baro's height) -- never the
// truth. A scale error stretches the map, a drift shears it, and ground seen
// twice lands twice. Drawn from where the VIO thinks the camera is, next to
// what the camera sees, the two line up only if the estimate is right.
//
// THE VIEWS: square splats, sized and faded by distance, nearest wins, over a
// grey fog -- the unknown stays fog, it is never drawn as open ground. Paths
// are clipped at the near plane, so a path running past the eye is drawn up
// to the eye instead of vanishing (the chase view's trail did: its camera sits
// on the trail).
// ---------------------------------------------------------------------------

#include <cstdint>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>

#include "geo_memory.hpp"   // geo::Pinhole

namespace kpm {

// A camera in the world: position (ENU metres) and R, camera axes (x right,
// y down, z along the optical axis) into ENU, row-major: world = R * cam --
// geo::CamPose's convention, which is what kvid::DownCam renders with.
struct View {
    double e = 0, n = 0, u = 0;
    float R[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1};
    geo::Pinhole cam;
};

// Looking from (e,n,u) at (te,tn,tu), image up towards world up.
View lookAt(double e, double n, double u, double te, double tn, double tu, int w, int h, float hfovDeg);

struct MapPoint {
    float e, n, u;
    uint8_t g;
};

class PointMap {
public:
    struct Params {
        float baselineFrac = 0.12f;   // a keyframe every this much of the height, sideways
        float minBaselineM = 1.0f;
        float maxClimbFrac = 0.04f;   // the pair's heights may differ by this much of the height
        float maxTiltDeg = 25.f;
        int gridPx = 3;               // every gridPx'th pixel of the rectified left image
        float cellM = 0.3f;           // one point per cell (the first seen)
        size_t maxPoints = 1500000;
        // Nearest believed: this much of the height (40 m up: anything 24 m
        // tall). Wider costs the left nd columns of every pair (SGBM cannot
        // match there) and lets low-texture mismatches in as floaters.
        float minDepthFrac = 0.4f;
    };
    PointMap() = default;
    explicit PointMap(const Params& p) : p_(p) {}
    // Every frame (or every few): the grey image, the camera's pose as
    // ESTIMATED, the height above the ground under it (rangefinder), the time.
    // Returns true when a pair was matched and points added.
    bool add(const cv::Mat& grey, const View& v, float heightM, double t);
    const std::vector<MapPoint>& points() const { return pts_; }
    int pairs() const { return pairs_; }
    // The last pair's disparity, coloured, for a look at the matcher (empty
    // before the first).
    const cv::Mat& lastDisparity() const { return lastDisp_; }
    void clear();

private:
    Params p_;
    std::vector<MapPoint> pts_;
    std::unordered_map<uint64_t, uint32_t> cells_;
    cv::Mat kfGrey_;
    View kf_;
    float kfH_ = 0;
    bool haveKf_ = false;
    int pairs_ = 0;
    cv::Mat lastDisp_;
};

// A path to draw: points in the world, a colour, a width; dashed or not.
struct Path {
    std::vector<cv::Point3f> pts;
    cv::Scalar col;
    int width = 2;
    bool dashed = false;
};

// The map from a View: BGR, w x h of the view's pinhole. Background: the fog.
// splatK: a point's square is splatK * f / depth pixels (clamped 1..maxSplat).
cv::Mat render(const std::vector<MapPoint>& pts, const View& v, const std::vector<Path>& paths,
               float splatK = 0.35f, int maxSplat = 9, float fogM = 220.f);

// A path's points projected into a view, clipped at the near plane: segments
// in pixels, for drawing over anything else of that view (the live frame).
void drawPath(cv::Mat& im, const View& v, const Path& p, float nearM = 0.3f);

}  // namespace kpm
