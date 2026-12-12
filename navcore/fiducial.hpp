#pragma once
// ---------------------------------------------------------------------------
// THE LANDING PAD'S MARKER, and finding it in a downward camera's frame.
//
// A drone-in-a-box lands on a pad a metre or so across, after flying home on
// GNSS that is a couple of metres out. The last metres are the camera's: it
// finds the pad's marker and tells the flight controller where it is
// (MavlinkBackend::sendLandingTarget -> ArduPilot's precision landing).
//
// TWO MARKERS, ONE INSIDE THE OTHER. One marker cannot serve the whole
// descent: big enough to read from 10 m is too big to keep in view at 1 m,
// and small enough to stay in view at 1 m is unreadable from 10 m. So the pad
// carries a big marker (8 x 8 cells) whose central 2 x 2 cells are a hole,
// and a small marker (6 x 6) sits in that hole. Both are centred on the pad;
// whichever is read gives its centre, and the descent hands over from one to
// the other without the target moving.
//
// WHY NOT ARUCO. The same idea (a black border, a binary code inside, four
// rotations told apart), written here on OpenCV core + imgproc only, because
// the Windows build's prebuilt OpenCV has no contrib modules and navcore must
// build everywhere it flies. The codes were chosen by search: the big one
// differs from its own rotations in 20 of 32 bits, the small one in 10 of 16,
// so a misread orientation is not a thing that happens.
//
// UNKNOWN IS NOT A DETECTION: a quad whose border is not black, or whose code
// is more than a couple of bits from the pad's, is not reported at all.
// ---------------------------------------------------------------------------

#include <cstdint>
#include <vector>

#include <opencv2/core.hpp>

namespace fid {

// One marker: `cells` x `cells` including a one-cell black border. The inner
// (cells-2)^2 bits are `code`, row-major from the top-left, MSB first, 1 =
// black; `hole` > 0 leaves the central hole x hole inner cells out of the code
// (they are white, and may hold another marker).
struct MarkerDef {
    int id = 0;
    int cells = 8;
    uint64_t code = 0;
    int hole = 0;
    float sizeM = 1.f;        // side, border included
    float cx = 0.f, cy = 0.f; // its centre on the pad, metres (x east, y north)
    int maxBitErrors = 2;     // inner bits that may be misread
};

struct PadLayout {
    float padM = 1.4f;        // the pad's side (white around the markers)
    std::vector<MarkerDef> markers;
};

// The pad this project's dock carries: a 1.2 m big marker with a 0.24 m small
// one in its hole.
PadLayout defaultPad();

// Albedo at pad-local (x east, y north) metres: 0.06 black, 0.85 white;
// returns -1 off the pad.
float padAlbedo(const PadLayout& pad, float x, float y);

// The pad as an image, `px` square, north up: to print, and for tests.
cv::Mat drawPad(const PadLayout& pad, int px);

struct Detection {
    int id = -1;
    // The marker's own corners, TL TR BR BL as drawn (TL = north-west), image px.
    cv::Point2f corners[4];
    cv::Point2f centre;
    float sidePx = 0.f;
    int bitErrors = 0;
};

struct DetectParams {
    int minSidePx = 14;           // smaller is not readable: ~2 px a cell
    double polyEps = 0.05;        // of the perimeter
    std::vector<int> blocks = {15, 41, 101};   // adaptive-threshold windows (odd)
};

std::vector<Detection> detect(const cv::Mat& grey, const PadLayout& pad, const DetectParams& dp = {});

// Where the PAD's centre is in the image, from whichever marker is best seen
// (the largest), via the homography of its corners. `padNorthDeg` is the
// direction of the pad's north in the image, degrees clockwise from image-up;
// `distM` the camera's distance along the axis, from the marker's apparent
// size (`fx` the focal length in px).
struct PadFix {
    bool ok = false;
    int id = -1;
    cv::Point2f centre;
    float padNorthDeg = 0.f;
    float sidePx = 0.f;
    float distM = -1.f;
};
PadFix padFix(const std::vector<Detection>& dets, const PadLayout& pad, float fx);

}  // namespace fid
