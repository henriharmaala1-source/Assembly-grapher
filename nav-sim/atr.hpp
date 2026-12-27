#pragma once
// ---------------------------------------------------------------------------
// ATR IN THE SIMULATOR: a vehicle detector for the aircraft's forward RGB
// camera, TRAINED ON THE SIMULATOR'S OWN RENDERS.
//
// Why not YOLO: a COCO-trained YOLOX-nano (models/yolox_nano.onnx) does not
// see this town at all. On rendered frames its cars scored ~0.0, and its best
// guesses were "airplane" (0.24) for the whole frame and "umbrella" for the
// trees -- it has never seen a voxel car. A detector for the simulator has to
// learn the simulator.
//
// So: HOG + a linear SVM (Dalal & Triggs 2005), trained by test/atr_train on
// views of towns OTHER than the one it is shown (seeds 1-24 by default; the
// films and the check use 101), labelled exactly from the world itself --
// every car is a connected set of car-material voxels, and its box in a view
// is the box of the pixels whose ray hits it first. Run time and training both
// need only OpenCV's objdetect (HOGDescriptor); the SVM solver is the trainer's
// own (dual coordinate descent).
//
// Not a YOLO: one class (vehicle), one window shape, sliding windows. What it
// scores on unseen seed 101 is measured by test/atr_check and written in
// docs/dock.md -- it is not assumed.
// ---------------------------------------------------------------------------

#include <map>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "depth_camera.hpp"
#include "voxel_world.hpp"

namespace katr {

// The forward RGB camera the detector is for: the D435i's colour imager,
// 69 deg horizontal, rendered at this size.
constexpr int   kCamW = 640, kCamH = 360;
constexpr float kCamHfov = 69.f;

// The HOG window: 72 x 40 (a car seen from 3-4 m up is ~1.8:1).
constexpr int kWinW = 72, kWinH = 40;

// EVERY VEHICLE IN A WORLD: connected components (26-neighbour) of car-paint
// and tyre voxels. id 0 = not a vehicle.
class VehicleIndex {
public:
    void build(const sim::VoxelWorld& w);
    int  idAt(int x, int y, int z) const;
    int  count() const { return n_; }
    // Each vehicle's centre (world metres), index id-1.
    const std::vector<cv::Point3f>& centres() const { return centres_; }

private:
    std::vector<cv::Point3f> centres_;
    std::map<long long, int> id_;     // cell key -> vehicle id
    int n_ = 0;
    int nx_ = 0, ny_ = 0;
};

// The TRUE vehicles in a forward view (renderFootage's projection: pinhole,
// `hfovDeg`, centred): one box per vehicle, from the pixels whose ray meets it
// first, cast on a grid of `step` px. A vehicle with fewer than `minPx` such
// pixels (full-resolution area) is not counted.
struct TruthBox { cv::Rect box; int id = 0; int px = 0; };
std::vector<TruthBox> truthVehicles(const sim::VoxelWorld& w, const VehicleIndex& vi, const sim::CamPose& cam,
                                    int W, int H, float hfovDeg, int step = 2, int minPx = 300);

struct Detection { cv::Rect box; float score = 0.f; };

class VehicleAtr {
public:
    // The model: an OpenCV HOGDescriptor saved with its SVM detector (YAML).
    // load() from the built-in copy (the bytes compiled into kestrel) or a file.
    bool loadBuiltin(std::string& note);
    // THE AERIAL MODEL: trained on a gimbal camera's view from 17-23 m up,
    // 12-28 m off (atr_train --height 17-23 --dist 12-28), for a mission
    // flown above the roofs (`kestrel sitl --gcs-mission`).
    bool loadBuiltinAerial(std::string& note);
    bool loadFile(const std::string& path, std::string& note);
    bool ready() const { return ready_; }
    // Boxes in `bgr` (kCamW x kCamH expected; any size works). `upscale`
    // enlarges first so cars smaller than the window are found.
    std::vector<Detection> detect(const cv::Mat& bgr, float hitThreshold = 0.4f, float upscale = 1.4f) const;

private:
    bool loadBytes(const unsigned char* bytes, size_t size, const char* what, std::string& note);
    bool ready_ = false;
    void* hog_ = nullptr;   // cv::HOGDescriptor (objdetect), kept out of the header
public:
    ~VehicleAtr();
};

// The model's bytes as compiled in (embedded_atr.cpp); size 0 when none.
const unsigned char* atrModelBytes();
size_t               atrModelSize();
const unsigned char* atrAerialModelBytes();
size_t               atrAerialModelSize();

double iou(const cv::Rect& a, const cv::Rect& b);

}  // namespace katr
