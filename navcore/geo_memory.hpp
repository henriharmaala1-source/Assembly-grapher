#pragma once
// ---------------------------------------------------------------------------
// GEO MEMORY -- "where am I?" from a downward camera, answered by what the
// ground looks like: against a satellite map loaded before the flight, and
// against places the aircraft has LEARNED on the fly.
//
// WHAT IT IS FOR. VIO drifts without bound: every odometer does. A fix from
// the ground's appearance is absolute, so it bounds that drift. With GNSS gone,
// that is the difference between "land where you are" and "fly home".
//
// ONE MEMORY, TWO KINDS OF SOURCE. An entry is a descriptor of one patch of
// ground with the world position it was seen at:
//   SATELLITE  computed before the flight from imagery of the area (a map
//              folder; nav-sim's `kestrel geoloc --build`). Covers anywhere in
//              the box, but only as sharp as the imagery (~0.3-0.6 m), and as
//              old: a summer photo of a winter field.
//   FLIGHT     LEARNED in the air, from the aircraft's own frames, whenever its
//              position is trusted (GNSS, or a recent fix). Same camera, same
//              angle, any height, and as fresh as the last flight: the climb
//              out of HOME learns home at every height on the way up, so the
//              way back down can be recognised all the way to the ground.
// The matcher does not care which is which: both answer the same query.
//
// WHY THIS CAN BE SIMPLE. A box that must find itself anywhere in a country
// with no prior needs a learned descriptor, a FAISS index and a 15-degree
// heading sweep. This aircraft knows:
//   HEADING  from the IMU and compass: the frame is turned NORTH-UP before it
//            is described, so the descriptor never has to be rotation-
//            invariant (which is what costs a descriptor its discrimination).
//   HEIGHT   from the rangefinder or barometer: the frame is scaled to the
//            memory's metres-per-pixel, so no scale search either.
//   ROUGHLY WHERE  from VIO: the search is a window, not a country.
// What remains is a 2D translation search, small enough for a Pi 5's CPU.
//
// THE PIPELINE (localise):
//   1. ORTHORECTIFY: the frame, through the camera's attitude and height, onto
//      a north-up raster of the ground at one LEVEL (metres per pixel, a power
//      of two times 1/16 m). Only levels coarser than the frame's own footprint
//      are used: nothing is invented.
//   2. DESCRIBE: a dense grid of cells (16 px, every 8 px), each a 4x4 x 8-bin
//      histogram of gradient orientation, UNSIGNED (mod 180 degrees: snow on a
//      dark field reverses every edge's polarity, not its direction), RootSIFT-
//      normalised so brightness and contrast drop out. Cells with too little
//      texture are not described at all: a flat field matches everything.
//   3. VOTE: each cell's nearest memory entries (in the search window) each
//      vote for where the camera must be. Thousands of similar-looking field
//      patches vote all over the place; the true position collects votes from
//      every cell at once.
//   4. CLUSTER: the votes are accumulated on a grid; the best peak wins, and it
//      must beat the best peak ELSEWHERE by a margin -- two equally good places
//      is no fix, which is what a row of identical fields looks like.
//   5. VERIFY: RANSAC on the peak's correspondences for a 2D rigid motion (a
//      small yaw correction is allowed: compasses are off by degrees); at least
//      12 inliers, and the yaw it implies must be small.
//   6. A fix with an honest sigma, or NONE. A wrong fix is far worse than no
//      fix, so every gate errs towards none.
//
// GeoFusion then holds the offset between the VIO's frame and the world's,
// grows its uncertainty with distance flown, takes GNSS while it is there and
// map fixes when it is not -- each GATED against what it already believes.
//
// UNKNOWN IS NOT FREE, here as everywhere: a raster pixel the frame did not
// cover is masked, a cell that touches one is not described, and a place the
// memory never saw has no entry -- it is not "a featureless place".
// ---------------------------------------------------------------------------

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>

namespace geo {

// ---- levels ----------------------------------------------------------------
constexpr int   kLevels = 7;
constexpr float kLevel0M = 0.0625f;           // 1/16 m; level k is 2^k times that
inline float levelGsd(int k) { return kLevel0M * float(1 << k); }  // 0.0625 .. 4 m
// The finest level not finer than `footM * oversample`; -1 if beyond level 6.
int levelFor(float footM, float oversample = 1.5f);

// ---- the camera, looking down ------------------------------------------------
struct Pinhole {
    int w = 400, h = 300;
    float fx = 238.f, fy = 238.f, cx = 199.5f, cy = 149.5f;
    static Pinhole fromHfov(int w, int h, float hfovDeg);
};

// Where the camera is and which way it looks. World is ENU metres; R maps
// camera axes (x right, y down, z along the optical axis) into ENU.
struct CamPose {
    double e = 0, n = 0;   // horizontal position (the PRIOR when localising)
    float agl = 50.f;      // height above the (flat) ground, metres
    float R[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1};   // straight down, image top = north
    // From roll/pitch/yaw of the AIRFRAME (deg; yaw clockwise from north,
    // ENU convention as everywhere here) with the camera straight down under
    // it, image top towards the nose.
    static CamPose fromAttitude(double e, double n, float agl, float rollDeg, float pitchDeg,
                                float yawDeg);
};

// ---- a north-up raster of the ground ---------------------------------------
struct GroundPatch {
    int level = -1;
    float gsd = 0.f;
    double e0 = 0, n0 = 0;        // world position of pixel (0,0)'s CENTRE (top-left; rows go south)
    cv::Mat img;                  // CV_32F, 0..1
    cv::Mat valid;                // CV_8U, 255 where the frame covered it
    double nadirE = 0, nadirN = 0;  // the camera's ground point, per the pose
    float agl = 0;                  // the projection distance (0: a raster, not a frame)
    bool ok() const { return !img.empty(); }
};

// The frame (CV_8U or CV_32F grey) projected onto a flat plane `pose.agl`
// below the camera, at `level`. Give it what a downward RANGEFINDER reads --
// over a forest, the canopy -- rather than the height above the ground: the
// texture being matched is on the surface the rangefinder sees, and projecting
// a canopy 40 m below as if it were ground 60 m below scales it by half again.
// maxPx caps the raster's side (the far edges of an oblique frame).
GroundPatch orthorectify(const cv::Mat& frame, const Pinhole& cam, const CamPose& pose, int level,
                         int maxPx = 640);

// A raster of a north-up image whose pixel (0,0) centre is at (e0, n0), at
// `level`'s gsd: e.g. a satellite map resampled into world metres.
GroundPatch fromRaster(const cv::Mat& grey, double e0, double n0, int level);

// ---- descriptors -------------------------------------------------------------
constexpr int kDim = 128;
constexpr int kCellPx = 16;
constexpr int kStridePx = 8;

struct Cell {
    double e = 0, n = 0;          // the cell centre's world position (per the pose)
    uint8_t d[kDim];
};

struct DescribeParams {
    // Mean gradient magnitude (image units 0..1 per pixel) below which a cell
    // is not described: too flat to say where it is.
    float minTexture = 0.012f;
};

std::vector<Cell> describe(const GroundPatch& p, const DescribeParams& dp = {});
// Dot product of two RootSIFT descriptors, 0..1.
float similarity(const uint8_t* a, const uint8_t* b);

// ---- the memory --------------------------------------------------------------
enum class Source : uint8_t { SATELLITE = 0, FLIGHT = 1 };

struct Entry {
    float e = 0, n = 0;           // relative to the memory's origin (metres)
    uint8_t d[kDim];
    Source src = Source::SATELLITE;
    uint8_t level = 0;
    uint16_t tag = 0;             // the capture: a satellite layer, or a flight number
    float t = 0;                  // seconds into that capture (flight) / 0
};

struct Place {
    std::string name;
    double e = 0, n = 0;
    float agl = 0;
};

struct LearnParams {
    // An entry already in this bucket from a flight, at least this similar, is
    // the same place in the same condition: refreshed, not duplicated.
    float sameSim = 0.86f;
    int maxPerBucket = 3;         // flight entries per bucket (conditions); oldest goes
};

class Memory {
public:
    // Positions are stored relative to an origin so floats stay exact; the
    // API speaks world metres (doubles).
    void setOrigin(double e, double n) { oe_ = e; on_ = n; }
    double originE() const { return oe_; }
    double originN() const { return on_; }

    // All of a ground raster's cells, as SATELLITE entries (tag: which layer).
    size_t addSatellite(const GroundPatch& p, uint16_t tag, const DescribeParams& dp = {});
    // A frame's cells, as FLIGHT entries at the position the pose says --
    // call only with a TRUSTED pose. Returns entries added (0: all known).
    size_t learn(const GroundPatch& p, uint16_t flight, float t, const LearnParams& lp = {},
                 const DescribeParams& dp = {});

    void markPlace(const std::string& name, double e, double n, float agl);
    const Place* place(const std::string& name) const;
    const std::vector<Place>& places() const { return places_; }

    size_t size() const;
    size_t size(int level, Source s) const;
    bool hasLevel(int level) const { return level >= 0 && level < kLevels && !lv_[level].ents.empty(); }

    // Entries of `level` within `r` metres (a square) of (e, n), world metres.
    void query(int level, double e, double n, double r, std::vector<int>& out) const;
    const Entry& entry(int level, int i) const { return lv_[level].ents[size_t(i)]; }

    bool save(const std::string& path, std::string& why) const;
    bool load(const std::string& path, std::string& why);
    void clear();

private:
    struct Level {
        std::vector<Entry> ents;
        std::unordered_map<int64_t, std::vector<int>> buckets;   // by stride-cell
    };
    int64_t key(int level, float e, float n) const;
    void insert(int level, const Entry& en);
    Level lv_[kLevels];
    std::vector<Place> places_;
    double oe_ = 0, on_ = 0;
};

// ---- localising ----------------------------------------------------------------
struct LocaliseParams {
    // Measured on the bench's satellite-vs-camera probe (a year and a sun
    // apart): 0.80/4 found 4 of 80 frames, 0.75/6 found 12, none wrong;
    // looser added a wrong fix and no recall.
    float minSim = 0.75f;         // a cell's candidates must be at least this similar
    int   topK = 6;               // candidates per cell
    int   minInliers = 12;
    // The best answer over the best OTHER one: a separate vote peak, or the
    // fitted pose slid 6-20 m (a ridge of stripes has no second peak).
    float minPeakRatio = 1.6f;
    float maxYawDeg = 8.f;        // largest yaw correction believed
    // RANSAC inlier radius, in cell strides. Half a stride: at a whole one,
    // trees leaning in the frame (2.5D parallax) joined the inliers and pulled
    // fixes 5-12 m off; at half, wrong fixes went 5 -> 1 of 60 frames.
    float inlierStrides = 0.5f;
    double maxPairs = 6e7;        // cells x window entries a level may cost
    // A level TOO FLAT to describe (fewer textured cells than minInliers):
    // by default the search stops there -- coarser levels have fewer cells.
    // But fewer is not flatter: a soft frame (motion blur, a rolling shutter,
    // grass 15 m down) has more gradient per pixel at a coarser gsd, and the
    // revisit's look from 15 m over the dock's clearing was refused 271 times
    // in 275 at level 1 ("too little texture") with level 2 never tried.
    // This many coarser levels are tried past a flat one.
    int flatLevelsUp = 0;
    int   ransacIters = 300;
    unsigned seed = 1;
    DescribeParams describe;
};

struct Fix {
    bool ok = false;
    double e = 0, n = 0;          // where the camera's ground point is (nadir per the pose's tilt)
    float sigmaM = 0;             // 1-sigma, each axis
    float yawCorrDeg = 0;         // add to the heading used
    int level = -1;
    int cells = 0, candidates = 0, inliers = 0;
    int satInliers = 0, flightInliers = 0;
    float peakRatio = 0;
    std::string why;              // why not, when !ok
};

// Search `mem` for where `frame` was taken, within `radiusM` of the pose's
// (e, n). Tries the finest level the frame supports whose search is cheap
// enough, then coarser ones; refines a coarse fix at a finer level.
Fix localise(const cv::Mat& frame, const Pinhole& cam, const CamPose& pose, double radiusM,
             const Memory& mem, const LocaliseParams& lp = {});
// The same on an already orthorectified patch (one level, no refinement).
Fix localisePatch(const GroundPatch& p, double radiusM, const Memory& mem, const LocaliseParams& lp);

// ---- fusion: the offset between the VIO's frame and the world ---------------
struct FusionParams {
    float driftPerM = 0.03f;      // VIO's horizontal error growth, 1-sigma per metre flown
    float driftFloor = 0.02f;     // and per second, hovering (m/s)
    float gateChi2 = 13.8f;       // 2-dof, 99.9 %
    // After this much uncertainty a fix outside the gate is not rejected
    // outright: two that agree with EACH OTHER re-acquire.
    float reacquireSigma = 25.f;
    float reacquireAgreeM = 6.f;
};

class GeoFusion {
public:
    explicit GeoFusion(const FusionParams& p = {}) : p_(p) {}
    // The VIO moved by (dE, dN) since the last call (its own frame).
    void predict(double vioE, double vioN, double dtS);
    // A GNSS (or any trusted absolute) position of the camera's ground point.
    void absolute(double e, double n, float sigmaM);
    // A map fix; returns false if gated out.
    bool fix(const Fix& f, double vioE, double vioN, std::string* why = nullptr);
    // Best world position for a VIO position, and its 1-sigma.
    void world(double vioE, double vioN, double& e, double& n) const;
    float sigmaM() const;
    bool initialised() const { return init_; }
    int accepted() const { return accepted_; }
    int rejected() const { return rejected_; }

private:
    FusionParams p_;
    bool init_ = false;
    double oE_ = 0, oN_ = 0;      // world = vio + offset
    double P_ = 1e6;              // offset variance (isotropic), m^2
    double lastE_ = 0, lastN_ = 0;
    bool haveLast_ = false;
    bool pendingOk_ = false;
    double pendE_ = 0, pendN_ = 0;   // offset implied by an out-of-gate fix
    int accepted_ = 0, rejected_ = 0;
};

}  // namespace geo
