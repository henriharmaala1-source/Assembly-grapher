#pragma once
// ---------------------------------------------------------------------------
// OBJECTS FROM THE SATELLITE VIEW -- the ground station's detection engine.
//
// The operator draws a box on the GPS map. The box is cut into SQUARES of the
// sharpest imagery the map folder has there (512 px, overlapping by 64), each
// square is stitched from the folder's tiles and handed to a detector, and
// what it finds -- buildings, cars, roads, trees, water -- is placed back on
// the map in latitude and longitude and SAVED beside the imagery, as GeoJSON
// any GIS opens (DIR/objects/objects.geojson). The map's OBJECTS layer draws
// whatever has been saved there.
//
// TWO DETECTORS, ONE INTERFACE:
//   classic  BUILT IN, no model, no download: colour, texture and shape rules
//            (vegetation index, grey paving that is long and narrow, compact
//            rectangular roofs with a shadow beside them, car-sized blobs on
//            paving). Measured on a rendered town with a known answer
//            (test/map_detect_check.cpp, nav-sim/docs/map_detect.md); real
//            imagery is harder than that, and the numbers there say how much
//            to trust it.
//   FILE     any ONNX aerial detector in the Ultralytics layouts: YOLOv8/11
//            boxes [1, 4+C, N] or oriented boxes [1, 4+C+1, N] (DOTA-style,
//            angle last). Labels from a text file, one per line. Mind the
//            licence of what you load: Ultralytics' models are AGPL-3.0.
//
// UNKNOWN IS NOT FREE, here too. A square with no imagery under it is not a
// square with nothing in it: it is recorded as NOT LOOKED AT, drawn hatched,
// and saved as such -- never as an empty result.
//
// Squares are read from the map folder through this engine's OWN MapStore
// (its tile cache is not shared with the window's), on a worker thread; the
// window draws a snapshot of the progress every frame.
// ---------------------------------------------------------------------------

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "kestrel_map.hpp"

namespace kdet {

// One detected object, placed on the earth.
struct Object {
    std::string cls;                 // building, car, road, tree, water -- or a model's own label
    float score = 0.f;               // 0..1. The classic detector's is a rule confidence, not a probability
    std::vector<cv::Point2d> ring;   // (lat, lon), closed implicitly
    double areaM2 = 0, lengthM = 0;  // lengthM for long things (roads)
    std::string detector, layer, date, run;
    int zoom = 0;
};

// One scanned box, and the parts of it nobody could look at.
struct Scan {
    std::string run, detector, layer, date;
    int zoom = 0;
    double mpp = 0;
    double lat0 = 0, lon0 = 0, lat1 = 0, lon1 = 0;   // south-west, north-east
    int squares = 0;
    std::vector<std::vector<cv::Point2d>> noImagery;  // (lat, lon) rings
};

// ------------------------------------------------------------- detectors
// What a detector returns, in the square's own pixels. A REGION (road, tree,
// water) is already clipped to `core` by the detector; an OBJECT (a building,
// a car) is returned whole and kept by whichever square's core its centre
// falls in -- so an object in the overlap is counted once.
struct PixelObject {
    std::string cls;
    float score = 0.f;
    std::vector<cv::Point2f> poly;
    bool region = false;
};

class Detector {
public:
    virtual ~Detector() = default;
    virtual std::string name() const = 0;
    // `bgr` a square of imagery, `valid` 255 where there is imagery, `mpp`
    // metres per pixel, `core` the part of the square this square answers for.
    virtual std::vector<PixelObject> detect(const cv::Mat& bgr, const cv::Mat& valid, double mpp,
                                            const cv::Rect& core) = 0;
    // The finest imagery the detector can use; coarser is reported, not refused.
    virtual double wantMpp() const { return 0.5; }
};

// "classic", or a path to an .onnx file (with `labels`, a text file, one
// class per line; optional). Null and `why` when it cannot be made.
std::unique_ptr<Detector> makeDetector(const std::string& spec, const std::string& labels, std::string& why);
// The same, for a map folder: "classic" there uses DIR/classic.txt if the
// folder has one (and says so in its name: "classic (tuned for this folder)").
std::unique_ptr<Detector> makeDetectorFor(const std::string& mapDir, const std::string& spec,
                                          const std::string& labels, std::string& why);

// THE BUILT-IN RULES' CUT-OFFS. The defaults are what was measured on the
// rendered town (test/map_detect_check.cpp). Real imagery is lit and coloured
// differently -- a real road is a lighter grey than the renderer's asphalt, a
// real roof can be darker than its shadow rule -- so a map folder may carry
// its own, TUNED on that folder against OpenStreetMap (`kestrel gcs
// --tune-map DIR`, map_known.hpp): DIR/classic.txt, key=value per line.
struct ClassicParams {
    float vegExg = 0.07f;            // excess green above this is vegetation
    float treeTex = 0.05f, treeLum = 0.30f;     // a canopy: rougher and darker than these
    float roadSatMax = 30.f;         // paving: HSV saturation below this (0-255)
    float roadLumMin = 0.10f, roadLumMax = 0.42f;   // ... and brightness between these
    float roadCloseM = 2.0f;         // closed over cars, markings and tree shadows (m)
    float roadWidthMin = 2.5f, roadWidthMax = 30.f, roadAspect = 3.f;
    float shadowLum = 0.16f;         // darker than this is shadow
    int   bldK = 7;                  // colour clusters the roofs are found among
    float bldRectMin = 0.72f;        // how rectangular a roof must be (area / its box)
    float bldScoreMin = 0.35f;
    float bldShadowMax = 0.5f;       // a region more than this much shadow is not a roof
    // DIR/classic.txt: false (and defaults) when there is none or it is damaged.
    bool load(const std::string& path, std::string* why = nullptr);
    bool save(const std::string& path, const std::string& comment) const;
    std::string summary() const;     // one line, the values that differ from the defaults
};

// The built-in one's rules, exposed for the test.
std::vector<PixelObject> classicDetect(const cv::Mat& bgr, const cv::Mat& valid, double mpp, const cv::Rect& core,
                                       const ClassicParams& prm = ClassicParams());

// A colour per class, BGR; and the class a model's label is drawn as.
cv::Scalar classColour(const std::string& cls);
std::string canonicalClass(const std::string& label);

// ------------------------------------------------------------- the plan
struct Plan {
    bool ok = false;
    std::string why;                 // when not ok; a note when ok
    int layer = -1, zoom = 0;
    double mpp = 0;
    int squarePx = 512, overlapPx = 64;
    double lat0 = 0, lon0 = 0, lat1 = 0, lon1 = 0;
    std::vector<cv::Rect2d> squares; // world pixels at `zoom`
    std::vector<cv::Rect2d> cores;   // the part each one answers for
};
// The squares for a box: the sharpest imagery layer present at its centre, at
// that layer's finest zoom -- coarsened only if the box would need more than
// `maxSquares` of them (and the plan says so).
Plan planScan(const kmap::MapStore& m, double latA, double lonA, double latB, double lonB, int zoomOverride = -1,
              int maxSquares = 600);

// One square of imagery from the folder: BGR, and 255 where a tile had data.
void stitch(const kmap::MapStore& m, int layer, int zoom, const cv::Rect2d& square, cv::Mat& bgr, cv::Mat& valid);

// ------------------------------------------------------------- the store
// DIR/objects/objects.geojson. One feature per line: objects, scanned boxes,
// and the parts of them that had no imagery. A new scan REPLACES what the same
// detector found earlier inside its box; other detectors' objects stay.
class ObjectStore {
public:
    bool load(const std::string& mapDir);           // false only on a damaged file; a missing one is empty
    bool save(std::string& why) const;
    void add(const Scan& s, const std::vector<Object>& objs);
    const std::vector<Object>& objects() const { return objects_; }
    const std::vector<Scan>& scans() const { return scans_; }
    std::string path() const;
    const std::string& mapDir() const { return dir_; }
private:
    std::string dir_;
    std::vector<Object> objects_;
    std::vector<Scan> scans_;
};

// ------------------------------------------------------------- the job
class ScanJob {
public:
    enum Square { PENDING, RUNNING, DONE, NO_IMAGERY };
    struct Progress {
        Plan plan;
        std::vector<Square> state;
        std::vector<Object> found;   // so far
        int done = 0;
        bool running = false, finished = false, cancelled = false, saved = false;
        std::string status, savedTo, error;
        double seconds = 0;
    };
    ~ScanJob();
    // Plans, then runs on a worker thread. False (and `why`) if it cannot start.
    bool start(const std::string& mapDir, double latA, double lonA, double latB, double lonB,
               const std::string& detector, const std::string& labels, int zoomOverride, std::string& why);
    // The least time each square is shown being read, so a window can be
    // watched (0 = as fast as it goes). Before start().
    void setPace(double minSquareSec) { pace_ = minSquareSec; }
    void cancel();
    void wait();
    bool active() const { return running_.load(); }
    Progress progress() const;
private:
    void run();
    std::unique_ptr<Detector> det_;
    kmap::MapStore store_;
    std::string dir_;
    std::thread th_;
    std::atomic<bool> running_{false}, cancel_{false};
    double pace_ = 0;
    mutable std::mutex mu_;
    Progress p_;
};

// ------------------------------------------------------------- drawing
// On the GPS view: what the store holds (OBJECTS layer) ...
void drawObjects(cv::Mat& out, const kmap::View& v, const ObjectStore& s, std::vector<std::string>& legend);
// ... a box being drawn, with the squares it would be cut into ...
void drawBox(cv::Mat& out, const kmap::View& v, const Plan& plan, double latA, double lonA, double latB,
             double lonB, std::vector<std::string>& legend);
// ... and a scan under way: squares done, the one being read FLASHING, those
// with no imagery hatched, and what has been found so far.
void drawScan(cv::Mat& out, const kmap::View& v, const ScanJob::Progress& p, double tSeconds,
              std::vector<std::string>& legend);

// Screen <-> earth on a GPS view of size `sz`.
cv::Point2f toScreen(const kmap::View& v, cv::Size sz, double lat, double lon);
void toEarth(const kmap::View& v, cv::Size sz, cv::Point2f p, double& lat, double& lon);

}  // namespace kdet
