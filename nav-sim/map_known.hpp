#pragma once
// ---------------------------------------------------------------------------
// WHAT IS ALREADY MAPPED, and how the detector does against it.
//
// A map folder can carry the roads and buildings someone has already drawn:
// OpenStreetMap's (fetch_map.py asks the Overpass API for every highway and
// building in the area -- in Finland nearly every building is there, imported
// from the land survey) or, for a synthetic folder, the rendered world's own
// truth. DIR/known/known.txt, one feature per line.
//
// Three uses:
//   - the ground station draws them (the GPS map's MAPPED layer): the roads
//     and houses that are KNOWN to be there, whatever the imagery shows;
//   - the detector is SCORED against them on that folder's real imagery
//     (`kestrel gcs --score-map DIR`): buildings one to one, roads by area,
//     each within a tolerance that covers the imagery and the map not quite
//     lining up;
//   - the classic rules are TUNED to that folder (`kestrel gcs --tune-map
//     DIR`): a search over their cut-offs on half the area's squares, the
//     result reported on the OTHER half, and kept in DIR/classic.txt only if
//     it beats the defaults there. Every detection in that folder then uses it.
//
// A MAPPED ROAD IS NOT A DETECTED ROAD. The map is somebody's drawing, of some
// date; it is drawn in its own colour and named as the map in the legend, and
// it is the answer key here only because nothing better is to hand. Where the
// map is incomplete, a correct detection scores as a false one -- the numbers
// are a lower bound on precision, and say so.
// ---------------------------------------------------------------------------

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "kestrel_map.hpp"
#include "map_detect.hpp"

namespace kknown {

struct Road {
    std::string type;                 // OSM highway=, or "street" (synthetic)
    double widthM = 5;                // carriageway, guessed from the type
    int paved = 1;                    // 1 paved, 0 not (gravel, dirt), -1 the map does not say
    bool carriageway = true;          // false: a footway, path, cycleway, steps
    std::vector<cv::Point2d> line;    // (lat, lon)
};
// What OSM says of a building beyond its outline (0 / false: it does not say).
struct BuildingInfo { int levels = 0; double heightM = 0; bool flatRoof = false; };
// A land-use area: forest, water, field, meadow, garden, bare, or open (an
// inner ring: an island, a clearing). Later areas are drawn over earlier ones.
struct Area { std::string kind; std::vector<cv::Point2d> ring; };
struct Known {
    std::string source, date;
    std::vector<std::vector<cv::Point2d>> buildings;   // (lat, lon) rings
    std::vector<BuildingInfo> buildingInfo;            // one per building
    std::vector<Area> areas;
    std::vector<Road> roads;                           // centre lines with a width
    std::vector<std::vector<cv::Point2d>> roadAreas;   // or surfaces (synthetic truth)
    bool empty() const { return buildings.empty() && roads.empty() && roadAreas.empty(); }
};

std::string path(const std::string& mapDir);           // DIR/known/known.txt
// False when the folder has none (`why` says so) or the file is damaged.
bool load(const std::string& mapDir, Known& k, std::string& why);
bool save(const std::string& mapDir, const Known& k, std::string& why);

// The GPS map's MAPPED layer: roads as their width, buildings outlined.
void draw(cv::Mat& out, const kmap::View& v, const Known& k, std::vector<std::string>& legend);

// ------------------------------------------------------------- scoring
struct Score {
    int squares = 0;
    // Buildings, one to one: a detection whose centre is on (or within
    // `tolM` of) a mapped building is a hit; a mapped building counts once.
    int bFound = 0, bHit = 0, bMapped = 0, bMatched = 0;
    // Roads by area, on the imagery's pixels: recall is the mapped surface
    // within `tolM` of a detected road; precision the detected road within
    // `tolM` of the mapped surface.
    double rMappedPx = 0, rMappedHit = 0, rFoundPx = 0, rFoundHit = 0;
    double bP() const { return bFound ? double(bHit) / bFound : 0; }
    double bR() const { return bMapped ? double(bMatched) / bMapped : 0; }
    double rP() const { return rFoundPx > 0 ? rFoundHit / rFoundPx : 0; }
    double rR() const { return rMappedPx > 0 ? rMappedHit / rMappedPx : 0; }
    static double f1(double p, double r) { return p + r > 0 ? 2 * p * r / (p + r) : 0; }
    double bF() const { return f1(bP(), bR()); }
    double rF() const { return f1(rP(), rR()); }
    void add(const Score& o);
    std::string line() const;
};

// One square of the plan, read once and kept: the imagery and the mapped
// features rasterised on its pixels.
struct Square {
    cv::Mat bgr, valid;
    cv::Rect core;
    double mpp = 0;
    cv::Mat roadMapped;               // 255 on the mapped road surface
    cv::Mat bldId;                    // CV_32S: mapped building id + 1, 0 none
    std::vector<int> bldInCore;       // ids whose centre lies in the core, on imagery
    int parity = 0;                   // 0 / 1: the half it belongs to (a checkerboard)
};

// The squares of the whole folder (as `--box all` would cut it) that have
// imagery and something mapped in them. `maxSquares` caps it, evenly spread.
bool readSquares(const std::string& mapDir, const Known& k, int maxSquares, std::vector<Square>& out,
                 std::string& why, std::string* note = nullptr);

// The classic rules, with `p`, over `sq` (only those of `parity`, or all when
// -1), scored against the map. `tolM`: how far off still counts.
Score scoreClassic(const std::vector<Square>& sq, const kdet::ClassicParams& p, int parity, double tolM = 3.0);

// THE TUNE. A coordinate search over the cut-offs that matter on real
// imagery (asphalt's brightness and colour, how far roads are closed over
// shadows, the shadow line, the roof rules), roads first and then buildings,
// each step kept only if it raises the F-score on the TUNING half. `log`
// gets a line per step. The held-out half is never looked at here.
kdet::ClassicParams tune(const std::vector<Square>& sq, const kdet::ClassicParams& start,
                         void (*log)(const std::string&) = nullptr);

}  // namespace kknown
