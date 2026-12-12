#pragma once
// ---------------------------------------------------------------------------
// The ground station's GPS and 3D maps, from a map folder made by
// nav-sim/python/fetch_map.py (`kestrel gcs --fetch-map DIR ...`).
//
// MANY SOURCES, ONE PICTURE, EVERY PIXEL WITH ITS DATE. The folder holds
// fresh 10 m Sentinel-2, old sharp imagery, perhaps your own drone's
// orthophoto, and elevation. For each tile drawn, the FRESHEST layer that is
// sharp enough for the zoom wins -- so the overview is this month's
// satellite pass and the close-up is the sharp old photo -- and the legend
// names every source on screen with its capture date. Where the fresh pass
// and the old photo disagree, the folder carries outlines of POSSIBLE CHANGE
// and they are drawn: a close-up of a three-year-old photo says where it may
// no longer be true.
//
// UNKNOWN IS NOT FREE, here too. Where no layer has a tile, the map is
// hatched fog, never black ground. The 3D view's terrain is bare earth unless
// a surface model was given, and it says so: a hill you can see is not a
// statement that nothing stands on it.
//
// No network and no GDAL here: tiles are PNG/JPEG on disk, elevation is the
// terrarium PNG encoding. The fetch is the only part that needs the internet,
// and it happens before the flight.
// ---------------------------------------------------------------------------

#include <list>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include <opencv2/core.hpp>

namespace kmap {

struct Layer {
    std::string name, kind, dir, ext = "png", date, source, quality, encoding;
    int zmin = 0, zmax = 0;
};

struct Change {
    double areaM2 = 0;
    std::string label;
    std::vector<cv::Point2d> ring;        // (lat, lon)
};

// Web Mercator "world pixels" at zoom z (256-pixel tiles).
cv::Point2d lonLatToWorld(double lat, double lon, double z);
void worldToLatLon(const cv::Point2d& w, double z, double& lat, double& lon);
double metresPerPixel(double lat, double z);

class MapStore {
public:
    bool open(const std::string& dir, std::string& why);
    bool isOpen() const { return open_; }
    const std::string& dir() const { return dir_; }
    const std::vector<Layer>& layers() const { return layers_; }
    const std::vector<Change>& changes() const { return changes_; }
    const std::vector<std::string>& notes() const { return notes_; }
    double areaLat() const { return lat_; }
    double areaLon() const { return lon_; }
    double radiusKm() const { return radiusKm_; }
    const std::string& fetched() const { return fetched_; }

    // One tile of one layer, from disk; empty if the folder has none there.
    // BGRA always (alpha 0 = no data). Cached.
    cv::Mat tile(int layer, int z, int x, int y) const;
    // The elevation layer to use: a surface model if asked and present,
    // else the bare-earth terrain; -1 if the folder has none.
    int elevationLayer(bool preferSurface) const;
    // Whether any layer is of this kind ("imagery", "streets", "elevation").
    bool hasKind(const std::string& kind) const;
    // Metres above sea level at a point, bilinear; false where no tile.
    bool elevation(int layer, double lat, double lon, double& m) const;

private:
    bool open_ = false;
    std::string dir_, fetched_;
    double lat_ = 0, lon_ = 0, radiusKm_ = 0;
    std::vector<Layer> layers_;
    std::vector<Change> changes_;
    std::vector<std::string> notes_;
    using Key = std::tuple<int, int, int, int>;
    mutable std::map<Key, std::pair<cv::Mat, std::list<Key>::iterator>> cache_;
    mutable std::list<Key> lru_;
};

// What the station knows about the aircraft, in map coordinates.
struct Overlay {
    bool haveVehicle = false, vehicleFresh = false;
    double lat = 0, lon = 0, altMsl = 0, yawRad = 0;
    std::vector<cv::Point3d> track;       // (lat, lon, alt MSL)
    bool haveHome = false;
    double homeLat = 0, homeLon = 0;
    // How far off the drawn position may be, and why: GNSS accuracy, or the
    // drift a GNSS-denied estimate is ASSUMED to have accumulated.
    double uncertaintyM = 0;
    std::string uncertaintyWhy;
};

struct View {
    double lat = 0, lon = 0;              // centre
    double zoom = 15;                     // fractional Web Mercator zoom
    // The 2D map drawn as a STREET MAP (the folder's "streets" layer: roads
    // and names) instead of imagery. A folder without one draws imagery and
    // says so in the legend.
    bool streets = false;
};

// The 2D map into `out` (any size). `legend` gets one line per source drawn,
// with its date, and one for the change outlines if any are in view.
void drawGps(cv::Mat& out, const MapStore& m, const View& v, const Overlay& o,
             std::vector<std::string>& legend);

// The 3D view: the terrain mesh of the area `v` shows, draped with the same
// imagery, the track and the aircraft over it. Software-rendered (painter's
// algorithm, 72x72 quads); vertical exaggeration `vexag`.
void draw3d(cv::Mat& out, const MapStore& m, const View& v, const Overlay& o, double azimuthDeg,
            double elevationDeg, double vexag, std::vector<std::string>& legend);

// A zoom that fits a lat/lon box in a w x h pixel view.
double fitZoom(double latMin, double lonMin, double latMax, double lonMax, int w, int h);

}  // namespace kmap
