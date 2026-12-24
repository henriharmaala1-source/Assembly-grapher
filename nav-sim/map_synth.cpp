// A synthetic map folder from a simulated world: see map_synth.hpp.
#include "map_synth.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "footage.hpp"
#include "kestrel_map.hpp"
#include "map_known.hpp"
#include "voxel_world.hpp"

namespace kmapsynth {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMPerDeg = 111319.49;   // the Web Mercator sphere's metres per degree
}  // namespace

bool buildWorld(const std::string& name, unsigned seed, sim::VoxelWorld& w, double* spawnX, double* spawnY,
                double* groundZ) {
    sim::WorldSpawn sp;
    if (name == "town") { sim::TownParams p; p.seed = seed; sim::genTown(w, p, &sp); }
    else if (name == "woodland") { sim::WoodlandParams p; p.seed = seed; sim::genWoodland(w, p, &sp); }
    else if (name == "region") { sim::RegionParams p; p.seed = seed; sim::genRegion(w, p, &sp); }
    else return false;
    if (spawnX) *spawnX = sp.sx;
    if (spawnY) *spawnY = sp.sy;
    if (groundZ) *groundZ = sp.sGround;
    return true;
}

bool writeFlightMap(const std::string& name, unsigned seed, bool dock, const std::string& dir, Placed& at,
                    std::string& why) {
    // The region is the one this process already built for the flight (or
    // builds it once, for both); the small worlds are built here.
    std::shared_ptr<sim::VoxelWorld> shared;
    sim::VoxelWorld local;
    double sx = 0, sy = 0, gz = 0;
    if (name == "region") {
        sim::WorldSpawn sp;
        sim::RegionParams rp;
        rp.seed = seed;
        shared = sim::regionShared(rp, &sp);
        sx = sp.sx; sy = sp.sy; gz = sp.sGround;
    } else if (!buildWorld(name, seed, local, &sx, &sy, &gz)) {
        why = "no world called '" + name + "'";
        return false;
    }
    sim::VoxelWorld& w = shared ? *shared : local;
    if (dock) sim::carveDock(w, float(sx), float(sy), float(gz));   // the same box the flight carves
    at.cxM = sx; at.cyM = sy;              // placed at at.lat / at.lon: SITL's home
    const std::string label = "gen" + std::string(name == "town" ? "Town" : name == "region" ? "Region" : "Woodland") +
                              " seed " + std::to_string(seed) + (dock ? ", with the dock" : "") + " (kestrel sitl's world)";
    // PAINTED ONCE: minutes of one core. The same world, generator and place in
    // the same folder is the same picture; painted.txt says so, written last.
    char stamp[400];
    std::snprintf(stamp, sizeof stamp, "%s | %s | %.7f %.7f", label.c_str(), sim::worldGenStamp(), at.lat, at.lon);
    const std::string mark = dir + "/painted.txt";
    {
        std::ifstream f(mark);
        std::string have;
        if (f && std::getline(f, have) && have == stamp) {
            std::printf("[map] %s is this world's already: not painted again\n", dir.c_str());
            return true;
        }
    }
    std::error_code ec;
    std::filesystem::remove(mark, ec);
    if (!writeMap(w, at, dir, 15, 20, label, why)) return false;
    std::ofstream(mark) << stamp << '\n';
    return true;
}

void toLatLon(const Placed& at, double xM, double yM, double& lat, double& lon) {
    lat = at.lat + (yM - at.cyM) / kMPerDeg;
    lon = at.lon + (xM - at.cxM) / (kMPerDeg * std::cos(at.lat * kPi / 180.0));
}

void toWorld(const Placed& at, double lat, double lon, double& xM, double& yM) {
    yM = at.cyM + (lat - at.lat) * kMPerDeg;
    xM = at.cxM + (lon - at.lon) * kMPerDeg * std::cos(at.lat * kPi / 180.0);
}

bool writeMap(const sim::VoxelWorld& w, const Placed& at, const std::string& dir, int zmin, int zmax,
              const std::string& label, std::string& why) {
    std::error_code ec;
    std::filesystem::create_directories(dir + "/hires", ec);
    if (ec) { why = "cannot create " + dir + ": " + ec.message(); return false; }
    const double x0 = w.ox(), y0 = w.oy(), x1 = w.ox() + w.nx() * w.cell(), y1 = w.oy() + w.ny() * w.cell();
    double latS, lonW, latN, lonE;
    toLatLon(at, x0, y0, latS, lonW);
    toLatLon(at, x1, y1, latN, lonE);
    int tiles = 0;
    for (int z = zmin; z <= zmax; ++z) {
        const cv::Point2d a = kmap::lonLatToWorld(latN, lonW, z), b = kmap::lonLatToWorld(latS, lonE, z);
        for (int ty = int(std::floor(a.y / 256)); ty <= int(std::floor(b.y / 256)); ++ty)
            for (int tx = int(std::floor(a.x / 256)); tx <= int(std::floor(b.x / 256)); ++tx) {
                double la, lo, wx, wy;
                kmap::worldToLatLon({tx * 256.0, ty * 256.0}, z, la, lo);
                toWorld(at, la, lo, wx, wy);
                const double mpp = kmap::metresPerPixel(la, z);
                const cv::Mat rgb = sim::renderOrtho(w, float(wx), float(wy), 256, 256, float(mpp));
                cv::Mat bgra(256, 256, CV_8UC4);
                int any = 0;
                for (int v = 0; v < 256; ++v)
                    for (int u = 0; u < 256; ++u) {
                        double pla, plo, px, py;
                        kmap::worldToLatLon({tx * 256.0 + u + 0.5, ty * 256.0 + v + 0.5}, z, pla, plo);
                        toWorld(at, pla, plo, px, py);
                        const bool in = px >= x0 && px < x1 && py >= y0 && py < y1;
                        const cv::Vec3b c = rgb.at<cv::Vec3b>(v, u);
                        bgra.at<cv::Vec4b>(v, u) = cv::Vec4b(c[0], c[1], c[2], in ? 255 : 0);
                        any += in;
                    }
                if (!any) continue;
                const std::string d = dir + "/hires/" + std::to_string(z) + "/" + std::to_string(tx);
                std::filesystem::create_directories(d, ec);
                if (!cv::imwrite(d + "/" + std::to_string(ty) + ".png", bgra)) {
                    why = "cannot write a tile under " + d;
                    return false;
                }
                ++tiles;
            }
    }
    std::ofstream f(dir + "/map.txt");
    if (!f) { why = "cannot write " + dir + "/map.txt"; return false; }
    const double rKm = 0.5 * std::hypot(x1 - x0, y1 - y0) / 1000.0;
    char b[512];
    f << "kestrel-map\t1\n";
    std::snprintf(b, sizeof b, "area\tlat=%.7f\tlon=%.7f\tradius_km=%.3f\tfetched=synthetic\n", at.lat, at.lon, rKm);
    f << b;
    std::snprintf(b, sizeof b,
                  "layer\tname=hires\tkind=imagery\tdir=hires\text=png\tzmin=%d\tzmax=%d\tdate=synthetic\t"
                  "source=%s\tquality=rendered\n",
                  zmin, zmax, label.c_str());
    f << b;
    f << "note\ttext=SYNTHETIC: " << label << ", rendered from straight above -- not a place on earth\n";
    if (!f) { why = "write failed: " + dir + "/map.txt"; return false; }
    if (!tiles) { why = "no tiles written"; return false; }
    return writeTruth(w, at, dir, why);
}

// THE ANSWER KEY, in the form a fetch's OpenStreetMap layer takes
// (map_known.hpp): every roof as a building outline, the carriageway as
// road surfaces. So `--score-map` / `--tune-map` run on a synthetic folder
// exactly as on a fetched one -- with a map that is complete and exact.
bool writeTruth(const sim::VoxelWorld& w, const Placed& at, const std::string& dir, std::string& why) {
    const double mpp = 0.2;
    const int W = int(w.nx() * w.cell() / mpp), H = int(w.ny() * w.cell() / mpp);
    const float west = float(w.ox()), north = float(w.oy() + w.ny() * w.cell());
    cv::Mat mat;
    sim::renderOrtho(w, west, north, W, H, float(mpp), sim::materialStyle(), &mat);
    cv::Mat roof(mat.size(), CV_8U), road(mat.size(), CV_8U);
    for (int y = 0; y < mat.rows; ++y)
        for (int x = 0; x < mat.cols; ++x) {
            const uint8_t m = mat.at<uint8_t>(y, x);
            roof.at<uint8_t>(y, x) = (m == sim::M_ROOF || m == sim::M_ROOF2) ? 255 : 0;
            road.at<uint8_t>(y, x) = (m == sim::M_ASPHALT || m == sim::M_PAINT) ? 255 : 0;
        }
    auto ll = [&](const cv::Point& p) {
        double la, lo;
        toLatLon(at, west + (p.x + 0.5) * mpp, north - (p.y + 0.5) * mpp, la, lo);
        return cv::Point2d(la, lo);
    };
    kknown::Known k;
    k.source = "SYNTHETIC truth: the rendered world";
    k.date = "synthetic";
    std::vector<std::vector<cv::Point>> cs;
    cv::findContours(roof, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& c : cs) {
        if (cv::contourArea(c) * mpp * mpp < 15.0) continue;
        std::vector<cv::Point> a;
        cv::approxPolyDP(c, a, 0.3 / mpp, true);
        std::vector<cv::Point2d> ring;
        for (const auto& p : a) ring.push_back(ll(p));
        k.buildings.push_back(std::move(ring));
    }
    // The street network encloses its blocks; an outline of all of it would
    // fill them in. Cut into 16 m cells, no piece can go round a block.
    const int cell = int(16.0 / mpp);
    for (int y0 = 0; y0 < road.rows; y0 += cell)
        for (int x0 = 0; x0 < road.cols; x0 += cell) {
            const cv::Rect r = cv::Rect(x0, y0, cell, cell) & cv::Rect(0, 0, road.cols, road.rows);
            cv::Mat piece = road(r).clone();
            std::vector<std::vector<cv::Point>> pc;
            cv::findContours(piece, pc, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
            for (const auto& c : pc) {
                if (cv::contourArea(c) * mpp * mpp < 2.0) continue;
                std::vector<cv::Point2d> ring;
                for (const auto& p : c) ring.push_back(ll(p + r.tl()));
                k.roadAreas.push_back(std::move(ring));
            }
        }
    return kknown::save(dir, k, why);
}

}  // namespace kmapsynth
