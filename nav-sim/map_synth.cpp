// A synthetic map folder from a simulated world: see map_synth.hpp.
#include "map_synth.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include <opencv2/imgcodecs.hpp>

#include "footage.hpp"
#include "kestrel_map.hpp"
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
    else return false;
    if (spawnX) *spawnX = sp.sx;
    if (spawnY) *spawnY = sp.sy;
    if (groundZ) *groundZ = sp.sGround;
    return true;
}

bool writeFlightMap(const std::string& name, unsigned seed, bool dock, const std::string& dir, Placed& at,
                    std::string& why) {
    sim::VoxelWorld w;
    double sx = 0, sy = 0, gz = 0;
    if (!buildWorld(name, seed, w, &sx, &sy, &gz)) { why = "no world called '" + name + "'"; return false; }
    if (dock) sim::carveDock(w, float(sx), float(sy), float(gz));
    at = Placed();
    at.cxM = sx; at.cyM = sy;
    const std::string label = "gen" + std::string(name == "town" ? "Town" : "Woodland") + " seed " +
                              std::to_string(seed) + (dock ? ", with the dock" : "") + " (kestrel sitl's world)";
    return writeMap(w, at, dir, 15, 20, label, why);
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
    return true;
}

}  // namespace kmapsynth
