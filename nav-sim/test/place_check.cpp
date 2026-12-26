// place_check -- `kestrel sitl --place DIR`'s world (kplace::load + sim::genPlace)
// built from a map folder made here, whose truth is known:
//
//   terrain   terrarium tiles of a plane rising 3 m per 100 m eastward
//   imagery   dark, textured green (forest) west of x = 180 m; smooth meadow
//             green elsewhere; a dark smooth patch (water the imagery sees)
//   OSM       three buildings (one with building:levels=2, one flat-roofed),
//             an asphalt road east-west, a lake (area kind=water), a field
//
// Checked: the ground follows the terrain; each building stands on its
// footprint and is as tall as it should be; the lake is water at a level; the
// road is asphalt; the forest is where the imagery says, and not on the
// meadow; the dock is on open, dry, level ground. Exit 0 pass, 1 fail.
//
//   place_check [--shot FILE.png]    (a view from above of the world)
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "footage.hpp"
#include "kestrel_map.hpp"
#include "map_synth.hpp"
#include "place_world.hpp"
#include "voxel_world.hpp"

namespace fs = std::filesystem;
namespace {
int fails = 0;
void check(bool ok, const char* what, double v = 0) {
    std::printf("  %s  %-62s %.2f\n", ok ? "ok  " : "FAIL", what, v);
    if (!ok) ++fails;
}
const double LAT = 61.6330, LON = 23.8350;
const double R_KM = 0.30;
// The folder's local frame: the area centre at (S/2, S/2) -- the same as kplace's.
kmapsynth::Placed frame(double S) {
    kmapsynth::Placed at;
    at.lat = LAT; at.lon = LON; at.cxM = S / 2; at.cyM = S / 2;
    return at;
}
double groundTruth(double x) { return 100.0 + 0.03 * x; }
bool inLake(double x, double y) { return std::hypot(x - 400, y - 420) < 45; }
bool inImgWater(double x, double y) { return std::hypot(x - 420, y - 120) < 25; }

void writeFolder(const std::string& dir, double S) {
    fs::remove_all(dir);
    fs::create_directories(dir + "/known");
    const kmapsynth::Placed at = frame(S);
    double latS, lonW, latN, lonE;
    kmapsynth::toLatLon(at, -60, -60, latS, lonW);
    kmapsynth::toLatLon(at, S + 60, S + 60, latN, lonE);
    auto tiles = [&](const std::string& sub, int z, auto paint) {
        const cv::Point2d a = kmap::lonLatToWorld(latN, lonW, z), b = kmap::lonLatToWorld(latS, lonE, z);
        for (int ty = int(a.y / 256); ty <= int(b.y / 256); ++ty)
            for (int tx = int(a.x / 256); tx <= int(b.x / 256); ++tx) {
                cv::Mat t(256, 256, CV_8UC4);
                for (int v = 0; v < 256; ++v)
                    for (int u = 0; u < 256; ++u) {
                        double la, lo, x, y;
                        kmap::worldToLatLon({tx * 256.0 + u + 0.5, ty * 256.0 + v + 0.5}, z, la, lo);
                        kmapsynth::toWorld(at, la, lo, x, y);
                        t.at<cv::Vec4b>(v, u) = paint(x, y, u, v);
                    }
                const std::string d = dir + "/" + sub + "/" + std::to_string(z) + "/" + std::to_string(tx);
                fs::create_directories(d);
                cv::imwrite(d + "/" + std::to_string(ty) + ".png", t);
            }
    };
    tiles("terrain", 14, [&](double x, double, int, int) {
        const double e = groundTruth(x) + 32768.0;
        const int R = int(e / 256), G = int(e) % 256, B = int((e - std::floor(e)) * 256);
        return cv::Vec4b(uchar(B), uchar(G), uchar(R), 255);
    });
    tiles("hires", 17, [&](double x, double y, int u, int v) {
        unsigned h = unsigned(u * 73856093u ^ v * 19349663u);
        h ^= h >> 13; h *= 0x5bd1e995u; h ^= h >> 15;
        const int n = int(h % 81) - 40;        // canopy: crowns and their shadows
        if (inImgWater(x, y)) return cv::Vec4b(48, 40, 30, 255);
        if (x < 180) return cv::Vec4b(uchar(30 + n / 2), uchar(70 + n), uchar(40 + n / 2), 255);   // forest
        return cv::Vec4b(70, 150, 110, 255);                                                         // meadow
    });
    std::ofstream m(dir + "/map.txt");
    m << "kestrel-map\t1\n";
    char b[256];
    std::snprintf(b, sizeof b, "area\tlat=%.7f\tlon=%.7f\tradius_km=%.3f\tfetched=synthetic\n", LAT, LON, R_KM);
    m << b;
    m << "layer\tname=hires\tkind=imagery\tdir=hires\text=png\tzmin=17\tzmax=17\tdate=synthetic\tsource=place_check\n";
    m << "layer\tname=terrain\tkind=elevation\tdir=terrain\text=png\tzmin=14\tzmax=14\tencoding=terrarium\tdate=synthetic\tsource=place_check\n";
    std::ofstream k(dir + "/known/known.txt");
    k << "kestrel-known\t1\nsource\ttext=place_check\tdate=synthetic\n";
    auto ring = [&](std::initializer_list<std::array<double, 2>> pts) {
        std::string s;
        for (const auto& p : pts) {
            double la, lo;
            kmapsynth::toLatLon(at, p[0], p[1], la, lo);
            char q[64];
            std::snprintf(q, sizeof q, "%s%.7f,%.7f", s.empty() ? "" : ";", la, lo);
            s += q;
        }
        return s;
    };
    k << "building\tring=" << ring({{300, 300}, {312, 300}, {312, 309}, {300, 309}}) << "\n";                 // 1 storey guessed
    k << "building\tring=" << ring({{330, 300}, {344, 300}, {344, 310}, {330, 310}}) << "\tlevels=2\n";        // two
    k << "building\tring=" << ring({{360, 296}, {400, 296}, {400, 320}, {360, 320}}) << "\theight=7.5\troof=flat\n";
    k << "road\ttype=residential\twidth=6\tsurface=paved\tcarriageway=1\tline=" << ring({{-20, 270}, {S + 20, 270}}) << "\n";
    std::string lake;
    {
        std::vector<std::array<double, 2>> pts;
        for (int a = 0; a < 36; ++a) pts.push_back({400 + 45 * std::cos(a * 0.17453), 420 + 45 * std::sin(a * 0.17453)});
        for (const auto& p : pts) {
            double la, lo;
            kmapsynth::toLatLon(at, p[0], p[1], la, lo);
            char q[64];
            std::snprintf(q, sizeof q, "%s%.7f,%.7f", lake.empty() ? "" : ";", la, lo);
            lake += q;
        }
    }
    k << "area\tkind=water\tring=" << lake << "\n";
    k << "area\tkind=field\tring=" << ring({{230, 120}, {330, 120}, {330, 200}, {230, 200}}) << "\n";
}

bool isVeg(uint8_t m) {
    return m == sim::M_LEAF || m == sim::M_LEAF2 || m == sim::M_CONIFER || m == sim::M_BARK || m == sim::M_BIRCH;
}
// The top solid cell of a column, its height and material.
bool top(const sim::VoxelWorld& w, float x, float y, float& z, uint8_t& m) {
    int i, j, k;
    w.worldToCell(x, y, 0, i, j, k);
    for (int kk = w.nz() - 1; kk >= 0; --kk)
        if (w.solid(i, j, kk)) {
            float cx, cy;
            w.cellCentre(i, j, kk, cx, cy, z);
            m = w.matAt(i, j, kk);
            return true;
        }
    return false;
}
// The ground: the highest non-vegetation, non-building cell below `under`.
float groundAt(const sim::VoxelWorld& w, float x, float y) {
    int i, j, k;
    w.worldToCell(x, y, 0, i, j, k);
    for (int kk = w.nz() - 1; kk >= 0; --kk) {
        if (!w.solid(i, j, kk)) continue;
        const uint8_t m = w.matAt(i, j, kk);
        if (m == sim::M_GRASS || m == sim::M_DIRT || m == sim::M_GRAVEL || m == sim::M_ASPHALT || m == sim::M_LITTER ||
            m == sim::M_MOSS || m == sim::M_PAINT || m == sim::M_CONCRETE) {
            float cx, cy, z;
            w.cellCentre(i, j, kk, cx, cy, z);
            // a grass tuft is one cell up: look one below too
            if (kk > 0 && !w.solid(i, j, kk - 1)) continue;
            return z;
        }
    }
    return -1;
}
}  // namespace

int main(int argc, char** argv) {
    std::string shot;
    for (int i = 1; i < argc; ++i)
        if (std::string(argv[i]) == "--shot" && i + 1 < argc) shot = argv[++i];
    const std::string dir = (fs::temp_directory_path() / "place_check_map").string();
    // The square kplace makes of a 0.30 km radius: 0.95 * 600 m, on 16 m.
    const double S = std::floor(R_KM * 2000.0 * 0.95 / 16.0) * 16.0;
    writeFolder(dir, S);
    kplace::Built b;
    std::string why;
    if (!kplace::load(dir, 0.f, b, why)) { std::printf("FAIL: %s\n", why.c_str()); return 1; }
    std::printf("%s\n", b.summary.c_str());
    check(std::fabs(b.data.sizeM - S) < 1e-3, "the square is the folder's area", b.data.sizeM);
    check(b.data.buildings.size() == 3 && b.data.roads.size() == 1, "3 buildings and 1 road read", double(b.data.buildings.size()));
    check(b.data.buildings[1].levels == 2 && b.data.buildings[2].flatRoof, "storeys and the flat roof read");
    sim::PlaceGenParams pp;
    pp.verbose = false;
    sim::VoxelWorld w;
    sim::WorldSpawn sp;
    sim::RegionLayout L;
    sim::genPlace(w, b.data, pp, &sp, &L);
    // The world's z is the terrain's, shifted: the shift from one point.
    const float g0 = groundAt(w, 240, 240), g1 = groundAt(w, 470, 240);
    check(std::fabs((g1 - g0) - float(groundTruth(470) - groundTruth(240))) < 0.6f,
          "the ground rises with the terrain (m over 230 m)", g1 - g0);
    // Buildings.
    float z, zg;
    uint8_t m;
    zg = groundAt(w, 296, 304.5f);
    top(w, 306, 304.5f, z, m);
    check(m == sim::M_ROOF || m == sim::M_ROOF2, "the guessed house has a pitched roof");
    check(z - zg > 3.5f && z - zg < 8.f, "... and is one storey with a roof (m)", z - zg);
    float z2;
    top(w, 337, 305, z2, m);
    check(z2 - zg > z - zg + 2.0f, "the 2-storey house is taller (m)", z2 - zg);
    // Its base is the lowest ground under it: its west side.
    const float zgF = groundAt(w, 358, 308);
    top(w, 380, 308, z, m);
    check(m == sim::M_CONCRETE && std::fabs(z - zgF - 7.75f) < 0.7f, "the flat-roofed one is 7.5 m, flat (m)", z - zgF);
    top(w, 380, 290, z, m);
    check(z - zgF < 1.5f, "... and stops at its footprint (m)", z - zgF);
    // Water.
    top(w, 400, 420, z, m);
    check(m == sim::M_WATER, "the OSM lake is water");
    top(w, 420, 120, z, m);
    check(m == sim::M_WATER, "the imagery's dark patch is water");
    // The road.
    top(w, 250, 270, z, m);
    check(m == sim::M_ASPHALT || m == sim::M_PAINT, "the road is asphalt");
    // Forest where the imagery says, none on the meadow away from it.
    int vegW = 0, vegE = 0, nW = 0, nE = 0;
    for (float y = 20; y < 240; y += 3)
        for (float x = 20; x < 160; x += 3) { top(w, x, y, z, m); vegW += isVeg(m); ++nW; }
    for (float y = 330; y < 520; y += 3)
        for (float x = 230; x < 340; x += 3) { top(w, x, y, z, m); vegE += isVeg(m); ++nE; }
    check(vegW > 0.4 * nW, "the imagery's forest is wooded (fraction)", double(vegW) / nW);
    check(vegE < 0.05 * nE, "the meadow is open (fraction)", double(vegE) / nE);
    // The field.
    top(w, 280, 160, z, m);
    check(m == sim::M_DIRT, "the field is ploughed");
    // The dock.
    float lo = 1e9f, hi = -1e9f;
    bool dry = true;
    for (float dy = -8; dy <= 8; dy += 2)
        for (float dx = -8; dx <= 8; dx += 2) {
            top(w, sp.sx + dx, sp.sy + dy, z, m);
            dry = dry && m != sim::M_WATER && !isVeg(m) && m != sim::M_ROOF && m != sim::M_ROOF2;
            lo = std::min(lo, z); hi = std::max(hi, z);
        }
    check(dry && hi - lo < 1.6f, "the dock is on open, dry, level ground (m of relief)", hi - lo);
    check(sp.sx > 30 && sp.sy > 30 && sp.sx < S - 30 && sp.sy < S - 30, "... inside the square");
    if (!shot.empty()) {
        const cv::Mat img = sim::renderOrtho(w, 0.f, float(S), 700, 700, float(S / 700.0));
        cv::imwrite(shot, img);
        std::printf("wrote %s\n", shot.c_str());
    }
    fs::remove_all(dir);
    std::printf("%s\n", fails ? "place_check: FAILED" : "place_check: all passed");
    return fails ? 1 : 0;
}
