// The ground station's GPS and 3D maps (kestrel_map.*), on a SYNTHETIC map
// folder: every layer a solid colour, so which source painted a pixel can be
// read straight off it.
//
//   - the FRESHEST layer that is sharp enough for the zoom paints it: fresh
//     Sentinel-2 for the overview, the older sharp layer close up, and a
//     newer AND sharper orthophoto over both where it exists;
//   - where no layer has a tile: hatched fog, never a colour that reads as
//     ground;
//   - elevation decodes from the terrarium encoding to the metre;
//   - change outlines are drawn, and the legend names every source shown
//     with its date;
//   - the 3D view draws terrain and says it is bare earth.
//
// Leaves the folder behind as gcs_map_fixture/ for the kestrel_gcs_map ctest.
#include "kestrel_map.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include <opencv2/imgcodecs.hpp>

namespace fs = std::filesystem;
static const double kPi = 3.14159265358979323846;
using namespace kmap;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

// SITL's CMAC, so the replay fixture's flight lands on it.
static const double LAT = -35.3632621, LON = 149.1652374;

// Every tile of a layer over a square around the centre, one solid colour.
static void solidLayer(const std::string& dir, int z0, int z1, const cv::Scalar& bgr, double halfKm,
                       const char* ext) {
    for (int z = z0; z <= z1; ++z) {
        const double dla = halfKm / 111.32, dlo = halfKm / (111.32 * std::cos(LAT * kPi / 180));
        const cv::Point2d a = lonLatToWorld(LAT + dla, LON - dlo, z), b = lonLatToWorld(LAT - dla, LON + dlo, z);
        for (int x = int(a.x / 256); x <= int(b.x / 256); ++x)
            for (int y = int(a.y / 256); y <= int(b.y / 256); ++y) {
                const std::string d = dir + "/" + std::to_string(z) + "/" + std::to_string(x);
                fs::create_directories(d);
                cv::Mat t(256, 256, CV_8UC3, bgr);
                cv::imwrite(d + "/" + std::to_string(y) + "." + ext, t);
            }
    }
}

// Elevation as a tilted plane: h = 600 + 0.02 * (metres east of centre).
static double planeH(double lon) {
    return 600.0 + 0.02 * (lon - LON) * 111320.0 * std::cos(LAT * kPi / 180);
}
static void terrainLayer(const std::string& dir, int z) {
    const double dla = 2.0 / 111.32, dlo = 2.0 / (111.32 * std::cos(LAT * kPi / 180));
    const cv::Point2d a = lonLatToWorld(LAT + dla, LON - dlo, z), b = lonLatToWorld(LAT - dla, LON + dlo, z);
    for (int x = int(a.x / 256); x <= int(b.x / 256); ++x)
        for (int y = int(a.y / 256); y <= int(b.y / 256); ++y) {
            cv::Mat t(256, 256, CV_8UC3);
            for (int py = 0; py < 256; ++py)
                for (int px = 0; px < 256; ++px) {
                    double la, lo;
                    worldToLatLon({x * 256.0 + px + 0.5, y * 256.0 + py + 0.5}, z, la, lo);
                    const double v = planeH(lo) + 32768.0;
                    const int R = int(v / 256), G = int(v - R * 256), B = int((v - std::floor(v)) * 256);
                    t.at<cv::Vec3b>(py, px) = cv::Vec3b(uchar(B), uchar(G), uchar(R));   // BGR
                }
            const std::string d = dir + "/" + std::to_string(z) + "/" + std::to_string(x);
            fs::create_directories(d);
            cv::imwrite(d + "/" + std::to_string(y) + ".png", t);
        }
}

static cv::Vec3b centre(const cv::Mat& im) { return im.at<cv::Vec3b>(im.rows / 2 + 30, im.cols / 2 + 30); }
static bool near(const cv::Vec3b& a, const cv::Scalar& b) {
    return std::abs(a[0] - b[0]) < 12 && std::abs(a[1] - b[1]) < 12 && std::abs(a[2] - b[2]) < 12;
}

int main() {
    const std::string root = "gcs_map_fixture";
    fs::remove_all(root);
    const cv::Scalar GREEN(40, 160, 40), RED(40, 40, 200), BLUE(200, 80, 40);
    solidLayer(root + "/sentinel2", 8, 14, GREEN, 3.0, "png");     // fresh, 10 m
    solidLayer(root + "/hires", 15, 17, RED, 1.0, "jpg");          // old, sharp, a smaller area
    terrainLayer(root + "/terrain", 13);
    {
        std::ofstream f(root + "/map.txt");
        f << "kestrel-map\t1\n"
          << "area\tlat=" << LAT << "\tlon=" << LON << "\tradius_km=2\tfetched=2026-12-01T00:00Z\n"
          << "layer\tname=sentinel2\tkind=imagery\tdir=sentinel2\text=png\tzmin=8\tzmax=14\tdate=2026-11-19\tsource=test\n"
          << "layer\tname=hires\tkind=imagery\tdir=hires\text=jpg\tzmin=15\tzmax=17\tdate=2023-04\tsource=test\n"
          << "layer\tname=terrain\tkind=elevation\tdir=terrain\text=png\tzmin=13\tzmax=13\tencoding=terrarium\t"
             "date=mixed\tsource=test\n"
          << "change\tarea_m2=900\tlabel=possible change since 2023-04\tring=" << LAT + 0.0003 << "," << LON - 0.0003
          << ";" << LAT + 0.0003 << "," << LON + 0.0003 << ";" << LAT - 0.0003 << "," << LON + 0.0003 << ";"
          << LAT - 0.0003 << "," << LON - 0.0003 << "\n"
          << "note\ttext=a test map\n";
    }
    MapStore m;
    std::string why;
    CHECK(m.open(root, why));
    CHECK(m.layers().size() == 3 && m.changes().size() == 1 && m.notes().size() == 1);

    Overlay none;
    std::vector<std::string> legend;
    cv::Mat im(400, 600, CV_8UC3);
    View v; v.lat = LAT; v.lon = LON;

    std::printf("layer choice\n");
    v.zoom = 13; drawGps(im, m, v, none, legend);
    CHECK(near(centre(im), GREEN));                      // overview: the fresh pass
    CHECK(!legend.empty() && legend[0].find("2026-11-19") != std::string::npos);
    v.zoom = 15; drawGps(im, m, v, none, legend);
    CHECK(near(centre(im), GREEN));                      // one zoom past its 10 m: still fresh
    v.zoom = 16.3; drawGps(im, m, v, none, legend);
    CHECK(near(centre(im), RED));                        // close up: the sharp old layer
    bool dated = false;
    for (const std::string& l : legend) dated = dated || l.find("2023-04") != std::string::npos;
    CHECK(dated);
    // Close up beyond the sharp layer's 1 km: the fresh layer, enlarged, and said so.
    v.lon = LON + 1.6 / (111.32 * std::cos(LAT * kPi / 180)); v.zoom = 16.3;
    drawGps(im, m, v, none, legend);
    CHECK(near(centre(im), GREEN));
    bool enl = false;
    for (const std::string& l : legend) enl = enl || l.find("enlarged") != std::string::npos;
    CHECK(enl);
    // Outside everything: fog, not a colour.
    v.lon = LON + 0.2; v.zoom = 15;
    drawGps(im, m, v, none, legend);
    CHECK(!near(centre(im), GREEN) && !near(centre(im), RED));
    v.lon = LON;

    std::printf("a newer, sharper orthophoto wins over both\n");
    solidLayer(root + "/ortho", 12, 19, BLUE, 0.3, "png");
    {
        std::ofstream f(root + "/map.txt", std::ios::app);
        f << "layer\tname=ortho\tkind=imagery\tdir=ortho\text=png\tzmin=12\tzmax=19\tdate=2026-11-30\tsource=test\n";
    }
    MapStore m2;
    CHECK(m2.open(root, why));
    v.zoom = 16.3; drawGps(im, m2, v, none, legend);
    CHECK(near(centre(im), BLUE));
    v.zoom = 13; drawGps(im, m2, v, none, legend);
    CHECK(near(centre(im), BLUE));                       // fresher than Sentinel-2 too

    std::printf("elevation\n");
    const int el = m.elevationLayer(true);
    CHECK(el == 2);
    double h = 0;
    for (double de : {-800.0, 0.0, 650.0}) {
        const double lon = LON + de / (111320.0 * std::cos(LAT * kPi / 180));
        CHECK(m.elevation(el, LAT, lon, h) && std::fabs(h - planeH(lon)) < 0.5);
    }
    CHECK(!m.elevation(el, LAT + 1.0, LON, h));         // off the tiles: no answer, not zero

    std::printf("overlays and the 3D view\n");
    Overlay o;
    o.haveVehicle = o.vehicleFresh = true;
    o.lat = LAT; o.lon = LON; o.altMsl = 650;
    o.uncertaintyM = 25; o.uncertaintyWhy = "NO GNSS: +-25 m, assumed";
    for (int i = 0; i < 20; ++i) o.track.push_back({LAT - 0.0001 * i, LON - 0.00012 * i, 640});
    v.zoom = 16.3; drawGps(im, m, v, o, legend);
    int orange = 0;
    for (int y = 0; y < im.rows; ++y)
        for (int x = 0; x < im.cols; ++x) {
            const cv::Vec3b p = im.at<cv::Vec3b>(y, x);
            if (p[2] > 220 && p[1] > 120 && p[1] < 180 && p[0] < 80) ++orange;
        }
    CHECK(orange > 100);                                 // the change outline
    bool said = false, gnss = false;
    for (const std::string& l : legend) {
        said = said || l.find("possible change") != std::string::npos;
        gnss = gnss || l.find("NO GNSS") != std::string::npos;
    }
    CHECK(said && gnss);
    cv::Mat d3(400, 600, CV_8UC3);
    v.zoom = 15;
    draw3d(d3, m, v, o, 210, 35, 1.5, legend);
    int terrain = 0;
    for (int y = 0; y < d3.rows; ++y)
        for (int x = 0; x < d3.cols; ++x) if (near(d3.at<cv::Vec3b>(y, x), GREEN * 0.8) ||
                                              d3.at<cv::Vec3b>(y, x)[1] > d3.at<cv::Vec3b>(y, x)[0] + 40) ++terrain;
    CHECK(terrain > d3.total() / 5);
    CHECK(!legend.empty() && legend[0].find("BARE EARTH") != std::string::npos);
    cv::imwrite("gcs_map_check_gps.png", im);
    cv::imwrite("gcs_map_check_3d.png", d3);

    // Leave the fixture as it was before the orthophoto was added: the replay
    // ctest checks the plain two-source case.
    fs::remove_all(root + "/ortho");
    {
        std::ifstream in(root + "/map.txt");
        std::string all, line;
        while (std::getline(in, line)) if (line.find("name=ortho") == std::string::npos) all += line + "\n";
        std::ofstream(root + "/map.txt") << all;
    }
    if (fails) { std::printf("gcs_map_check: %d failure(s)\n", fails); return 1; }
    std::printf("gcs_map_check: all passed\n");
    return 0;
}
