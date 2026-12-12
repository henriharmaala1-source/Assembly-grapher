// The ground station's detection engine (map_detect.hpp), end to end, on a
// rendered town whose every pixel's material is known:
//
//   1. the town is written as a map folder (map_synth.hpp) at z15-19 -- the
//      tiles a fetch would leave, no imagery past the town's edge;
//   2. a box over it is SCANNED by the real job on its worker thread, with the
//      built-in detector, exactly as the window runs it;
//   3. what it found is scored against the truth: buildings and cars matched
//      one to one (precision, recall, and NO object found twice across the
//      squares' overlap), roads and trees by area overlap (IoU);
//   4. the engine's promises: a box half off the imagery has its off-imagery
//      squares recorded as NOT LOOKED AT with nothing found in them; the store
//      reloads what it saved; a rescan replaces rather than piles up.
//
//   map_detect_check [seeds...] [--verbose] [--keep DIR]
#include "footage.hpp"
#include "map_detect.hpp"
#include "map_synth.hpp"
#include "voxel_world.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

using namespace sim;

namespace {

int fails = 0;
void check(bool ok, const char* what) {
    std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++fails;
}

bool isRoof(uint8_t m) { return m == M_ROOF || m == M_ROOF2; }
bool isCar(uint8_t m) {
    return m == M_CAR_RED || m == M_CAR_BLUE || m == M_CAR_WHITE || m == M_CAR_DARK || m == M_TYRE;
}
bool isRoad(uint8_t m) { return m == M_ASPHALT || m == M_PAINT; }
// "tree" is woody vegetation from above: canopies and hedges. Lawns are not.
bool isTree(uint8_t m) { return m == M_LEAF || m == M_LEAF2 || m == M_CONIFER || m == M_HEDGE; }

struct Truth {
    double mpp = 0.1;
    cv::Mat mat;                     // top material, row 0 = north
    cv::Mat building, car;           // component labels (0 = none)
    int nBuilding = 0, nCar = 0;
    cv::Mat road, tree;              // masks
};

Truth truthOf(const VoxelWorld& w) {
    Truth t;
    const int W = int(w.nx() * w.cell() / t.mpp), H = int(w.ny() * w.cell() / t.mpp);
    renderOrtho(w, w.ox(), w.oy() + w.ny() * w.cell(), W, H, float(t.mpp), materialStyle(), &t.mat);
    cv::Mat roof(t.mat.size(), CV_8U), car(t.mat.size(), CV_8U);
    t.road = cv::Mat::zeros(t.mat.size(), CV_8U);
    t.tree = cv::Mat::zeros(t.mat.size(), CV_8U);
    for (int y = 0; y < t.mat.rows; ++y)
        for (int x = 0; x < t.mat.cols; ++x) {
            const uint8_t m = t.mat.at<uint8_t>(y, x);
            roof.at<uint8_t>(y, x) = isRoof(m) ? 255 : 0;
            car.at<uint8_t>(y, x) = (isCar(m) || m == M_GLASS) ? 255 : 0;
            if (isRoad(m)) t.road.at<uint8_t>(y, x) = 255;
            if (isTree(m)) t.tree.at<uint8_t>(y, x) = 255;
        }
    // Car glass is the same material as house glass: keep only glass that
    // belongs to a car body.
    cv::Mat body(t.mat.size(), CV_8U);
    for (int y = 0; y < t.mat.rows; ++y)
        for (int x = 0; x < t.mat.cols; ++x) body.at<uint8_t>(y, x) = isCar(t.mat.at<uint8_t>(y, x)) ? 255 : 0;
    cv::Mat nearBody;
    cv::dilate(body, nearBody, cv::Mat(), {-1, -1}, 6);
    car &= nearBody;
    cv::morphologyEx(car, car, cv::MORPH_CLOSE, cv::Mat(), {-1, -1}, 2);
    auto label = [&](const cv::Mat& m, double minM2, double maxM2, cv::Mat& lab) {
        cv::Mat stats, cent;
        const int n = cv::connectedComponentsWithStats(m, lab, stats, cent, 8, CV_32S);
        int kept = 0;
        std::vector<int> remap(size_t(n), 0);
        for (int i = 1; i < n; ++i) {
            const double a = stats.at<int>(i, cv::CC_STAT_AREA) * t.mpp * t.mpp;
            if (a >= minM2 && a <= maxM2) remap[size_t(i)] = ++kept;
        }
        for (int y = 0; y < lab.rows; ++y)
            for (int x = 0; x < lab.cols; ++x) lab.at<int>(y, x) = remap[size_t(lab.at<int>(y, x))];
        return kept;
    };
    t.nBuilding = label(roof, 15.0, 5000.0, t.building);
    t.nCar = label(car, 2.0, 20.0, t.car);
    return t;
}

struct Score {
    int found = 0, tp = 0, matched = 0, truth = 0, twice = 0;
    double P() const { return found ? double(tp) / found : 0; }
    double R() const { return truth ? double(matched) / truth : 0; }
};

// One-to-one: a detection whose centre lands on (or within 1 m of) a true
// object is a hit; a second detection on the same object is counted as found
// twice -- the overlap between squares must not do that.
Score matchObjects(const std::vector<kdet::Object>& objs, const std::string& cls, const cv::Mat& lab, int nTruth,
                   const Truth& t, const VoxelWorld& w, const kmapsynth::Placed& at) {
    Score s;
    s.truth = nTruth;
    std::map<int, int> hits;
    const int r = int(std::lround(1.0 / t.mpp));
    for (const kdet::Object& o : objs) {
        if (o.cls != cls) continue;
        ++s.found;
        double la = 0, lo = 0;
        for (const cv::Point2d& p : o.ring) { la += p.x; lo += p.y; }
        la /= double(o.ring.size()); lo /= double(o.ring.size());
        double x, y;
        kmapsynth::toWorld(at, la, lo, x, y);
        const int u = int((x - w.ox()) / t.mpp), v = int((w.oy() + w.ny() * w.cell() - y) / t.mpp);
        int id = 0;
        for (int dy = -r; dy <= r && !id; ++dy)
            for (int dx = -r; dx <= r && !id; ++dx) {
                const int uu = u + dx, vv = v + dy;
                if (uu >= 0 && vv >= 0 && uu < lab.cols && vv < lab.rows) id = lab.at<int>(vv, uu);
            }
        if (id) { ++s.tp; if (hits[id]++ == 1) ++s.twice; }
    }
    s.matched = int(hits.size());
    return s;
}

// Area overlap of a class's polygons with a truth mask, on the truth grid.
double iouOf(const std::vector<kdet::Object>& objs, const std::string& cls, const cv::Mat& truth, const Truth& t,
             const VoxelWorld& w, const kmapsynth::Placed& at) {
    cv::Mat det = cv::Mat::zeros(truth.size(), CV_8U);
    for (const kdet::Object& o : objs) {
        if (o.cls != cls) continue;
        std::vector<cv::Point> poly;
        for (const cv::Point2d& p : o.ring) {
            double x, y;
            kmapsynth::toWorld(at, p.x, p.y, x, y);
            poly.push_back({int((x - w.ox()) / t.mpp), int((w.oy() + w.ny() * w.cell() - y) / t.mpp)});
        }
        cv::fillPoly(det, std::vector<std::vector<cv::Point>>{poly}, cv::Scalar(255));
    }
    const double inter = cv::countNonZero(det & truth), uni = cv::countNonZero(det | truth);
    return uni > 0 ? inter / uni : 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<unsigned> seeds;
    bool verbose = false;
    std::string keep;
    for (int a = 1; a < argc; ++a) {
        if (!std::strcmp(argv[a], "--verbose")) verbose = true;
        else if (!std::strcmp(argv[a], "--keep") && a + 1 < argc) keep = argv[++a];
        else seeds.push_back(unsigned(std::atoi(argv[a])));
    }
    if (seeds.empty()) seeds = {3, 7};
    const std::string root = keep.empty() ? (std::filesystem::temp_directory_path() / "map_detect_check").string()
                                          : keep;
    Score bAll, cAll;
    double roadIou = 0, treeIou = 0;
    for (unsigned seed : seeds) {
        VoxelWorld w;
        kmapsynth::buildWorld("town", seed, w);
        kmapsynth::Placed at;
        at.cxM = w.ox() + 0.5 * w.nx() * w.cell();
        at.cyM = w.oy() + 0.5 * w.ny() * w.cell();
        const std::string dir = root + "/town" + std::to_string(seed);
        std::filesystem::remove_all(dir);
        std::string why;
        if (!kmapsynth::writeMap(w, at, dir, 15, 20, "genTown seed " + std::to_string(seed), why)) {
            std::printf("FAIL writing the map: %s\n", why.c_str());
            return 1;
        }
        const Truth t = truthOf(w);
        // The whole town, a metre inside its edge.
        double la0, lo0, la1, lo1;
        kmapsynth::toLatLon(at, w.ox() + 1, w.oy() + 1, la0, lo0);
        kmapsynth::toLatLon(at, w.ox() + w.nx() * w.cell() - 1, w.oy() + w.ny() * w.cell() - 1, la1, lo1);
        kdet::ScanJob job;
        if (!job.start(dir, la0, lo0, la1, lo1, "classic", "", -1, why)) {
            std::printf("FAIL starting the scan: %s\n", why.c_str());
            return 1;
        }
        job.wait();
        const kdet::ScanJob::Progress p = job.progress();
        std::printf("town seed %u: %zu squares at z%d (%.3f m/px) in %.1f s, %zu objects; %s\n", seed,
                    p.plan.squares.size(), p.plan.zoom, p.plan.mpp, p.seconds, p.found.size(), p.status.c_str());
        const Score b = matchObjects(p.found, "building", t.building, t.nBuilding, t, w, at);
        const Score c = matchObjects(p.found, "car", t.car, t.nCar, t, w, at);
        const double ri = iouOf(p.found, "road", t.road, t, w, at), ti = iouOf(p.found, "tree", t.tree, t, w, at);
        std::printf("  buildings: %d found, precision %.2f, recall %.2f (%d of %d), found twice %d\n", b.found, b.P(),
                    b.R(), b.matched, b.truth, b.twice);
        std::printf("  cars:      %d found, precision %.2f, recall %.2f (%d of %d), found twice %d\n", c.found, c.P(),
                    c.R(), c.matched, c.truth, c.twice);
        std::printf("  roads IoU %.2f, trees IoU %.2f\n", ri, ti);
        bAll.found += b.found; bAll.tp += b.tp; bAll.matched += b.matched; bAll.truth += b.truth; bAll.twice += b.twice;
        cAll.found += c.found; cAll.tp += c.tp; cAll.matched += c.matched; cAll.truth += c.truth; cAll.twice += c.twice;
        roadIou += ri / double(seeds.size());
        treeIou += ti / double(seeds.size());
        if (verbose) {
            // The scan drawn over the imagery, for a human.
            kmap::MapStore m;
            m.open(dir, why);
            kmap::View v;
            v.lat = 0.5 * (la0 + la1); v.lon = 0.5 * (lo0 + lo1); v.zoom = 19.6;
            cv::Mat im(720, 720, CV_8UC3, cv::Scalar(0, 0, 0));
            kmap::Overlay o;
            std::vector<std::string> legend;
            kmap::drawGps(im, m, v, o, legend);
            kdet::drawScan(im, v, p, 0.0, legend);
            cv::imwrite(dir + "/scan.png", im);
            std::printf("  wrote %s/scan.png\n", dir.c_str());
        }

        if (seed == seeds.front()) {
            std::printf("engine promises, seed %u:\n", seed);
            kdet::ObjectStore st;
            check(st.load(dir) && st.objects().size() == p.found.size() && st.scans().size() == 1,
                  "the store reloads exactly what the scan saved");
            // A box hanging off the imagery on the east: those squares are
            // NOT LOOKED AT, and nothing is found in them.
            double laE, loE;
            kmapsynth::toLatLon(at, w.ox() + w.nx() * w.cell() + 60, w.oy() + w.ny() * w.cell() * 0.6, laE, loE);
            kdet::ScanJob j2;
            double laW, loW;
            kmapsynth::toLatLon(at, w.ox() + w.nx() * w.cell() * 0.6, w.oy() + w.ny() * w.cell() * 0.3, laW, loW);
            check(j2.start(dir, laW, loW, laE, loE, "classic", "", -1, why), "a box half off the imagery starts");
            j2.wait();
            const kdet::ScanJob::Progress q = j2.progress();
            int none = 0;
            for (kdet::ScanJob::Square s : q.state) none += s == kdet::ScanJob::NO_IMAGERY;
            bool foundOff = false;
            for (const kdet::Object& o : q.found)
                for (const cv::Point2d& pt : o.ring) {
                    double x, y;
                    kmapsynth::toWorld(at, pt.x, pt.y, x, y);
                    if (x > w.ox() + w.nx() * w.cell() + 2) foundOff = true;
                }
            check(none > 0, "squares with no imagery are recorded as not looked at");
            check(!foundOff, "nothing is found where there is no imagery");
            kdet::ObjectStore st2;
            st2.load(dir);
            size_t holes = 0;
            for (const kdet::Scan& s : st2.scans()) holes += s.noImagery.size();
            check(holes >= size_t(none), "the not-looked-at squares (and the empty parts of the rest) are saved as such");
            // Rescan the whole town: it replaces, it does not pile up.
            kdet::ScanJob j3;
            j3.start(dir, la0, lo0, la1, lo1, "classic", "", -1, why);
            j3.wait();
            kdet::ObjectStore st3;
            st3.load(dir);
            check(st3.objects().size() == j3.progress().found.size(),
                  "a rescan of the same box replaces what was found there");
            check(b.twice == 0 && c.twice == 0, "no object is found twice across the squares' overlap");
        }
    }
    std::printf("\nALL SEEDS: buildings precision %.2f recall %.2f | cars precision %.2f recall %.2f | "
                "roads IoU %.2f | trees IoU %.2f\n",
                bAll.P(), bAll.R(), cAll.P(), cAll.R(), roadIou, treeIou);
    // FLOORS, not targets: set below what the rules measure on this rendered
    // town so a regression shows. Real imagery is harder (docs/map_detect.md).
    // Measured, seeds 3/7/11/15 (2026-12-07): buildings P 1.00 R 0.93, cars
    // P 0.50 R 0.50, roads IoU 0.68, trees and hedges IoU 0.35.
    check(bAll.P() >= 0.8 && bAll.R() >= 0.8, "buildings: precision and recall at least 0.8");
    check(cAll.R() >= 0.35, "cars: recall at least 0.35");
    check(roadIou >= 0.55, "roads: IoU at least 0.55");
    if (keep.empty()) std::filesystem::remove_all(root);
    std::printf(fails ? "map_detect_check: %d FAILED\n" : "map_detect_check: ok\n", fails);
    return fails ? 1 : 0;
}
