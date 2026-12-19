// What is MAPPED, and the classic detector scored and TUNED against it
// (map_known.hpp), on a rendered town with its truth written as the folder's
// known map -- then the same town made to look like REAL imagery, which is
// lighter: real asphalt from the air is a light grey, not the renderer's 0.22.
//
//   1. a synthetic folder carries its truth as DIR/known/known.txt, and it
//      reads back;
//   2. on the rendered town, the defaults score high against it (they were
//      tuned there);
//   3. on the LIGHTENED town the defaults lose the roads -- the failure seen on
//      real Finnish imagery -- and --tune-map's search, run on half the
//      squares, gets them back on the OTHER half;
//   4. the tuned cut-offs are written to DIR/classic.txt and a DETECT scan of
//      that folder uses them.
//
//   map_known_check [--keep DIR]
#include "map_detect.hpp"
#include "map_known.hpp"
#include "map_synth.hpp"
#include "voxel_world.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace {

int fails = 0;
void check(bool ok, const char* what) {
    std::printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++fails;
}

// Every tile lighter, and the greys a little bluer: roughly how a real
// aerial photo's road differs from the renderer's.
void lighten(const std::string& dir) {
    for (const auto& e : std::filesystem::recursive_directory_iterator(dir + "/hires")) {
        if (e.path().extension() != ".png") continue;
        cv::Mat t = cv::imread(e.path().string(), cv::IMREAD_UNCHANGED);
        for (int y = 0; y < t.rows; ++y)
            for (int x = 0; x < t.cols; ++x) {
                cv::Vec4b& p = t.at<cv::Vec4b>(y, x);
                p[0] = cv::saturate_cast<uchar>(p[0] * 2.4 + 8);
                p[1] = cv::saturate_cast<uchar>(p[1] * 2.4);
                p[2] = cv::saturate_cast<uchar>(p[2] * 2.4);
            }
        cv::imwrite(e.path().string(), t);
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::string keep;
    for (int i = 1; i < argc; ++i)
        if (!std::strcmp(argv[i], "--keep") && i + 1 < argc) keep = argv[++i];
    const std::string base = keep.empty() ? (std::filesystem::temp_directory_path() / "map_known_check").string() : keep;
    std::error_code ec;
    std::filesystem::remove_all(base, ec);
    const std::string dir = base + "/town", lit = base + "/lit";

    std::printf("synthetic folder with its truth as the known map\n");
    sim::VoxelWorld w;
    double sx = 0, sy = 0;
    check(kmapsynth::buildWorld("town", 7, w, &sx, &sy), "town seed 7 built");
    kmapsynth::Placed at;
    at.cxM = sx; at.cyM = sy;
    std::string why;
    check(kmapsynth::writeMap(w, at, dir, 15, 20, "genTown seed 7", why), "folder written");
    kknown::Known k;
    check(kknown::load(dir, k, why), "known map reads back");
    std::printf("  %zu buildings, %zu road surfaces\n", k.buildings.size(), k.roadAreas.size());
    check(k.buildings.size() >= 8 && k.roadAreas.size() >= 10, "buildings and roads in it");

    std::printf("rendered imagery, default rules\n");
    std::vector<kknown::Square> sq;
    check(kknown::readSquares(dir, k, 120, sq, why), "squares read");
    const kknown::Score s0 = kknown::scoreClassic(sq, kdet::ClassicParams(), -1);
    std::printf("  %s\n", s0.line().c_str());
    check(s0.bF() >= 0.8 && s0.rF() >= 0.8, "defaults: buildings and roads F >= 0.8 where they were tuned");

    std::printf("LIGHTENED imagery (as real photos are): defaults, then tuned on half, scored on the other\n");
    std::filesystem::copy(dir, lit, std::filesystem::copy_options::recursive, ec);
    lighten(lit);
    std::vector<kknown::Square> lq;
    check(kknown::readSquares(lit, k, 120, lq, why), "squares read");
    int n0 = 0, n1 = 0;
    for (const auto& q : lq) (q.parity ? n1 : n0)++;
    check(n0 >= 2 && n1 >= 2, "both halves have squares");
    const kknown::Score b = kknown::scoreClassic(lq, kdet::ClassicParams(), 1);
    std::printf("  held out, defaults: %s\n", b.line().c_str());
    check(b.rR() < 0.3, "defaults lose the light roads (the real-imagery failure)");
    const kdet::ClassicParams t = kknown::tune(lq, kdet::ClassicParams());
    const kknown::Score a = kknown::scoreClassic(lq, t, 1);
    std::printf("  held out, tuned (%s): %s\n", t.summary().c_str(), a.line().c_str());
    check(a.rF() >= 0.8, "tuned: roads F >= 0.8 on the half it never saw");
    check(a.bF() >= b.bF(), "tuned: buildings no worse there");

    std::printf("the folder's classic.txt is what DETECT uses\n");
    check(t.save(lit + "/classic.txt", "map_known_check"), "classic.txt written");
    kdet::ClassicParams back;
    check(back.load(lit + "/classic.txt") && back.summary() == t.summary(), "reads back the same");
    std::unique_ptr<kdet::Detector> d = kdet::makeDetectorFor(lit, "classic", "", why);
    check(d && d->name().find("tuned") != std::string::npos, "the folder's detector is the tuned one");
    std::unique_ptr<kdet::Detector> d0 = kdet::makeDetectorFor(dir, "classic", "", why);
    check(d0 && d0->name() == "classic", "a folder without one keeps the defaults");

    if (keep.empty()) std::filesystem::remove_all(base, ec);
    std::printf("\n%s\n", fails ? "map_known_check: FAILED" : "map_known_check: all passed");
    return fails ? 1 : 0;
}
