#pragma once
// ---------------------------------------------------------------------------
// PICTURES FROM A SIMULATOR, for `kestrel --station` itself: station.camera = dir:PATH.
//
// `kestrel sitl --gcs-mission --companion PROGRAM` renders what the aircraft's sensors
// would see and leaves each frame in PATH as one file, written under another name and
// renamed, so it is there whole or not at all. The program takes the newest and removes
// it; that is also how the simulator knows it was taken, and waits. The FC link is the
// real one (SITL's own TCP port): nothing else is different from the aircraft.
// ---------------------------------------------------------------------------
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace station {

struct FeedFrame {
    double t = 0;                 // the FC's clock, seconds
    cv::Mat grey;                 // rectified already: the ideal camera's (empty: dead)
    double heightM = 0;           // the rangefinder, as a vertical height
    bool rangeOk = false;
    std::vector<float> ring;      // the forward camera's, when it had a new frame
};

namespace feed_detail {
struct Head { char magic[4]; int32_t w, h, ring, rangeOk; double t, heightM; };
}

inline std::string feedPath(const std::string& dir) { return dir + "/frame.bin"; }

inline bool writeFeed(const std::string& dir, const FeedFrame& f) {
    const std::string tmp = dir + "/frame.tmp";
    std::FILE* o = std::fopen(tmp.c_str(), "wb");
    if (!o) return false;
    feed_detail::Head h{{'K', 'S', 'F', '1'}, f.grey.cols, f.grey.rows, int32_t(f.ring.size()), f.rangeOk ? 1 : 0, f.t, f.heightM};
    bool ok = std::fwrite(&h, sizeof h, 1, o) == 1;
    for (int y = 0; ok && y < f.grey.rows; ++y) ok = std::fwrite(f.grey.ptr(y), 1, size_t(f.grey.cols), o) == size_t(f.grey.cols);
    if (ok && !f.ring.empty()) ok = std::fwrite(f.ring.data(), sizeof(float), f.ring.size(), o) == f.ring.size();
    ok = std::fclose(o) == 0 && ok;
    std::error_code ec;
    if (ok) std::filesystem::rename(tmp, feedPath(dir), ec);
    return ok && !ec;
}
inline bool feedWaiting(const std::string& dir) {
    std::error_code ec;
    return std::filesystem::exists(feedPath(dir), ec);
}
// Read; taken away by feedDone, once it has been dealt with.
inline bool readFeed(const std::string& dir, FeedFrame& f) {
    std::FILE* i = std::fopen(feedPath(dir).c_str(), "rb");
    if (!i) return false;
    feed_detail::Head h;
    bool ok = std::fread(&h, sizeof h, 1, i) == 1 && std::memcmp(h.magic, "KSF1", 4) == 0 && h.w >= 0 && h.h >= 0 &&
              h.w <= 4096 && h.h <= 4096 && h.ring >= 0 && h.ring <= 720;
    if (ok) {
        f.t = h.t; f.heightM = h.heightM; f.rangeOk = h.rangeOk != 0;
        f.grey = h.w && h.h ? cv::Mat(h.h, h.w, CV_8U) : cv::Mat();
        for (int y = 0; ok && y < f.grey.rows; ++y) ok = std::fread(f.grey.ptr(y), 1, size_t(h.w), i) == size_t(h.w);
        f.ring.resize(size_t(h.ring));
        if (ok && h.ring) ok = std::fread(f.ring.data(), sizeof(float), f.ring.size(), i) == f.ring.size();
    }
    std::fclose(i);
    return ok;
}
inline void feedDone(const std::string& dir) {
    std::error_code ec;
    std::filesystem::remove(feedPath(dir), ec);
}

}  // namespace station
