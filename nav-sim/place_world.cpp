#include "place_world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <mutex>

#include <opencv2/imgproc.hpp>

#include "kestrel_map.hpp"
#include "map_known.hpp"

namespace kplace {
namespace fs = std::filesystem;
namespace {

// Land cover off the imagery, one 2 m cell: PlaceData::Cover.
// Measured on nothing: a colour-and-texture rule for Finnish summer imagery,
// used only where OSM has no land use.
int classify(const std::vector<cv::Vec4b>& px) {
    int nIn = 0;
    double sb = 0, sg = 0, sr = 0, sl = 0, sl2 = 0;
    for (const cv::Vec4b& p : px) {
        if (p[3] == 0) continue;
        ++nIn;
        sb += p[0]; sg += p[1]; sr += p[2];
        const double l = (p[0] + p[1] + p[2]) / 3.0;
        sl += l; sl2 += l * l;
    }
    if (nIn < int(px.size()) / 2) return sim::PlaceData::UNKNOWN;
    const double b = sb / nIn, g = sg / nIn, r = sr / nIn, l = sl / nIn;
    const double sd = std::sqrt(std::max(0.0, sl2 / nIn - l * l));
    const double exg = 2 * g - r - b;
    if (l < 70 && sd < 6 && b >= r) return sim::PlaceData::WATER;
    if (sd > 9 && ((exg > 8 && l < 115) || (l < 70 && g >= r))) return sim::PlaceData::FOREST;
    if (exg > 10 && l >= 70) return sim::PlaceData::MEADOW;
    if (r > g && exg < 4 && l > 80 && l < 175 && sd < 12) return sim::PlaceData::FIELD;
    if (exg < 3 && l > 150) return sim::PlaceData::BARE;
    return sim::PlaceData::UNKNOWN;
}

int coverOf(const std::string& kind) {
    if (kind == "forest") return sim::PlaceData::FOREST;
    if (kind == "water") return sim::PlaceData::WATER;
    if (kind == "field") return sim::PlaceData::FIELD;
    if (kind == "meadow") return sim::PlaceData::MEADOW;
    if (kind == "garden") return sim::PlaceData::GARDEN;
    if (kind == "bare") return sim::PlaceData::BARE;
    return sim::PlaceData::UNKNOWN;                 // "open": an island, a clearing
}

}  // namespace

bool load(const std::string& dir, float sizeM, Built& out, std::string& why) {
    out = Built();
    kmap::MapStore m;
    if (!m.open(dir, why)) return false;
    // The square: the folder's area, at most a kilometre, on the 16 m grid.
    float S = sizeM > 0.f ? sizeM : 1024.f;
    if (m.radiusKm() > 0) S = std::min(S, float(m.radiusKm() * 2000.0 * 0.95));
    S = std::max(128.f, std::floor(S / 16.f) * 16.f);
    sim::PlaceData& d = out.data;
    d.sizeM = S;
    out.at.lat = m.areaLat();
    out.at.lon = m.areaLon();
    out.at.cxM = S * 0.5;
    out.at.cyM = S * 0.5;
    auto ll = [&](double x, double y, double& lat, double& lon) { kmapsynth::toLatLon(out.at, x, y, lat, lon); };
    auto xy = [&](const cv::Point2d& p) {
        double x, y;
        kmapsynth::toWorld(out.at, p.x, p.y, x, y);
        return std::array<float, 2>{float(x), float(y)};
    };
    std::string parts;
    // THE GROUND.
    const int el = m.elevationLayer(false);
    int got = 0;
    if (el >= 0) {
        d.groundStep = 2.f;
        d.groundN = int(S / d.groundStep) + 1;
        d.ground.assign(size_t(d.groundN) * d.groundN, 0.f);
        std::vector<char> ok(d.ground.size(), 0);
        double sum = 0;
        for (int j = 0; j < d.groundN; ++j)
            for (int i = 0; i < d.groundN; ++i) {
                double lat, lon, h;
                ll(i * d.groundStep, j * d.groundStep, lat, lon);
                if (m.elevation(el, lat, lon, h)) {
                    d.ground[size_t(j) * d.groundN + i] = float(h);
                    ok[size_t(j) * d.groundN + i] = 1;
                    sum += h; ++got;
                }
            }
        if (got) {
            const float mean = float(sum / got);
            for (size_t k = 0; k < d.ground.size(); ++k)
                if (!ok[k]) d.ground[k] = mean;
        } else {
            d.ground.clear(); d.groundN = 0;
        }
    }
    {
        char b[96];
        std::snprintf(b, sizeof b, got ? "terrain (%d posts)" : "FLAT ground (no terrain in the folder)", got);
        parts += b;
    }
    // WHAT IS MAPPED.
    kknown::Known k;
    std::string kwhy;
    const bool haveKnown = kknown::load(dir, k, kwhy);
    auto inside = [&](const std::array<float, 2>& q) { return q[0] > -50 && q[1] > -50 && q[0] < S + 50 && q[1] < S + 50; };
    if (haveKnown) {
        for (size_t b = 0; b < k.buildings.size(); ++b) {
            sim::PlaceData::Building B;
            bool any = false;
            for (const auto& p : k.buildings[b]) { B.ring.push_back(xy(p)); any = any || inside(B.ring.back()); }
            if (!any) continue;
            if (b < k.buildingInfo.size()) {
                B.levels = k.buildingInfo[b].levels;
                B.heightM = float(k.buildingInfo[b].heightM);
                // OSM's height is to the TOP; the eaves are about 2 m lower on a pitched roof.
                if (B.heightM > 0 && !k.buildingInfo[b].flatRoof) B.heightM = std::max(2.4f, B.heightM - 2.f);
                B.flatRoof = k.buildingInfo[b].flatRoof;
            }
            d.buildings.push_back(std::move(B));
        }
        for (const auto& r : k.roads) {
            sim::PlaceData::Road R;
            bool any = false;
            for (const auto& p : r.line) { R.line.push_back(xy(p)); any = any || inside(R.line.back()); }
            if (!any) continue;
            R.halfW = float(std::max(0.6, r.widthM * 0.5));
            R.surface = !r.carriageway ? sim::PlaceData::PATH
                      : r.paved == 1   ? sim::PlaceData::ASPHALT
                      : r.paved == 0   ? sim::PlaceData::GRAVEL
                      : (r.widthM >= 5 ? sim::PlaceData::ASPHALT : sim::PlaceData::GRAVEL);
            d.roads.push_back(std::move(R));
        }
    }
    {
        char b[160];
        std::snprintf(b, sizeof b, ", %zu buildings and %zu roads (OSM)%s", d.buildings.size(), d.roads.size(),
                      haveKnown ? "" : " -- none: no known/known.txt in the folder");
        parts += b;
    }
    // LAND COVER, on 2 m cells: the imagery first, OSM's land use over it.
    d.coverStep = 2.f;
    d.coverN = int(S / d.coverStep);
    d.cover.assign(size_t(d.coverN) * d.coverN, sim::PlaceData::UNKNOWN);
    std::vector<uint8_t> fromImg(d.cover.size(), sim::PlaceData::UNKNOWN);
    int img = -1, z = 0;
    for (size_t li = 0; li < m.layers().size(); ++li) {
        const kmap::Layer& L = m.layers()[li];
        if (L.kind != "imagery") continue;
        if (img < 0 || L.zmax > m.layers()[size_t(img)].zmax) { img = int(li); z = std::min(L.zmax, 17); }
    }
    if (img >= 0) {
        std::vector<cv::Vec4b> px;
        for (int j = 0; j < d.coverN; ++j)
            for (int i = 0; i < d.coverN; ++i) {
                px.clear();
                for (int b = 0; b < 3; ++b)
                    for (int a = 0; a < 3; ++a) {
                        double lat, lon;
                        ll((i + 0.2 + 0.3 * a) * d.coverStep, (j + 0.2 + 0.3 * b) * d.coverStep, lat, lon);
                        const cv::Point2d wp = kmap::lonLatToWorld(lat, lon, z);
                        const int tx = int(std::floor(wp.x / 256)), ty = int(std::floor(wp.y / 256));
                        const cv::Mat t = m.tile(img, z, tx, ty);
                        if (t.empty()) { px.push_back(cv::Vec4b(0, 0, 0, 0)); continue; }
                        const int u = std::min(t.cols - 1, std::max(0, int(wp.x - tx * 256.0) * t.cols / 256));
                        const int v = std::min(t.rows - 1, std::max(0, int(wp.y - ty * 256.0) * t.rows / 256));
                        px.push_back(t.at<cv::Vec4b>(v, u));
                    }
                fromImg[size_t(j) * d.coverN + i] = uint8_t(classify(px));
            }
    }
    // A 3 x 3 majority: a lone cell, or the mixed ring round a pond (dark and
    // textured: "forest"), takes its neighbours' class.
    if (img >= 0) {
        std::vector<uint8_t> sm(fromImg);
        for (int j = 1; j + 1 < d.coverN; ++j)
            for (int i = 1; i + 1 < d.coverN; ++i) {
                int cnt[8] = {0};
                for (int b = -1; b <= 1; ++b)
                    for (int a = -1; a <= 1; ++a) ++cnt[std::min<int>(7, fromImg[size_t(j + b) * d.coverN + i + a])];
                int best = fromImg[size_t(j) * d.coverN + i];
                for (int q = 0; q < 8; ++q)
                    if (cnt[q] > cnt[best]) best = q;
                if (cnt[best] >= 5) sm[size_t(j) * d.coverN + i] = uint8_t(best);
            }
        fromImg.swap(sm);
    }
    d.cover = fromImg;
    // OSM's areas, biggest first (fetch_map wrote them so): each paints its
    // kind -- except that a garden, meadow or bare area where the imagery sees
    // FOREST stays forest (a residential zone in Finland is half woods).
    std::vector<uint8_t> osm(d.cover.size(), 0);
    if (haveKnown)
        for (const auto& a : k.areas) {
            const int cv = coverOf(a.kind);
            std::vector<cv::Point> pts;
            pts.reserve(a.ring.size());
            for (const auto& p : a.ring) {
                const auto q = xy(p);
                pts.emplace_back(int(std::lround(q[0] / d.coverStep * 8)), int(std::lround(q[1] / d.coverStep * 8)));
            }
            cv::Mat mask(d.coverN, d.coverN, CV_8U, cv::Scalar(0));
            cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{pts}, cv::Scalar(255), cv::LINE_8, 3);
            for (int j = 0; j < d.coverN; ++j) {
                const uint8_t* mr = mask.ptr<uint8_t>(j);
                for (int i = 0; i < d.coverN; ++i) {
                    if (!mr[i]) continue;
                    const size_t q = size_t(j) * d.coverN + i;
                    const bool keepForest = fromImg[q] == sim::PlaceData::FOREST &&
                                            (cv == sim::PlaceData::GARDEN || cv == sim::PlaceData::MEADOW ||
                                             cv == sim::PlaceData::BARE || cv == sim::PlaceData::UNKNOWN);
                    d.cover[q] = uint8_t(keepForest ? sim::PlaceData::FOREST : cv);
                    osm[q] = 1;
                }
            }
        }
    int nImg = 0, nOsm = 0, nForest = 0, nWater = 0;
    for (size_t q = 0; q < d.cover.size(); ++q) {
        nOsm += osm[q];
        nImg += !osm[q] && fromImg[q] != sim::PlaceData::UNKNOWN;
        nForest += d.cover[q] == sim::PlaceData::FOREST;
        nWater += d.cover[q] == sim::PlaceData::WATER;
    }
    out.coverFromImagery = nImg;
    {
        const double cells = double(d.cover.size());
        char b[256];
        std::snprintf(b, sizeof b,
                      "; land use %.0f%% from OSM (%zu areas), %.0f%% read off the imagery%s; %.0f%% forest, %.0f%% water",
                      100.0 * nOsm / cells, haveKnown ? k.areas.size() : size_t(0), 100.0 * nImg / cells,
                      img < 0 ? " (no imagery in the folder)" : "", 100.0 * nForest / cells, 100.0 * nWater / cells);
        parts += b;
    }
    if (!got && d.buildings.empty() && d.roads.empty() && nOsm == 0 && nImg == 0) {
        why = dir + " has no terrain, no mapped features and no imagery to build a place from";
        return false;
    }
    char b[160];
    std::snprintf(b, sizeof b, "%.0f m square round %.6f %.6f: ", double(S), out.at.lat, out.at.lon);
    out.summary = b + parts;
    return true;
}

namespace {
std::mutex g_mu;
std::shared_ptr<sim::VoxelWorld> g_world;
std::string g_dir;
sim::WorldSpawn g_spawn;
kmapsynth::Placed g_at;
sim::RegionLayout g_layout;
}  // namespace

std::shared_ptr<sim::VoxelWorld> placeShared(const std::string& dir, sim::WorldSpawn* spawn, kmapsynth::Placed* at,
                                             std::string& why, sim::RegionLayout* layout) {
    std::lock_guard<std::mutex> lk(g_mu);
    if (!g_world || g_dir != dir) {
        g_world.reset();
        Built b;
        if (!load(dir, 0.f, b, why)) return nullptr;
        std::printf("[place] %s\n", b.summary.c_str());
        auto w = std::make_shared<sim::VoxelWorld>();
        sim::PlaceGenParams pp;
        // THE WORLD CACHE: keyed by the folder, and stamped with when its map
        // and its OSM file last changed (a refetch rebuilds it).
        std::error_code ec;
        const std::string canon = fs::weakly_canonical(dir, ec).string();
        auto mtime = [&](const std::string& f) {
            const auto t = fs::last_write_time(fs::path(dir) / f, ec);
            return ec ? 0LL : (long long)t.time_since_epoch().count();
        };
        char st[1024];
        std::snprintf(st, sizeof st, "place dir=%s map=%lld known=%lld seed=%u cell=%.4f gen=%s", canon.c_str(),
                      mtime("map.txt"), mtime("known/known.txt"), pp.seed, double(pp.cell), sim::worldGenStamp());
        const std::string key = "place_" + std::to_string(std::hash<std::string>()(canon) % 1000000007ULL);
        std::string meta;
        if (sim::worldCacheGet(key, st, *w, meta) && meta.size() == sizeof(sim::WorldSpawn)) {
            std::memcpy(&g_spawn, meta.data(), sizeof g_spawn);
            g_layout = sim::RegionLayout();
            g_layout.dockX = g_spawn.sx; g_layout.dockY = g_spawn.sy; g_layout.dockZ = g_spawn.sGround;
            std::printf("[place] loaded from the world cache (%s)\n", sim::worldCacheDir().c_str());
        } else {
            sim::genPlace(*w, b.data, pp, &g_spawn, &g_layout);
            sim::worldCachePut(key, st, *w, std::string(reinterpret_cast<const char*>(&g_spawn), sizeof g_spawn));
        }
        g_world = w;
        g_dir = dir;
        g_at = b.at;
        double lat, lon;
        kmapsynth::toLatLon(g_at, g_spawn.sx, g_spawn.sy, lat, lon);
        std::printf("[place] the dock at %.7f %.7f (world %.0f, %.0f)\n", lat, lon, double(g_spawn.sx), double(g_spawn.sy));
    }
    if (spawn) *spawn = g_spawn;
    if (at) *at = g_at;
    if (layout) *layout = g_layout;
    return g_world;
}

void placeSharedRelease() {
    std::lock_guard<std::mutex> lk(g_mu);
    g_world.reset();
    g_dir.clear();
}

}  // namespace kplace
