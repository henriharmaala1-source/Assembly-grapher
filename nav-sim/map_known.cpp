// What is already mapped, drawn, and the detector scored and tuned against it.
// See map_known.hpp.
#include "map_known.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <thread>

#include <opencv2/imgproc.hpp>

namespace kknown {

namespace {

std::string field(const std::string& line, const std::string& key) {
    const std::string k = "\t" + key + "=";
    const size_t a = line.find(k);
    if (a == std::string::npos) return "";
    const size_t b = line.find('\t', a + k.size());
    return line.substr(a + k.size(), b == std::string::npos ? std::string::npos : b - a - k.size());
}

std::vector<cv::Point2d> pointsOf(const std::string& s) {
    std::vector<cv::Point2d> out;
    std::istringstream in(s);
    std::string p;
    while (std::getline(in, p, ';')) {
        double la = 0, lo = 0;
        if (std::sscanf(p.c_str(), "%lf,%lf", &la, &lo) == 2) out.push_back({la, lo});
    }
    return out;
}

std::string pointsStr(const std::vector<cv::Point2d>& v) {
    std::string s;
    char b[64];
    for (const cv::Point2d& p : v) {
        std::snprintf(b, sizeof b, "%s%.7f,%.7f", s.empty() ? "" : ";", p.x, p.y);
        s += b;
    }
    return s;
}

const cv::Scalar KNOWN_ROAD(150, 150, 255), KNOWN_BLD(255, 120, 230);

}  // namespace

std::string path(const std::string& mapDir) { return mapDir + "/known/known.txt"; }

bool load(const std::string& mapDir, Known& k, std::string& why) {
    k = Known();
    std::ifstream f(path(mapDir));
    if (!f) { why = "no mapped roads or buildings in " + mapDir + " (fetch it again: they come with --fetch-map)"; return false; }
    std::string line;
    if (!std::getline(f, line) || line.rfind("kestrel-known", 0) != 0) { why = path(mapDir) + " is not a known map"; return false; }
    while (std::getline(f, line)) {
        const std::string kind = line.substr(0, line.find('\t'));
        if (kind == "source") {
            k.source = field(line, "text");
            k.date = field(line, "date");
        } else if (kind == "building") {
            std::vector<cv::Point2d> r = pointsOf(field(line, "ring"));
            if (r.size() >= 3) {
                k.buildings.push_back(std::move(r));
                BuildingInfo bi;
                bi.levels = std::atoi(field(line, "levels").c_str());
                bi.heightM = std::atof(field(line, "height").c_str());
                bi.flatRoof = field(line, "roof") == "flat";
                k.buildingInfo.push_back(bi);
            }
        } else if (kind == "area") {
            Area a;
            a.kind = field(line, "kind");
            a.ring = pointsOf(field(line, "ring"));
            if (a.ring.size() >= 3 && !a.kind.empty()) k.areas.push_back(std::move(a));
        } else if (kind == "roadarea") {
            std::vector<cv::Point2d> r = pointsOf(field(line, "ring"));
            if (r.size() >= 3) k.roadAreas.push_back(std::move(r));
        } else if (kind == "road") {
            Road r;
            r.type = field(line, "type");
            r.widthM = std::atof(field(line, "width").c_str());
            const std::string sf = field(line, "surface");
            r.paved = sf == "paved" ? 1 : sf == "unpaved" ? 0 : -1;
            r.carriageway = field(line, "carriageway") != "0";
            r.line = pointsOf(field(line, "line"));
            if (r.line.size() >= 2 && r.widthM > 0) k.roads.push_back(std::move(r));
        }
    }
    return true;
}

bool save(const std::string& mapDir, const Known& k, std::string& why) {
    std::error_code ec;
    std::filesystem::create_directories(mapDir + "/known", ec);
    std::ofstream f(path(mapDir));
    if (!f) { why = "cannot write " + path(mapDir); return false; }
    f << "kestrel-known\t1\n";
    f << "source\ttext=" << k.source << "\tdate=" << k.date << "\n";
    for (size_t b = 0; b < k.buildings.size(); ++b) {
        f << "building\tring=" << pointsStr(k.buildings[b]);
        if (b < k.buildingInfo.size()) {
            const BuildingInfo& bi = k.buildingInfo[b];
            if (bi.levels > 0) f << "\tlevels=" << bi.levels;
            if (bi.heightM > 0) f << "\theight=" << bi.heightM;
            if (bi.flatRoof) f << "\troof=flat";
        }
        f << "\n";
    }
    for (const Area& a : k.areas) f << "area\tkind=" << a.kind << "\tring=" << pointsStr(a.ring) << "\n";
    for (const auto& a : k.roadAreas) f << "roadarea\tring=" << pointsStr(a) << "\n";
    for (const Road& r : k.roads)
        f << "road\ttype=" << r.type << "\twidth=" << r.widthM
          << "\tsurface=" << (r.paved == 1 ? "paved" : r.paved == 0 ? "unpaved" : "unknown")
          << "\tcarriageway=" << (r.carriageway ? 1 : 0) << "\tline=" << pointsStr(r.line) << "\n";
    return bool(f);
}

void draw(cv::Mat& out, const kmap::View& v, const Known& k, std::vector<std::string>& legend) {
    const double mpp = kmap::metresPerPixel(v.lat, v.zoom);
    auto S = [&](const cv::Point2d& p) { return cv::Point(kdet::toScreen(v, out.size(), p.x, p.y)); };
    const cv::Rect frame(-200, -200, out.cols + 400, out.rows + 400);
    int nb = 0, nr = 0;
    cv::Mat lay = out.clone();
    for (const auto& a : k.roadAreas) {
        std::vector<cv::Point> pts;
        for (const auto& p : a) pts.push_back(S(p));
        cv::fillPoly(lay, std::vector<std::vector<cv::Point>>{pts}, KNOWN_ROAD, cv::LINE_AA);
        ++nr;
    }
    for (const Road& r : k.roads) {
        std::vector<cv::Point> pts;
        bool in = false;
        for (const auto& p : r.line) { pts.push_back(S(p)); in = in || frame.contains(pts.back()); }
        if (!in) continue;
        ++nr;
        const int w = std::max(r.carriageway ? 2 : 1, int(std::lround(r.widthM / mpp)));
        const cv::Scalar c = !r.carriageway ? cv::Scalar(200, 200, 200)
                           : r.paved == 1 ? KNOWN_ROAD : r.paved == 0 ? cv::Scalar(120, 170, 210) : cv::Scalar(170, 160, 220);
        cv::polylines(lay, pts, false, c, w, cv::LINE_AA);
    }
    cv::addWeighted(lay, 0.45, out, 0.55, 0, out);
    for (const auto& b : k.buildings) {
        std::vector<cv::Point> pts;
        bool in = false;
        for (const auto& p : b) { pts.push_back(S(p)); in = in || frame.contains(pts.back()); }
        if (!in) continue;
        ++nb;
        cv::polylines(out, pts, true, KNOWN_BLD, 1, cv::LINE_AA);
    }
    legend.push_back("MAPPED (" + (k.source.empty() ? std::string("map") : k.source) + ", " + k.date + "): " +
                     std::to_string(nb) + " buildings, " + std::to_string(nr) + " roads here -- a map, not a detection");
}

// ------------------------------------------------------------- scoring
void Score::add(const Score& o) {
    squares += o.squares;
    bFound += o.bFound; bHit += o.bHit; bMapped += o.bMapped; bMatched += o.bMatched;
    rMappedPx += o.rMappedPx; rMappedHit += o.rMappedHit; rFoundPx += o.rFoundPx; rFoundHit += o.rFoundHit;
}

std::string Score::line() const {
    char b[320];
    std::snprintf(b, sizeof b,
                  "buildings: found %d, precision %.2f, recall %.2f (%d of %d mapped), F %.2f | "
                  "roads: precision %.2f, recall %.2f, F %.2f",
                  bFound, bP(), bR(), bMatched, bMapped, bF(), rP(), rR(), rF());
    return b;
}

bool readSquares(const std::string& mapDir, const Known& k, int maxSquares, std::vector<Square>& out,
                 std::string& why, std::string* note) {
    out.clear();
    kmap::MapStore m;
    if (!m.open(mapDir, why)) return false;
    const double r = std::max(0.05, m.radiusKm()) * 1000.0;
    const double la0 = m.areaLat() - r / 111320.0, la1 = m.areaLat() + r / 111320.0;
    const double d = r / (111320.0 * std::cos(m.areaLat() * CV_PI / 180.0));
    const kdet::Plan plan = kdet::planScan(m, la0, m.areaLon() - d, la1, m.areaLon() + d, -1, 4000);
    if (!plan.ok) { why = plan.why; return false; }
    const int z = plan.zoom;
    const double mpp = plan.mpp;
    const int S = plan.squarePx, step = plan.squarePx - plan.overlapPx;
    const cv::Point2d sq0 = plan.squares.empty() ? cv::Point2d() : plan.squares[0].tl();

    // Everything mapped, in world pixels at the plan's zoom.
    struct Bld { std::vector<cv::Point2d> w; cv::Point2d c; double areaM2; };
    std::vector<Bld> blds;
    for (const auto& ring : k.buildings) {
        Bld b;
        double A = 0;
        for (const auto& p : ring) b.w.push_back(kmap::lonLatToWorld(p.x, p.y, z));
        for (size_t i = 0; i < b.w.size(); ++i) {
            const cv::Point2d& a = b.w[i], &c = b.w[(i + 1) % b.w.size()];
            A += a.x * c.y - c.x * a.y;
            b.c += a;
        }
        b.c *= 1.0 / double(b.w.size());
        b.areaM2 = std::fabs(A) / 2.0 * mpp * mpp;
        blds.push_back(std::move(b));
    }
    struct RoadW { std::vector<cv::Point2d> w; double widthPx; };
    std::vector<RoadW> roads;
    for (const Road& rd : k.roads) {
        // The rules look for PAVING: a gravel road, a road whose surface the
        // map does not give, and a footpath are drawn but not scored.
        if (rd.paved != 1 || !rd.carriageway) continue;
        RoadW rw;
        for (const auto& p : rd.line) rw.w.push_back(kmap::lonLatToWorld(p.x, p.y, z));
        rw.widthPx = std::max(1.0, rd.widthM / mpp);
        roads.push_back(std::move(rw));
    }
    std::vector<std::vector<cv::Point2d>> areas;
    for (const auto& a : k.roadAreas) {
        std::vector<cv::Point2d> w;
        for (const auto& p : a) w.push_back(kmap::lonLatToWorld(p.x, p.y, z));
        areas.push_back(std::move(w));
    }

    // Which squares have anything mapped in their core: cheap, before any
    // imagery is read.
    std::vector<size_t> cand;
    for (size_t i = 0; i < plan.squares.size(); ++i) {
        const cv::Rect2d& c = plan.cores[i];
        bool any = false;
        for (const Bld& b : blds) if (c.contains(b.c)) { any = true; break; }
        for (size_t j = 0; !any && j < roads.size(); ++j)
            for (const auto& p : roads[j].w) if (c.contains(p)) { any = true; break; }
        for (size_t j = 0; !any && j < areas.size(); ++j)
            for (const auto& p : areas[j]) if (c.contains(p)) { any = true; break; }
        if (any) cand.push_back(i);
    }
    if (cand.empty()) { why = "nothing mapped inside the imagery"; return false; }
    std::vector<size_t> pick;
    const size_t want = size_t(std::max(1, maxSquares));
    for (size_t j = 0; j < want && j < cand.size(); ++j) pick.push_back(cand[j * cand.size() / std::min(want, cand.size())]);

    for (size_t i : pick) {
        Square s;
        const cv::Rect2d& sq = plan.squares[i];
        kdet::stitch(m, plan.layer, z, sq, s.bgr, s.valid);
        if (cv::countNonZero(s.valid) < 0.3 * S * S) continue;
        const cv::Rect2d& c = plan.cores[i];
        s.core = cv::Rect(int(std::floor(c.x - sq.x)), int(std::floor(c.y - sq.y)), int(std::ceil(c.width)),
                          int(std::ceil(c.height))) & cv::Rect(0, 0, S, S);
        s.mpp = mpp;
        const int gi = int(std::lround((sq.x - sq0.x) / step)), gj = int(std::lround((sq.y - sq0.y) / step));
        s.parity = (gi + gj) & 1;
        auto P = [&](const cv::Point2d& w) { return cv::Point(int(std::lround(w.x - sq.x)), int(std::lround(w.y - sq.y))); };
        s.roadMapped = cv::Mat::zeros(S, S, CV_8U);
        for (const RoadW& rw : roads) {
            std::vector<cv::Point> pts;
            for (const auto& w : rw.w) pts.push_back(P(w));
            cv::polylines(s.roadMapped, pts, false, cv::Scalar(255), int(std::lround(rw.widthPx)));
        }
        for (const auto& a : areas) {
            std::vector<cv::Point> pts;
            for (const auto& w : a) pts.push_back(P(w));
            cv::fillPoly(s.roadMapped, std::vector<std::vector<cv::Point>>{pts}, cv::Scalar(255));
        }
        s.bldId = cv::Mat::zeros(S, S, CV_32S);
        for (size_t b = 0; b < blds.size(); ++b) {
            std::vector<cv::Point> pts;
            for (const auto& w : blds[b].w) pts.push_back(P(w));
            cv::fillPoly(s.bldId, std::vector<std::vector<cv::Point>>{pts}, cv::Scalar(double(b + 1)));
            // Counted where its centre is: on imagery, in this core, and big
            // enough for the rules to be asked about it (a sauna is not).
            const cv::Point cp = P(blds[b].c);
            if (blds[b].areaM2 >= 20.0 && s.core.contains(cp) && s.valid.at<uchar>(cp) && !s.roadMapped.at<uchar>(cp))
                s.bldInCore.push_back(int(b + 1));
        }
        out.push_back(std::move(s));
    }
    if (out.empty()) { why = "no square with both imagery and something mapped"; return false; }
    if (note) {
        char b[200];
        std::snprintf(b, sizeof b, "%zu squares of %d px at z%d (%.2f m/px), of %zu with something mapped", out.size(),
                      S, z, mpp, cand.size());
        *note = b;
    }
    return true;
}

namespace {

// One square: its score, and which mapped buildings it matched.
Score scoreSquare(const Square& s, const kdet::ClassicParams& p, double tolM, std::set<int>& matched) {
    Score sc;
    sc.squares = 1;
    const std::vector<kdet::PixelObject> det = kdet::classicDetect(s.bgr, s.valid, s.mpp, s.core, p);
    const int tol = std::max(1, int(std::lround(tolM / s.mpp)));
    const cv::Mat disc = cv::getStructuringElement(cv::MORPH_ELLIPSE, {2 * tol + 1, 2 * tol + 1});
    cv::Mat coreMask = cv::Mat::zeros(s.bgr.size(), CV_8U);
    coreMask(s.core).setTo(255);
    coreMask &= s.valid;

    cv::Mat road = cv::Mat::zeros(s.bgr.size(), CV_8U);
    for (const kdet::PixelObject& o : det) {
        if (o.cls == "road") {
            std::vector<cv::Point> pts;
            for (const auto& q : o.poly) pts.push_back(cv::Point(q));
            cv::fillPoly(road, std::vector<std::vector<cv::Point>>{pts}, cv::Scalar(255));
        } else if (o.cls == "building") {
            cv::Point2f c(0, 0);
            for (const auto& q : o.poly) c += q;
            c *= 1.f / float(std::max<size_t>(1, o.poly.size()));
            const cv::Point ci(c);
            if (!s.core.contains(ci)) continue;              // another square's
            ++sc.bFound;
            int id = 0;
            for (int r = 0; r <= tol && !id; ++r)
                for (int dy = -r; dy <= r && !id; ++dy)
                    for (int dx = -r; dx <= r && !id; ++dx) {
                        const cv::Point q(ci.x + dx, ci.y + dy);
                        if (q.x >= 0 && q.y >= 0 && q.x < s.bldId.cols && q.y < s.bldId.rows) id = s.bldId.at<int>(q);
                    }
            if (id) { ++sc.bHit; matched.insert(id); }
        }
    }
    road &= coreMask;
    cv::Mat roadDil, mappedDil;
    cv::dilate(road, roadDil, disc);
    cv::dilate(s.roadMapped, mappedDil, disc);
    const cv::Mat mappedIn = s.roadMapped & coreMask;
    sc.rMappedPx = cv::countNonZero(mappedIn);
    sc.rMappedHit = cv::countNonZero(mappedIn & roadDil);
    sc.rFoundPx = cv::countNonZero(road);
    sc.rFoundHit = cv::countNonZero(road & mappedDil);
    sc.bMapped = int(s.bldInCore.size());
    return sc;
}

}  // namespace

Score scoreClassic(const std::vector<Square>& sq, const kdet::ClassicParams& p, int parity, double tolM) {
    std::vector<size_t> idx;
    for (size_t i = 0; i < sq.size(); ++i)
        if (parity < 0 || sq[i].parity == parity) idx.push_back(i);
    std::vector<Score> part(idx.size());
    std::vector<std::set<int>> hit(idx.size());
    std::atomic<size_t> next{0};
    const unsigned nt = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
    std::vector<std::thread> th;
    for (unsigned t = 0; t < nt; ++t)
        th.emplace_back([&] {
            for (size_t j; (j = next++) < idx.size();) part[j] = scoreSquare(sq[idx[j]], p, tolM, hit[j]);
        });
    for (auto& t : th) t.join();
    Score total;
    std::set<int> inCore, matched;
    for (size_t j = 0; j < idx.size(); ++j) {
        total.add(part[j]);
        for (int id : sq[idx[j]].bldInCore) inCore.insert(id);
        matched.insert(hit[j].begin(), hit[j].end());
    }
    // A mapped building counts once, matched by whichever square found it.
    total.bMapped = int(inCore.size());
    total.bMatched = 0;
    for (int id : matched) total.bMatched += inCore.count(id) ? 1 : 0;
    return total;
}

kdet::ClassicParams tune(const std::vector<Square>& sq, const kdet::ClassicParams& start,
                         void (*log)(const std::string&)) {
    kdet::ClassicParams best = start;
    auto say = [&](const std::string& s) { if (log) log(s); };
    struct Knob { const char* name; float kdet::ClassicParams::*f; int kdet::ClassicParams::*i; std::vector<double> v; };
    const std::vector<Knob> roadKnobs = {
        {"road_lum_max", &kdet::ClassicParams::roadLumMax, nullptr, {0.42, 0.50, 0.58, 0.66, 0.74}},
        {"road_sat_max", &kdet::ClassicParams::roadSatMax, nullptr, {30, 45, 60, 80}},
        {"road_lum_min", &kdet::ClassicParams::roadLumMin, nullptr, {0.10, 0.05}},
        {"road_close_m", &kdet::ClassicParams::roadCloseM, nullptr, {2.0, 3.0, 4.5}},
        {"road_aspect", &kdet::ClassicParams::roadAspect, nullptr, {3.0, 2.0}},
        {"road_width_min", &kdet::ClassicParams::roadWidthMin, nullptr, {2.5, 2.0}},
    };
    const std::vector<Knob> bldKnobs = {
        {"shadow_lum", &kdet::ClassicParams::shadowLum, nullptr, {0.16, 0.12, 0.08, 0.05}},
        {"bld_shadow_max", &kdet::ClassicParams::bldShadowMax, nullptr, {0.5, 0.7, 0.9}},
        {"bld_k", nullptr, &kdet::ClassicParams::bldK, {7, 10, 14}},
        {"bld_rect_min", &kdet::ClassicParams::bldRectMin, nullptr, {0.72, 0.65, 0.58}},
        {"bld_score_min", &kdet::ClassicParams::bldScoreMin, nullptr, {0.35, 0.28, 0.22}},
    };
    auto get = [](const kdet::ClassicParams& p, const Knob& k) { return k.f ? double(p.*(k.f)) : double(p.*(k.i)); };
    auto set = [](kdet::ClassicParams& p, const Knob& k, double v) {
        if (k.f) p.*(k.f) = float(v); else p.*(k.i) = int(std::lround(v));
    };
    auto search = [&](const std::vector<Knob>& knobs, bool roads) {
        auto f = [&](const kdet::ClassicParams& p) {
            const Score s = scoreClassic(sq, p, 0);
            return roads ? s.rF() : s.bF();
        };
        double bestF = f(best);
        say(std::string(roads ? "roads" : "buildings") + ": start F " + std::to_string(bestF).substr(0, 5));
        for (int pass = 0; pass < 2; ++pass) {
            bool moved = false;
            for (const Knob& k : knobs) {
                const double was = get(best, k);
                double keep = was;
                for (double v : k.v) {
                    if (std::fabs(v - was) < 1e-9) continue;
                    kdet::ClassicParams t = best;
                    set(t, k, v);
                    const double ft = f(t);
                    if (ft > bestF + 1e-4) { bestF = ft; keep = v; }
                }
                if (std::fabs(keep - was) > 1e-9) {
                    set(best, k, keep);
                    moved = true;
                    char b[160];
                    std::snprintf(b, sizeof b, "  %s %.3g -> %.3g: F %.3f", k.name, was, keep, bestF);
                    say(b);
                }
            }
            if (!moved) break;
        }
    };
    search(roadKnobs, true);
    search(bldKnobs, false);
    return best;
}

}  // namespace kknown
