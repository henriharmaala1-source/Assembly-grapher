#include "kestrel_map.hpp"
#include "kestrel_ui.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <set>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace kmap {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMPerDegLat = 111320.0;

// The ground station's palette and meanings (kestrel_gcs.cpp): the track is
// history (cyan), the aircraft its symbol colour, home green, a possible
// change a caution (amber).
const cv::Scalar INK{238, 234, 230}, DIM{150, 143, 136}, FAINT{98, 92, 87};
const cv::Scalar ACCENT{226, 200, 90}, YELLOW{36, 198, 250}, GOOD{120, 214, 70};
const cv::Scalar CHANGE{40, 172, 246}, FOG{40, 37, 34}, FOG_LINE{56, 52, 48};

// B612, with a one-pixel shadow so it reads over imagery. `sc` is the old
// Hershey scale, mapped to a pixel size.
void txt(cv::Mat& im, const std::string& s, int x, int y, double sc, const cv::Scalar& c, int th = 1) {
    const int px = std::max(11, int(std::lround(sc * 30)));
    const kui::Face f = th > 1 ? kui::SANS_BOLD : kui::SANS;
    kui::text(im, s, x + 1, y + 1, px, cv::Scalar(8, 8, 8), f);
    kui::text(im, s, x, y, px, c, f);
}

std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : s) {
        if (c == sep) { out.push_back(cur); cur.clear(); }
        else cur += c;
    }
    out.push_back(cur);
    return out;
}

// Fog: hatched, so "no imagery here" never reads as dark ground.
void fog(cv::Mat& im, const cv::Rect& r) {
    const cv::Rect R = r & cv::Rect(0, 0, im.cols, im.rows);
    if (R.empty()) return;
    cv::Mat a = im(R);
    a.setTo(FOG);
    for (int k = -a.rows; k < a.cols; k += 10) {
        // Anchored to the canvas, not the rectangle, so neighbouring fog joins up.
        const int off = (R.x + R.y) % 10;
        cv::line(a, {k - off, a.rows}, {k - off + a.rows, 0}, FOG_LINE, 1, cv::LINE_AA);
    }
}

// Alpha-blends a BGRA tile into `dst` at `at` (clipped).
void blit(cv::Mat& dst, const cv::Mat& bgra, const cv::Point& at) {
    const cv::Rect R = cv::Rect(at, bgra.size()) & cv::Rect(0, 0, dst.cols, dst.rows);
    if (R.empty()) return;
    for (int y = R.y; y < R.y + R.height; ++y) {
        const cv::Vec4b* s = bgra.ptr<cv::Vec4b>(y - at.y);
        cv::Vec3b* d = dst.ptr<cv::Vec3b>(y);
        for (int x = R.x; x < R.x + R.width; ++x) {
            const cv::Vec4b& p = s[x - at.x];
            if (p[3] == 255) { d[x] = cv::Vec3b(p[0], p[1], p[2]); continue; }
            if (p[3] == 0) continue;
            const float a = p[3] / 255.f;
            for (int c = 0; c < 3; ++c) d[x][c] = uchar(p[c] * a + d[x][c] * (1 - a));
        }
    }
}

std::string niceDate(const Layer& L) {
    return L.date.empty() || L.date == "unknown" ? std::string("date unknown") : L.date;
}
}  // namespace

cv::Point2d lonLatToWorld(double lat, double lon, double z) {
    const double n = 256.0 * std::pow(2.0, z);
    const double la = std::max(-85.05112878, std::min(85.05112878, lat)) * kPi / 180.0;
    return {(lon + 180.0) / 360.0 * n, (1.0 - std::asinh(std::tan(la)) / kPi) / 2.0 * n};
}

void worldToLatLon(const cv::Point2d& w, double z, double& lat, double& lon) {
    const double n = 256.0 * std::pow(2.0, z);
    lon = w.x / n * 360.0 - 180.0;
    lat = std::atan(std::sinh(kPi * (1.0 - 2.0 * w.y / n))) * 180.0 / kPi;
}

double metresPerPixel(double lat, double z) {
    return 156543.03392 * std::cos(lat * kPi / 180.0) / std::pow(2.0, z);
}

double fitZoom(double latMin, double lonMin, double latMax, double lonMax, int w, int h) {
    for (double z = 20; z > 1; z -= 0.25) {
        const cv::Point2d a = lonLatToWorld(latMax, lonMin, z), b = lonLatToWorld(latMin, lonMax, z);
        if (b.x - a.x <= w && b.y - a.y <= h) return z;
    }
    return 1;
}

// -------------------------------------------------------------- the folder
bool MapStore::open(const std::string& dir, std::string& why) {
    open_ = false;
    layers_.clear(); changes_.clear(); notes_.clear(); cache_.clear(); lru_.clear();
    dir_ = dir;
    std::ifstream f(dir + "/map.txt");
    if (!f) { why = "no map.txt in " + dir; return false; }
    std::string line;
    bool header = false;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::vector<std::string> t = split(line, '\t');
        if (t.empty() || t[0].empty()) continue;
        if (t[0] == "kestrel-map") { header = true; continue; }
        std::map<std::string, std::string> kv;
        for (size_t i = 1; i < t.size(); ++i) {
            const size_t eq = t[i].find('=');
            if (eq != std::string::npos) kv[t[i].substr(0, eq)] = t[i].substr(eq + 1);
        }
        if (t[0] == "area") {
            lat_ = std::atof(kv["lat"].c_str());
            lon_ = std::atof(kv["lon"].c_str());
            radiusKm_ = std::atof(kv["radius_km"].c_str());
            fetched_ = kv["fetched"];
        } else if (t[0] == "layer") {
            Layer L;
            L.name = kv["name"]; L.kind = kv["kind"]; L.dir = kv["dir"];
            if (!kv["ext"].empty()) L.ext = kv["ext"];
            L.date = kv["date"]; L.source = kv["source"]; L.quality = kv["quality"]; L.encoding = kv["encoding"];
            L.zmin = std::atoi(kv["zmin"].c_str()); L.zmax = std::atoi(kv["zmax"].c_str());
            if (!L.dir.empty() && L.zmax >= L.zmin) layers_.push_back(L);
        } else if (t[0] == "change") {
            Change c;
            c.areaM2 = std::atof(kv["area_m2"].c_str());
            c.label = kv["label"];
            for (const std::string& p : split(kv["ring"], ';')) {
                const size_t k = p.find(',');
                if (k != std::string::npos)
                    c.ring.push_back({std::atof(p.substr(0, k).c_str()), std::atof(p.substr(k + 1).c_str())});
            }
            if (c.ring.size() >= 3) changes_.push_back(c);
        } else if (t[0] == "note") {
            notes_.push_back(kv["text"]);
        }
    }
    if (!header) { why = dir + "/map.txt is not a kestrel map (no 'kestrel-map' line)"; return false; }
    if (layers_.empty()) { why = dir + "/map.txt lists no layers"; return false; }
    open_ = true;
    return true;
}

cv::Mat MapStore::tile(int li, int z, int x, int y) const {
    if (li < 0 || li >= int(layers_.size())) return {};
    const Key k{li, z, x, y};
    auto it = cache_.find(k);
    if (it != cache_.end()) {
        lru_.splice(lru_.begin(), lru_, it->second.second);
        return it->second.first;
    }
    const Layer& L = layers_[size_t(li)];
    char path[1024];
    std::snprintf(path, sizeof path, "%s/%s/%d/%d/%d.%s", dir_.c_str(), L.dir.c_str(), z, x, y, L.ext.c_str());
    // A missing tile is normal -- outside the fetched area, drawn as unknown --
    // so it is looked for first: imread would print a warning for each one.
    cv::Mat m;
    if (std::ifstream(path, std::ios::binary).good()) m = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (!m.empty()) {
        if (m.channels() == 3) cv::cvtColor(m, m, cv::COLOR_BGR2BGRA);
        else if (m.channels() == 1) cv::cvtColor(m, m, cv::COLOR_GRAY2BGRA);
        if (m.depth() != CV_8U) m.convertTo(m, CV_8U, 1.0 / 256);
    }
    lru_.push_front(k);
    cache_[k] = {m, lru_.begin()};
    while (lru_.size() > 400) { cache_.erase(lru_.back()); lru_.pop_back(); }
    return m;
}

bool MapStore::hasKind(const std::string& kind) const {
    for (const Layer& L : layers_)
        if (L.kind == kind) return true;
    return false;
}

int MapStore::elevationLayer(bool preferSurface) const {
    int bare = -1, surface = -1;
    for (size_t i = 0; i < layers_.size(); ++i) {
        if (layers_[i].kind != "elevation") continue;
        if (layers_[i].name == "dsm") surface = int(i);
        else if (bare < 0) bare = int(i);
    }
    return preferSurface && surface >= 0 ? surface : bare >= 0 ? bare : surface;
}

bool MapStore::elevation(int li, double lat, double lon, double& m) const {
    if (li < 0) return false;
    const Layer& L = layers_[size_t(li)];
    const int z = L.zmax;
    const cv::Point2d w = lonLatToWorld(lat, lon, z);
    // Bilinear over the four pixel centres around the point; each may sit in
    // a different tile.
    const double px = w.x - 0.5, py = w.y - 0.5;
    const double fx = std::floor(px), fy = std::floor(py);
    double acc = 0, wsum = 0;
    for (int dy = 0; dy < 2; ++dy)
        for (int dx = 0; dx < 2; ++dx) {
            const long gx = long(fx) + dx, gy = long(fy) + dy;
            const cv::Mat t = tile(li, z, int(gx / 256), int(gy / 256));
            if (t.empty()) continue;
            const cv::Vec4b p = t.at<cv::Vec4b>(int(gy % 256), int(gx % 256));
            if (p[3] == 0) continue;
            // terrarium: (R * 256 + G + B / 256) - 32768, stored BGR(A)
            const double h = (p[2] * 256.0 + p[1] + p[0] / 256.0) - 32768.0;
            const double wgt = (dx ? px - fx : 1 - (px - fx)) * (dy ? py - fy : 1 - (py - fy));
            acc += h * wgt;
            wsum += wgt;
        }
    if (wsum < 1e-6) return false;
    m = acc / wsum;
    return true;
}

// ------------------------------------------------------------- 2D imagery
namespace {

// Which imagery layer paints tile (z, x, y): the FRESHEST layer that is
// sharp enough here (its own zoom within one of this one) and has the tile;
// failing that, the sharpest layer that has anything, enlarged. Returns the
// layer and the BGRA 256x256 tile.
int pickTile(const MapStore& m, int z, int x, int y, cv::Mat& out, bool& enlarged, const std::string& kind) {
    const auto& Ls = m.layers();
    std::vector<int> order;
    for (size_t i = 0; i < Ls.size(); ++i)
        if (Ls[i].kind == kind) order.push_back(int(i));
    // Newest first ("unknown" sorts oldest), ties to the sharper.
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        const std::string da = Ls[size_t(a)].date == "unknown" ? "" : Ls[size_t(a)].date;
        const std::string db = Ls[size_t(b)].date == "unknown" ? "" : Ls[size_t(b)].date;
        if (da != db) return da > db;
        return Ls[size_t(a)].zmax > Ls[size_t(b)].zmax;
    });
    auto fetch = [&](int li, cv::Mat& t, bool& enl) {
        const Layer& L = Ls[size_t(li)];
        if (z < L.zmin) return false;
        if (z <= L.zmax) { t = m.tile(li, z, x, y); enl = false; return !t.empty(); }
        const int d = z - L.zmax;
        const cv::Mat p = m.tile(li, L.zmax, x >> d, y >> d);
        if (p.empty()) return false;
        const int sz = 256 >> d;
        if (sz < 1) return false;
        const cv::Rect sub((x & ((1 << d) - 1)) * sz, (y & ((1 << d) - 1)) * sz, sz, sz);
        cv::resize(p(sub), t, {256, 256}, 0, 0, cv::INTER_LINEAR);
        enl = true;
        return true;
    };
    for (int li : order) {
        if (z > Ls[size_t(li)].zmax + 1) continue;           // not sharp enough here
        cv::Mat t; bool enl = false;
        if (fetch(li, t, enl)) { out = t; enlarged = enl; return li; }
    }
    int best = -1;
    for (int li : order) {                                   // anything at all, sharpest first
        cv::Mat t; bool enl = false;
        if (!fetch(li, t, enl)) continue;
        if (best < 0 || Ls[size_t(li)].zmax > Ls[size_t(best)].zmax) { best = li; out = t; enlarged = enl; }
    }
    return best;
}

// The imagery alone, for a view, into `out`. Reports the layers used.
void drawImagery(cv::Mat& out, const MapStore& m, const View& v, std::set<int>& used, bool& anyEnlarged) {
    const int zi = std::max(0, std::min(22, int(std::floor(v.zoom + 1e-9))));
    const double scale = std::pow(2.0, v.zoom - zi);
    const cv::Point2d c = lonLatToWorld(v.lat, v.lon, zi);
    const double halfW = out.cols / 2.0 / scale, halfH = out.rows / 2.0 / scale;
    const int tx0 = int(std::floor((c.x - halfW) / 256)), tx1 = int(std::floor((c.x + halfW) / 256));
    const int ty0 = int(std::floor((c.y - halfH) / 256)), ty1 = int(std::floor((c.y + halfH) / 256));
    const int ntiles = 1 << zi;
    const std::string kind = v.streets && m.hasKind("streets") ? "streets" : "imagery";
    fog(out, {0, 0, out.cols, out.rows});
    for (int ty = ty0; ty <= ty1; ++ty) {
        if (ty < 0 || ty >= ntiles) continue;
        for (int tx = tx0; tx <= tx1; ++tx) {
            const int wx = ((tx % ntiles) + ntiles) % ntiles;
            cv::Mat t;
            bool enl = false;
            const int li = m.isOpen() ? pickTile(m, zi, wx, ty, t, enl, kind) : -1;
            if (li < 0) continue;
            used.insert(li);
            anyEnlarged = anyEnlarged || enl;
            const double sx = out.cols / 2.0 + (tx * 256.0 - c.x) * scale;
            const double sy = out.rows / 2.0 + (ty * 256.0 - c.y) * scale;
            const int x0 = int(std::floor(sx)), y0 = int(std::floor(sy));
            const int x1 = int(std::floor(sx + 256 * scale)), y1 = int(std::floor(sy + 256 * scale));
            if (x1 <= x0 || y1 <= y0) continue;
            cv::Mat r;
            cv::resize(t, r, {x1 - x0, y1 - y0}, 0, 0, scale > 1.0 ? cv::INTER_LINEAR : cv::INTER_AREA);
            blit(out, r, {x0, y0});
        }
    }
}

std::string layerLabel(const Layer& L) {
    std::string name = L.name == "sentinel2" ? "Sentinel-2 (10 m)"
                     : L.name == "hires" ? "high-res"
                     : L.name == "ortho" ? "your orthophoto" : L.name;
    if (L.kind == "streets") return "street map (Esri, OpenStreetMap contributors), fetched " + L.date;
    return name + ", " + niceDate(L);
}

}  // namespace

void drawGps(cv::Mat& out, const MapStore& m, const View& v, const Overlay& o, std::vector<std::string>& legend) {
    std::set<int> used;
    bool enlarged = false;
    drawImagery(out, m, v, used, enlarged);
    const double zoom = v.zoom;
    const cv::Point2d c = lonLatToWorld(v.lat, v.lon, zoom);
    auto P = [&](double lat, double lon) {
        const cv::Point2d w = lonLatToWorld(lat, lon, zoom);
        return cv::Point2f(float(out.cols / 2.0 + w.x - c.x), float(out.rows / 2.0 + w.y - c.y));
    };
    const double mpp = metresPerPixel(v.lat, zoom);

    // Possible change: outlined, never filled -- the photo under it is what
    // the operator needs to see, with the warning on top.
    int changesInView = 0;
    std::string changeLabel;
    for (const Change& ch : m.changes()) {
        std::vector<cv::Point> pts;
        bool inView = false;
        for (const cv::Point2d& p : ch.ring) {
            const cv::Point2f s = P(p.x, p.y);
            pts.push_back(s);
            if (s.x >= 0 && s.y >= 0 && s.x < out.cols && s.y < out.rows) inView = true;
        }
        if (!inView) continue;
        ++changesInView;
        changeLabel = ch.label;
        cv::polylines(out, pts, true, CHANGE, 2, cv::LINE_AA);
    }
    // The fetched area's edge: beyond it nothing was fetched at all.
    if (m.isOpen() && m.radiusKm() > 0) {
        const float r = float(m.radiusKm() * 1000.0 / mpp);
        const cv::Point2f a = P(m.areaLat(), m.areaLon());
        cv::ellipse(out, a, cv::Size2f(r, r), 0, 0, 360, FAINT, 1, cv::LINE_AA);
    }
    // Track, home, the aircraft and how far off it may be.
    if (o.track.size() > 1) {
        std::vector<cv::Point> pts;
        for (const cv::Point3d& p : o.track) pts.push_back(P(p.x, p.y));
        cv::polylines(out, pts, false, cv::Scalar(20, 20, 20), 4, cv::LINE_AA);
        cv::polylines(out, pts, false, ACCENT, 2, cv::LINE_AA);
    }
    if (o.haveHome) {
        const cv::Point2f h = P(o.homeLat, o.homeLon);
        cv::circle(out, h, 9, cv::Scalar(20, 20, 20), 3, cv::LINE_AA);
        cv::circle(out, h, 9, GOOD, 2, cv::LINE_AA);
        txt(out, "H", int(h.x) - 5, int(h.y) + 5, 0.4, GOOD, 1);
    }
    if (o.haveVehicle) {
        const cv::Point2f p = P(o.lat, o.lon);
        const float r = float(o.uncertaintyM / mpp);
        if (r > 3) {
            cv::Mat lay = out.clone();
            cv::circle(lay, p, int(r), YELLOW, cv::FILLED, cv::LINE_AA);
            cv::addWeighted(lay, 0.15, out, 0.85, 0, out);
            cv::circle(out, p, int(r), YELLOW, 1, cv::LINE_AA);
        }
        const cv::Point2f f(float(std::sin(o.yawRad)), float(-std::cos(o.yawRad)));
        const cv::Point2f s(float(std::cos(o.yawRad)), float(std::sin(o.yawRad)));
        const std::vector<cv::Point> tri{p + f * 14.f, p - f * 9.f + s * 9.f, p - f * 4.f, p - f * 9.f - s * 9.f};
        cv::fillPoly(out, std::vector<std::vector<cv::Point>>{tri}, o.vehicleFresh ? YELLOW : FAINT, cv::LINE_AA);
        cv::polylines(out, tri, true, cv::Scalar(20, 20, 20), 1, cv::LINE_AA);
    }
    // Scale bar.
    {
        double len = 1;
        for (double s : {1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000})
            if (s / mpp <= out.cols * 0.3) len = s;
        const int px = int(len / mpp);
        cv::line(out, {12, out.rows - 14}, {12 + px, out.rows - 14}, cv::Scalar(20, 20, 20), 4);
        cv::line(out, {12, out.rows - 14}, {12 + px, out.rows - 14}, INK, 2);
        txt(out, len >= 1000 ? std::to_string(int(len / 1000)) + " km" : std::to_string(int(len)) + " m",
            18 + px, out.rows - 9, 0.42, INK);
    }
    // The legend: every source on screen, with its date.
    legend.clear();
    for (int li : used) legend.push_back(layerLabel(m.layers()[size_t(li)]));
    if (enlarged) legend.push_back("(enlarged past its resolution in places)");
    if (v.streets && m.isOpen() && !m.hasKind("streets"))
        legend.push_back("no street map in this folder: fetch it again (--fetch-map) to add one");
    if (changesInView) legend.push_back(std::to_string(changesInView) + " outlined: " + changeLabel);
    if (!m.isOpen()) legend.push_back("no map folder: --tiles DIR (fetch one: --fetch-map)");
    else if (used.empty()) legend.push_back("no imagery here: outside the fetched area");
    if (o.haveVehicle && o.uncertaintyM > 0) legend.push_back(o.uncertaintyWhy);
}

// ------------------------------------------------------------------- 3D
void draw3d(cv::Mat& out, const MapStore& m, const View& v, const Overlay& o, double azDeg, double elDeg,
            double vexag, std::vector<std::string>& legend) {
    legend.clear();
    // Sky.
    for (int y = 0; y < out.rows; ++y) {
        const double t = double(y) / out.rows;
        cv::line(out, {0, y}, {out.cols, y}, cv::Scalar(70 + 60 * (1 - t), 50 + 40 * (1 - t), 35 + 20 * (1 - t)));
    }
    const int el = m.isOpen() ? m.elevationLayer(true) : -1;
    if (el < 0) {
        txt(out, m.isOpen() ? "no elevation in this map folder" : "no map folder: --tiles DIR",
            20, out.rows / 2, 0.55, INK);
        txt(out, "fetch one with --fetch-map (terrain comes free)", 20, out.rows / 2 + 26, 0.42, DIM);
        return;
    }
    const Layer& EL = m.layers()[size_t(el)];
    // The ground covered: what the 2D view at this zoom would show.
    const double span = std::max(200.0, metresPerPixel(v.lat, v.zoom) * std::min(out.cols, out.rows));
    const double lat0 = v.lat, lon0 = v.lon, cosl = std::cos(lat0 * kPi / 180.0);
    auto toLL = [&](double e, double n, double& la, double& lo) {
        la = lat0 + n / kMPerDegLat;
        lo = lon0 + e / (kMPerDegLat * cosl);
    };
    // The texture: the 2D imagery of exactly that square, no overlays.
    const int T = 512;
    cv::Mat tex(T, T, CV_8UC3);
    {
        View tv = v;
        tv.zoom = std::log2(156543.03392 * cosl / (span / T));
        std::set<int> used;
        bool enl = false;
        drawImagery(tex, m, tv, used, enl);
        for (int li : used) legend.push_back(layerLabel(m.layers()[size_t(li)]));
    }
    const int N = 72;
    std::vector<double> hgt(size_t((N + 1) * (N + 1)), std::nan(""));
    double hc = 0;
    bool haveC = m.elevation(el, lat0, lon0, hc);
    double hsum = 0; int hn = 0;
    for (int j = 0; j <= N; ++j)
        for (int i = 0; i <= N; ++i) {
            double la, lo, h;
            toLL(-span / 2 + span * i / N, span / 2 - span * j / N, la, lo);
            if (m.elevation(el, la, lo, h)) { hgt[size_t(j * (N + 1) + i)] = h; hsum += h; ++hn; }
        }
    if (!hn) { txt(out, "no elevation over this area", 20, out.rows / 2, 0.55, INK); return; }
    if (!haveC) hc = hsum / hn;
    // Camera: orbiting the centre, looking down at `elDeg`.
    const double az = azDeg * kPi / 180.0, elv = elDeg * kPi / 180.0, dist = span * 1.05;
    const cv::Vec3d target(0, 0, 0);
    const cv::Vec3d cam(dist * std::sin(az) * std::cos(elv), dist * std::cos(az) * std::cos(elv), dist * std::sin(elv));
    const cv::Vec3d fwd = cv::normalize(target - cam);
    const cv::Vec3d right = cv::normalize(fwd.cross(cv::Vec3d(0, 0, 1)));
    const cv::Vec3d up = right.cross(fwd);
    const double fpx = out.cols / 2.0 / std::tan(25.0 * kPi / 180.0);
    struct Pj { cv::Point2f s; double z; };
    auto project = [&](double e, double n, double hMsl, Pj& p) {
        const cv::Vec3d w(e, n, (hMsl - hc) * vexag);
        const cv::Vec3d d = w - cam;
        p.z = d.dot(fwd);
        if (p.z < 1.0) return false;
        p.s = cv::Point2f(float(out.cols / 2.0 + fpx * d.dot(right) / p.z),
                          float(out.rows / 2.0 - fpx * d.dot(up) / p.z));
        return true;
    };
    // Quads, far to near; each the colour of its texture patch, shaded by
    // its slope against a sun in the north-west.
    struct Quad { double z; std::vector<cv::Point> pts; cv::Scalar col; };
    std::vector<Quad> quads;
    quads.reserve(size_t(N * N));
    const cv::Vec3d sun = cv::normalize(cv::Vec3d(-0.5, 0.6, 0.8));
    const double cell = span / N;
    for (int j = 0; j < N; ++j)
        for (int i = 0; i < N; ++i) {
            const double h00 = hgt[size_t(j * (N + 1) + i)], h10 = hgt[size_t(j * (N + 1) + i + 1)];
            const double h01 = hgt[size_t((j + 1) * (N + 1) + i)], h11 = hgt[size_t((j + 1) * (N + 1) + i + 1)];
            if (std::isnan(h00) || std::isnan(h10) || std::isnan(h01) || std::isnan(h11)) continue;
            const double e0 = -span / 2 + cell * i, n0 = span / 2 - cell * j;
            Pj a, b, cc, d;
            if (!project(e0, n0, h00, a) || !project(e0 + cell, n0, h10, b) ||
                !project(e0 + cell, n0 - cell, h11, cc) || !project(e0, n0 - cell, h01, d))
                continue;
            const cv::Vec3d nrm = cv::normalize(cv::Vec3d((h00 - h10 + h01 - h11) * vexag / 2,
                                                          (h01 - h00 + h11 - h10) * vexag / 2, cell));
            const double shade = 0.55 + 0.45 * std::max(0.0, nrm.dot(sun));
            const cv::Vec3b t = tex.at<cv::Vec3b>(std::min(T - 1, int((j + 0.5) * T / N)),
                                                  std::min(T - 1, int((i + 0.5) * T / N)));
            quads.push_back({(a.z + b.z + cc.z + d.z) / 4,
                             {a.s, b.s, cc.s, d.s},
                             cv::Scalar(t[0] * shade, t[1] * shade, t[2] * shade)});
        }
    std::sort(quads.begin(), quads.end(), [](const Quad& x, const Quad& y) { return x.z > y.z; });
    for (const Quad& q : quads) cv::fillConvexPoly(out, q.pts, q.col, cv::LINE_AA);

    // The track and the aircraft, with a line down to the ground under it.
    // Drawn after the terrain, so they are never hidden by a hill: an aid to
    // reading the picture, not a visibility claim.
    auto en = [&](double la, double lo, double& e, double& n) {
        n = (la - lat0) * kMPerDegLat;
        e = (lo - lon0) * kMPerDegLat * cosl;
    };
    if (o.track.size() > 1) {
        std::vector<cv::Point> pts;
        for (const cv::Point3d& p : o.track) {
            double e, n; Pj q;
            en(p.x, p.y, e, n);
            if (project(e, n, p.z, q)) pts.push_back(q.s);
        }
        if (pts.size() > 1) {
            cv::polylines(out, pts, false, cv::Scalar(20, 20, 20), 4, cv::LINE_AA);
            cv::polylines(out, pts, false, ACCENT, 2, cv::LINE_AA);
        }
    }
    if (o.haveVehicle) {
        double e, n, g;
        en(o.lat, o.lon, e, n);
        Pj top, foot;
        const bool haveG = m.elevation(el, o.lat, o.lon, g);
        if (project(e, n, o.altMsl, top)) {
            if (haveG && project(e, n, g, foot)) cv::line(out, top.s, foot.s, YELLOW, 1, cv::LINE_AA);
            cv::circle(out, top.s, 7, cv::Scalar(20, 20, 20), cv::FILLED, cv::LINE_AA);
            cv::circle(out, top.s, 5, o.vehicleFresh ? YELLOW : FAINT, cv::FILLED, cv::LINE_AA);
            if (haveG) {
                char b[64];
                std::snprintf(b, sizeof b, "%.0f m above terrain", o.altMsl - g);
                txt(out, b, int(top.s.x) + 10, int(top.s.y) - 8, 0.42, INK);
            }
        }
    }
    const bool surface = EL.name == "dsm";
    legend.insert(legend.begin(), std::string("3D, vertical x") + (vexag == std::floor(vexag) ?
                  std::to_string(int(vexag)) : cv::format("%.1f", vexag)) + ", " +
                  (surface ? "your surface model: trees, buildings in it"
                           : "BARE EARTH: no trees, no buildings"));
}

}  // namespace kmap
