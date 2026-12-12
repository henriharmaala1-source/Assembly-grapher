// The ground station's detection engine: see map_detect.hpp.
#include "map_detect.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

#include <opencv2/imgproc.hpp>
#if KESTREL_HAVE_DNN
#include <opencv2/dnn.hpp>
#endif

namespace kdet {
namespace {

constexpr double kPi = 3.14159265358979323846;

double polyArea(const std::vector<cv::Point2f>& p) { return std::fabs(cv::contourArea(p)); }

cv::Point2f centroidOf(const std::vector<cv::Point2f>& p) {
    const cv::Moments m = cv::moments(p);
    if (std::fabs(m.m00) > 1e-6) return {float(m.m10 / m.m00), float(m.m01 / m.m00)};
    cv::Point2f c(0, 0);
    for (const cv::Point2f& q : p) c += q;
    return p.empty() ? c : c * (1.f / float(p.size()));
}

std::string utcNow() {
    // To the millisecond, and a counter: two scans in one second are two runs.
    static std::atomic<int> n{0};
    const auto now = std::chrono::system_clock::now();
    const int ms = int(std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
    const std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm g{};
#if defined(_WIN32)
    gmtime_s(&g, &t);
#else
    gmtime_r(&t, &g);
#endif
    char b[32], o[64];
    std::strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%S", &g);
    std::snprintf(o, sizeof o, "%s.%03dZ-%d", b, ms, ++n);
    return o;
}

cv::Mat disc(double radiusPx) {
    const int r = std::max(1, int(std::lround(radiusPx)));
    return cv::getStructuringElement(cv::MORPH_ELLIPSE, {2 * r + 1, 2 * r + 1});
}

// Regions of a mask, clipped to `core`, as polygons in square pixels.
void regionsOf(const cv::Mat& mask, const cv::Rect& core, double minAreaPx, const std::string& cls, float score,
               double simplifyPx, std::vector<PixelObject>& out) {
    cv::Mat m = cv::Mat::zeros(mask.size(), CV_8U);
    mask(core).copyTo(m(core));
    std::vector<std::vector<cv::Point>> cs;
    cv::findContours(m, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& c : cs) {
        if (std::fabs(cv::contourArea(c)) < minAreaPx) continue;
        std::vector<cv::Point> s;
        cv::approxPolyDP(c, s, simplifyPx, true);
        if (s.size() < 3) continue;
        PixelObject o;
        o.cls = cls; o.score = score; o.region = true;
        for (const cv::Point& p : s) o.poly.push_back(cv::Point2f(float(p.x), float(p.y)));
        out.push_back(std::move(o));
    }
}

}  // namespace

// ------------------------------------------------------------- classes
std::string canonicalClass(const std::string& label) {
    std::string l = label;
    for (char& ch : l) ch = char(std::tolower(static_cast<unsigned char>(ch)));
    auto has = [&](const char* k) { return l.find(k) != std::string::npos; };
    if (has("vehicle") || has("car") || has("truck") || has("van") || has("bus")) return "car";
    if (has("build") || has("house") || has("roof") || has("hut")) return "building";
    if (has("road") || has("street") || has("highway")) return "road";
    if (has("tree") || has("forest") || has("wood")) return "tree";
    if (has("water") || has("pool") || has("lake") || has("river")) return "water";
    return label;
}

cv::Scalar classColour(const std::string& cls) {
    if (cls == "building") return {40, 150, 255};
    if (cls == "car") return {255, 90, 255};
    if (cls == "road") return {215, 185, 140};
    if (cls == "tree") return {70, 205, 70};
    if (cls == "water") return {235, 150, 40};
    return {60, 225, 240};
}

// ------------------------------------------------------------- classic
// THE RULES, in metres so they mean the same at any resolution:
//   vegetation  excess green, chromatic (2G - R - B) / (R + G + B)
//   tree        vegetation that is dark or rough; grass is neither
//   water       blue over green over red, dark, smooth
//   road        grey paving, closed over its cars and markings, 3-30 m wide
//               and at least 3x as long -- a car park is not a road
//   building    a colour region (k-means in Lab) that is compact, roughly
//               rectangular, 20-2500 m2, not vegetation or road, scored up
//               when a shadow lies against it
//   car         a car-sized rectangle (3.2-6.2 x 1.4-2.8 m) that stands out
//               from its surroundings on or beside paving
std::vector<PixelObject> classicDetect(const cv::Mat& bgr, const cv::Mat& validIn, double mpp, const cv::Rect& core,
                                       const ClassicParams& prm) {
    std::vector<PixelObject> out;
    if (bgr.empty()) return out;
    const double px = 1.0 / std::max(1e-3, mpp);           // pixels per metre
    cv::Mat valid = validIn.empty() ? cv::Mat(bgr.size(), CV_8U, cv::Scalar(255)) : validIn;
    cv::Mat validIn1;
    cv::erode(valid, validIn1, disc(1.0 * px));

    cv::Mat f;
    bgr.convertTo(f, CV_32F, 1.0 / 255.0);
    std::vector<cv::Mat> ch;
    cv::split(f, ch);
    const cv::Mat& B = ch[0];
    const cv::Mat& G = ch[1];
    const cv::Mat& R = ch[2];
    cv::Mat sum = B + G + R + 1e-3f;
    cv::Mat exg = (2 * G - R - B) / sum;
    cv::Mat lum = sum / 3.f;
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    std::vector<cv::Mat> hs;
    cv::split(hsv, hs);
    const cv::Mat& S = hs[1];
    // Texture: local standard deviation of brightness over ~1.5 m.
    cv::Mat mu, mu2, tex;
    const int k = std::max(3, int(1.5 * px) | 1);
    cv::blur(lum, mu, {k, k});
    cv::blur(lum.mul(lum), mu2, {k, k});
    cv::sqrt(cv::max(mu2 - mu.mul(mu), 0), tex);

    cv::Mat veg = (exg > prm.vegExg) & valid;
    // A canopy is ROUGH and darker than a lawn: leaves, gaps and self-shadow
    // over ~1.5 m (texture 0.10 against grass's 0.015, measured).
    cv::Mat tree = veg & (tex > prm.treeTex) & (lum < prm.treeLum);
    cv::morphologyEx(tree, tree, cv::MORPH_CLOSE, disc(0.5 * px));
    cv::morphologyEx(tree, tree, cv::MORPH_OPEN, disc(0.8 * px));
    cv::Mat water = (B > G + 0.015f) & (G > R) & (lum < 0.40f) & (tex < 0.03f) & ~veg & valid;
    cv::morphologyEx(water, water, cv::MORPH_OPEN, disc(1.0 * px));

    // CARRIAGEWAY: grey and DARK -- asphalt, not the light concrete of
    // pavements and paths (0.22 against 0.62), and less coloured than a slate
    // roof. Paths join houses to the street; were they paving here, every
    // house would be part of the road network.
    cv::Mat grey = (S < prm.roadSatMax) & ~veg & (lum > prm.roadLumMin) & (lum < prm.roadLumMax) & valid;
    // Close over cars and lane markings, open away thin strips, then keep
    // what is long and narrow.
    cv::Mat paved;
    cv::morphologyEx(grey, paved, cv::MORPH_CLOSE, disc(prm.roadCloseM * px));
    cv::morphologyEx(paved, paved, cv::MORPH_OPEN, disc(1.4 * px));
    cv::Mat road = cv::Mat::zeros(bgr.size(), CV_8U);
    {
        cv::Mat lab;
        const int n = cv::connectedComponents(paved, lab, 8, CV_32S);
        std::vector<std::vector<cv::Point>> cs;
        cv::Mat tmp = paved.clone();
        cv::findContours(tmp, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
        (void)n;
        for (const auto& c : cs) {
            const double A = std::fabs(cv::contourArea(c)), P = cv::arcLength(c, true);
            if (A < 30.0 * px * px || P <= 0) continue;
            const double widthM = 2.0 * A / P / px, lengthM = 0.5 * P / px;
            if (widthM < prm.roadWidthMin || widthM > prm.roadWidthMax || lengthM < prm.roadAspect * widthM) continue;
            cv::drawContours(road, std::vector<std::vector<cv::Point>>{c}, 0, cv::Scalar(255), cv::FILLED);
        }
        road &= paved;
    }

    regionsOf(road & validIn1, core, 40.0 * px * px, "road", 0.6f, 0.6 * px, out);
    regionsOf(tree & validIn1, core, 6.0 * px * px, "tree", 0.6f, 0.4 * px, out);
    regionsOf(water & validIn1, core, 40.0 * px * px, "water", 0.5f, 0.8 * px, out);

    // Shadows: dark, unsaturated-or-not, not vegetation-bright.
    cv::Mat shadow = (lum < prm.shadowLum) & valid;

    // --- buildings: colour regions, compact and rectangular.
    {
        cv::Mat sm;
        cv::medianBlur(bgr, sm, std::max(3, int(0.5 * px) | 1));
        cv::Mat lab8, lab;
        cv::cvtColor(sm, lab8, cv::COLOR_BGR2Lab);
        lab8.convertTo(lab, CV_32F);
        // k-means on a sample, then every pixel to its nearest centre.
        cv::Mat samples;
        for (int y = 0; y < lab.rows; y += 4)
            for (int x = 0; x < lab.cols; x += 4)
                if (valid.at<uchar>(y, x)) samples.push_back(lab.at<cv::Vec3f>(y, x));
        const int K = std::max(2, prm.bldK);
        if (samples.rows > K * 20) {
            samples = samples.reshape(1, samples.rows);
            cv::Mat lbl, centres;
            cv::setRNGSeed(12345);
            cv::kmeans(samples, K, lbl, cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 12, 1.0),
                       2, cv::KMEANS_PP_CENTERS, centres);
            cv::Mat assign(lab.size(), CV_8U);
            for (int y = 0; y < lab.rows; ++y)
                for (int x = 0; x < lab.cols; ++x) {
                    const cv::Vec3f& p = lab.at<cv::Vec3f>(y, x);
                    int best = 0; float bd = 1e30f;
                    for (int c = 0; c < K; ++c) {
                        const float* q = centres.ptr<float>(c);
                        const float d = (p[0] - q[0]) * (p[0] - q[0]) + (p[1] - q[1]) * (p[1] - q[1]) +
                                        (p[2] - q[2]) * (p[2] - q[2]);
                        if (d < bd) { bd = d; best = c; }
                    }
                    assign.at<uchar>(y, x) = uchar(best);
                }
            const cv::Mat notBuilding = veg | road | water;
            for (int c = 0; c < K; ++c) {
                cv::Mat m = (assign == c) & valid;
                cv::morphologyEx(m, m, cv::MORPH_OPEN, disc(0.5 * px));
                cv::morphologyEx(m, m, cv::MORPH_CLOSE, disc(0.8 * px));
                std::vector<std::vector<cv::Point>> cs;
                cv::findContours(m, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
                for (const auto& cont : cs) {
                    const double A = std::fabs(cv::contourArea(cont));
                    const double Am = A / (px * px);
                    if (Am < 20.0 || Am > 2500.0) continue;
                    const cv::RotatedRect rr = cv::minAreaRect(cont);
                    const double w = std::min(rr.size.width, rr.size.height) / px;
                    const double l = std::max(rr.size.width, rr.size.height) / px;
                    if (w < 3.0 || l / std::max(0.1, w) > 4.0) continue;
                    const double rect = A / std::max(1.0, double(rr.size.area()));
                    if (rect < prm.bldRectMin) continue;
                    // What it is not.
                    cv::Mat inside = cv::Mat::zeros(bgr.size(), CV_8U);
                    cv::drawContours(inside, std::vector<std::vector<cv::Point>>{cont}, 0, cv::Scalar(255),
                                     cv::FILLED);
                    const double n = cv::countNonZero(inside);
                    if (n < 1) continue;
                    if (cv::countNonZero(inside & notBuilding) > 0.3 * n) continue;
                    if (cv::countNonZero(inside & shadow) > prm.bldShadowMax * n) continue;   // a shadow is not a roof
                    // A shadow against it: a ring 0.5-2 m out.
                    cv::Mat ring;
                    cv::dilate(inside, ring, disc(2.0 * px));
                    ring &= ~inside;
                    const double rn = std::max(1, cv::countNonZero(ring));
                    const double shadowFrac = cv::countNonZero(ring & shadow) / rn;
                    // Contrast with the ring.
                    const double ci = cv::mean(lum, inside)[0], co = cv::mean(lum, ring)[0];
                    const double contrast = std::min(1.0, std::fabs(ci - co) / 0.15);
                    const float score = float(0.45 * std::min(1.0, (rect - prm.bldRectMin) / 0.2) +
                                              0.30 * std::min(1.0, shadowFrac / 0.15) + 0.25 * contrast);
                    if (score < prm.bldScoreMin) continue;
                    PixelObject o;
                    o.cls = "building";
                    o.score = score;
                    cv::Point2f pts[4];
                    rr.points(pts);
                    o.poly.assign(pts, pts + 4);
                    out.push_back(std::move(o));
                }
            }
        }
    }

    // --- cars: only where the imagery can show one (~0.6 m/px or finer).
    if (mpp <= 0.6) {
        // A CAR IS A PATCH OF NOT-ASPHALT INSIDE THE CARRIAGEWAY. The
        // carriageway is closed wide enough to take in cars parked at its
        // edge; inside it, anything bright, coloured, or darker than the
        // asphalt around it -- but not as dark as a shadow -- is a candidate.
        // (Standing out from the background near a road is not enough: the
        // pavement beside it does too, and swallows the cars against it.)
        cv::Mat hull;
        cv::morphologyEx(road, hull, cv::MORPH_CLOSE, disc(3.0 * px));
        cv::Mat bg;
        const int kb = std::max(5, int(7.0 * px) | 1);
        cv::Mat lum8;
        lum.convertTo(lum8, CV_8U, 255.0);
        cv::medianBlur(lum8, bg, std::min(255, kb));
        cv::Mat bgf;
        bg.convertTo(bgf, CV_32F, 1.0 / 255.0);
        cv::Mat diff = cv::abs(lum - bgf);
        cv::Mat blob = hull & valid & ~veg & ((lum > 0.42f) | (S >= 30) | ((diff > 0.06f) & (lum > 0.115f)));
        // OPENED FIRST, by a 1.1 m disc: a lane line or a zebra stripe (~0.5 m
        // wide) cannot hold it, a car (~1.8 m) can. Closing first fused a
        // crossing's stripes into one block, which the opening then kept --
        // cars beside it vanished into a 21 x 12 m "object".
        cv::morphologyEx(blob, blob, cv::MORPH_OPEN, disc(0.55 * px));
        cv::morphologyEx(blob, blob, cv::MORPH_CLOSE, disc(0.25 * px));
        std::vector<std::vector<cv::Point>> cs;
        cv::findContours(blob, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (const auto& c : cs) {
            const double A = std::fabs(cv::contourArea(c)) / (px * px);
            if (A < 3.0 || A > 16.0) continue;
            const cv::RotatedRect rr = cv::minAreaRect(c);
            const double w = std::min(rr.size.width, rr.size.height) / px;
            const double l = std::max(rr.size.width, rr.size.height) / px;
            if (l < 3.2 || l > 6.2 || w < 1.4 || w > 2.8) continue;
            const double fill = A * px * px / std::max(1.0, double(rr.size.area()));
            if (fill < 0.6) continue;
            PixelObject o;
            o.cls = "car";
            o.score = float(std::min(1.0, 0.4 + 0.6 * (fill - 0.6) / 0.3));
            cv::Point2f pts[4];
            rr.points(pts);
            o.poly.assign(pts, pts + 4);
            out.push_back(std::move(o));
        }
    }
    return out;
}

namespace {

class ClassicDetector : public Detector {
public:
    ClassicDetector() = default;
    ClassicDetector(const ClassicParams& p, bool tuned) : p_(p), tuned_(tuned) {}
    std::string name() const override { return tuned_ ? "classic (tuned for this folder)" : "classic"; }
    std::vector<PixelObject> detect(const cv::Mat& bgr, const cv::Mat& valid, double mpp,
                                    const cv::Rect& core) override {
        return classicDetect(bgr, valid, mpp, core, p_);
    }
private:
    ClassicParams p_;
    bool tuned_ = false;
};

#if KESTREL_HAVE_DNN
// Ultralytics' export: [1, 4 + C, N] boxes, or [1, 4 + C + 1, N] oriented
// boxes with the angle (radians) last. Centre/size in input pixels.
class OnnxDetector : public Detector {
public:
    bool open(const std::string& path, const std::string& labels, std::string& why) {
        try {
            net_ = cv::dnn::readNetFromONNX(path);
        } catch (const cv::Exception& e) {
            why = "could not read " + path + ": " + e.what();
            return false;
        }
        if (net_.empty()) { why = "could not read " + path; return false; }
        if (!labels.empty()) {
            std::ifstream f(labels);
            if (!f) { why = "no labels file " + labels; return false; }
            std::string l;
            while (std::getline(f, l)) {
                while (!l.empty() && (l.back() == '\r' || l.back() == ' ')) l.pop_back();
                if (!l.empty()) labels_.push_back(l);
            }
        }
        name_ = std::filesystem::path(path).filename().string();
        return true;
    }
    std::string name() const override { return name_; }
    double wantMpp() const override { return 0.3; }
    std::vector<PixelObject> detect(const cv::Mat& bgr, const cv::Mat&, double, const cv::Rect&) override {
        std::vector<PixelObject> out;
        cv::Mat in;
        cv::resize(bgr, in, {inp_, inp_}, 0, 0, cv::INTER_AREA);
        net_.setInput(cv::dnn::blobFromImage(in, 1.0 / 255.0, {inp_, inp_}, cv::Scalar(), true));
        cv::Mat o = net_.forward();
        if (o.dims != 3 || o.size[0] != 1) return out;
        const int C = o.size[1], N = o.size[2];
        const int nl = int(labels_.size());
        const bool obb = nl > 0 ? C == 5 + nl : false;
        const int nc = nl > 0 ? nl : C - 4;
        if (nc <= 0 || (nl > 0 && C != 4 + nl && C != 5 + nl)) return out;
        const cv::Mat m(C, N, CV_32F, o.ptr<float>());
        const float sc = float(bgr.cols) / float(inp_);
        std::map<int, std::vector<cv::RotatedRect>> rrs;
        std::map<int, std::vector<float>> scs;
        for (int i = 0; i < N; ++i) {
            int best = -1; float bs = 0.f;
            for (int c = 0; c < nc; ++c) {
                const float s = m.at<float>(4 + c, i);
                if (s > bs) { bs = s; best = c; }
            }
            if (bs < 0.3f) continue;
            const float cx = m.at<float>(0, i) * sc, cy = m.at<float>(1, i) * sc;
            const float w = m.at<float>(2, i) * sc, h = m.at<float>(3, i) * sc;
            const float ang = obb ? m.at<float>(4 + nc, i) * float(180.0 / kPi) : 0.f;
            rrs[best].push_back(cv::RotatedRect({cx, cy}, {w, h}, ang));
            scs[best].push_back(bs);
        }
        for (auto& kv : rrs) {
            std::vector<int> keep;
            cv::dnn::NMSBoxes(kv.second, scs[kv.first], 0.3f, 0.45f, keep);
            for (int j : keep) {
                PixelObject p;
                p.cls = canonicalClass(kv.first < nl ? labels_[size_t(kv.first)] : "class " + std::to_string(kv.first));
                p.score = scs[kv.first][size_t(j)];
                cv::Point2f pts[4];
                kv.second[size_t(j)].points(pts);
                p.poly.assign(pts, pts + 4);
                out.push_back(std::move(p));
            }
        }
        return out;
    }
private:
    cv::dnn::Net net_;
    std::vector<std::string> labels_;
    std::string name_;
    int inp_ = 640;
};
#endif

}  // namespace

std::unique_ptr<Detector> makeDetectorFor(const std::string& mapDir, const std::string& spec,
                                          const std::string& labels, std::string& why) {
    if (spec.empty() || spec == "classic") {
        ClassicParams p;
        const bool tuned = !mapDir.empty() && p.load(mapDir + "/classic.txt");
        return std::unique_ptr<Detector>(new ClassicDetector(tuned ? p : ClassicParams(), tuned));
    }
    return makeDetector(spec, labels, why);
}

std::unique_ptr<Detector> makeDetector(const std::string& spec, const std::string& labels, std::string& why) {
    if (spec.empty() || spec == "classic") return std::unique_ptr<Detector>(new ClassicDetector());
#if KESTREL_HAVE_DNN
    std::unique_ptr<OnnxDetector> d(new OnnxDetector());
    if (!d->open(spec, labels, why)) return nullptr;
    return std::unique_ptr<Detector>(d.release());
#else
    (void)labels;
    why = "this build has no OpenCV dnn module: only the built-in 'classic' detector";
    return nullptr;
#endif
}

// ------------------------------------------------------------- plan
Plan planScan(const kmap::MapStore& m, double latA, double lonA, double latB, double lonB, int zoomOverride,
              int maxSquares) {
    Plan p;
    p.lat0 = std::min(latA, latB); p.lat1 = std::max(latA, latB);
    p.lon0 = std::min(lonA, lonB); p.lon1 = std::max(lonA, lonB);
    if (!m.isOpen()) { p.why = "no map folder (--tiles DIR)"; return p; }
    const double clat = 0.5 * (p.lat0 + p.lat1), clon = 0.5 * (p.lon0 + p.lon1);
    // THE SHARPEST IMAGERY PRESENT HERE: a finer layer that has no tile under
    // the box is no use to it.
    int best = -1, bestZ = -1, anyBest = -1, anyZ = -1;
    for (int li = 0; li < int(m.layers().size()); ++li) {
        const kmap::Layer& L = m.layers()[size_t(li)];
        if (L.kind != "imagery") continue;
        if (L.zmax > anyZ) { anyZ = L.zmax; anyBest = li; }
        const cv::Point2d w = kmap::lonLatToWorld(clat, clon, L.zmax);
        if (!m.tile(li, L.zmax, int(std::floor(w.x / 256)), int(std::floor(w.y / 256))).empty() && L.zmax > bestZ) {
            bestZ = L.zmax; best = li;
        }
    }
    if (best < 0) best = anyBest;
    if (best < 0) { p.why = "the map folder has no imagery layer"; return p; }
    const kmap::Layer& L = m.layers()[size_t(best)];
    p.layer = best;
    p.zoom = zoomOverride > 0 ? std::max(L.zmin, std::min(L.zmax, zoomOverride)) : L.zmax;
    const int S = p.squarePx, O = p.overlapPx, step = S - O;
    std::string note;
    for (;;) {
        const cv::Point2d a = kmap::lonLatToWorld(p.lat1, p.lon0, p.zoom), b = kmap::lonLatToWorld(p.lat0, p.lon1, p.zoom);
        const double wpx = b.x - a.x, hpx = b.y - a.y;
        const int nx = std::max(1, int(std::ceil((wpx - O) / step))), ny = std::max(1, int(std::ceil((hpx - O) / step)));
        if (nx * ny > maxSquares && p.zoom > L.zmin) {
            --p.zoom;
            note = "box too large for the finest zoom: scanned coarser, z" + std::to_string(p.zoom);
            continue;
        }
        if (wpx < 16 || hpx < 16) { p.why = "box too small: draw at least a few pixels of imagery"; return p; }
        if (nx * ny > maxSquares) {
            p.why = "box too large: " + std::to_string(nx * ny) + " squares (most " + std::to_string(maxSquares) + ")";
            return p;
        }
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                const double x = std::floor(a.x) + i * step, y = std::floor(a.y) + j * step;
                p.squares.push_back({x, y, double(S), double(S)});
                const double cx0 = std::max(a.x, i == 0 ? x : x + O / 2.0);
                const double cx1 = std::min(b.x, i == nx - 1 ? x + S : x + S - O / 2.0);
                const double cy0 = std::max(a.y, j == 0 ? y : y + O / 2.0);
                const double cy1 = std::min(b.y, j == ny - 1 ? y + S : y + S - O / 2.0);
                p.cores.push_back({cx0, cy0, std::max(0.0, cx1 - cx0), std::max(0.0, cy1 - cy0)});
            }
        break;
    }
    p.mpp = kmap::metresPerPixel(clat, p.zoom);
    p.ok = true;
    p.why = note;
    return p;
}

void stitch(const kmap::MapStore& m, int layer, int zoom, const cv::Rect2d& sq, cv::Mat& bgr, cv::Mat& valid) {
    const int S = int(sq.width), x0 = int(std::floor(sq.x)), y0 = int(std::floor(sq.y));
    bgr = cv::Mat(S, S, CV_8UC3, cv::Scalar(0, 0, 0));
    valid = cv::Mat::zeros(S, S, CV_8U);
    const int n = 1 << zoom;
    for (int ty = int(std::floor(y0 / 256.0)); ty <= int(std::floor((y0 + S - 1) / 256.0)); ++ty)
        for (int tx = int(std::floor(x0 / 256.0)); tx <= int(std::floor((x0 + S - 1) / 256.0)); ++tx) {
            if (ty < 0 || ty >= n) continue;
            const int wx = ((tx % n) + n) % n;
            cv::Mat t = m.tile(layer, zoom, wx, ty);
            if (t.empty()) continue;
            if (t.cols != 256 || t.rows != 256) cv::resize(t, t, {256, 256}, 0, 0, cv::INTER_AREA);
            const cv::Rect tr(tx * 256, ty * 256, 256, 256), sr(x0, y0, S, S);
            const cv::Rect ov = tr & sr;
            if (ov.empty()) continue;
            const cv::Mat src = t(cv::Rect(ov.x - tr.x, ov.y - tr.y, ov.width, ov.height));
            const cv::Rect dst(ov.x - x0, ov.y - y0, ov.width, ov.height);
            std::vector<cv::Mat> c;
            cv::split(src, c);
            cv::Mat rgb;
            cv::merge(std::vector<cv::Mat>{c[0], c[1], c[2]}, rgb);
            rgb.copyTo(bgr(dst));
            cv::Mat a = c.size() > 3 ? (c[3] > 0) : cv::Mat(src.size(), CV_8U, cv::Scalar(255));
            a.copyTo(valid(dst));
        }
}

// ------------------------------------------------------------- store
namespace {

std::string esc(const std::string& s) {
    std::string o;
    for (char c : s) {
        if (c == '"' || c == '\\') o += '\\';
        if (c == '\n' || c == '\r') continue;
        o += c;
    }
    return o;
}

std::string ringJson(const std::vector<cv::Point2d>& ring) {
    std::ostringstream s;
    s.precision(9);
    s << "[[";
    for (size_t i = 0; i <= ring.size(); ++i) {
        const cv::Point2d& p = ring[i % ring.size()];
        s << (i ? "," : "") << "[" << p.y << "," << p.x << "]";
    }
    s << "]]";
    return s.str();
}

std::string strOf(const std::string& line, const std::string& key) {
    const std::string k = "\"" + key + "\":\"";
    const size_t a = line.find(k);
    if (a == std::string::npos) return "";
    std::string v;
    for (size_t i = a + k.size(); i < line.size() && line[i] != '"'; ++i) {
        if (line[i] == '\\' && i + 1 < line.size()) ++i;
        v += line[i];
    }
    return v;
}

double numOf(const std::string& line, const std::string& key, double dflt = 0) {
    const std::string k = "\"" + key + "\":";
    const size_t a = line.find(k);
    if (a == std::string::npos) return dflt;
    return std::atof(line.c_str() + a + k.size());
}

std::vector<cv::Point2d> ringOf(const std::string& line) {
    std::vector<cv::Point2d> r;
    const size_t a = line.find("\"coordinates\":");
    if (a == std::string::npos) return r;
    std::vector<double> v;
    const char* p = line.c_str() + a + 14;
    while (*p) {
        if ((*p >= '0' && *p <= '9') || *p == '-' || *p == '.') {
            char* e = nullptr;
            v.push_back(std::strtod(p, &e));
            p = e;
        } else if (*p == '}') {
            break;
        } else {
            ++p;
        }
    }
    for (size_t i = 0; i + 1 < v.size(); i += 2) r.push_back({v[i + 1], v[i]});   // (lat, lon)
    if (r.size() > 1 && r.front() == r.back()) r.pop_back();
    return r;
}

bool insideBox(const Scan& s, const cv::Point2d& ll) {
    return ll.x >= s.lat0 && ll.x <= s.lat1 && ll.y >= s.lon0 && ll.y <= s.lon1;
}

cv::Point2d centreOf(const std::vector<cv::Point2d>& r) {
    cv::Point2d c(0, 0);
    for (const cv::Point2d& p : r) c += p;
    return r.empty() ? c : c * (1.0 / double(r.size()));
}

std::vector<cv::Point2d> boxRing(double lat0, double lon0, double lat1, double lon1) {
    return {{lat0, lon0}, {lat0, lon1}, {lat1, lon1}, {lat1, lon0}};
}

}  // namespace

std::string ObjectStore::path() const { return dir_ + "/objects/objects.geojson"; }

bool ObjectStore::load(const std::string& mapDir) {
    dir_ = mapDir;
    objects_.clear();
    scans_.clear();
    std::ifstream f(path());
    if (!f) return true;                      // nothing scanned yet
    std::string line;
    bool header = false;
    while (std::getline(f, line)) {
        if (line.find("\"FeatureCollection\"") != std::string::npos) { header = true; continue; }
        if (line.find("\"Feature\"") == std::string::npos) continue;
        const std::string kind = strOf(line, "kind");
        const std::vector<cv::Point2d> ring = ringOf(line);
        if (ring.size() < 3) continue;
        if (kind == "scan") {
            Scan s;
            s.run = strOf(line, "run"); s.detector = strOf(line, "detector");
            s.layer = strOf(line, "layer"); s.date = strOf(line, "date");
            s.zoom = int(numOf(line, "zoom")); s.mpp = numOf(line, "mpp"); s.squares = int(numOf(line, "squares"));
            s.lat0 = s.lat1 = ring[0].x; s.lon0 = s.lon1 = ring[0].y;
            for (const cv::Point2d& p : ring) {
                s.lat0 = std::min(s.lat0, p.x); s.lat1 = std::max(s.lat1, p.x);
                s.lon0 = std::min(s.lon0, p.y); s.lon1 = std::max(s.lon1, p.y);
            }
            scans_.push_back(s);
        } else if (kind == "no_imagery") {
            const std::string run = strOf(line, "run");
            for (Scan& s : scans_) if (s.run == run) s.noImagery.push_back(ring);
        } else if (kind == "object") {
            Object o;
            o.cls = strOf(line, "class"); o.score = float(numOf(line, "score"));
            o.areaM2 = numOf(line, "area_m2"); o.lengthM = numOf(line, "length_m");
            o.detector = strOf(line, "detector"); o.layer = strOf(line, "layer"); o.date = strOf(line, "date");
            o.run = strOf(line, "run"); o.zoom = int(numOf(line, "zoom"));
            o.ring = ring;
            objects_.push_back(o);
        }
    }
    return header;
}

bool ObjectStore::save(std::string& why) const {
    std::error_code ec;
    std::filesystem::create_directories(dir_ + "/objects", ec);
    const std::string tmp = path() + ".tmp";
    {
        std::ofstream f(tmp);
        if (!f) { why = "cannot write " + tmp; return false; }
        f << "{\"type\":\"FeatureCollection\",\"kestrel\":\"objects 1\",\"features\":[\n";
        std::vector<std::string> lines;
        char b[256];
        for (const Scan& s : scans_) {
            std::snprintf(b, sizeof b, "\"zoom\":%d,\"mpp\":%.4f,\"squares\":%d", s.zoom, s.mpp, s.squares);
            lines.push_back("{\"type\":\"Feature\",\"properties\":{\"kind\":\"scan\",\"run\":\"" + esc(s.run) +
                            "\",\"detector\":\"" + esc(s.detector) + "\",\"layer\":\"" + esc(s.layer) +
                            "\",\"date\":\"" + esc(s.date) + "\"," + b +
                            "},\"geometry\":{\"type\":\"Polygon\",\"coordinates\":" +
                            ringJson(boxRing(s.lat0, s.lon0, s.lat1, s.lon1)) + "}}");
            for (const auto& r : s.noImagery)
                lines.push_back("{\"type\":\"Feature\",\"properties\":{\"kind\":\"no_imagery\",\"run\":\"" +
                                esc(s.run) + "\"},\"geometry\":{\"type\":\"Polygon\",\"coordinates\":" + ringJson(r) +
                                "}}");
        }
        for (const Object& o : objects_) {
            std::snprintf(b, sizeof b, "\"score\":%.3f,\"area_m2\":%.1f,\"length_m\":%.1f,\"zoom\":%d", o.score,
                          o.areaM2, o.lengthM, o.zoom);
            lines.push_back("{\"type\":\"Feature\",\"properties\":{\"kind\":\"object\",\"class\":\"" + esc(o.cls) +
                            "\"," + b + ",\"detector\":\"" + esc(o.detector) + "\",\"layer\":\"" + esc(o.layer) +
                            "\",\"date\":\"" + esc(o.date) + "\",\"run\":\"" + esc(o.run) +
                            "\"},\"geometry\":{\"type\":\"Polygon\",\"coordinates\":" + ringJson(o.ring) + "}}");
        }
        for (size_t i = 0; i < lines.size(); ++i) f << lines[i] << (i + 1 < lines.size() ? ",\n" : "\n");
        f << "]}\n";
        if (!f) { why = "write failed: " + tmp; return false; }
    }
    std::filesystem::rename(tmp, path(), ec);
    if (ec) { why = "cannot replace " + path() + ": " + ec.message(); return false; }
    return true;
}

void ObjectStore::add(const Scan& s, const std::vector<Object>& objs) {
    // A RESCAN REPLACES what the same detector found inside the box before.
    objects_.erase(std::remove_if(objects_.begin(), objects_.end(),
                                  [&](const Object& o) {
                                      return o.detector == s.detector && insideBox(s, centreOf(o.ring));
                                  }),
                   objects_.end());
    for (Scan& old : scans_)
        if (old.detector == s.detector)
            old.noImagery.erase(std::remove_if(old.noImagery.begin(), old.noImagery.end(),
                                               [&](const std::vector<cv::Point2d>& r) {
                                                   return insideBox(s, centreOf(r));
                                               }),
                                old.noImagery.end());
    scans_.push_back(s);
    objects_.insert(objects_.end(), objs.begin(), objs.end());
}

// ------------------------------------------------------------- job
ScanJob::~ScanJob() {
    cancel();
    wait();
}

bool ScanJob::start(const std::string& mapDir, double latA, double lonA, double latB, double lonB,
                    const std::string& detector, const std::string& labels, int zoomOverride, std::string& why) {
    if (running_.load()) { why = "a scan is already running"; return false; }
    wait();
    if (!store_.open(mapDir, why)) return false;
    det_ = makeDetectorFor(mapDir, detector, labels, why);
    if (!det_) return false;
    Plan plan = planScan(store_, latA, lonA, latB, lonB, zoomOverride);
    if (!plan.ok) { why = plan.why; return false; }
    dir_ = mapDir;
    {
        std::lock_guard<std::mutex> lk(mu_);
        p_ = Progress();
        p_.plan = plan;
        p_.state.assign(plan.squares.size(), PENDING);
        p_.running = true;
        p_.status = "starting";
    }
    cancel_ = false;
    running_ = true;
    th_ = std::thread([this] { run(); });
    return true;
}

void ScanJob::cancel() { cancel_ = true; }

void ScanJob::wait() {
    if (th_.joinable()) th_.join();
}

ScanJob::Progress ScanJob::progress() const {
    std::lock_guard<std::mutex> lk(mu_);
    return p_;
}

void ScanJob::run() {
    const auto t0 = std::chrono::steady_clock::now();
    Plan plan;
    { std::lock_guard<std::mutex> lk(mu_); plan = p_.plan; }
    const kmap::Layer& L = store_.layers()[size_t(plan.layer)];
    const std::string run = utcNow();
    Scan scan;
    scan.run = run; scan.detector = det_->name(); scan.layer = L.name; scan.date = L.date;
    scan.zoom = plan.zoom; scan.mpp = plan.mpp;
    scan.lat0 = plan.lat0; scan.lat1 = plan.lat1; scan.lon0 = plan.lon0; scan.lon1 = plan.lon1;
    scan.squares = int(plan.squares.size());
    auto ll = [&](double wx, double wy) {
        double la, lo;
        kmap::worldToLatLon({wx, wy}, plan.zoom, la, lo);
        return cv::Point2d(la, lo);
    };
    for (size_t i = 0; i < plan.squares.size() && !cancel_; ++i) {
        {
            std::lock_guard<std::mutex> lk(mu_);
            p_.state[i] = RUNNING;
            char b[96];
            std::snprintf(b, sizeof b, "square %zu of %zu", i + 1, plan.squares.size());
            p_.status = b;
        }
        const auto tSq = std::chrono::steady_clock::now();
        const cv::Rect2d& sq = plan.squares[i];
        const cv::Rect2d& core = plan.cores[i];
        cv::Mat bgr, valid;
        stitch(store_, plan.layer, plan.zoom, sq, bgr, valid);
        const double frac = double(cv::countNonZero(valid)) / double(valid.total());
        const int x0 = int(std::floor(sq.x)), y0 = int(std::floor(sq.y));
        if (frac < 0.3) {
            // NOT LOOKED AT: no imagery is not "nothing there".
            scan.noImagery.push_back({ll(core.x, core.y + core.height), ll(core.x + core.width, core.y + core.height),
                                      ll(core.x + core.width, core.y), ll(core.x, core.y)});
            std::lock_guard<std::mutex> lk(mu_);
            p_.state[i] = NO_IMAGERY;
            ++p_.done;
            continue;
        }
        const cv::Rect coreLocal = cv::Rect(int(std::floor(core.x)) - x0, int(std::floor(core.y)) - y0,
                                            int(std::ceil(core.width)), int(std::ceil(core.height))) &
                                   cv::Rect(0, 0, bgr.cols, bgr.rows);
        // A square partly off the imagery: its empty part is NOT LOOKED AT too.
        {
            cv::Mat hole = cv::Mat::zeros(valid.size(), CV_8U);
            hole(coreLocal).setTo(255, valid(coreLocal) == 0);
            if (cv::countNonZero(hole) > 0.02 * coreLocal.area()) {
                std::vector<std::vector<cv::Point>> cs;
                cv::findContours(hole, cs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
                for (const auto& c : cs) {
                    if (std::fabs(cv::contourArea(c)) < 0.01 * coreLocal.area()) continue;
                    std::vector<cv::Point> sp;
                    cv::approxPolyDP(c, sp, 3.0, true);
                    std::vector<cv::Point2d> ring;
                    for (const cv::Point& q : sp) ring.push_back(ll(x0 + q.x, y0 + q.y));
                    if (ring.size() >= 3) scan.noImagery.push_back(ring);
                }
            }
        }
        std::vector<PixelObject> po;
        try {
            po = det_->detect(bgr, valid, plan.mpp, coreLocal);
        } catch (const cv::Exception& e) {
            std::lock_guard<std::mutex> lk(mu_);
            p_.error = std::string("detector failed: ") + e.what();
            break;
        }
        std::vector<Object> got;
        for (const PixelObject& p : po) {
            if (p.poly.size() < 3) continue;
            if (!p.region) {
                const cv::Point2f c = centroidOf(p.poly);
                if (!coreLocal.contains(cv::Point(int(c.x), int(c.y)))) continue;   // another square's
                if (!valid.at<uchar>(std::min(valid.rows - 1, std::max(0, int(c.y))),
                                     std::min(valid.cols - 1, std::max(0, int(c.x)))))
                    continue;
            }
            Object o;
            o.cls = p.cls; o.score = p.score;
            for (const cv::Point2f& q : p.poly) o.ring.push_back(ll(x0 + q.x, y0 + q.y));
            o.areaM2 = polyArea(p.poly) * plan.mpp * plan.mpp;
            if (p.cls == "road") o.lengthM = 0.5 * cv::arcLength(p.poly, true) * plan.mpp;
            o.detector = scan.detector; o.layer = scan.layer; o.date = scan.date; o.run = run; o.zoom = plan.zoom;
            got.push_back(std::move(o));
        }
        // THE WINDOW'S PACE: a square read in 40 ms would never be seen
        // flashing. Headless runs at full speed (pace 0).
        while (pace_ > 0 && !cancel_ &&
               std::chrono::duration<double>(std::chrono::steady_clock::now() - tSq).count() < pace_)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        std::lock_guard<std::mutex> lk(mu_);
        p_.found.insert(p_.found.end(), got.begin(), got.end());
        p_.state[i] = DONE;
        ++p_.done;
    }
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::vector<Object> found;
    std::string error;
    { std::lock_guard<std::mutex> lk(mu_); found = p_.found; error = p_.error; }
    bool saved = false;
    std::string savedTo, why;
    if (!cancel_ && error.empty()) {
        ObjectStore st;
        st.load(dir_);
        st.add(scan, found);
        saved = st.save(why);
        savedTo = saved ? st.path() : why;
    }
    std::lock_guard<std::mutex> lk(mu_);
    p_.running = false;
    p_.finished = true;
    p_.cancelled = cancel_;
    p_.saved = saved;
    p_.savedTo = savedTo;
    p_.seconds = secs;
    if (!error.empty()) p_.status = error;
    else if (cancel_) p_.status = "cancelled: nothing saved";
    else p_.status = saved ? "done" : "done, NOT saved: " + why;
    running_ = false;
}

// ------------------------------------------------------------- drawing
cv::Point2f toScreen(const kmap::View& v, cv::Size sz, double lat, double lon) {
    const cv::Point2d c = kmap::lonLatToWorld(v.lat, v.lon, v.zoom), w = kmap::lonLatToWorld(lat, lon, v.zoom);
    return {float(sz.width / 2.0 + w.x - c.x), float(sz.height / 2.0 + w.y - c.y)};
}

void toEarth(const kmap::View& v, cv::Size sz, cv::Point2f p, double& lat, double& lon) {
    const cv::Point2d c = kmap::lonLatToWorld(v.lat, v.lon, v.zoom);
    kmap::worldToLatLon({c.x + p.x - sz.width / 2.0, c.y + p.y - sz.height / 2.0}, v.zoom, lat, lon);
}

namespace {

bool regionClass(const std::string& c) { return c == "road" || c == "tree" || c == "water"; }

std::vector<cv::Point> screenRing(const kmap::View& v, cv::Size sz, const std::vector<cv::Point2d>& r) {
    std::vector<cv::Point> s;
    for (const cv::Point2d& p : r) {
        const cv::Point2f q = toScreen(v, sz, p.x, p.y);
        s.push_back(cv::Point(int(std::lround(q.x)), int(std::lround(q.y))));
    }
    return s;
}

bool onScreen(const std::vector<cv::Point>& s, cv::Size sz) {
    const cv::Rect b = cv::boundingRect(s);
    return (b & cv::Rect(0, 0, sz.width, sz.height)).area() > 0 || (b.width == 0 && b.height == 0 &&
                                                                    cv::Rect(0, 0, sz.width, sz.height).contains(b.tl()));
}

// Hatched: NOT LOOKED AT. Diagonal lines inside the polygon.
void hatch(cv::Mat& out, const std::vector<cv::Point>& poly, const cv::Scalar& c) {
    if (!onScreen(poly, out.size())) return;
    cv::Mat mask = cv::Mat::zeros(out.size(), CV_8U);
    cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{poly}, cv::Scalar(255));
    cv::Mat lines = out.clone();
    for (int d = -out.rows; d < out.cols; d += 9)
        cv::line(lines, {d, 0}, {d + out.rows, out.rows}, c, 1, cv::LINE_AA);
    lines.copyTo(out, mask);
    cv::polylines(out, std::vector<std::vector<cv::Point>>{poly}, true, c, 1, cv::LINE_AA);
}

void drawObjectList(cv::Mat& out, const kmap::View& v, const std::vector<Object>& objs,
                    std::map<std::string, int>& counts, double& roadM) {
    const cv::Size sz = out.size();
    cv::Mat fill = out.clone();
    std::vector<std::pair<std::vector<cv::Point>, cv::Scalar>> outlines;
    for (const Object& o : objs) {
        const std::vector<cv::Point> s = screenRing(v, sz, o.ring);
        if (!onScreen(s, sz)) continue;
        ++counts[o.cls];
        roadM += o.lengthM;
        const cv::Scalar c = classColour(o.cls);
        if (regionClass(o.cls)) {
            cv::fillPoly(fill, std::vector<std::vector<cv::Point>>{s}, c, cv::LINE_AA);
        }
        outlines.push_back({s, c});
    }
    cv::addWeighted(fill, 0.35, out, 0.65, 0, out);
    for (const auto& o : outlines) {
        cv::polylines(out, std::vector<std::vector<cv::Point>>{o.first}, true, cv::Scalar(20, 20, 20), 3, cv::LINE_AA);
        cv::polylines(out, std::vector<std::vector<cv::Point>>{o.first}, true, o.second, 1, cv::LINE_AA);
    }
}

std::string countLine(const std::map<std::string, int>& counts, double roadM) {
    static const char* order[] = {"building", "car", "road", "tree", "water"};
    std::string s;
    std::set<std::string> done;
    auto add = [&](const std::string& k, int n) {
        char b[96];
        if (k == "road") std::snprintf(b, sizeof b, "%d road pieces (%.0f m)", n, roadM);
        else std::snprintf(b, sizeof b, "%d %s%s", n, k.c_str(), n == 1 ? "" : (k == "tree" ? "s" : "s"));
        s += (s.empty() ? "" : " · ") + std::string(b);
    };
    for (const char* k : order) {
        const auto it = counts.find(k);
        if (it != counts.end()) { add(k, it->second); done.insert(k); }
    }
    for (const auto& kv : counts) if (!done.count(kv.first)) add(kv.first, kv.second);
    return s;
}

}  // namespace

void drawObjects(cv::Mat& out, const kmap::View& v, const ObjectStore& st, std::vector<std::string>& legend) {
    const cv::Size sz = out.size();
    const Scan* latest = nullptr;
    int holes = 0;
    for (const Scan& s : st.scans()) {
        const std::vector<cv::Point> b = screenRing(v, sz, boxRing(s.lat0, s.lon0, s.lat1, s.lon1));
        if (!onScreen(b, sz)) continue;
        latest = &s;
        cv::polylines(out, std::vector<std::vector<cv::Point>>{b}, true, cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
        for (const auto& r : s.noImagery) {
            const std::vector<cv::Point> h = screenRing(v, sz, r);
            if (onScreen(h, sz)) { hatch(out, h, cv::Scalar(150, 150, 150)); ++holes; }
        }
    }
    std::map<std::string, int> counts;
    double roadM = 0;
    drawObjectList(out, v, st.objects(), counts, roadM);
    if (counts.empty() && !latest) {
        legend.push_back(st.scans().empty() ? "objects: none saved yet -- DETECT, then draw a box"
                                            : "objects: none in view");
        return;
    }
    legend.push_back("objects: " + (counts.empty() ? std::string("none found here") : countLine(counts, roadM)));
    if (latest) {
        char b[240];
        std::snprintf(b, sizeof b, "found by %s on %s (%s), %.2f m/px%s", latest->detector.c_str(),
                      latest->layer.c_str(), latest->date.c_str(), latest->mpp,
                      holes ? " · hatched: no imagery, not looked at" : "");
        legend.push_back(b);
    }
}

void drawBox(cv::Mat& out, const kmap::View& v, const Plan& plan, double latA, double lonA, double latB, double lonB,
             std::vector<std::string>& legend) {
    const cv::Size sz = out.size();
    const double lat0 = std::min(latA, latB), lat1 = std::max(latA, latB);
    const double lon0 = std::min(lonA, lonB), lon1 = std::max(lonA, lonB);
    if (plan.ok) {
        for (const cv::Rect2d& c : plan.cores) {
            double la0, lo0, la1, lo1;
            kmap::worldToLatLon({c.x, c.y}, plan.zoom, la1, lo0);
            kmap::worldToLatLon({c.x + c.width, c.y + c.height}, plan.zoom, la0, lo1);
            cv::polylines(out, std::vector<std::vector<cv::Point>>{screenRing(v, sz, boxRing(la0, lo0, la1, lo1))},
                          true, cv::Scalar(200, 200, 120), 1, cv::LINE_AA);
        }
    }
    const std::vector<cv::Point> b = screenRing(v, sz, boxRing(lat0, lon0, lat1, lon1));
    cv::polylines(out, std::vector<std::vector<cv::Point>>{b}, true, cv::Scalar(20, 20, 20), 4, cv::LINE_AA);
    cv::polylines(out, std::vector<std::vector<cv::Point>>{b}, true, cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
    const double wm = (lon1 - lon0) * 111320.0 * std::cos(0.5 * (lat0 + lat1) * kPi / 180.0);
    const double hm = (lat1 - lat0) * 111320.0;
    char s[200];
    if (plan.ok) {
        std::snprintf(s, sizeof s, "box %.0f x %.0f m: %zu squares at z%d (%.2f m/px)", wm, hm, plan.squares.size(),
                      plan.zoom, plan.mpp);
        legend.push_back(s);
        if (!plan.why.empty()) legend.push_back(plan.why);
    } else {
        std::snprintf(s, sizeof s, "box %.0f x %.0f m: %s", wm, hm, plan.why.c_str());
        legend.push_back(s);
    }
}

void drawScan(cv::Mat& out, const kmap::View& v, const ScanJob::Progress& p, double t,
              std::vector<std::string>& legend) {
    const cv::Size sz = out.size();
    const Plan& plan = p.plan;
    auto squareRing = [&](const cv::Rect2d& c) {
        double la0, lo0, la1, lo1;
        kmap::worldToLatLon({c.x, c.y}, plan.zoom, la1, lo0);
        kmap::worldToLatLon({c.x + c.width, c.y + c.height}, plan.zoom, la0, lo1);
        return screenRing(v, sz, boxRing(la0, lo0, la1, lo1));
    };
    // Squares under the objects, so what is found stays readable.
    const double pulse = 0.5 + 0.5 * std::sin(t * 9.0);
    for (size_t i = 0; i < plan.cores.size() && i < p.state.size(); ++i) {
        const std::vector<cv::Point> r = squareRing(plan.cores[i]);
        if (!onScreen(r, sz)) continue;
        switch (p.state[i]) {
        case ScanJob::DONE:
            cv::polylines(out, std::vector<std::vector<cv::Point>>{r}, true, cv::Scalar(120, 200, 120), 1, cv::LINE_AA);
            break;
        case ScanJob::NO_IMAGERY:
            hatch(out, r, cv::Scalar(150, 150, 150));
            break;
        case ScanJob::RUNNING: {
            cv::Mat lay = out.clone();
            cv::fillPoly(lay, std::vector<std::vector<cv::Point>>{r}, cv::Scalar(255, 255, 0), cv::LINE_AA);
            cv::addWeighted(lay, 0.12 + 0.33 * pulse, out, 0.88 - 0.33 * pulse, 0, out);
            cv::polylines(out, std::vector<std::vector<cv::Point>>{r}, true,
                          pulse > 0.5 ? cv::Scalar(255, 255, 255) : cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
            break;
        }
        default:
            cv::polylines(out, std::vector<std::vector<cv::Point>>{r}, true, cv::Scalar(110, 110, 110), 1, cv::LINE_AA);
            break;
        }
    }
    const std::vector<cv::Point> b = screenRing(v, sz, boxRing(plan.lat0, plan.lon0, plan.lat1, plan.lon1));
    cv::polylines(out, std::vector<std::vector<cv::Point>>{b}, true, cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
    std::map<std::string, int> counts;
    double roadM = 0;
    drawObjectList(out, v, p.found, counts, roadM);
    char s[200];
    if (p.running)
        std::snprintf(s, sizeof s, "DETECTING: %s, %d done", p.status.c_str(), p.done);
    else
        std::snprintf(s, sizeof s, "DETECT %s: %d squares in %.0f s", p.status.c_str(), p.done, p.seconds);
    legend.push_back(s);
    if (!counts.empty()) legend.push_back("found: " + countLine(counts, roadM));
    if (p.saved) legend.push_back("saved: " + p.savedTo);
}

// ------------------------------------------------------------- params file
namespace {
struct ParamField { const char* key; float ClassicParams::*f; int ClassicParams::*i; };
const ParamField kParamFields[] = {
    {"veg_exg", &ClassicParams::vegExg, nullptr},
    {"tree_tex", &ClassicParams::treeTex, nullptr},
    {"tree_lum", &ClassicParams::treeLum, nullptr},
    {"road_sat_max", &ClassicParams::roadSatMax, nullptr},
    {"road_lum_min", &ClassicParams::roadLumMin, nullptr},
    {"road_lum_max", &ClassicParams::roadLumMax, nullptr},
    {"road_close_m", &ClassicParams::roadCloseM, nullptr},
    {"road_width_min", &ClassicParams::roadWidthMin, nullptr},
    {"road_width_max", &ClassicParams::roadWidthMax, nullptr},
    {"road_aspect", &ClassicParams::roadAspect, nullptr},
    {"shadow_lum", &ClassicParams::shadowLum, nullptr},
    {"bld_k", nullptr, &ClassicParams::bldK},
    {"bld_rect_min", &ClassicParams::bldRectMin, nullptr},
    {"bld_score_min", &ClassicParams::bldScoreMin, nullptr},
    {"bld_shadow_max", &ClassicParams::bldShadowMax, nullptr},
};
}  // namespace

bool ClassicParams::load(const std::string& path, std::string* why) {
    std::ifstream f(path);
    if (!f) { if (why) *why = "no " + path; return false; }
    ClassicParams p;
    std::string line;
    int n = 0;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr(0, eq);
        const double v = std::atof(line.c_str() + eq + 1);
        bool known = false;
        for (const ParamField& pf : kParamFields)
            if (k == pf.key) {
                if (pf.f) p.*(pf.f) = float(v); else p.*(pf.i) = int(std::lround(v));
                known = true;
            }
        if (!known) { if (why) *why = path + ": unknown key '" + k + "'"; return false; }
        ++n;
    }
    if (n == 0) { if (why) *why = path + " is empty"; return false; }
    *this = p;
    return true;
}

bool ClassicParams::save(const std::string& path, const std::string& comment) const {
    std::ofstream f(path);
    if (!f) return false;
    std::istringstream c(comment);
    std::string l;
    while (std::getline(c, l)) f << "# " << l << "\n";
    for (const ParamField& pf : kParamFields) {
        if (pf.f) f << pf.key << "=" << this->*(pf.f) << "\n";
        else f << pf.key << "=" << this->*(pf.i) << "\n";
    }
    return bool(f);
}

std::string ClassicParams::summary() const {
    const ClassicParams d;
    std::ostringstream o;
    for (const ParamField& pf : kParamFields) {
        const double a = pf.f ? double(this->*(pf.f)) : double(this->*(pf.i));
        const double b = pf.f ? double(d.*(pf.f)) : double(d.*(pf.i));
        if (std::fabs(a - b) > 1e-6) o << (o.tellp() > 0 ? " " : "") << pf.key << "=" << a;
    }
    return o.tellp() > 0 ? o.str() : std::string("the defaults");
}

}  // namespace kdet
