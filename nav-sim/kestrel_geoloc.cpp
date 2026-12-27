// ---------------------------------------------------------------------------
// kestrel geoloc -- FLY HOME WITHOUT GNSS, on what the ground looks like.
//
// One sortie per seed, over a procedural landscape (geo_world.hpp) seen by a
// satellite before the flight and by the aircraft's belly camera during it:
//
//   SATELLITE  the area rendered from above (its own season, year and sun,
//              leaning a few degrees as real imagery does), cut into the
//              geo memory at 0.5, 1, 2 and 4 m per pixel before anything flies
//   TEACH      a flight WITH GNSS: climb out over home -- learning home at
//              every height on the way up -- fly a loop, come back, land. Every
//              frame is LEARNED into the same memory at its GNSS position.
//   TEST       another flight, later: out WITH GNSS to a far point, where GNSS
//              is LOST; then home on its own ESTIMATE -- VIO, plus every map
//              fix the localiser finds and the fusion's gate lets in -- and
//              down onto home, recognising it all the way to the ground.
//   BASELINE   the same test flight on VIO alone.
//
// The aircraft steers on its ESTIMATE, never on the truth: a wrong estimate
// flies it somewhere wrong, and that is what the landing error measures.
//
// THE NUMBER THAT MATTERS MOST is not the fix rate: it is WRONG FIXES the
// fusion ACCEPTED. A wrong fix taken in is worse than none -- it moves the
// aircraft confidently to the wrong place. Exit 7 if any run took one in.
//
// VIO is a drift model, not DepthVio on the frames: a heading bias (1 deg,
// wandering), a scale error (1 %) and a random walk -- ~2-3 % of distance,
// the downward VIO measured in docs/downward_vio.md. The point here is what
// map fixes do to that drift, not the drift itself.
// ---------------------------------------------------------------------------
#include "kestrel_geoloc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "geo_memory.hpp"
#include "geo_world.hpp"
#include "kestrel_map.hpp"

namespace kgeoloc {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Opt {
    unsigned seed = 1;
    int seeds = 1;
    float size = 1500.f;
    float alt = 60.f;
    int season = kgeo::SUMMER, satSeason = kgeo::SUMMER, teachSeason = -1;
    int years = 1;                       // satellite imagery this many years older than the flights
    float sunEl = 35.f, sunAz = 230.f;   // the test flight's sun
    float satSunEl = 55.f, satSunAz = 150.f;
    std::string memory = "both";         // both | sat | flight
    int teach = 1;
    float every = 2.f;                   // seconds between frames in cruise
    float speed = 10.f;
    float outM = 700.f;                  // how far out the test flight goes before GNSS is lost
    std::string csv, shot;
    bool quiet = false;
    // REAL IMAGERY: a map folder (`kestrel gcs --fetch-map DIR`); the memory
    // from one imagery layer, the camera from another.
    std::string map, mapLayer, camLayer;
};

// ---------------------------------------------------------------------------
// A MAP FOLDER AS THE GROUND: real imagery, flat. The memory is built from
// one layer (by default the sharpest), the belly camera sees another (by
// default the next sharpest: another date, or your own drone's orthophoto).
// With one layer the camera sees the very pixels the memory was built from,
// which is the most optimistic case there is -- and it says so.
// ---------------------------------------------------------------------------
class MapScene : public kgeo::Scene {
public:
    bool open(const Opt& o, std::string& why) {
        if (!store_.open(o.map, why)) return false;
        std::vector<int> img;
        for (size_t i = 0; i < store_.layers().size(); ++i)
            if (store_.layers()[i].kind == "imagery") img.push_back(int(i));
        if (img.empty()) { why = o.map + " has no imagery layer"; return false; }
        std::sort(img.begin(), img.end(), [&](int a, int b) { return store_.layers()[size_t(a)].zmax > store_.layers()[size_t(b)].zmax; });
        // A layer by name, or by RANK among the imagery layers, sharpest first
        // ("1", "2", ...): the window does not know a folder's layer names.
        auto byName = [&](const std::string& n) {
            for (int i : img) if (store_.layers()[size_t(i)].name == n) return i;
            const int k = std::atoi(n.c_str());
            if (k >= 1 && k <= int(img.size()) && n == std::to_string(k)) return img[size_t(k - 1)];
            return -1;
        };
        memL_ = o.mapLayer.empty() ? img[0] : byName(o.mapLayer);
        if (memL_ < 0) { why = "no imagery layer '" + o.mapLayer + "' in " + o.map; return false; }
        if (o.camLayer == "same") camL_ = memL_;
        else if (o.camLayer.empty()) {
            camL_ = memL_;
            for (int i : img)
                if (i != memL_) { camL_ = i; break; }
        } else camL_ = byName(o.camLayer);
        if (camL_ < 0) { why = "no imagery layer '" + o.camLayer + "' in " + o.map; return false; }
        lat0_ = store_.areaLat();
        lon0_ = store_.areaLon();
        size_ = std::min(o.size, float(store_.radiusKm() * 1000.0 * 1.8));
        if (size_ < 400) { why = o.map + ": the area is too small (under 400 m across)"; return false; }
        mem_ = raster(memL_);
        cam_ = camL_ == memL_ ? mem_ : raster(camL_);
        const auto& a = store_.layers()[size_t(memL_)];
        const auto& b = store_.layers()[size_t(camL_)];
        std::printf("[geoloc] map %s: %.0f m around %.5f, %.5f; memory from '%s' (%s, z%d), camera sees '%s' (%s, z%d)\n",
                    o.map.c_str(), size_, lat0_, lon0_, a.name.c_str(), a.date.c_str(), a.zmax, b.name.c_str(),
                    b.date.c_str(), b.zmax);
        if (camL_ == memL_)
            std::printf("[geoloc] ONE LAYER: the camera sees the pixels the memory was built from -- the most "
                        "optimistic case there is\n");
        return true;
    }
    float sizeM() const override { return size_; }
    float height(double, double) const override { return 0.f; }   // flat: the imagery has no heights
    void home(double& e, double& n) const override { e = n = 0.5 * size_; }
    cv::Mat renderSatellite(double e0, double n0, int w, int h, float gsd, const kgeo::Condition&, float,
                            float) const override {
        return sample(mem_, e0, n0, w, h, gsd);
    }
    cv::Mat renderCamera(const geo::Pinhole& cam, const geo::CamPose& p, const kgeo::Condition&,
                         unsigned noiseSeed) const override {
        cv::Mat mx(cam.h, cam.w, CV_32F), my(cam.h, cam.w, CV_32F);
        for (int v = 0; v < cam.h; ++v)
            for (int u = 0; u < cam.w; ++u) {
                const double x = (u - cam.cx) / cam.fx, y = (v - cam.cy) / cam.fy;
                const double dE = p.R[0] * x + p.R[1] * y + p.R[2], dN = p.R[3] * x + p.R[4] * y + p.R[5],
                             dU = p.R[6] * x + p.R[7] * y + p.R[8];
                float X = -1, Y = -1;
                if (dU < -0.05) {
                    const double t = p.agl / -dU;
                    X = float((p.e + t * dE - 0.5 * kGsd) / kGsd);
                    Y = float((size_ - 0.5 * kGsd - (p.n + t * dN)) / kGsd);
                }
                mx.at<float>(v, u) = X;
                my.at<float>(v, u) = Y;
            }
        cv::Mat rad;
        cv::remap(cam_, rad, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0.5));
        return kgeo::exposeFrame(rad, cam, noiseSeed);
    }

private:
    static constexpr double kGsd = 0.5;   // the rasters' metres per pixel
    // The layer resampled into local metres, [0, size]^2, pixel (0,0) centre
    // at (0.25, size - 0.25). Built at the layer's own resolution, then
    // averaged down: imagery finer than 0.5 m is not thrown away by aliasing.
    cv::Mat raster(int layer) const {
        const auto& L = store_.layers()[size_t(layer)];
        const int z = L.zmax;
        const double mpp = std::min(kGsd, kmap::metresPerPixel(lat0_, z));
        const int n = int(std::ceil(size_ / mpp));
        cv::Mat r(n, n, CV_32F);
        const double kLat = 1.0 / 110540.0, kLon = 1.0 / (111320.0 * std::cos(lat0_ * kPi / 180));
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) {
                const double e = (j + 0.5) * mpp - 0.5 * size_, nn = 0.5 * size_ - (i + 0.5) * mpp;
                const cv::Point2d w = kmap::lonLatToWorld(lat0_ + nn * kLat, lon0_ + e * kLon, z);
                const int tx = int(std::floor(w.x / 256)), ty = int(std::floor(w.y / 256));
                const cv::Mat t = store_.tile(layer, z, tx, ty);
                float g = 0.5f;
                if (!t.empty()) {
                    const int px = std::clamp(int(w.x - tx * 256.0), 0, t.cols - 1);
                    const int py = std::clamp(int(w.y - ty * 256.0), 0, t.rows - 1);
                    const cv::Vec4b c = t.at<cv::Vec4b>(py, px);
                    if (c[3]) g = (0.114f * c[0] + 0.587f * c[1] + 0.299f * c[2]) / 255.f;
                }
                r.at<float>(i, j) = g;
            }
        const int m = int(std::lround(size_ / kGsd));
        cv::Mat out;
        cv::resize(r, out, cv::Size(m, m), 0, 0, cv::INTER_AREA);
        return out;
    }
    cv::Mat sample(const cv::Mat& r, double e0, double n0, int w, int h, float gsd) const {
        cv::Mat mx(h, w, CV_32F), my(h, w, CV_32F);
        for (int i = 0; i < h; ++i)
            for (int j = 0; j < w; ++j) {
                mx.at<float>(i, j) = float((e0 + j * gsd - 0.5 * kGsd) / kGsd);
                my.at<float>(i, j) = float((size_ - 0.5 * kGsd - (n0 - i * gsd)) / kGsd);
            }
        cv::Mat out;
        cv::remap(r, out, mx, my, gsd > kGsd * 1.5 ? cv::INTER_AREA : cv::INTER_LINEAR, cv::BORDER_CONSTANT,
                  cv::Scalar(0.5));
        if (gsd > kGsd * 1.5) cv::GaussianBlur(out, out, cv::Size(0, 0), 0.5 * gsd / kGsd);
        return out;
    }
    kmap::MapStore store_;
    int memL_ = -1, camL_ = -1;
    double lat0_ = 0, lon0_ = 0;
    float size_ = 0;
    cv::Mat mem_, cam_;
};

struct Stats {
    int frames = 0, tried = 0, ok = 0, accepted = 0, wrongOk = 0, wrongAccepted = 0;
    int satFix = 0, flightFix = 0;
    double deniedM = 0, maxErr = 0, sumErr2 = 0;
    int nErr = 0;
    double arriveErr = -1, landErr = -1;
    double sumFixErr = 0;
    int nFixErr = 0;
    // Every fix's true error, wrong or not, by source: 0 satellite, 1 learned.
    double srcSum[2] = {}, srcMax[2] = {};
    int srcN[2] = {};
    int okBand[4] = {}, triedBand[4] = {};   // AGL: <10, 10-30, 30-70, >70
};

struct Track {
    std::vector<cv::Point2d> truth, est;
    std::vector<std::pair<cv::Point2d, int>> fixes;   // 0 accepted, 1 refused, 2 wrong-accepted, 3 wrong-refused
};

int band(float agl) { return agl < 10 ? 0 : agl < 30 ? 1 : agl < 70 ? 2 : 3; }

// The VIO's horizontal position: the truth's motion, biased and noisy.
struct Vio {
    double e = 0, n = 0, scale = 0, bias = 0;
    std::mt19937 rng;
    std::normal_distribution<double> N{0, 1};
    explicit Vio(unsigned s) : rng(s) {
        scale = 0.01 * N(rng);
        bias = 1.0 * N(rng) * kPi / 180;
    }
    void step(double dE, double dN, double dt) {
        bias += 0.05 * kPi / 180 * std::sqrt(dt) * N(rng);
        const double c = std::cos(bias), s = std::sin(bias);
        e += (1 + scale) * (c * dE + s * dN) + 0.01 * std::sqrt(dt) * N(rng);
        n += (1 + scale) * (-s * dE + c * dN) + 0.01 * std::sqrt(dt) * N(rng);
    }
};

struct Flight {
    const kgeo::Scene* L = nullptr;
    geo::Memory* mem = nullptr;
    kgeo::Condition cond;
    std::vector<cv::Point2d> legs;   // waypoints after the climb; home is added at the end
    int gpsLegs = 1 << 30;           // GNSS until this many legs are flown
    bool learn = false, useMap = false;
    uint16_t tag = 1;
    unsigned seed = 1;
};

Stats fly(const Flight& F, const Opt& o, Track* track, cv::Mat* sampleFrame, geo::GroundPatch* samplePatch) {
    Stats st;
    double homeE, homeN;
    F.L->home(homeE, homeN);
    const geo::Pinhole cam = geo::Pinhole::fromHfov(400, 300, 80.f);
    std::mt19937 rng(F.seed * 7919u + 17u);
    std::normal_distribution<double> N(0, 1);
    Vio vio(F.seed * 104729u + 3u);
    geo::GeoFusion fusion;
    geo::LocaliseParams lp;
    lp.seed = F.seed;
    const double compassBias = 2.0 * N(rng);
    const double aglScale = 1 + 0.01 * N(rng);

    double te = homeE, tn = homeN, agl = 0.5, yaw = 0;
    double lastFrameT = -1e9;
    const double dt = 0.25;
    enum { CLIMB, LEGS, HOME, DESCEND, DONE } phase = CLIMB;
    size_t leg = 0;
    bool gps = true;
    fusion.predict(vio.e, vio.n, 0);
    fusion.absolute(te, tn, 1.0f);
    double t = 0;
    int legsFlown = 0;
    while (phase != DONE && t < 3600) {
        double ee, en;
        fusion.world(vio.e, vio.n, ee, en);
        // ---- guidance, on the ESTIMATE ----
        double vE = 0, vN = 0, vU = 0;
        auto toward = [&](double x, double y, double sp) {
            const double dx = x - ee, dy = y - en, d = std::hypot(dx, dy);
            if (d < 1e-6) return d;
            const double s = std::min(sp, d / dt);
            vE = dx / d * s;
            vN = dy / d * s;
            yaw = std::atan2(dx, dy) * 180 / kPi;
            return d;
        };
        if (phase == CLIMB) {
            vU = 2.0;
            if (agl >= o.alt) phase = LEGS;
        } else if (phase == LEGS) {
            if (leg >= F.legs.size()) phase = HOME;
            else if (toward(F.legs[leg].x, F.legs[leg].y, o.speed) < 3.0) {
                ++leg;
                ++legsFlown;
                if (legsFlown >= F.gpsLegs && gps) {
                    gps = false;
                    if (!o.quiet)
                        std::printf("[geoloc]   t=%.0f s  %s: GNSS LOST at %.0f, %.0f\n", t,
                                    F.useMap ? "with map" : "VIO only", te, tn);
                }
            }
        } else if (phase == HOME) {
            if (toward(homeE, homeN, o.speed) < 2.0) {
                phase = DESCEND;
                st.arriveErr = std::hypot(te - homeE, tn - homeN);
            }
        } else if (phase == DESCEND) {
            toward(homeE, homeN, 1.0);
            vU = -1.5;
            if (agl <= 0.6) {
                phase = DONE;
                st.landErr = std::hypot(te - homeE, tn - homeN);
            }
        }
        // ---- truth moves as commanded; the VIO sees that motion ----
        const double dE = vE * dt, dN = vN * dt;
        te += dE;
        tn += dN;
        agl = std::max(0.5, agl + vU * dt);
        vio.step(dE, dN, dt);
        t += dt;
        fusion.predict(vio.e, vio.n, dt);
        if (!gps) st.deniedM += std::hypot(dE, dN);

        // ---- a frame ----
        const double every = (phase == LEGS || phase == HOME) ? o.every : 0.5;
        if (t - lastFrameT + 1e-9 >= every && agl > 2.5) {
            lastFrameT = t;
            ++st.frames;
            const float roll = float(2.0 * std::sin(0.7 * t) + 0.5 * N(rng));
            const float pitch = float(-2.0 * std::sin(0.5 * t + 1) + 0.5 * N(rng));
            const geo::CamPose truth = geo::CamPose::fromAttitude(te, tn, float(agl), roll, pitch, float(yaw));
            // Rendered only when something looks at it: the VIO-only twin never
            // does (its random draws are taken all the same, so both flights
            // see identical noise).
            const bool look = (gps && F.learn) || (!gps && F.useMap);
            const cv::Mat frame = look ? F.L->renderCamera(cam, truth, F.cond, F.seed * 1000003u + unsigned(st.frames))
                                       : cv::Mat();
            // A downward RANGEFINDER: the distance to whatever is under the
            // aircraft -- canopy, roof or ground -- with a scale error and noise.
            const float under = F.L->height(te, tn);
            const float aglMeas = float(std::max(1.0, (agl - under) * aglScale + 0.3 * N(rng)));
            const float yawMeas = float(yaw + compassBias + 0.3 * N(rng));
            if (gps) {
                const double ge = te + 0.7 * N(rng), gn = tn + 0.7 * N(rng);
                fusion.absolute(ge, gn, 1.0f);
                if (F.learn) {
                    // LEARN at the GNSS position, at the frame's own level and the next.
                    const geo::CamPose meas = geo::CamPose::fromAttitude(ge, gn, aglMeas, roll, pitch, yawMeas);
                    const int l0 = geo::levelFor(aglMeas / cam.fx);
                    for (int L = l0; L >= 0 && L <= l0 + 1 && L < geo::kLevels; ++L)
                        F.mem->learn(geo::orthorectify(frame, cam, meas, L), F.tag, float(t));
                }
            } else if (F.useMap) {
                fusion.world(vio.e, vio.n, ee, en);
                const double radius = std::clamp(3.0 * fusion.sigmaM() + 10.0, 20.0, 400.0);
                const geo::CamPose prior = geo::CamPose::fromAttitude(ee, en, aglMeas, roll, pitch, yawMeas);
                ++st.tried;
                ++st.triedBand[band(float(agl))];
                const geo::Fix f = geo::localise(frame, cam, prior, radius, *F.mem, lp);
                if (sampleFrame && sampleFrame->empty() && f.ok) {
                    *sampleFrame = frame.clone();
                    if (samplePatch) *samplePatch = geo::orthorectify(frame, cam, prior, f.level);
                }
                if (f.ok) {
                    ++st.ok;
                    ++st.okBand[band(float(agl))];
                    const int src = f.flightInliers > f.satInliers ? 1 : 0;
                    if (src) ++st.flightFix; else ++st.satFix;
                    const double err = std::hypot(f.e - te, f.n - tn);
                    st.srcSum[src] += err;
                    st.srcMax[src] = std::max(st.srcMax[src], err);
                    ++st.srcN[src];
                    const bool wrong = err > std::max(5.0, 3.0 * f.sigmaM);
                    if (wrong) ++st.wrongOk;
                    else { st.sumFixErr += err; ++st.nFixErr; }
                    std::string why;
                    const bool acc = fusion.fix(f, vio.e, vio.n, &why);
                    if (acc) ++st.accepted;
                    if (acc && wrong) ++st.wrongAccepted;
                    if (wrong && !o.quiet)
                        std::printf("[geoloc]   t=%.0f s  WRONG FIX %s: %.1f m off, sigma %.1f (inliers %d: %d sat %d learned, "
                                    "ratio %.2f, level %d, %.0f m up, %.0f m under it)\n",
                                    t, acc ? "ACCEPTED" : "refused", err, f.sigmaM, f.inliers, f.satInliers,
                                    f.flightInliers, f.peakRatio, f.level, agl, under);
                    if (track) track->fixes.push_back({{f.e, f.n}, wrong ? (acc ? 2 : 3) : (acc ? 0 : 1)});
                }
            }
        }
        fusion.world(vio.e, vio.n, ee, en);
        if (!gps) {
            const double err = std::hypot(ee - te, en - tn);
            st.maxErr = std::max(st.maxErr, err);
            st.sumErr2 += err * err;
            ++st.nErr;
        }
        if (track && (int(t / dt) % 4 == 0)) {
            track->truth.push_back({te, tn});
            track->est.push_back({ee, en});
        }
    }
    return st;
}

bool parse(const std::vector<std::string>& a, Opt& o, std::string& why) {
    auto season = [&](const std::string& s, int& out) {
        out = kgeo::seasonFromName(s);
        if (out < 0) { why = "unknown season '" + s + "' (summer autumn winter snow spring)"; return false; }
        return true;
    };
    for (size_t i = 0; i < a.size(); ++i) {
        const std::string& k = a[i];
        auto val = [&]() -> std::string {
            if (i + 1 >= a.size()) { why = k + " needs a value"; return ""; }
            return a[++i];
        };
        if (k == "--seed") o.seed = unsigned(std::atoi(val().c_str()));
        else if (k == "--seeds") o.seeds = std::max(1, std::atoi(val().c_str()));
        else if (k == "--size") o.size = float(std::atof(val().c_str()));
        else if (k == "--alt") o.alt = float(std::atof(val().c_str()));
        else if (k == "--season") { if (!season(val(), o.season)) return false; }
        else if (k == "--sat-season") { if (!season(val(), o.satSeason)) return false; }
        else if (k == "--teach-season") { if (!season(val(), o.teachSeason)) return false; }
        else if (k == "--years") o.years = std::atoi(val().c_str());
        else if (k == "--sun") {
            const std::string v = val();
            if (std::sscanf(v.c_str(), "%f,%f", &o.sunEl, &o.sunAz) != 2) { why = "--sun ELEV,AZ"; return false; }
        } else if (k == "--memory") {
            o.memory = val();
            if (o.memory != "both" && o.memory != "sat" && o.memory != "flight") {
                why = "--memory both | sat | flight";
                return false;
            }
        } else if (k == "--teach") o.teach = std::max(0, std::atoi(val().c_str()));
        else if (k == "--every") o.every = std::max(0.5f, float(std::atof(val().c_str())));
        else if (k == "--out") o.outM = float(std::atof(val().c_str()));
        else if (k == "--csv") o.csv = val();
        else if (k == "--shot") o.shot = val();
        else if (k == "--quiet") o.quiet = true;
        else if (k == "--map") o.map = val();
        else if (k == "--map-layer") o.mapLayer = val();
        else if (k == "--camera-layer") o.camLayer = val();
        else { why = "unknown option " + k; return false; }
        if (!why.empty()) return false;
    }
    if (o.size < 400 || o.size > 4000) { why = "--size 400..4000 m"; return false; }
    if (o.alt < 20 || o.alt > 150) { why = "--alt 20..150 m"; return false; }
    if (o.memory == "flight" && o.teach == 0) { why = "--memory flight needs a teach flight (--teach >= 1)"; return false; }
    if (o.teachSeason < 0) o.teachSeason = o.season;
    return true;
}

void usage() {
    std::printf(
        "kestrel geoloc [--seed N] [--seeds N] [--size M] [--alt M] [--memory both|sat|flight]\n"
        "               [--teach N] [--season S] [--teach-season S] [--sat-season S] [--years N]\n"
        "               [--sun ELEV,AZ] [--out M] [--every S] [--csv FILE] [--shot PREFIX] [--quiet]\n"
        "               [--map DIR [--map-layer NAME] [--camera-layer NAME]]\n"
        "  GNSS-denied flight home on what the ground looks like (navcore/geo_memory.hpp),\n"
        "  over a procedural landscape seen by a satellite and by the belly camera.\n"
        "  --memory    what the localiser may match against: the satellite imagery, places\n"
        "              LEARNED on teach flights (and the test flight's own GNSS part), or both\n"
        "  --teach     teach flights flown first WITH GNSS, learning as they go (default 1)\n"
        "  --season    summer autumn winter snow spring: the test flight's (default summer)\n"
        "  --sat-season   the satellite imagery's (default summer); --years how much older it\n"
        "              is (crops rotate; default 1)\n"
        "  --sun       the test flight's sun, elevation,azimuth deg (default 35,230)\n"
        "  --alt       cruise height above ground (default 60 m); --out how far GNSS lasts (700 m)\n"
        "  --size      the landscape's side (default 1500 m)\n"
        "  --csv       append one row per seed; --shot PREFIX writes PREFIX_map.png, _frame.png\n"
        "  --map DIR   REAL IMAGERY instead (`kestrel gcs --fetch-map DIR`): the memory from\n"
        "              one imagery layer (default the sharpest), the camera seeing another\n"
        "              (default the next: another date, or your own orthophoto). Flat; no\n"
        "              seasons but the layers' own. The area's centre is home. A layer is a\n"
        "              name or a rank, sharpest first (1, 2, ...); --camera-layer same is the\n"
        "              memory's own pixels (optimistic, and it says so)\n"
        "  Exit 7 if a WRONG fix (> max(5 m, 3 sigma) off) was accepted into the estimate.\n");
}

}  // namespace

int run(const std::vector<std::string>& args) {
    for (const auto& a : args)
        if (a == "--help" || a == "-h") { usage(); return 0; }
    Opt o;
    std::string why;
    if (!parse(args, o, why)) {
        std::fprintf(stderr, "[geoloc] %s\n", why.c_str());
        usage();
        return 2;
    }
    std::printf("[geoloc] %d seed(s) from %u; %.0f m landscape; cruise %.0f m; memory %s; %d teach flight(s)\n",
                o.seeds, o.seed, o.size, o.alt, o.memory.c_str(), o.teach);
    std::printf("[geoloc] satellite: %s, %d year(s) older, sun %.0f/%.0f | teach: %s | test: %s, sun %.0f/%.0f\n",
                kgeo::seasonName(o.satSeason), o.years, o.satSunEl, o.satSunAz, kgeo::seasonName(o.teachSeason),
                kgeo::seasonName(o.season), o.sunEl, o.sunAz);
    MapScene mapScene;
    if (!o.map.empty()) {
        if (!mapScene.open(o, why)) {
            std::fprintf(stderr, "[geoloc] %s\n", why.c_str());
            return 2;
        }
        o.size = mapScene.sizeM();
    }
    int anyWrongAccepted = 0;
    std::vector<double> landV, landF, maxV, maxF;
    Stats tot;
    for (int si = 0; si < o.seeds; ++si) {
        const unsigned seed = o.seed + unsigned(si);
        const auto t0 = std::chrono::steady_clock::now();
        kgeo::Landscape land;
        const kgeo::Scene* scene = &land;
        if (!o.map.empty()) scene = &mapScene;   // real imagery: the same ground every seed
        else land.build(seed, o.size);
        const kgeo::Scene& L = *scene;
        double he, hn;
        L.home(he, hn);
        geo::Memory mem;
        mem.setOrigin(0, 0);
        mem.markPlace("home", he, hn, 0);
        // ---- the satellite, before anything flies ----
        cv::Mat sat;
        if (o.memory != "flight") {
            kgeo::Condition sc;
            sc.season = o.satSeason;
            sc.year = 0;
            sc.sunElevDeg = o.satSunEl;
            sc.sunAzDeg = o.satSunAz;
            const int px = int(o.size / 0.5f);
            sat = L.renderSatellite(0.25, o.size - 0.25, px, px, 0.5f, sc);
            cv::Mat lv = sat;
            double e0 = 0.25, n0 = o.size - 0.25;
            for (int level = 3; level <= 6; ++level) {
                mem.addSatellite(geo::fromRaster(lv, e0, n0, level), 1);
                cv::Mat next;
                cv::resize(lv, next, cv::Size(lv.cols / 2, lv.rows / 2), 0, 0, cv::INTER_AREA);
                const double g = geo::levelGsd(level);
                e0 += 0.5 * g;
                n0 -= 0.5 * g;
                lv = next;
            }
        }
        const size_t satEntries = mem.size();

        // ---- routes ----
        std::mt19937 rng(seed * 31u + 7u);
        std::uniform_real_distribution<double> U(0, 1);
        auto inside = [&](double e, double n) {
            const double m = 120;
            return cv::Point2d(std::clamp(e, m, double(o.size) - m), std::clamp(n, m, double(o.size) - m));
        };
        const double a0 = U(rng) * 2 * kPi;
        const double r = std::min(double(o.outM), 0.45 * o.size);
        const cv::Point2d P1 = inside(he + r * std::sin(a0), hn + r * std::cos(a0));
        const cv::Point2d P2 = inside(he + r * std::sin(a0 + 1.6), hn + r * std::cos(a0 + 1.6));
        const cv::Point2d Q = inside(he + r * std::sin(a0 - 1.2), hn + r * std::cos(a0 - 1.2));

        // ---- teach flights, with GNSS ----
        if (o.memory != "sat") {
            kgeo::Condition tc;
            tc.season = o.teachSeason;
            tc.year = o.years;
            tc.sunElevDeg = 45;
            tc.sunAzDeg = 140;
            for (int k = 0; k < o.teach; ++k) {
                Flight F;
                F.L = &L;
                F.mem = &mem;
                F.cond = tc;
                F.legs = {P1, P2};
                F.learn = true;
                F.tag = uint16_t(1 + k);
                F.seed = seed * 100 + unsigned(k);
                fly(F, o, nullptr, nullptr, nullptr);
            }
        }
        const size_t learned = mem.size() - satEntries;

        // ---- the test flight, and its VIO-only twin ----
        kgeo::Condition fc;
        fc.season = o.season;
        fc.year = o.years;
        fc.sunElevDeg = o.sunEl;
        fc.sunAzDeg = o.sunAz;
        Flight T;
        T.L = &L;
        T.mem = &mem;
        T.cond = fc;
        T.legs = {P1, Q};
        T.gpsLegs = 2;                     // GNSS lost on reaching Q
        T.learn = o.memory != "sat";
        T.tag = uint16_t(100);
        T.seed = seed * 100 + 99;
        Flight B = T;                       // flown first, touching nothing in the memory
        B.useMap = false;
        B.learn = false;
        T.useMap = true;
        Track trk, trkB;
        cv::Mat sample;
        geo::GroundPatch samplePatch;
        const Stats sv = fly(B, o, o.shot.empty() ? nullptr : &trkB, nullptr, nullptr);
        const Stats sf = fly(T, o, o.shot.empty() ? nullptr : &trk, &sample, &samplePatch);
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

        std::printf("[geoloc] seed %u: memory %zu satellite + %zu learned entries; %.0f m without GNSS\n", seed,
                    satEntries, learned, sf.deniedM);
        std::printf("[geoloc]   fixes: %d tried, %d found (%d satellite, %d learned), %d accepted, "
                    "%d wrong found, %d WRONG ACCEPTED; mean fix error %.2f m\n",
                    sf.tried, sf.ok, sf.satFix, sf.flightFix, sf.accepted, sf.wrongOk, sf.wrongAccepted,
                    sf.nFixErr ? sf.sumFixErr / sf.nFixErr : 0.0);
        std::printf("[geoloc]   fix error: satellite %.2f m mean, %.1f m worst (%d); learned %.2f m mean, %.1f m worst (%d)\n",
                    sf.srcN[0] ? sf.srcSum[0] / sf.srcN[0] : 0.0, sf.srcMax[0], sf.srcN[0],
                    sf.srcN[1] ? sf.srcSum[1] / sf.srcN[1] : 0.0, sf.srcMax[1], sf.srcN[1]);
        std::printf("[geoloc]   found by height: <10 m %d/%d, 10-30 m %d/%d, 30-70 m %d/%d, >70 m %d/%d\n",
                    sf.okBand[0], sf.triedBand[0], sf.okBand[1], sf.triedBand[1], sf.okBand[2], sf.triedBand[2],
                    sf.okBand[3], sf.triedBand[3]);
        std::printf("[geoloc]   VIO only : arrived %.1f m from home, LANDED %.1f m off, worst %.1f m\n", sv.arriveErr,
                    sv.landErr, sv.maxErr);
        std::printf("[geoloc]   with map : arrived %.1f m from home, LANDED %.1f m off, worst %.1f m  (%.0f s)\n",
                    sf.arriveErr, sf.landErr, sf.maxErr, secs);
        std::fflush(stdout);   // a long run shows each seed as it lands, also into a file
        if (sf.wrongAccepted) anyWrongAccepted = 1;
        landV.push_back(sv.landErr);
        landF.push_back(sf.landErr);
        maxV.push_back(sv.maxErr);
        maxF.push_back(sf.maxErr);
        tot.tried += sf.tried; tot.ok += sf.ok; tot.accepted += sf.accepted;
        tot.wrongOk += sf.wrongOk; tot.wrongAccepted += sf.wrongAccepted;
        tot.satFix += sf.satFix; tot.flightFix += sf.flightFix;
        for (int q = 0; q < 2; ++q) {
            tot.srcSum[q] += sf.srcSum[q];
            tot.srcN[q] += sf.srcN[q];
            tot.srcMax[q] = std::max(tot.srcMax[q], sf.srcMax[q]);
        }

        if (!o.csv.empty()) {
            const bool fresh = !std::ifstream(o.csv).good();
            std::ofstream f(o.csv, std::ios::app);
            if (fresh)
                f << "seed,memory,teach,season,teach_season,sat_season,years,sun_el,sun_az,alt,denied_m,tried,found,"
                     "sat_fix,learned_fix,accepted,wrong_found,wrong_accepted,fix_err_m,vio_arrive_m,map_arrive_m,"
                     "vio_land_m,map_land_m,vio_worst_m,map_worst_m,sat_err_mean,sat_err_max,learned_err_mean,learned_err_max\n";
            char row[512];
            std::snprintf(row, sizeof row,
                          "%u,%s,%d,%s,%s,%s,%d,%.0f,%.0f,%.0f,%.0f,%d,%d,%d,%d,%d,%d,%d,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,"
                          "%.2f,%.1f,%.2f,%.1f\n",
                          seed, o.memory.c_str(), o.teach, kgeo::seasonName(o.season), kgeo::seasonName(o.teachSeason),
                          kgeo::seasonName(o.satSeason), o.years, o.sunEl, o.sunAz, o.alt, sf.deniedM, sf.tried, sf.ok,
                          sf.satFix, sf.flightFix, sf.accepted, sf.wrongOk, sf.wrongAccepted,
                          sf.nFixErr ? sf.sumFixErr / sf.nFixErr : -1.0, sv.arriveErr, sf.arriveErr, sv.landErr,
                          sf.landErr, sv.maxErr, sf.maxErr, sf.srcN[0] ? sf.srcSum[0] / sf.srcN[0] : -1.0,
                          sf.srcMax[0], sf.srcN[1] ? sf.srcSum[1] / sf.srcN[1] : -1.0, sf.srcMax[1]);
            f << row;
        }
        if (!o.shot.empty() && si == 0) {
            // The map: the area at 2 m, the routes, the fixes.
            cv::Mat base;
            if (!sat.empty()) cv::resize(sat, base, cv::Size(), 0.25, 0.25, cv::INTER_AREA);
            else {
                kgeo::Condition sc;
                base = L.renderSatellite(1.0, o.size - 1.0, int(o.size / 2), int(o.size / 2), 2.f, sc);
            }
            cv::Mat m8, col;
            base.convertTo(m8, CV_8U, 200.0);
            cv::cvtColor(m8, col, cv::COLOR_GRAY2BGR);
            const double k = double(col.cols) / o.size;
            auto P = [&](const cv::Point2d& p) { return cv::Point(int(p.x * k), int((o.size - p.y) * k)); };
            auto line = [&](const std::vector<cv::Point2d>& v, cv::Scalar c, int w) {
                for (size_t i = 1; i < v.size(); ++i) cv::line(col, P(v[i - 1]), P(v[i]), c, w, cv::LINE_AA);
            };
            line(trkB.est, cv::Scalar(60, 60, 230), 2);    // VIO only (red)
            line(trk.truth, cv::Scalar(255, 255, 255), 1); // where it really flew (white)
            line(trk.est, cv::Scalar(80, 220, 80), 2);     // its estimate with the map (green)
            for (const auto& fx : trk.fixes) {
                const cv::Scalar c = fx.second == 0 ? cv::Scalar(80, 255, 80) : fx.second == 1 ? cv::Scalar(0, 220, 255)
                                   : fx.second == 2 ? cv::Scalar(255, 0, 255) : cv::Scalar(0, 140, 255);
                cv::circle(col, P(fx.first), fx.second >= 2 ? 6 : 3, c, fx.second >= 2 ? 2 : -1, cv::LINE_AA);
            }
            cv::circle(col, P({he, hn}), 9, cv::Scalar(255, 220, 0), 2, cv::LINE_AA);
            cv::putText(col, "home", P({he, hn}) + cv::Point(12, 5), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                        cv::Scalar(255, 220, 0), 1, cv::LINE_AA);
            cv::putText(col, "white: truth  green: estimate with map fixes  red: VIO only  dots: fixes "
                             "(green taken, yellow refused, magenta WRONG taken)",
                        cv::Point(8, col.rows - 10), cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(255, 255, 255), 1,
                        cv::LINE_AA);
            cv::imwrite(o.shot + "_map.png", col);
            if (!sample.empty() && samplePatch.ok()) {
                cv::Mat p8, both;
                samplePatch.img.convertTo(p8, CV_8U, 255.0);
                cv::resize(p8, p8, cv::Size(int(p8.cols * double(sample.rows) / p8.rows), sample.rows));
                cv::hconcat(sample, p8, both);
                cv::imwrite(o.shot + "_frame.png", both);
            }
            std::printf("[geoloc] pictures: %s_map.png, %s_frame.png\n", o.shot.c_str(), o.shot.c_str());
        }
    }
    auto ms = [](const std::vector<double>& v, double& m, double& se) {
        m = 0;
        for (double x : v) m += x;
        m /= double(v.size());
        double s = 0;
        for (double x : v) s += (x - m) * (x - m);
        se = v.size() > 1 ? std::sqrt(s / double(v.size() - 1) / double(v.size())) : 0;
    };
    if (o.seeds > 1) {
        double a, b, c, d;
        ms(landV, a, b);
        ms(landF, c, d);
        std::printf("[geoloc] OVER %d SEEDS: landed %.1f +/- %.1f m off on VIO alone, %.1f +/- %.1f m with the map\n",
                    o.seeds, a, b, c, d);
        ms(maxV, a, b);
        ms(maxF, c, d);
        std::printf("[geoloc]   worst error without GNSS: %.1f +/- %.1f m VIO alone, %.1f +/- %.1f m with the map\n", a, b, c, d);
        std::printf("[geoloc]   fixes: %d tried, %d found (%d satellite, %d learned), %d accepted, %d wrong found, "
                    "%d WRONG ACCEPTED\n",
                    tot.tried, tot.ok, tot.satFix, tot.flightFix, tot.accepted, tot.wrongOk, tot.wrongAccepted);
        std::printf("[geoloc]   fix error: satellite %.2f m mean, %.1f m worst (%d); learned %.2f m mean, %.1f m worst (%d)\n",
                    tot.srcN[0] ? tot.srcSum[0] / tot.srcN[0] : 0.0, tot.srcMax[0], tot.srcN[0],
                    tot.srcN[1] ? tot.srcSum[1] / tot.srcN[1] : 0.0, tot.srcMax[1], tot.srcN[1]);
    }
    return anyWrongAccepted ? 7 : 0;
}

}  // namespace kgeoloc
