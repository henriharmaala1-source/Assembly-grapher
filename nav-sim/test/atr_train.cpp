// atr_train -- train the vehicle ATR (atr.hpp) on the simulator's own towns,
// and measure it on one it never saw.
//
//   atr_train [--seeds A-B] [--test-seed S] [--views N] [--out FILE.yml] [--dump DIR]
//             [--height LO-HI] [--dist LO-HI]   (the camera's height and range)
//
// For each training seed: a town (genTown), every vehicle in it found as a
// connected set of car voxels (katr::VehicleIndex), and N forward views from
// 2.5-4 m up -- most aimed at a vehicle 4-16 m off, the rest anywhere. Each
// view is rendered as the film renders it (renderFootage, materialStyle) and
// labelled from the world: a vehicle's box is the box of the pixels whose ray
// meets it first. Positives: each box padded to the 72x40 window, and its
// mirror. Negatives: random windows clear of every box, then one round of HARD
// negatives -- the first model's false alarms on the training views.
//
// Then the held-out seed (default 101, the town the films fly): views drawn
// the same way, the detector run at several thresholds, and precision/recall
// at IoU >= 0.4 against the truth. That table is the ATR's measurement; the
// model file is what kestrel compiles in (nav-sim/models/atr_vehicle_hog.yml).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>

#include "atr.hpp"
#include "footage.hpp"
#include "voxel_world.hpp"

namespace {

struct View {
    cv::Mat gray;
    std::vector<katr::TruthBox> truth;
};

const int kMinH = 22;   // truth boxes shorter than this are not asked for

bool freeAt(const sim::VoxelWorld& w, float e, float n, float u) {
    int x, y, z;
    w.worldToCell(e, n, u, x, y, z);
    const int r = int(std::ceil(0.6f / w.cell()));
    for (int dz = -r; dz <= r; ++dz)
        for (int dy = -r; dy <= r; ++dy)
            for (int dx = -r; dx <= r; ++dx)
                if (w.solid(x + dx, y + dy, z + dz)) return false;
    return w.inBounds(x, y, z);
}

// The camera's height over the street and its distance to the vehicle it is
// aimed at. Default: the forward camera at 2.5-4 m, 4-16 m off. --height /
// --dist give the GIMBAL camera of a mission flown higher (kestrel sitl
// --gcs-mission): 12-25 m up, 10-40 m off, looking down at it.
float gH0 = 2.5f, gH1 = 4.f, gD0 = 4.f, gD1 = 16.f;

std::vector<View> makeViews(unsigned seed, int nViews, std::mt19937& rng) {
    sim::VoxelWorld w;
    sim::TownParams tp; tp.seed = seed;
    tp.heightM = std::max(tp.heightM, gH1 + 4.f);       // room above the roofs for the gimbal's views
    sim::WorldSpawn sp;
    sim::genTown(w, tp, &sp);
    katr::VehicleIndex vi;
    vi.build(w);
    std::uniform_real_distribution<float> U(0.f, 1.f);
    auto u = [&](float a, float b) { return a + (b - a) * U(rng); };
    std::vector<View> out;
    const float size = tp.sizeM;
    int tries = 0;
    while (int(out.size()) < nViews && tries++ < nViews * 40) {
        sim::CamPose cam;
        cam.u = sp.sGround + u(gH0, gH1);
        if (U(rng) < 0.7f && vi.count() > 0) {
            const cv::Point3f c = vi.centres()[size_t(rng() % vi.centres().size())];
            const float d = u(gD0, gD1), b = u(0.f, 6.2832f);
            cam.e = c.x + d * std::sin(b); cam.n = c.y + d * std::cos(b);
            cam.yawDeg = float(std::atan2(c.x - cam.e, c.y - cam.n) * 180 / 3.14159265) + u(-20.f, 20.f);
            cam.pitchDeg = -float(std::atan2(cam.u - c.z, d) * 180 / 3.14159265) + u(-5.f, 5.f);
        } else {
            cam.e = u(4.f, size - 4.f); cam.n = u(4.f, size - 4.f);
            cam.yawDeg = u(0.f, 360.f);
            // Aimed nowhere in particular, at the same depression as an aimed view.
            const float dep = float(std::atan2(0.5f * (gH0 + gH1), 0.5f * (gD0 + gD1)) * 180 / 3.14159265);
            cam.pitchDeg = gH1 <= 4.f ? u(-20.f, -5.f) : -dep + u(-10.f, 10.f);   // the forward model's, unchanged
        }
        if (!freeAt(w, cam.e, cam.n, cam.u)) continue;
        const cv::Mat bgr = sim::renderFootage(w, cam, katr::kCamW, katr::kCamH, katr::kCamHfov, 60.f,
                                               sp.sGround + 0.3f, sim::materialStyle());
        View v;
        cv::cvtColor(bgr, v.gray, cv::COLOR_BGR2GRAY);
        v.truth = katr::truthVehicles(w, vi, cam, katr::kCamW, katr::kCamH, katr::kCamHfov);
        out.push_back(std::move(v));
    }
    return out;
}

// A box padded to the window's shape (and a 12 % margin), as a window crop.
bool windowCrop(const cv::Mat& g, const cv::Rect& b, cv::Mat& out) {
    const float ar = float(katr::kWinW) / katr::kWinH;
    float w = b.width * 1.12f, h = b.height * 1.12f;
    if (w / h < ar) w = h * ar; else h = w / ar;
    const float cx = b.x + b.width * 0.5f, cy = b.y + b.height * 0.5f;
    cv::Rect r(int(cx - w / 2), int(cy - h / 2), int(w), int(h));
    const cv::Rect img(0, 0, g.cols, g.rows);
    if ((r & img).area() < 0.85 * r.area()) return false;          // mostly off the frame
    cv::Mat pad;
    cv::copyMakeBorder(g, pad, 64, 64, 64, 64, cv::BORDER_REPLICATE);
    const cv::Rect rp = r + cv::Point(64, 64);
    if ((rp & cv::Rect(0, 0, pad.cols, pad.rows)) != rp) return false;   // past even the border
    cv::resize(pad(rp), out, {katr::kWinW, katr::kWinH}, 0, 0, cv::INTER_AREA);
    return true;
}

cv::HOGDescriptor makeHog() {
    return cv::HOGDescriptor(cv::Size(katr::kWinW, katr::kWinH), cv::Size(16, 16), cv::Size(8, 8), cv::Size(8, 8), 9);
}

// A LINEAR SVM by dual coordinate descent (Hsieh et al. 2008, LIBLINEAR's
// L2-regularised L1-loss solver), with a bias feature. OpenCV's ml::SVM is a
// kernel SMO solver: on tens of thousands of HOG vectors it did not finish in
// ten minutes; this takes seconds. Returns HOGDescriptor's detector layout:
// the weights, then the bias (score = w.x + b, positive = vehicle).
std::vector<float> trainLinearSvm(const std::vector<std::vector<float>>& X, const std::vector<int>& y, double C,
                                  int epochs, std::mt19937& rng) {
    const size_t n = X.size(), d = X[0].size();
    // CLASS WEIGHTS: far more windows are not vehicles than are; each class
    // carries the same total weight, or the empty answer wins.
    size_t np = 0;
    for (int v : y) np += v > 0;
    const double cPos = C * 0.5 * double(n) / std::max<size_t>(1, np), cNeg = C * 0.5 * double(n) / std::max<size_t>(1, n - np);
    std::vector<double> w(d + 1, 0.0), alpha(n, 0.0), qii(n);
    for (size_t i = 0; i < n; ++i) {
        double q = 1.0;                                  // the bias feature
        for (float v : X[i]) q += double(v) * v;
        qii[i] = q;
    }
    std::vector<size_t> order(n);
    for (size_t i = 0; i < n; ++i) order[i] = i;
    for (int ep = 0; ep < epochs; ++ep) {
        std::shuffle(order.begin(), order.end(), rng);
        double maxPg = 0;
        for (size_t i : order) {
            const double yi = y[i];
            double g = w[d];
            for (size_t k = 0; k < d; ++k) g += w[k] * X[i][k];
            g = yi * g - 1.0;
            const double Ci = yi > 0 ? cPos : cNeg;
            double pg = g;
            if (alpha[i] <= 0) pg = std::min(g, 0.0);
            else if (alpha[i] >= Ci) pg = std::max(g, 0.0);
            maxPg = std::max(maxPg, std::fabs(pg));
            if (pg == 0) continue;
            const double old = alpha[i];
            alpha[i] = std::min(std::max(old - g / qii[i], 0.0), Ci);
            const double s = (alpha[i] - old) * yi;
            for (size_t k = 0; k < d; ++k) w[k] += s * X[i][k];
            w[d] += s;
        }
        if (maxPg < 1e-3) break;
    }
    return std::vector<float>(w.begin(), w.end());
}

struct Score { int tp = 0, fp = 0, fn = 0, tpBig = 0, fnBig = 0; };
Score evaluate(const cv::HOGDescriptor& hog, const std::vector<View>& views, double thr, float upscale) {
    Score s;
    for (const View& v : views) {
        cv::Mat g = v.gray;
        if (upscale != 1.f) cv::resize(g, g, {}, upscale, upscale);
        std::vector<cv::Rect> found;
        std::vector<double> wts;
        hog.detectMultiScale(g, found, wts, thr, cv::Size(8, 8), cv::Size(0, 0), 1.1, 2.0, false);
        std::vector<bool> used(v.truth.size(), false);
        for (cv::Rect r : found) {
            r = cv::Rect(int(r.x / upscale), int(r.y / upscale), int(r.width / upscale), int(r.height / upscale));
            int best = -1; double bi = 0.0;
            for (size_t k = 0; k < v.truth.size(); ++k) {
                const double q = katr::iou(r, v.truth[k].box);
                if (q > bi) { bi = q; best = int(k); }
            }
            if (best >= 0 && bi >= 0.4) {
                if (v.truth[size_t(best)].box.height < kMinH) continue;   // not asked for: neither hit nor miss
                if (!used[size_t(best)]) { used[size_t(best)] = true; ++s.tp; s.tpBig += v.truth[size_t(best)].box.height >= 40; }
                // a second box on a found vehicle is a duplicate, not an alarm
            } else if (best >= 0 && bi >= 0.1) {
                continue;                                               // a loose box on a vehicle: neither
            } else {
                ++s.fp;
            }
        }
        for (size_t k = 0; k < v.truth.size(); ++k)
            if (!used[k] && v.truth[k].box.height >= kMinH) { ++s.fn; s.fnBig += v.truth[k].box.height >= 40; }
    }
    return s;
}

}  // namespace

int main(int argc, char** argv) {
    int s0 = 1, s1 = 24, nViews = 60, nTest = 120;
    unsigned testSeed = 101;
    std::string out = "atr_vehicle_hog.yml", dump, evalOnly;
    float upscale = 1.4f;
    std::string show;
    double assertThr = -99, assertP = 0, assertR = 0;     // --assert THR P R: fail below these
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        const bool more = i + 1 < argc;
        if (a == "--seeds" && more) std::sscanf(argv[++i], "%d-%d", &s0, &s1);
        else if (a == "--test-seed" && more) testSeed = unsigned(std::atoi(argv[++i]));
        else if (a == "--views" && more) nViews = std::atoi(argv[++i]);
        else if (a == "--test-views" && more) nTest = std::atoi(argv[++i]);
        else if (a == "--out" && more) out = argv[++i];
        else if (a == "--dump" && more) dump = argv[++i];
        else if (a == "--eval" && more) evalOnly = argv[++i];
        else if (a == "--upscale" && more) upscale = float(std::atof(argv[++i]));
        else if (a == "--show" && more) show = argv[++i];
        else if (a == "--height" && more) std::sscanf(argv[++i], "%f-%f", &gH0, &gH1);
        else if (a == "--dist" && more) std::sscanf(argv[++i], "%f-%f", &gD0, &gD1);
        else if (a == "--assert" && i + 3 < argc) {
            assertThr = std::atof(argv[++i]); assertP = std::atof(argv[++i]); assertR = std::atof(argv[++i]);
        }
        else { std::fprintf(stderr, "usage: atr_train [--seeds A-B] [--test-seed S] [--views N] [--out F] [--dump DIR]\n"); return 2; }
    }
    const auto t0 = std::chrono::steady_clock::now();
    auto secs = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    std::mt19937 rng(12345);
    cv::HOGDescriptor hog = makeHog();
    if (!evalOnly.empty()) {
        if (!hog.load(evalOnly)) { std::fprintf(stderr, "cannot read %s\n", evalOnly.c_str()); return 1; }
        s0 = 1; s1 = 0;                                  // no training
    }
    std::vector<View> train;
    for (int s = s0; s <= s1; ++s) {
        if (unsigned(s) == testSeed) continue;
        std::vector<View> v = makeViews(unsigned(s), nViews, rng);
        int boxes = 0;
        for (const View& x : v) boxes += int(x.truth.size());
        std::printf("seed %3d: %zu views, %d vehicle boxes  (%.0f s)\n", s, v.size(), boxes, secs());
        std::fflush(stdout);
        for (View& x : v) train.push_back(std::move(x));
    }
    // POSITIVES and random NEGATIVES.
    std::vector<std::vector<float>> feats;
    std::vector<int> labels;
    auto add = [&](const cv::Mat& win, int label) {
        std::vector<float> f;
        hog.compute(win, f);
        feats.push_back(std::move(f));
        labels.push_back(label);
    };
    std::uniform_real_distribution<float> U(0.f, 1.f);
    int npos = 0, nneg = 0, dumped = 0;
    for (const View& v : train) {
        for (const katr::TruthBox& t : v.truth) {
            if (t.box.height < kMinH) continue;
            cv::Mat w;
            if (!windowCrop(v.gray, t.box, w)) continue;
            add(w, 1);
            cv::Mat f;
            cv::flip(w, f, 1);
            add(f, 1);
            npos += 2;
            if (!dump.empty() && dumped < 60) cv::imwrite(dump + "/pos_" + std::to_string(dumped++) + ".png", w);
        }
        for (int k = 0; k < 12; ++k) {
            const int h = int(24 + U(rng) * 120), wd = int(h * float(katr::kWinW) / katr::kWinH);
            if (wd >= v.gray.cols) continue;
            const cv::Rect r(int(U(rng) * (v.gray.cols - wd)), int(U(rng) * (v.gray.rows - h)), wd, h);
            bool clear = true;
            for (const katr::TruthBox& t : v.truth) clear = clear && katr::iou(r, t.box) < 0.05 && (r & t.box).area() < 0.3 * t.box.area();
            if (!clear) continue;
            cv::Mat w;
            cv::resize(v.gray(r), w, {katr::kWinW, katr::kWinH}, 0, 0, cv::INTER_AREA);
            add(w, -1);
            ++nneg;
        }
    }
    if (evalOnly.empty()) {
    std::printf("positives %d, negatives %d  (%.0f s)\n", npos, nneg, secs());
    auto trainSvm = [&]() { return trainLinearSvm(feats, labels, 0.1, 60, rng); };
    hog.setSVMDetector(trainSvm());
    std::printf("first model trained  (%.0f s)\n", secs());
    // HARD NEGATIVES, three rounds: each model's false alarms on a random
    // third of the views go back in as negatives, up to twice the positives a
    // round, and the model is trained again.
    int hard = 0;
    for (int round = 0; round < 3; ++round) {
        const int cap = hard + 2 * npos;
        std::vector<size_t> hv;
        for (size_t i = 0; i < train.size(); ++i) hv.push_back(i);
        std::shuffle(hv.begin(), hv.end(), rng);
        for (size_t j = 0; j < hv.size() / 3 && hard < cap; ++j) {
            const View& v = train[hv[j]];
            cv::Mat g;
            cv::resize(v.gray, g, {}, 1.4, 1.4);
            std::vector<cv::Rect> found;
            std::vector<double> wts;
            hog.detectMultiScale(g, found, wts, 0.0, cv::Size(8, 8), cv::Size(0, 0), 1.1, 0.0, false);
            for (cv::Rect r : found) {
                r = cv::Rect(int(r.x / 1.4), int(r.y / 1.4), int(r.width / 1.4), int(r.height / 1.4)) &
                    cv::Rect(0, 0, v.gray.cols, v.gray.rows);
                bool onCar = false;
                for (const katr::TruthBox& t : v.truth) onCar = onCar || katr::iou(r, t.box) >= 0.1;
                if (onCar || r.width < 8 || r.height < 8 || hard >= cap) continue;
                cv::Mat w;
                cv::resize(v.gray(r), w, {katr::kWinW, katr::kWinH}, 0, 0, cv::INTER_AREA);
                add(w, -1);
                ++hard;
            }
        }
        std::printf("round %d: hard negatives %d  (%.0f s)\n", round + 1, hard, secs());
        std::fflush(stdout);
        if (round < 2) hog.setSVMDetector(trainSvm());
    }
    hog.setSVMDetector(trainSvm());
    hog.save(out);
    std::printf("model -> %s  (%.0f s)\n", out.c_str(), secs());
    }
    // THE HELD-OUT TOWN.
    std::mt19937 trng(777);
    const std::vector<View> test = makeViews(testSeed, nTest, trng);
    int tb = 0;
    for (const View& v : test) for (const katr::TruthBox& t : v.truth) tb += t.box.height >= kMinH;
    std::printf("\nheld-out seed %u: %zu views, %d vehicles asked for (box >= %d px high)\n", testSeed, test.size(), tb, kMinH);
    std::printf("threshold  precision  recall  (>= 40 px)   tp  fp  fn\n");
    int failed = 0;
    for (double thr : {-0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0, 1.5}) {
        const Score s = evaluate(hog, test, thr, upscale);
        if (std::fabs(thr - assertThr) < 1e-6) {
            const double P = s.tp + s.fp ? double(s.tp) / (s.tp + s.fp) : 0.0, R = s.tp + s.fn ? double(s.tp) / (s.tp + s.fn) : 0.0;
            if (P < assertP || R < assertR) {
                std::printf("FAIL: at threshold %.2f precision %.2f (want >= %.2f), recall %.2f (want >= %.2f)\n", thr, P,
                            assertP, R, assertR);
                failed = 1;
            }
        }
        std::printf("  %4.1f      %5.2f     %5.2f    %5.2f     %3d %3d %3d\n", thr,
                    s.tp + s.fp ? double(s.tp) / (s.tp + s.fp) : 0.0, s.tp + s.fn ? double(s.tp) / (s.tp + s.fn) : 0.0,
                    s.tpBig + s.fnBig ? double(s.tpBig) / (s.tpBig + s.fnBig) : 0.0, s.tp, s.fp, s.fn);
    }
    if (!show.empty()) {
        // Truth green, detections (threshold 0.5) yellow, on the first 16 views with a vehicle.
        int k = 0;
        for (const View& v : test) {
            if (v.truth.empty() || k >= 16) continue;
            cv::Mat im;
            cv::cvtColor(v.gray, im, cv::COLOR_GRAY2BGR);
            for (const katr::TruthBox& t : v.truth) cv::rectangle(im, t.box, {0, 255, 0}, 2);
            cv::Mat g;
            cv::resize(v.gray, g, {}, upscale, upscale);
            std::vector<cv::Rect> found; std::vector<double> wts;
            hog.detectMultiScale(g, found, wts, 0.5, cv::Size(8, 8), cv::Size(0, 0), 1.1, 2.0, false);
            for (const cv::Rect& r : found)
                cv::rectangle(im, cv::Rect(int(r.x / upscale), int(r.y / upscale), int(r.width / upscale), int(r.height / upscale)),
                              {0, 255, 255}, 2);
            cv::imwrite(show + "/v" + std::to_string(k++) + ".png", im);
        }
    }
    std::printf("(%.0f s)\n", secs());
    return failed;
}

// The trainer MAKES the model; it has none compiled in.
namespace katr {
const unsigned char* atrModelBytes() { return nullptr; }
size_t atrModelSize() { return 0; }
const unsigned char* atrAerialModelBytes() { return nullptr; }
size_t atrAerialModelSize() { return 0; }
}  // namespace katr
