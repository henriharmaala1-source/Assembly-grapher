// The demo. See kestrel_demo.hpp for what it shows and why those four things.
#include "kestrel_demo.hpp"

#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#if SIM_HAVE_HIGHGUI
#include <opencv2/highgui.hpp>
#endif
#if KESTREL_HAVE_OBJDETECT
#include <opencv2/objdetect.hpp>
#endif
#if KESTREL_HAVE_DNN
#include <opencv2/dnn.hpp>
#endif
// getCudaEnabledDeviceCount() is in core and returns 0 on a build without
// CUDA, so this header is safe everywhere and the question is answered at RUN
// time. That matters for the same reason librealsense is loaded at run time:
// the machine the demo is shown on is not the machine it was built on.
#include <opencv2/core/cuda.hpp>
#include <opencv2/core/ocl.hpp>
#if KESTREL_HAVE_VIDEOIO
#include <opencv2/videoio.hpp>
#endif

#include "depth_vis.hpp"
#include "flight_show.hpp"
#include "flight_view.hpp"
#include "frame_source.hpp"
#include "nav_pipeline.hpp"
#include "visual_pose.hpp"
#include "person_detector.hpp"
#include "rl_env.hpp"
#include "voxel_map.hpp"

namespace kdemo {
namespace {

// ------------------------------------------------------------------ painting
// The launcher's palette (kestrel_gui.cpp), so the two windows read as one app.
const cv::Scalar INK{242, 240, 238}, DIM{160, 152, 146}, EDGE{84, 77, 70};
const cv::Scalar BG{34, 30, 27}, WARN{60, 160, 250}, OK{120, 210, 120};
const cv::Scalar CARD{44, 39, 35}, HEADER{44, 39, 35}, ACCENT{214, 146, 60};

void txt(cv::Mat& im, const std::string& s, int x, int y, double sc,
         const cv::Scalar& c, int th = 1) {
    cv::putText(im, s, {x, y}, cv::FONT_HERSHEY_SIMPLEX, sc, {0, 0, 0}, th + 2,
                cv::LINE_AA);
    cv::putText(im, s, {x, y}, cv::FONT_HERSHEY_SIMPLEX, sc, c, th, cv::LINE_AA);
}

// KEEP THE FRONT OF A CAPTION. Same rule as the GUI's buttons and for the same
// reason: the first words say which pane this is, and eliding them leaves a
// parenthetical that is identical for all four.
std::string fit(const std::string& s, int wpx, double sc) {
    int base = 0;
    if (cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, sc, 1, &base).width <= wpx)
        return s;
    std::string t = s;
    while (t.size() > 3 &&
           cv::getTextSize(t + "...", cv::FONT_HERSHEY_SIMPLEX, sc, 1, &base).width > wpx)
        t.pop_back();
    return t + "...";
}

// Scale to fit WITHOUT stretching. A depth image and an FPV render have
// different aspects, and stretching one to the pane silently changes the
// apparent field of view -- which is exactly the quantity a viewer is trying
// to read off these panes.
cv::Mat letterbox(const cv::Mat& src, int w, int h) {
    cv::Mat out(h, w, CV_8UC3, BG);
    if (src.empty()) return out;
    const double s = std::min(double(w) / src.cols, double(h) / src.rows);
    cv::Mat r;
    // AREA when shrinking -- nearest-neighbour turned a live 848x480 depth
    // frame into speckle at pane size -- nearest when enlarging, so a cube
    // stays a cube.
    cv::resize(src, r, {}, s, s, s < 1.0 ? cv::INTER_AREA : cv::INTER_NEAREST);
    r.copyTo(out(cv::Rect((w - r.cols) / 2, (h - r.rows) / 2, r.cols, r.rows)));
    return out;
}

// One pane: the image, a frame, a title and a subtitle. The subtitle is where
// a pane says what it is ACTUALLY showing -- "classical: cover" rather than
// "learned" when no network loaded. A demo that mislabels its own panes is
// worse than a demo with fewer panes.
struct Pane {
    std::string title, sub;
    cv::Mat     img;
    cv::Scalar  subColour = DIM;
};

const int CAPTION_H = 46;   // title + subtitle strip under each image

void drawPane(cv::Mat& canvas, const cv::Rect& r, const Pane& p) {
    cv::rectangle(canvas, r, CARD, cv::FILLED);                 // a card
    const cv::Rect img(r.x, r.y, r.width, r.height - CAPTION_H);
    letterbox(p.img, img.width, img.height).copyTo(canvas(img));
    cv::rectangle(canvas, {r.x, r.y + r.height - CAPTION_H, 3, CAPTION_H}, ACCENT,
                  cv::FILLED);                                  // caption marker
    cv::rectangle(canvas, r, EDGE, 1);
    txt(canvas, fit(p.title, r.width - 20, 0.56),
        r.x + 10, r.y + r.height - 26, 0.56, INK, 1);
    txt(canvas, fit(p.sub, r.width - 20, 0.42),
        r.x + 10, r.y + r.height - 8, 0.42, p.subColour, 1);
}

// The window's header bar: the app mark, the title, and what the input is.
void drawHeader(cv::Mat& canvas, const std::string& title, const std::string& note) {
    cv::rectangle(canvas, {0, 0, canvas.cols, 38}, HEADER, cv::FILLED);
    cv::line(canvas, {0, 38}, {canvas.cols, 38}, EDGE, 1);
    cv::rectangle(canvas, {10, 8, 22, 22}, ACCENT, cv::FILLED);
    const std::vector<cv::Point> k{{16, 12}, {16, 26}, {20, 22}, {27, 26}, {22, 19}, {27, 12}};
    cv::polylines(canvas, k, false, INK, 2, cv::LINE_AA);
    cv::putText(canvas, title, {40, 26}, cv::FONT_HERSHEY_SIMPLEX, 0.62, INK, 2, cv::LINE_AA);
    int base = 0;
    const int tw = cv::getTextSize(title, cv::FONT_HERSHEY_SIMPLEX, 0.62, 2, &base).width;
    cv::putText(canvas, note, {52 + tw, 26}, cv::FONT_HERSHEY_SIMPLEX, 0.44, DIM, 1,
                cv::LINE_AA);
}

// THE LAYOUT, as data, so `check` can assert it without a display and without
// running a single frame.
struct Layout {
    cv::Size canvas;
    cv::Rect pane[4];
    cv::Rect strip;          // the status line along the bottom
};

Layout layoutFor(int paneW, int paneH) {
    Layout L;
    const int PAD = 8, TOP = 44;
    const int pw = paneW, ph = paneH + CAPTION_H;
    L.canvas = {PAD + 2 * pw + PAD + PAD, TOP + 2 * ph + PAD + 34 + PAD};
    for (int i = 0; i < 4; ++i)
        L.pane[i] = cv::Rect(PAD + (i % 2) * (pw + PAD), TOP + (i / 2) * (ph + PAD),
                             pw, ph);
    L.strip = cv::Rect(PAD, L.canvas.height - PAD - 26, L.canvas.width - 2 * PAD, 26);
    return L;
}

// ------------------------------------------------------------------ backends
// WHERE THE TWO NETWORKS RUN, decided at run time and REPORTED.
//
// A demo that claims CUDA and silently runs on the CPU is worse than one that
// never mentioned it: the number on screen is then a CPU number wearing a GPU
// label, and the first question anyone asks about a live demo is how fast it
// is. So the backend each net actually got is written on its pane.
//
// OpenCV will accept DNN_BACKEND_CUDA on a build without CUDA and quietly fall
// back, which is exactly the silent-wrong-label case -- hence the device count
// is checked first rather than the request being trusted.
// Was THIS OpenCV compiled with CUDA at all? The official Windows release is
// not -- and then no GPU, however good, can be used by it, which is a
// different thing to say than "no device found".
bool opencvHasCuda() {
    const std::string b = cv::getBuildInformation();
    const size_t i = b.find("NVIDIA CUDA:");
    return i != std::string::npos && b.find("YES", i) < b.find('\n', i);
}

int cudaDevices() {
    try { return cv::cuda::getCudaEnabledDeviceCount(); }
    catch (const cv::Exception&) { return 0; }
}

// THE GPU WITHOUT CUDA. The prebuilt OpenCV has no CUDA but does have OpenCL,
// and NVIDIA's (and AMD's, and Intel's) driver ships an OpenCL runtime -- so
// dnn's OpenCL target reaches the same card. A laptop usually shows TWO GPUs,
// the integrated one first, so the discrete one is chosen by name before
// OpenCL first initialises (OPENCV_OPENCL_DEVICE is read once, then). Returns
// the device's name, or "" when there is no usable OpenCL GPU.
std::string openclGpu() {
    static std::string name = [] {
#if KESTREL_HAVE_DNN
        try {
            if (!std::getenv("OPENCV_OPENCL_DEVICE")) {
                std::vector<cv::ocl::PlatformInfo> plats;
                cv::ocl::getPlatfomsInfo(plats);
                std::string pick;
                int rank = 0;                         // NVIDIA > AMD > anything else
                for (auto& pl : plats)
                    for (int d = 0; d < pl.deviceNumber(); ++d) {
                        cv::ocl::Device dev;
                        pl.getDevice(dev, d);
                        if (dev.type() != cv::ocl::Device::TYPE_GPU &&
                            dev.type() != cv::ocl::Device::TYPE_DGPU) continue;
                        const int r = dev.isNVidia() ? 3 : dev.isAMD() ? 2 : 1;
                        if (r > rank) { rank = r; pick = pl.name() + ":GPU:" + dev.name(); }
                    }
                if (pick.empty()) return std::string();
#ifdef _WIN32
                _putenv_s("OPENCV_OPENCL_DEVICE", pick.c_str());
#else
                setenv("OPENCV_OPENCL_DEVICE", pick.c_str(), 0);
#endif
            }
            cv::ocl::setUseOpenCL(true);
            if (!cv::ocl::haveOpenCL() || !cv::ocl::useOpenCL()) return std::string();
            const cv::ocl::Device& d = cv::ocl::Device::getDefault();
            if (!d.available() || (d.type() & cv::ocl::Device::TYPE_GPU) == 0) return std::string();
            return d.name();
        } catch (const cv::Exception&) { return std::string(); }
#else
        return std::string();
#endif
    }();
    return name;
}

// Can --cuda be honoured at all: a CUDA device, or failing that an OpenCL GPU.
bool gpuAvailable() { return cudaDevices() > 0 || !openclGpu().empty(); }

// Returns the label to print. `want` is Options::Cuda. *onGpu: the net was
// put on a GPU (CUDA or OpenCL).
std::string applyBackend(void* netv, int want, bool* onGpu) {
    *onGpu = false;
#if KESTREL_HAVE_DNN
    cv::dnn::Net& net = *static_cast<cv::dnn::Net*>(netv);
    if (want == Options::CUDA_OFF) {
        net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        return "cpu (--no-cuda)";
    }
    const int n = cudaDevices();
    if (n > 0) {
        try {
            net.setPreferableBackend(cv::dnn::DNN_BACKEND_CUDA);
            // FP16 is not free accuracy-wise and this is a detector and a
            // policy, not a benchmark, so the default target is the plain one.
            net.setPreferableTarget(cv::dnn::DNN_TARGET_CUDA);
            *onGpu = true;
            return cv::format("cuda (%d device%s)", n, n == 1 ? "" : "s");
        } catch (const cv::Exception& e) {
            return std::string("cpu (cuda refused: ") + e.what() + ")";
        }
    }
    // OpenCL only when the GPU was ASKED for: its first frames compile kernels
    // (a second or two), and on a small net it is not always faster, so the
    // default stays the CPU and the pane says which it got.
    if (want == Options::CUDA_ON) {
        const std::string g = openclGpu();
        if (!g.empty()) {
            try {
                net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
                net.setPreferableTarget(cv::dnn::DNN_TARGET_OPENCL);
                *onGpu = true;
                return "gpu via opencl (" + g + ")";
            } catch (const cv::Exception& e) {
                net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
                net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
                return std::string("cpu (opencl refused: ") + e.what() + ")";
            }
        }
    }
    net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    if (!opencvHasCuda()) return "cpu (this OpenCV has no CUDA)";
    return want == Options::CUDA_ON
             ? "cpu -- NO CUDA DEVICE, and --cuda asked for one"
             : "cpu (no cuda device)";
#else
    (void)netv; (void)want;
    return "cpu (this build has no opencv dnn)";
#endif
}

// --------------------------------------------------------------- the detector
// person_detector.hpp: built-in YOLOX-nano by default, HOG as the fallback,
// or any .onnx detector via --detector; range from the depth frame.

void drawPeople(cv::Mat& bgr, const std::vector<Person>& ps) {
    for (const Person& p : ps) {
        cv::rectangle(bgr, p.box, OK, 2);
        // The range is the point, so it goes on the box and not in a corner.
        const std::string lab = p.rangeM > 0.f
            ? cv::format("person  %.2f m", p.rangeM)
            : std::string("person  (no depth)");
        txt(bgr, lab, p.box.x, std::max(14, p.box.y - 6), 0.5,
            p.rangeM > 0.f ? OK : WARN, 1);
    }
}


// ---------------------------------------------------------------- the stages
// ONE SLOT PER STAGE, holding the latest FINISHED frame. A queue would be
// wrong here: the compositor wants the newest thing, not the oldest unshown
// one, and a stage that falls behind should drop frames rather than build a
// backlog that makes the pane lag further the longer the demo runs.
template <class T>
class Slot {
public:
    void publish(T v) {
        std::lock_guard<std::mutex> lk(m_);
        v_ = std::move(v);
        ++gen_;
    }
    bool take(T& out, unsigned long& seen) const {
        std::lock_guard<std::mutex> lk(m_);
        if (gen_ == seen) return false;
        out = v_; seen = gen_; return true;
    }
    unsigned long gen() const { std::lock_guard<std::mutex> lk(m_); return gen_; }

private:
    mutable std::mutex m_;
    T             v_{};
    unsigned long gen_ = 0;
};

// THE SIM PANE: FPV footage of the simulated scene, with the map the
// aircraft is building inset beside it -- first-person, then from above.
// Footage alone would show a scene the aircraft cannot see; the map alone is
// mostly fog, correctly, and a viewer cannot tell fog from failure. Together
// the gap between them IS the demonstration: what is there, and how much of
// it the aircraft has actually measured.
struct SimInsets { cv::Rect fpv, top; };
SimInsets simInsets(int iw, int ih) {
    const int m = std::max(4, iw / 80);
    const int W = iw * 36 / 100, H = W * 3 / 4;
    const int S = std::min(H, ih - H - 3 * m);          // top-down is square
    SimInsets r;
    r.fpv = cv::Rect(iw - W - m, m, W, H);
    r.top = cv::Rect(iw - S - m, m + H + m, S, S);
    return r;
}
cv::Mat composeSim(const cv::Mat& footage, const cv::Mat& belief,
                   const cv::Mat& topDown, int iw, int ih) {
    cv::Mat out = footage.empty() ? cv::Mat(ih, iw, CV_8UC3, BG)
                                  : letterbox(footage, iw, ih);
    const SimInsets r = simInsets(iw, ih);
    auto inset = [&](const cv::Mat& src, const cv::Rect& at, const char* label) {
        if (!src.empty()) letterbox(src, at.width, at.height).copyTo(out(at));
        cv::rectangle(out, at, INK, 1);
        txt(out, label, at.x + 4, at.y + at.height - 5, 0.36, INK, 1);
    };
    inset(belief, r.fpv, "MAP: what it believes");
    inset(topDown, r.top, "MAP from above");
    // Never mistakable for a sensor: this is the true scene, rendered.
    txt(out, "SIMULATED SCENE (truth)", 8, 18, 0.42, INK, 1);
    return out;
}

// A SIMULATED D435i on the simulated aircraft, for when no camera is plugged
// in. It runs the LIVE path unchanged -- stereo depth into navcore's
// NavPipeline (the aircraft's own), both tiers in first person -- so the two live
// panes show what --live will show, instead of repeating the SIM pane's own
// belief view. It keeps its own copy of the world (same name, same seed, so the
// same geometry) because the planner thread rebuilds its world on reset.
//
// 424x240: a real D435i depth mode, and what a laptop can stereo-match at a
// usable rate here (45 ms; 848x480 is 194 ms). Its honest marking range is
// shorter, ~2.5 m against ~3.5 m, and the caption says which camera it is.
//
// MOUNTED 20 DEG DOWN, like the sim's camera (voxel_live.cpp says why). Level,
// at the forest's 1.5 m, the first floor this camera sees is 2.7 m ahead and
// its map reaches 2.5 m -- so the floor never registered at all. Tilted, the
// floor is in view from 1.3 m and marked out to its reach.
constexpr float kSimEyeTiltDeg = -20.f;

// THE DEPTH PANE IS ON AN ABSOLUTE SCALE: red is 0 m, blue is 8 m and beyond,
// grey is no return. It was histogram-equalised, which makes red mean "the
// nearest thing in THIS frame" -- so floor 5-6 m away, well past the map's
// reach, painted the bottom of the pane red beside a voxel pane with nothing
// there, and read as a close-range blind spot in the map. Measured at that
// pose: every one of those returns was 5-6.4 m out. Equalising suits a
// scene you are inspecting; beside a map with a fixed reach, the colour has
// to mean a distance.
constexpr float kDepthScaleM = 8.f;
class SimEye {
public:
    explicit SimEye(const sim::EnvConfig& cfg) : cfg_(cfg) {
        cp_.width = 424; cp_.height = 240; cp_.hfovDeg = 87.f; cp_.baselineM = 0.05f;
    }
    // One frame from `pose` in world `world`, layout `seed`. It follows the
    // planner onto every new map. Returns false if nothing drawn.
    bool frame(const sim::CamPose& aircraft, const std::string& world, unsigned seed,
               int outW, int outH, cv::Mat& depthVis, cv::Mat& mapFpv, float& validFrac) {
        sim::CamPose pose = aircraft;
        pose.pitchDeg += kSimEyeTiltDeg;      // the camera's mount, not the airframe
        if (!twin_ || seed != seed_ || world != world_) {
            sim::EnvConfig c = cfg_; c.seed = seed; c.world = world;
            twin_.reset(new sim::VoxelEnv(c));
            cam_.reset(new sim::SimFrameSource(twin_->world(), cp_, /*truth*/ false));
            nav_.init(cam_->camera(), sim::NavPipelineParams(), pose);
            seed_ = seed;
            world_ = world;
        }
        cam_->setPose(pose);
        cv::Mat depth; sim::PoseHint hint;
        if (!cam_->next(depth, hint) || depth.empty()) return false;
        // The sim KNOWS its pose, so this map follows the aircraft (step()
        // recentres on it); the real camera's cannot, and holds a fixed pose.
        nav_.step(depth, pose);
        int valid = 0;
        for (int y = 0; y < depth.rows; ++y) {
            const float* r = depth.ptr<float>(y);
            for (int x = 0; x < depth.cols; ++x) valid += (r[x] > 0.f);
        }
        validFrac = float(valid) / std::max(1, depth.rows * depth.cols);
        // ABSOLUTE colour, not equalised -- see kDepthScaleM.
        depthVis = letterbox(sim::colourDepth(depth, kDepthScaleM), outW, outH);
        // BOTH TIERS, as voxel_live draws them: the fine map to its honest
        // range and the bearing field beyond. The fine map alone is fog past
        // 2.5-3.5 m, which from flying height is nearly the whole frame.
        mapFpv = letterbox(nav_.renderFpv(pose, 320, 180, cp_.hfovDeg), outW, outH);
        return true;
    }
private:
    sim::EnvConfig cfg_;
    sim::CamParams cp_;
    std::unique_ptr<sim::VoxelEnv> twin_;
    std::unique_ptr<sim::SimFrameSource> cam_;
    sim::NavPipeline nav_;
    unsigned seed_ = ~0u;
    std::string world_;
};

struct PlannerFrame {
    cv::Mat fpv, depth, top, footage;
    sim::CamPose pose;           // where the aircraft is, for the sim D435i
    std::string  world;          // which world it is flying
    unsigned     seed = 0;       // ... and which layout of it
    int          map = 0;        // how many maps this run has flown before this one
    float   travelM = 0, netM = 0;
    int     steps = 0, cells = 0, collisions = 0;
};
struct CameraFrame {
    cv::Mat depthVis, mapFpv, colour;
    cv::Mat depthRaw;            // CV_32F metres, for the detector's range
    // The D435i's RGB camera, when it streams, and the depth's ranges
    // re-projected into it (registerDepthToColour): a person found in colour
    // then reads a MEASURED range.
    cv::Mat rgb, rgbRange;
    float   validFrac = 0;
    std::string poseNote;        // what placed the map, for the pane caption
    bool    poseOk = true;
};
struct PeopleFrame {
    cv::Mat  image;
    int      n = 0;
    double   msPerFrame = 0;
    // Whether the image came from the camera that measured the depth. When it
    // did not, the boxes have no range and the pane says why.
    bool     aligned = false;
};

// ------------------------------------------------------------ policy loading
// The policy pane needs an ACTION each step. Three ways to get one, and the
// pane must always say which it used:
//
//   ONNX       the exported checkpoint, run through opencv dnn. No python at
//              demo time, so the binary stays the only thing to install.
//   classical  a named planner from rl_env.hpp. Not a stand-in for the policy
//              -- it is a different planner and is captioned as one.
//
// THE MASK IS NOT OPTIONAL. Selecting a masked primitive is treated as "hold"
// by the environment, so a network whose logits are used raw will appear to
// stall rather than to choose badly. Masked entries go to -inf before argmax,
// exactly as the trainer does it.
class Policy {
public:
    bool loadOnnx(const std::string& path, int want, std::string& note) {
#if KESTREL_HAVE_DNN
        if (path.empty()) return false;
        try {
            net_ = cv::dnn::readNet(path);
            if (net_.empty()) { note = "onnx loaded empty: " + path; return false; }
            haveNet_ = true;
            backend_ = applyBackend(&net_, want, &cuda_);
            note = "learned policy, onnx on " + backend_;
            return true;
        } catch (const cv::Exception& e) {
            note = std::string("onnx failed: ") + e.what();
            return false;
        }
#else
        (void)path;
        note = "this build has no opencv dnn";
        return false;
#endif
    }

    int act(const std::vector<float>& obs, const std::vector<uint8_t>& mask,
            int nPrims, sim::BaselinePolicy fallback, unsigned& rng) {
#if KESTREL_HAVE_DNN
        if (haveNet_) {
            try {
                cv::Mat in(1, int(obs.size()), CV_32F, (void*)obs.data());
                net_.setInput(in.clone());
                cv::Mat logits = net_.forward();
                logits = logits.reshape(1, 1);
                int best = -1; float bv = -1e30f;
                for (int i = 0; i < nPrims && i < logits.cols; ++i) {
                    if (i < int(mask.size()) && !mask[i]) continue;   // the mask
                    const float v = logits.at<float>(0, i);
                    if (v > bv) { bv = v; best = i; }
                }
                if (best >= 0) return best;
            } catch (const cv::Exception&) {
                // A network that throws mid-demo falls back rather than ending
                // the demo, and the caption already says which is flying.
                haveNet_ = false;
            }
        }
#endif
        return sim::chooseBaseline(fallback, obs, mask, nPrims, rng);
    }

    bool learned() const { return haveNet_; }
    const std::string& backend() const { return backend_; }
    bool onCuda() const { return cuda_; }

private:
    bool haveNet_ = false;
    std::string backend_ = "cpu";
    bool cuda_ = false;
#if KESTREL_HAVE_DNN
    cv::dnn::Net net_;
#endif
};

sim::BaselinePolicy baselineByName(const std::string& s, bool* found) {
    using P = sim::BaselinePolicy;
    const P all[] = {P::Random, P::FreeM, P::Goal, P::Score, P::FreeG,
                     P::NovelG, P::Cover, P::FrontRaw, P::Circler};
    for (P p : all)
        if (s == sim::baselineName(p)) { if (found) *found = true; return p; }
    if (found) *found = false;
    return P::Cover;
}

// ---------------------------------------------------------- synthetic camera
// WHAT --shot AND --check SEE. No device, no world, no policy: a frame that
// exercises every drawing path so the layout can be asserted in ctest. It is
// deliberately obviously fake -- a demo screenshot must never be mistakable
// for a measurement.
cv::Mat syntheticColour(int w, int h) {
    cv::Mat im(h, w, CV_8UC3, cv::Scalar(40, 44, 50));
    for (int y = 0; y < h; ++y)
        im.row(y) = cv::Scalar(34 + y * 30 / h, 38 + y * 34 / h, 46 + y * 40 / h);
    // A person-shaped silhouette, so the detector pane has something with the
    // right aspect in it even where no detector ran.
    const int cx = w / 2, cy = h / 2;
    cv::circle(im, {cx, cy - h / 6}, h / 14, cv::Scalar(180, 180, 185), cv::FILLED);
    cv::rectangle(im, cv::Rect(cx - h / 12, cy - h / 12, h / 6, h / 3),
                  cv::Scalar(170, 172, 180), cv::FILLED);
    txt(im, "synthetic frame -- no camera attached", 10, h - 12, 0.42, WARN, 1);
    return im;
}

// THE REAL CAMERA STAGE, one implementation for both windows: a RealSense or
// a recording, through the AIRCRAFT'S pipeline (navcore's NavPipeline, the map
// configured from THIS camera, plus the bearing field), placed by the pose
// source the demo was given, with the image the depth was measured in kept
// for the detector.
// The live camera's map cells -- see LiveCamera::step: 5 cm near, 10 cm past
// the near rung's honest range, the far tier's bearings beyond.
constexpr float kLiveCellM = 0.10f, kNearCellM = 0.05f;

// A LEVEL first-person picture turned into a camera ROLLED by `rollDeg`
// (DepthCamera::camToWorld's roll: positive = the right side down). Roll is
// about the optical axis, so for a pinhole it is exactly a rotation of the
// image about its centre: camera pixel p shows level pixel R(roll) p. Pass
// -roll to go the other way.
cv::Mat rollImage(const cv::Mat& src, float rollDeg, int interp) {
    const double a = rollDeg * CV_PI / 180.0, c = std::cos(a), s = std::sin(a);
    const double cx = (src.cols - 1) * 0.5, cy = (src.rows - 1) * 0.5;
    const cv::Matx23d M(c, -s, cx - c * cx + s * cy,
                        s,  c, cy - s * cx - c * cy);
    cv::Mat out;
    cv::warpAffine(src, out, M, src.size(), interp | cv::WARP_INVERSE_MAP,
                   cv::BORDER_CONSTANT, cv::Scalar::all(0));
    return out;
}

class LiveCamera {
public:
    LiveCamera(const Options& o, int iw, int ih) : o_(o), iw_(iw), ih_(ih) {
        if (o.source == Options::LIVE) {
            std::string err;
            sim::parsePoseMode(o.pose, poseMode_);
            const bool track = poseMode_ != sim::PoseMode::Fixed;
            // THE RGB CAMERA for people, unless IR was asked for (--infrared)
            // or people are off. It is refused quietly if the link cannot
            // carry it -- depth is never the price.
            const bool rgb = o.eyes == Options::AUTO || o.eyes == Options::COLOUR;
            src_ = sim::makeLiveSource(o.depthW, o.depthH, o.camFps, o.emitter, &err,
                                       o.emitter && track, poseMode_ == sim::PoseMode::Slam,
                                       rgb);
            note_ = src_ ? "RealSense" : ("no live camera: " + err);
        } else if (o.source == Options::REPLAY) {
            auto r = std::make_unique<sim::ReplayFrameSource>();
            std::string err;
            sim::parsePoseMode(o.pose, poseMode_);
            if (r->open(o.replayPath, &err)) {
                // The file's NAME: a caption has no room for the path to it.
                const size_t cut = o.replayPath.find_last_of("/\\");
                note_ = "replay " + (cut == std::string::npos ? o.replayPath
                                                              : o.replayPath.substr(cut + 1));
                src_ = std::move(r);
            }
            else note_ = "replay failed: " + err;
        } else {
            note_ = "simulated D435i on the sim aircraft";
        }
        if (ok()) {
            sim::VisualPoseParams vp;
            vp.mode = poseMode_;
            vp.emitter = o.emitter ? sim::EmitterMode::Strobe : sim::EmitterMode::Off;
            vp.slamSocket = o.slamSocket;
            vp.fps = float(o.camFps);
            visual_.init(*src_, vp);
        }
        t0_ = std::chrono::steady_clock::now();
    }
    bool ok() const { return src_ && src_->ok(); }
    const std::string& note() const { return note_; }

    // One frame into `f`; false when none arrived.
    // Mean milliseconds a frame spends in step() after it arrived: mapping,
    // the planner, the first-person render. For the 30 s performance line.
    double msPerFrame() const { return msAvg_.load(); }

    bool step(CameraFrame& f) {
        cv::Mat depth;
        sim::PoseHint hint;
        if (!ok() || !src_->next(depth, hint) || depth.empty()) return false;
        const auto tStep = std::chrono::steady_clock::now();
        struct Timer {
            std::chrono::steady_clock::time_point t0;
            std::atomic<double>* avg;
            ~Timer() {
                const double ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t0).count();
                avg->store(avg->load() * 0.9 + ms * 0.1);
            }
        } timer{tStep, &msAvg_};
        // POSE IS THE HONEST LIMIT, exactly as in voxel_live: a handheld
        // camera has none, so the map is built from a FIXED pose and says so.
        // Inventing motion here would produce a map that looks plausible and
        // means nothing.
        sim::CamPose pose = hint.valid ? hint.pose : sim::CamPose{};
        if (poseMode_ != sim::PoseMode::Fixed) {
            // Attitude from the camera's IMU; POSITION (and heading) from the
            // tracker, relative to where the map was begun.
            const double tNow = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t0_).count();
            const sim::PoseEstimate& ve = visual_.step(*src_, depth, pose, pose.yawDeg, tNow);
            if (ve.valid) {
                pose.e = origin_.e + ve.e; pose.n = origin_.n + ve.n;
                pose.u = origin_.u + ve.u; pose.yawDeg = ve.yawDeg;
                lastEst_ = pose;
            } else if (inited_) {
                // No pose this frame: HOLD the last one (the map does not
                // jump back to where it began).
                pose.e = lastEst_.e; pose.n = lastEst_.n; pose.u = lastEst_.u;
            }
            f.poseNote = std::string("pose ") + sim::poseModeName(poseMode_) + ": " +
                         ve.status + cv::format("   lost %d  resets %d", ve.lost, ve.resets);
            f.poseOk = ve.valid;
        } else {
            f.poseNote = "pose FIXED: move the camera and the map smears";
            f.poseOk = true;
        }
        if (!inited_) {
            // 0.10 m CELLS FOR THE DESK. The aircraft maps at 0.25 m, which
            // is right for flying through rooms and reads as a few big blocks
            // when the camera is pointed round a room from a desk (seen on
            // the first run with a real D435i). Same pipeline, finer cells;
            // the honest marking range shrinks with them (sqrt of the cell,
            // ~2.2 m at 848x480), which is the right trade up close. The
            // caption says which.
            sim::NavPipelineParams np;
            np.cell = kLiveCellM;
            // A DISPLAY MAP: carved to 6 m, not the aircraft's 25 (at 10 cm
            // that is 250 steps a ray), from every 3rd pixel -- at 2 m a
            // 10 cm cell is still crossed by ~20 rays. The planner drawn on
            // it only looks a few metres ahead anyway.
            np.maxCarveM = 6.f;
            np.stride = 3;
            nav_.init(src_->camera(), np, pose);
            // THE NEAR RUNG: 5 cm cells out to where 5 cm can honestly be
            // marked (sqrt of the cell: ~1.6 m at 848x480) -- a hand, a
            // chair leg, the edge of a desk. Free space is carved only a
            // little past that: this rung says nothing further out, and
            // carving 25 m in 5 cm steps would cost the frame rate for it.
            nearP_ = sim::fineMapParams(src_->camera(), kNearCellM, 2);
            nearP_.maxCarveM = nearP_.maxIntegM + 1.f;
            near_.init(nearP_, pose.e, pose.n, pose.u);
            origin_ = pose; lastEst_ = pose;
            inited_ = true;
        }
        plan_ = nav_.step(depth, pose);
        if (const sim::TrajectoryPlanner* tp = nav_.planner()) {
            chosen_ = tp->chosen();
            cands_ = tp->candidates();
        }
        near_.integrate(depth, src_->camera(), pose);
        int valid = 0;
        for (int y = 0; y < depth.rows; ++y) {
            const float* r = depth.ptr<float>(y);
            for (int x = 0; x < depth.cols; ++x) valid += (r[x] > 0.f);
        }
        f.validFrac = float(valid) / std::max(1, depth.rows * depth.cols);
        f.depthRaw = depth.clone();
        f.depthVis = kshow::depthPane(depth, 640, 640 * depth.rows / std::max(1, depth.cols),
                                      kDepthScaleM);
        // THE IMAGE THE DEPTH WAS MEASURED IN, when the source has one.
        // Registered with the depth by construction, so a box found here
        // indexes straight into f.depthRaw -- which is what makes "person at
        // 2.3 m" a measurement rather than an estimate from apparent height.
        cv::Mat ir;
        if (src_->intensity(ir) && !ir.empty()) cv::cvtColor(ir, f.colour, cv::COLOR_GRAY2BGR);
        src_->colour(f.rgb, f.rgbRange);
        // THE FIRST-PERSON MAP at a real resolution (it was 320 px wide and
        // scaled up: blocks on blocks), redrawn at most 10 times a second --
        // every frame still goes INTO the map.
        const auto now = std::chrono::steady_clock::now();
        if (fpv_.empty() || now - lastFpv_ > std::chrono::milliseconds(100)) {
            const float hf = src_->camera().params().hfovDeg;
            const int fw = 640, fh = 640 * depth.rows / std::max(1, depth.cols);
            // THE LADDER: near rung, then the pipeline's map, then the far
            // tier's bearings -- navcore's first-person render, one copy.
            const float nearEnd = nearP_.maxIntegM, mainEnd = nav_.mapParams().maxIntegM;
            std::vector<sim::VoxelMap::Layer> ladder;
            if (nearEnd < mainEnd) {
                ladder.push_back({&near_, 0.f, nearEnd});
                ladder.push_back({&nav_.map(), nearEnd, mainEnd});
            } else {
                ladder.push_back({&nav_.map(), 0.f, mainEnd});
            }
            cv::Mat hitMask, hitDist;
            const cv::Mat vox = sim::VoxelMap::renderLadder(ladder, pose.e, pose.n, pose.u,
                                                            pose.yawDeg, pose.pitchDeg, fw, fh,
                                                            hf, sim::FpvStyle(), &hitMask,
                                                            &hitDist);
            cv::Mat view;
            if (!ir.empty()) {
                // THE CAMERA'S OWN IMAGE BEHIND THE VOXELS. The left IR imager
                // is the one depth is computed in, so every voxel lands on the
                // pixels it came from. Where nothing is mapped the pane shows
                // what the camera sees -- the scene, not a claim that it is
                // empty: unknown is still not drawn as free air.
                //
                // AND IN THE CAMERA'S ROLL. The map is built with the IMU's
                // roll, but the first-person renders are level (yaw and pitch
                // only), while the IR image is in the camera's own frame -- so
                // a camera held a few degrees off level showed its voxels
                // turned by that much against the scene they came from. Roll
                // is a rotation about the optical axis, which for a pinhole is
                // exactly a rotation of the image about its centre: the
                // overlay is composed LEVEL (over the IR turned level) and
                // turned back by the roll onto the untouched IR.
                const cv::Mat irv = kshow::showIR(ir, fw, fh);
                const float roll = pose.rollDeg;
                const bool rolled = std::fabs(roll) > 0.3f;
                cv::Mat lvl = rolled ? rollImage(irv, -roll, cv::INTER_LINEAR) : irv.clone();
                const cv::Mat bare = lvl.clone();
                vox.copyTo(lvl, hitMask);
                // THE FAR TIER over the camera image too: past the ladder's
                // honest range (~2.2 m at 10 cm cells) the bearing field is
                // all the map has, and without it a room's walls were simply
                // absent. Blended, so the scene reads through; nothing is
                // painted where it found no depth.
                kshow::overlayFar(lvl, hitMask, hitDist, nav_.field(), pose, hf, mainEnd,
                                  nav_.params().farRangeM, 0.7);
                drawPlan(lvl, pose, hf, hitDist);
                if (rolled) {
                    // Only what was drawn goes back: the IR stays sharp.
                    cv::Mat drawn;
                    cv::absdiff(lvl, bare, drawn);
                    cv::cvtColor(drawn, drawn, cv::COLOR_BGR2GRAY);
                    drawn = drawn > 0;
                    view = irv.clone();
                    rollImage(lvl, roll, cv::INTER_LINEAR)
                        .copyTo(view, rollImage(drawn, roll, cv::INTER_NEAREST));
                } else {
                    view = lvl;
                }
            } else {
                // No image in this source: navcore's first-person render, the
                // far tier's bearings past the ladder and fog for unknown.
                view = sim::NavPipeline::renderFpv(ladder, mainEnd, nav_.field(),
                                                   nav_.params().farRangeM, pose, fw, fh, hf);
                vox.copyTo(view, hitMask);
                drawPlan(view, pose, hf, hitDist);
            }
            planText(view);
            fpv_ = view;
            lastFpv_ = now;
        }
        f.mapFpv = fpv_;
        return true;
    }

private:
    const Options& o_;
    int iw_, ih_;
    std::unique_ptr<sim::FrameSource> src_;
    std::string note_;
    sim::PoseMode poseMode_ = sim::PoseMode::Fixed;
    sim::VisualPose visual_;
    sim::NavPipeline nav_;
    bool inited_ = false;
    sim::CamPose origin_, lastEst_;
    std::chrono::steady_clock::time_point t0_, lastFpv_;
    std::atomic<double> msAvg_{0.0};
    cv::Mat fpv_;
    sim::VoxelMapParams nearP_;
    sim::VoxelMap near_;                   // the 5 cm rung (display)
    // What the aircraft's planner decided on the last frame, and what it
    // weighed: its chosen primitive and every admissible one, world frame.
    sim::GeneralResult plan_;
    std::vector<std::array<float, 3>> chosen_;
    std::vector<std::vector<std::array<float, 3>>> cands_;

    // WHERE IT WOULD FLY, drawn INTO the voxel world: the planner's chosen
    // primitive as a wide ribbon lying flat, every other admissible one as a
    // narrower muted one. Each ribbon is built in 3D -- its edges offset half
    // a width either side of the path, perpendicular to it -- and projected
    // quad by quad, so perspective narrows it into the distance; and each
    // pixel of it is drawn only if it is NEARER than the voxel behind that
    // pixel (renderLadder's hit distance), so the map hides it where it
    // passes behind something. The planner is navcore's own (NavPipeline's
    // TrajectoryPlanner) on this map.
    //
    // LAID 0.8 m BELOW THE EYE, and labelled so -- the path's shadow, as a
    // road is below a driver. At eye height a path straight ahead projects
    // onto the horizon and cannot be seen at all.
    void drawPlan(cv::Mat& im, const sim::CamPose& pose, float hfov,
                  const cv::Mat& hitDist) const {
        const float drop = 0.8f;
        auto ribbon = [&](const std::vector<std::array<float, 3>>& pts, const cv::Scalar& col,
                          float halfW, double alpha, bool arrow) {
            kshow::drawRibbon(im, pose, hfov, hitDist, pts, col, halfW, alpha, arrow, drop);
        };
        // A few of the alternatives, spread across the set, muted.
        const size_t nc = cands_.size();
        const size_t stride = std::max<size_t>(1, nc / 6);
        int k = 0;
        for (size_t i = 0; i < nc; i += stride, ++k)
            ribbon(cands_[i], (k % 2) ? cv::Scalar(150, 70, 110) : cv::Scalar(60, 60, 200),
                   0.04f, 0.55, false);
        if (plan_.blocked || chosen_.size() < 2) return;
        ribbon(chosen_, cv::Scalar(255, 110, 40), 0.08f, 0.95, true);
    }
    // The planner's verdict in words, along the pane's foot -- drawn on the
    // final picture, never on the level one that gets rotated by the roll.
    void planText(cv::Mat& im) const {
        if (plan_.blocked || chosen_.size() < 2) {
            txt(im, "planner: BLOCKED -- nothing clears the airframe, it would hold",
                10, im.rows - 14, 0.5, cv::Scalar(80, 80, 240), 1);
            return;
        }
        txt(im, cv::format("planner: %03.0f deg  %+.0f up   %.1f m confirmed free", plan_.azDeg,
                           plan_.elDeg, plan_.freeM),
            10, im.rows - 34, 0.5, cv::Scalar(255, 170, 90), 1);
        txt(im, "path laid 0.8 m below the eye", 10, im.rows - 14, 0.42, DIM, 1);
    }
};

// ------------------------------------------------------------ the showcase
// `kestrel demo` (without --model): the AIRCRAFT'S OWN autonomy
// (flight_show.hpp) flying the showcase worlds, and the live camera panes --
//
//   +------------------------------------------+
//   |  THE FLIGHT: chase view of the true scene |
//   |  + what this stop's map knows, minimap    |
//   +-------------+--------------+-------------+
//   | LIVE DEPTH  | LIVE VOXEL   | HUMANS      |
//   +-------------+--------------+-------------+
//
// The top row is always the simulated flight. The bottom row is the CAMERA:
// a RealSense or a recording with --live / --replay -- depth, its own voxel map
// through the aircraft's pipeline, people with a range each -- and without
// one, the flight's own simulated D435i. Every caption says which.
// The window is data, so `check` can assert it with no display.
struct ShowLayout {
    int      unit = 0;             // the small panes' width it was built for
    cv::Size canvas;
    cv::Rect chase, depth, fpv, people;
    cv::Rect strip;
};

// `u` is one small pane's width; the small panes are 16:9.
ShowLayout showLayoutFor(int u) {
    ShowLayout L;
    L.unit = u;
    const int PAD = 8, TOP = 44;
    const int sh = u * 9 / 16;
    // The flight across the whole width, as tall as a 16:9 picture two panes
    // wide -- a wide shot, and the chase lens widens to match (flight_view).
    const int bw = 3 * u + 2 * PAD, bh = (2 * u + PAD) * 9 / 16;
    L.chase = cv::Rect(PAD, TOP, bw, bh + CAPTION_H);
    const int yb = TOP + bh + CAPTION_H + PAD;
    L.depth  = cv::Rect(PAD, yb, u, sh + CAPTION_H);
    L.fpv    = cv::Rect(PAD + (u + PAD), yb, u, sh + CAPTION_H);
    L.people = cv::Rect(PAD + 2 * (u + PAD), yb, u, sh + CAPTION_H);
    L.canvas = {3 * u + 4 * PAD, yb + sh + CAPTION_H + PAD + 26 + PAD};
    L.strip = cv::Rect(PAD, L.canvas.height - PAD - 26, L.canvas.width - 2 * PAD, 26);
    return L;
}

// The window's small-pane width for a --pane: 5/6 of it, so the default
// (480) makes a 1232 x 875 window -- a 1080p laptop screen with room to spare.
int showUnit(int paneW) { return std::max(240, paneW * 5 / 6); }

// THE LARGEST LAYOUT THAT FITS a window of `room` pixels, so a maximised or
// full-screen window is drawn at its size instead of a small picture on grey.
// Capped: every pixel of the flight picture is a ray cast on the CPU, and past
// ~640 the window is better served by highgui scaling the image up.
int showUnitFor(const cv::Size& room) {
    int u = 640;
    while (u > 240) {
        const cv::Size c = showLayoutFor(u).canvas;
        if (c.width <= room.width && c.height <= room.height) break;
        u -= 8;
    }
    return u;
}

cv::Size imgSize(const cv::Rect& r) { return {r.width, r.height - CAPTION_H}; }

// The minimap inset in the flight pane: a square, top right -- dropped below
// the HUD's phase line when the picture is too narrow for both side by side.
cv::Rect minimapRect(const cv::Size& img) {
    const int m = std::max(96, std::min(img.width * 20 / 100, img.height * 55 / 100));
    const int x = img.width - m - 10;
    return {x, x < 430 ? 62 : 10, m, m};
}

struct ShowPanes {
    int     unit = 0;              // the layout they were drawn for
    cv::Mat chase, minimap, depth, fpv, cam;
    kshow::ShowSnap snap;          // what they were drawn from (numbers only)
};

ShowPanes renderShow(kshow::FlightView& v, const kshow::ShowSnap& s, const ShowLayout& L) {
    v.update(s);
    ShowPanes p;
    p.unit = L.unit;
    // SEQUENTIAL ON PURPOSE. The chase view already spreads across cores
    // (renderFootage's parallel_for); rendering the small pictures on a second
    // thread beside it was measured SLOWER on a 4-core machine -- 3.8 fps
    // against 6.2, and it starved the flight to 0.86x real time -- because
    // the cores were already busy. The flight keeping real time comes first.
    cv::Size z = imgSize(L.chase);
    p.chase = v.chase(s, z.width, z.height);
    const cv::Rect mm = minimapRect(z);
    p.minimap = v.mission(s, mm.width, mm.height, true);
    z = imgSize(L.depth); p.depth = v.depth(s, z.width, z.height);
    z = imgSize(L.fpv);   p.fpv   = v.fpv(s, z.width, z.height);
    // The IR image, for the detector when there is no real camera.
    p.cam = v.camera(s, 424, 240);
    p.snap = s;
    p.snap.trail.clear(); p.snap.legs.clear(); p.snap.fan.clear();
    p.snap.map.reset(); p.snap.field.reset(); p.snap.depth.release();
    return p;
}

// THE BOTTOM ROW, from wherever it came: the pictures and what to say about
// them. warn = draw the caption in the warning colour (not the real sensor,
// or a sensor in trouble).
struct LiveRow {
    cv::Mat depth, fpv, people;
    std::string depthSub, fpvSub, peopleSub;
    bool depthWarn = false, fpvWarn = false, peopleWarn = false;
};

// The bottom row when there is no camera: the flight's own simulated D435i.
LiveRow simRow(const ShowPanes& p) {
    LiveRow r;
    r.depth = p.depth;
    r.depthSub = cv::format("simulated D435i, %dx%d: the aircraft's own",
                            p.snap.cam.width, p.snap.cam.height);
    r.depthWarn = true;
    r.fpv = p.fpv;
    r.fpvSub = "the aircraft's map, its eye; pale = UNKNOWN";
    r.fpvWarn = true;
    return r;
}

void composeShow(cv::Mat& canvas, const ShowLayout& L, const ShowPanes& p,
                 const LiveRow& row, const std::string& note) {
    canvas.create(L.canvas, CV_8UC3);
    canvas.setTo(BG);
    const kshow::ShowSnap& s = p.snap;
    drawHeader(canvas, "kestrel demo", note);
    // A TITLE CARD for the first seconds of every map, so a new world reads
    // as the tour moving on rather than as the demo restarting.
    cv::Mat chaseImg = p.chase.empty() ? cv::Mat() : p.chase.clone();
    if (!chaseImg.empty() && s.stats.timeS < 4.f) {
        const float a = s.stats.timeS < 3.f ? 1.f : 4.f - s.stats.timeS;
        cv::Mat band = chaseImg.clone();
        const int bh = 96, by = chaseImg.rows / 2 - bh / 2;
        cv::rectangle(band, {0, by, chaseImg.cols, bh}, cv::Scalar(30, 26, 22), cv::FILLED);
        cv::addWeighted(band, 0.78 * a, chaseImg, 1.0 - 0.78 * a, 0.0, chaseImg);
        if (a > 0.3f) {
            std::string name = s.worldName;
            for (char& ch : name) ch = char(std::toupper(static_cast<unsigned char>(ch)));
            txt(chaseImg, cv::format("%s   --   map %d", name.c_str(), s.mapNo + 1),
                30, by + 42, 1.0, INK, 2);
            txt(chaseImg, "every stop: hover, map from stereo, certify a straight leg, fly it",
                30, by + 74, 0.52, DIM, 1);
        }
    }
    if (!chaseImg.empty() && !p.minimap.empty()) {
        const cv::Rect mm = minimapRect(chaseImg.size());
        if (p.minimap.size() == mm.size()) {
            p.minimap.copyTo(chaseImg(mm));
            cv::rectangle(chaseImg, mm, INK, 1);
        }
    }
    Pane a;
    a.title = "THE AIRCRAFT'S OWN AUTONOMY, FLYING";
    a.sub = "onboard VoxelNavModule + MissionController, compiled in -- not a model of them";
    a.subColour = OK;
    a.img = chaseImg;
    drawPane(canvas, L.chase, a);
    Pane d;
    d.title = "LIVE DEPTH";
    d.sub = row.depthSub;
    d.subColour = row.depthWarn ? WARN : DIM;
    d.img = row.depth;
    drawPane(canvas, L.depth, d);
    Pane f;
    f.title = "LIVE VOXEL -- first person";
    f.sub = row.fpvSub;
    f.subColour = row.fpvWarn ? WARN : DIM;
    f.img = row.fpv;
    drawPane(canvas, L.fpv, f);
    Pane h;
    h.title = "HUMANS";
    h.sub = row.peopleSub;
    h.subColour = row.peopleWarn ? WARN : DIM;
    h.img = row.people;
    drawPane(canvas, L.people, h);
    const kshow::FlightStats& st = s.stats;
    txt(canvas,
        cv::format("%s  map %d   |   t %02d:%02d   flown %.0f m   %d m from start   "
                   "stops %d   collisions %d   |   [q] quit  [r] next map  [f] full screen",
                   s.worldName.c_str(), s.mapNo + 1, int(st.timeS) / 60, int(st.timeS) % 60,
                   st.travelM, int(st.netM), st.stops, st.collisions),
        L.strip.x + 4, L.strip.y + 18, 0.44, DIM, 1);
}

// The showcase is what `kestrel demo` shows, with or without a camera. Only
// a learned policy (--model) keeps the four-pane research window, whose top
// pane is about that policy.
bool showcase(const Options& o) { return o.model.empty(); }

cv::Mat syntheticDepth(int w, int h) {
    cv::Mat d(h, w, CV_32F, cv::Scalar(0.f));
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const float r = std::hypot(float(x - w / 2), float(y - h / 2));
            // A hole in the middle, because a depth image with no invalid
            // pixels is the one case that never happens and the one case a
            // three-state map is built for.
            d.at<float>(y, x) = (r < h / 10.f) ? 0.f : 1.0f + r * 0.02f;
        }
    return d;
}

}  // namespace

std::string worldForEpisode(const std::string& world, int ep) {
    // gallery and hall ONLY: the two worlds on the voxel ladder's own lattice
    // (see Options::world). The training worlds read as a broken map in the
    // first-person pane, which is the last thing a looping showcase should do.
    static const char* TOUR[] = {"gallery", "hall"};
    if (world != "tour") return world;
    return TOUR[(ep < 0 ? 0 : ep) % 2];
}

namespace {
// The planner's lookahead: the maze's corridors are too tight for 2 s.
float horizonFor(const std::string& world) { return world == "maze" ? 0.6f : 2.0f; }
}  // namespace

// --------------------------------------------------------------------- parse
bool parse(const std::vector<std::string>& args, Options& o, std::string& err) {
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto next = [&](const char* what) -> std::string {
            if (i + 1 >= args.size()) { err = std::string(what) + " needs a value"; return ""; }
            return args[++i];
        };
        if (a == "--live")         o.source = Options::LIVE;
        else if (a == "--sim")     o.source = Options::SIM;
        else if (a == "--replay") { o.source = Options::REPLAY; o.replayPath = next("--replay"); }
        else if (a == "--model")   o.model = next("--model");
        else if (a == "--fallback") o.fallback = next("--fallback");
        else if (a == "--world")   o.world = next("--world");
        else if (a == "--seed")    o.seed = unsigned(std::stoul(next("--seed")));
        else if (a == "--detector") o.detector = next("--detector");
        else if (a == "--webcam") { o.eyes = Options::WEBCAM; o.webcamIndex = std::stoi(next("--webcam")); }
        else if (a == "--infrared") o.eyes = Options::INFRARED;
        else if (a == "--no-people") o.eyes = Options::NOEYES;
        else if (a == "--pane")   { o.paneW = std::stoi(next("--pane")); o.paneH = o.paneW * 3 / 4; }
        else if (a == "--no-mirror") o.mirror = false;
        else if (a == "--no-emitter") o.emitter = false;
        else if (a == "--pose") {
            o.pose = next("--pose");
            sim::PoseMode m;
            if (err.empty() && !sim::parsePoseMode(o.pose, m))
                err = "--pose takes fixed, vio or slam (got '" + o.pose + "')";
        }
        else if (a == "--slam-socket") o.slamSocket = next("--slam-socket");
        else if (a == "--cuda")     o.cuda = Options::CUDA_ON;
        else if (a == "--no-cuda")  o.cuda = Options::CUDA_OFF;
        else { err = "unknown argument: " + a; return false; }
        if (!err.empty()) return false;
    }
    // --cuda MEANS "I INTEND TO RUN ON THE GPU". Letting it pass silently on a
    // machine with no device is how a rehearsal becomes a surprise, so it is
    // refused here rather than noted on a pane an hour later. AUTO is the
    // default precisely so this is opt-in.
    if (o.cuda == Options::CUDA_ON && !gpuAvailable()) {
        err = opencvHasCuda()
            ? "--cuda: no CUDA device visible to OpenCV, and no OpenCL GPU either. "
              "Drop the flag to run on the CPU, or --no-cuda to say so deliberately."
            : "--cuda: this build's OpenCV has no CUDA (the official prebuilt release "
              "does not), and no OpenCL GPU was found to use instead -- is the GPU "
              "driver installed? Drop the flag to run on the CPU.";
        return false;
    }
    // A MISTYPED WORLD IS SILENTLY A FOREST. VoxelEnv::reset falls through to
    // forest for anything it does not recognise, which is right for the
    // environment -- it must always build something -- and wrong here, where
    // `--world galery` would quietly show the exact thing gallery exists to
    // avoid and nothing would say so.
    static const char* WORLDS[] = {"tour", "gallery", "hall", "forest", "maze", "city",
                                   "road", "culdesac", "corridor", "town", "woodland"};
    bool knownWorld = false;
    for (const char* wn : WORLDS) if (o.world == wn) knownWorld = true;
    if (!knownWorld) {
        err = "--world: no such world: " + o.world + ". One of:";
        for (const char* wn : WORLDS) err += std::string(" ") + wn;
        return false;
    }
    bool ok = false;
    baselineByName(o.fallback, &ok);
    if (!ok) { err = "--fallback: no such planner: " + o.fallback; return false; }
    return true;
}

// --------------------------------------------------------------------- check
int check() {
    int bad = 0;
    auto fail = [&](const std::string& m) { std::printf("  %s\n", m.c_str()); ++bad; };
    for (int pw : {320, 480, 640}) {
        const Layout L = layoutFor(pw, pw * 3 / 4);
        const cv::Rect canvas(0, 0, L.canvas.width, L.canvas.height);
        for (int i = 0; i < 4; ++i) {
            if ((L.pane[i] & canvas) != L.pane[i])
                fail(cv::format("pane %d off the canvas at paneW=%d", i, pw));
            for (int j = i + 1; j < 4; ++j)
                if ((L.pane[i] & L.pane[j]).area() > 0)
                    fail(cv::format("panes %d and %d overlap at paneW=%d", i, j, pw));
            if ((L.pane[i] & L.strip).area() > 0)
                fail(cv::format("pane %d runs into the status strip at paneW=%d", i, pw));
            // A caption strip that cannot hold two lines of text is a caption
            // strip that silently drops the subtitle -- which is the line that
            // says whether the policy is learned or classical.
            if (L.pane[i].height - CAPTION_H < 40)
                fail(cv::format("pane %d has no room for its image at paneW=%d", i, pw));
        }
        if ((L.strip & canvas) != L.strip)
            fail(cv::format("status strip off the canvas at paneW=%d", pw));
    }
    // Every caption this demo can show must survive fit() with its FIRST WORD
    // intact at the narrowest pane, or the pane cannot say what it is.
    // THE SIM PANE'S INSETS must sit inside its image, clear of each other
    // and of the caption burned into the footage's top-left corner.
    for (int pw : {320, 480, 640}) {
        const int iw = pw, ih = pw * 3 / 4;
        const SimInsets r = simInsets(iw, ih);
        const cv::Rect img(0, 0, iw, ih), caption(0, 0, iw / 2, 26);
        if ((r.fpv & img) != r.fpv || (r.top & img) != r.top)
            fail(cv::format("sim inset off its pane at paneW=%d", pw));
        if ((r.fpv & r.top).area() > 0)
            fail(cv::format("sim insets overlap at paneW=%d", pw));
        if ((r.fpv & caption).area() > 0 || (r.top & caption).area() > 0)
            fail(cv::format("sim inset covers the SIMULATED caption at paneW=%d", pw));
        if (r.top.width < 60)
            fail(cv::format("top-down inset too small to read at paneW=%d", pw));
    }
    // THE SHOWCASE WINDOW: every pane inside the canvas, none overlapping,
    // the strip clear of all of them, the pipeline row in order and on one
    // line, and the whole window no taller than a 1080p screen at the default.
    for (int pw : {320, 480, 640, 800}) {
        const ShowLayout S = showLayoutFor(showUnit(pw));
        const cv::Rect canvas(0, 0, S.canvas.width, S.canvas.height);
        const cv::Rect all[4] = {S.chase, S.depth, S.fpv, S.people};
        for (int i = 0; i < 4; ++i) {
            if ((all[i] & canvas) != all[i])
                fail(cv::format("showcase pane %d off the canvas at pane=%d", i, pw));
            if ((all[i] & S.strip).area() > 0)
                fail(cv::format("showcase pane %d runs into the strip at pane=%d", i, pw));
            if (all[i].height - CAPTION_H < 100)
                fail(cv::format("showcase pane %d has no room for its image at pane=%d", i, pw));
            for (int j = i + 1; j < 4; ++j)
                if ((all[i] & all[j]).area() > 0)
                    fail(cv::format("showcase panes %d and %d overlap at pane=%d", i, j, pw));
        }
        if (!(S.depth.x < S.fpv.x && S.fpv.x < S.people.x && S.depth.y == S.fpv.y &&
              S.fpv.y == S.people.y))
            fail(cv::format("showcase camera row out of order at pane=%d", pw));
        // The minimap sits inside the flight picture, clear of the HUD's
        // phase line in its top-left corner.
        const cv::Size ci = imgSize(S.chase);
        const cv::Rect mm = minimapRect(ci), hud(0, 0, 420, 56);
        if ((mm & cv::Rect(0, 0, ci.width, ci.height)) != mm)
            fail(cv::format("minimap off the flight picture at pane=%d", pw));
        if ((mm & hud).area() > 0)
            fail(cv::format("minimap covers the phase HUD at pane=%d", pw));
        if ((S.strip & canvas) != S.strip)
            fail(cv::format("showcase strip off the canvas at pane=%d", pw));
        if (pw == 480 && S.canvas.height > 1000)
            fail(cv::format("showcase window %d px tall at the default pane: taller than a "
                            "1080p screen leaves room for", S.canvas.height));
    }
    // A RESIZED WINDOW gets the largest layout that fits it -- at the common
    // screens, fitted, and never bigger than the window it is for.
    for (const cv::Size room : {cv::Size(1280, 720), cv::Size(1600, 900), cv::Size(1920, 1080),
                                cv::Size(2560, 1440), cv::Size(1024, 700)}) {
        const cv::Size c = showLayoutFor(showUnitFor(room)).canvas;
        if (showUnitFor(room) > 240 && (c.width > room.width || c.height > room.height))
            fail(cv::format("fitted layout %dx%d overflows a %dx%d window", c.width, c.height,
                            room.width, room.height));
    }
    const char* showCaps[] = {"THE AIRCRAFT'S OWN AUTONOMY, FLYING",
                              "LIVE DEPTH", "LIVE VOXEL -- first person", "HUMANS"};
    for (const char* c : showCaps) {
        const int narrow = showUnit(320) - 20;
        const std::string f = fit(c, narrow, 0.56);
        if (f.size() < 4 || f.substr(0, 3) == "...")
            fail(std::string("showcase caption elided to nothing: ") + c);
    }
    const char* caps[] = {"SIM DEMONSTRATION", "LIVE DEPTH", "LIVE VOXEL -- first person",
                          "HUMANS", "flying freeM (classical)",
                          "learned policy (onnx)", "no detector in this build"};
    for (const char* c : caps) {
        const std::string f = fit(c, 320 - 20, 0.56);
        if (f.size() < 4 || f.substr(0, 3) == "...")
            fail(std::string("caption elided to nothing: ") + c);
    }
    std::printf("[demo check] %d layout violation(s)\n", bad);
    return bad;
}

// ---------------------------------------------------------------------- shot
// THE SHOWCASE, headless: the real stack flown until there is something to
// see -- a few legs in, mid-leg, so the chase view has a trail, a leg and a
// map under it -- then every pane and the window, as the demo would draw them.
int shotShowcase(const Options& o, const std::string& prefix) {
    const ShowLayout L = showLayoutFor(showUnit(o.paneW));
    kshow::FlightParams fp;
    fp.world = worldForEpisode(o.world, 0);
    fp.seed = o.seed;
    kshow::FlightShow f(fp);
    kshow::ShowSnap snap;
    const int maxTicks = int(90.f / kshow::FlightShow::kDt);
    for (int i = 0; i < maxTicks; ++i) {
        f.tick();
        snap = kshow::ShowSnap::of(f, &snap);           // carries the fan
        if (f.stats().legs >= 4 && f.phase() == "MOVE" && f.speed() > 0.6f) break;
    }
    kshow::FlightView v;
    v.setLook(kshow::FlightView::Look::FILM);
    const ShowPanes p = renderShow(v, snap, L);
    // THE CAMERA ROW headless. A recording needs no device, so --replay
    // fills it from the file -- depth, its map through the aircraft's
    // pipeline, people with a range from the depth camera's own image -- and
    // anything else from the flight's own D435i, with the detector run on the
    // aircraft's IR. (--live cannot be shot: a shot never opens a device.)
    LiveRow row = simRow(p);
    PersonDetector det;
    std::string dnote;
    if (o.eyes != Options::NOEYES)
        det.init(o.detector, [&](void* n, bool* c) { return applyBackend(n, o.cuda, c); }, dnote);
    cv::Mat peopleIn = p.cam, peopleDepth;
    std::string peopleFrom = "sim IR, no people in it";
    if (o.source == Options::REPLAY) {
        Options ro = o;
        const cv::Size cz = imgSize(L.depth);
        LiveCamera live(ro, cz.width, cz.height);
        CameraFrame cf;
        int n = 0;
        for (int i = 0; i < 30 && live.ok(); ++i)
            if (live.step(cf)) ++n;
        if (n > 0) {
            row.depth = cf.depthVis;
            row.depthSub = live.note() + cv::format(", %d frames   %.0f%% returned", n,
                                                    cf.validFrac * 100.f);
            row.depthWarn = false;
            row.fpv = cf.mapFpv;
            row.fpvSub = cv::format("5 cm near, %.0f cm on  ", kLiveCellM * 100.f) + cf.poseNote;
            row.fpvWarn = !cf.poseOk;
            if (!cf.colour.empty()) {
                peopleIn = cf.colour; peopleDepth = cf.depthRaw;
                peopleFrom = "the recording's own imager";
            }
        } else {
            std::printf("[demo shot] %s -- camera row from the simulated D435i\n",
                        live.note().c_str());
        }
    }
    row.people = peopleIn.clone();
    if (det.available()) {
        const std::vector<Person> ps = det.detect(peopleIn, peopleDepth);
        drawPeople(row.people, ps);
        row.peopleSub = cv::format("%s on %s: %d found", det.kindName(), peopleFrom.c_str(),
                                   int(ps.size()));
    } else {
        row.peopleSub = dnote.empty() ? std::string("no detector") : dnote;
    }
    row.peopleWarn = peopleDepth.empty();
    cv::Mat canvas;
    composeShow(canvas, L, p, row, "the aircraft's own autonomy, flying a simulated " + fp.world);
    int n = 0;
    const std::pair<const char*, const cv::Mat*> out[] = {
        {"flight", &p.chase}, {"depth", &row.depth},
        {"voxel", &row.fpv}, {"humans", &row.people}, {"window", &canvas}};
    for (const auto& q : out) n += cv::imwrite(prefix + "_" + q.first + ".png", *q.second) ? 1 : 0;
    const kshow::FlightStats& st = f.stats();
    std::printf("[demo shot] %s, %.0f s flown by the aircraft's own stack: %.1f m, %d legs, "
                "%d collisions\n", fp.world.c_str(), st.timeS, st.travelM, st.legs,
                st.collisions);
    std::printf("[demo shot] %d image(s) written as %s_*.png\n", n, prefix.c_str());
    return n;
}

int shot(const Options& o, const std::string& prefix) {
    if (showcase(o)) return shotShowcase(o, prefix);
    const Layout L = layoutFor(o.paneW, o.paneH);
    const int iw = o.paneW, ih = o.paneH;

    // The planner pane from a real VoxelEnv, stepped a little so the map has
    // something in it -- this part needs no camera and no policy, so it is the
    // same picture the demo shows.
    sim::EnvConfig cfg;
    cfg.world = worldForEpisode(o.world, 0); cfg.seed = o.seed; cfg.maxSteps = 100000;
    cfg.objective = sim::EnvConfig::RANGE;
    cfg.horizonS = horizonFor(cfg.world);
    sim::VoxelEnv env(cfg);
    unsigned rng = 7u;
    bool found = false;
    const sim::BaselinePolicy fb = baselineByName(o.fallback, &found);
    // THE SHOT FLIES WHAT THE DEMO WOULD FLY. Using the fallback here
    // regardless would mean --shot could never show the one thing the demo
    // exists for, and an exported policy would have no path through this
    // binary that runs without a display -- so nothing headless could ever
    // check that the .onnx loads, masks and steers.
    Policy pol;
    std::string polNote;
    const bool learned = pol.loadOnnx(o.model, o.cuda, polNote);
    // FAR ENOUGH TO HAVE A MAP. At 60 steps both the FPV and the plan view are
    // almost entirely UNKNOWN -- which is correct, and reads as a broken
    // renderer to anyone who has not been told that pale means fog. The shot is
    // a picture of the layout, so it shows the layout with something in it.
    for (int i = 0; i < 500; ++i) {
        const sim::EnvStep st = env.step(
            pol.act(env.observation(), env.actionMask(), env.nPrims(), fb, rng));
        if (st.done || st.truncated) break;
    }
    auto toMat = [&](std::vector<uint8_t> v, int w, int h) {
        return v.size() == size_t(w) * h * 3
                   ? cv::Mat(h, w, CV_8UC3, v.data()).clone()
                   : cv::Mat(h, w, CV_8UC3, BG);
    };
    Pane p[4];
    p[0].title = "SIM DEMONSTRATION";
    p[0].sub   = learned ? polNote
                         : std::string("flying ") + sim::baselineName(fb) + " (classical)";
    p[0].subColour = learned ? OK : DIM;
    p[0].img   = composeSim(toMat(env.renderFootage(iw, ih), iw, ih),
                            toMat(env.renderFrame(iw, ih, false), iw, ih),
                            toMat(env.renderFrame(ih, ih, true), ih, ih), iw, ih);

    // THE LIVE PANES FROM A SIMULATED D435i on the same aircraft, so the shot
    // shows the live path -- depth, map, and the map in FIRST PERSON -- rather
    // than a stand-in. A short yaw sweep first, so the map has more than one
    // frame's worth in it.
    const cv::Mat dRaw = syntheticDepth(iw, ih);
    {
        SimEye eye(cfg);
        cv::Mat dv, mf; float vf = 0.f;
        const sim::CamPose at = env.pose();
        for (int k = -3; k <= 3; ++k) {
            sim::CamPose q = at; q.yawDeg = at.yawDeg + 8.f * float(k);
            eye.frame(q, cfg.world, cfg.seed, iw, ih, dv, mf, vf);
        }
        eye.frame(at, cfg.world, cfg.seed, iw, ih, dv, mf, vf);
        p[1].img = dv; p[2].img = mf;
        p[1].sub = cv::format("simulated D435i 424x240, red 0 m .. blue 8 m   %.0f%% returned",
                              vf * 100.f);
    }
    p[1].title = "LIVE DEPTH";
    p[1].subColour = WARN;
    p[2].title = "LIVE VOXEL -- first person";
    p[2].sub   = "sim D435i: voxels to 2.5 m, far tier beyond; grey is UNKNOWN";
    p[2].subColour = WARN;

    PersonDetector det;
    std::string dnote;
    det.init(o.detector, [&](void* n, bool* c) { return applyBackend(n, o.cuda, c); },
             dnote);
    cv::Mat colour = syntheticColour(iw, ih);
    drawPeople(colour, det.detect(colour, dRaw));
    p[3].title = "HUMANS";
    p[3].sub   = det.available() ? dnote : "no detector in this build";
    p[3].subColour = det.available() ? DIM : WARN;
    p[3].img   = colour;

    cv::Mat canvas(L.canvas, CV_8UC3, BG);
    drawHeader(canvas, "kestrel demo", "synthetic input -- nothing measured here");
    for (int i = 0; i < 4; ++i) drawPane(canvas, L.pane[i], p[i]);
    txt(canvas, "source: shot (no device)   planner: "
                + std::string(learned ? pol.backend() : "classical")
                + "   people: " + det.kindName(),
        L.strip.x + 4, L.strip.y + 18, 0.44, DIM, 1);

    int n = 0;
    const char* names[4] = {"sim", "depth", "voxel", "humans"};
    for (int i = 0; i < 4; ++i)
        n += cv::imwrite(prefix + "_" + names[i] + ".png", p[i].img) ? 1 : 0;
    n += cv::imwrite(prefix + "_window.png", canvas) ? 1 : 0;
    std::printf("[demo shot] %d image(s) written as %s_*.png\n", n, prefix.c_str());
    return n;
}


// ----------------------------------------------------------------------- run
#if !SIM_HAVE_HIGHGUI
int run(const Options&) {
    std::printf("[demo] this build has no OpenCV highgui, so there is no window.\n"
                "       `kestrel demo --shot PREFIX` still writes every pane to PNG.\n");
    return -1;
}
#else
namespace {

// The colour image the detector reads. Kept behind its own tiny seam for the
// same reason FrameSource exists: the detector must not know or care whether
// the pixels came from a camera or from nothing, and a demo whose one webcam
// is missing should lose one pane rather than fail to start.
class ColourSource {
public:
    bool open(const Options& o, std::string& note) {
        if (o.eyes == Options::NOEYES) { note = "people pane off (--no-people)"; return false; }
#if KESTREL_HAVE_VIDEOIO
        if (o.eyes == Options::AUTO || o.eyes == Options::WEBCAM) {
            cap_.open(o.webcamIndex);
            if (cap_.isOpened()) {
                cap_.set(cv::CAP_PROP_FRAME_WIDTH, o.camW);
                cap_.set(cv::CAP_PROP_FRAME_HEIGHT, o.camH);
                note = cv::format("webcam %d", o.webcamIndex);
                live_ = true;
                return true;
            }
        }
        note = "no camera opened; showing a synthetic frame";
#else
        note = "this build has no opencv videoio; showing a synthetic frame";
#endif
        return false;
    }

    // Always returns something drawable, so the pane never goes blank. It does
    // NOT mirror: the caller detects in sensor orientation and mirrors once,
    // afterwards, so there is exactly one place that decides which way round
    // the pane is.
    cv::Mat grab(int w, int h) {
#if KESTREL_HAVE_VIDEOIO
        if (live_) {
            cv::Mat f;
            if (cap_.read(f) && !f.empty()) return f;
            live_ = false;      // it went away mid-demo; fall through, say so
        }
#endif
        return syntheticColour(w, h);
    }
    bool live() const { return live_; }

private:
#if KESTREL_HAVE_VIDEOIO
    cv::VideoCapture cap_;
#endif
    bool live_ = false;
};

cv::Mat matFrom(const std::vector<uint8_t>& v, int w, int h) {
    return v.size() == size_t(w) * h * 3 ? cv::Mat(h, w, CV_8UC3, (void*)v.data()).clone()
                                         : cv::Mat(h, w, CV_8UC3, BG);
}

}  // namespace

// THE SHOWCASE WINDOW. Three threads, each at its own rate:
//   flight   the aircraft's stack, ticked at 20 Hz and paced to the wall
//            clock -- real time whenever this machine keeps up. Publishes a
//            ShowSnap every tick.
//   render   the five pictures from the newest snapshot, as fast as it can.
//   window   composes what is there and never waits (this thread).
// A webcam, if one opens, adds a fourth: people, as an inset.
int runShowcase(const Options& o) {
    const ShowLayout L = showLayoutFor(showUnit(o.paneW));
    std::atomic<bool> stop{false}, nextMap{false};
    std::atomic<double> renderMs{0.0}, peopleMs{0.0};
    std::atomic<float> chaseScale{0.75f};
    // The layout the render thread draws for: follows the window's size.
    std::atomic<int> unit{L.unit};

    Slot<kshow::ShowSnap> snapSlot;
    std::thread flight([&] {
        int map = 0;
        while (!stop.load()) {
            kshow::FlightParams fp;
            fp.world = worldForEpisode(o.world, map);
            fp.seed = o.seed + unsigned(map);
            kshow::FlightShow f(fp);
            kshow::ShowSnap snap;
            const auto t0 = std::chrono::steady_clock::now();
            double simT = 0.0;
            int collisions = 0;
            const char* why = nullptr;
            while (!stop.load() && !why) {
                f.tick();
                simT += kshow::FlightShow::kDt;
                snap = kshow::ShowSnap::of(f, &snap);
                snap.mapNo = map;
                snapSlot.publish(snap);
                // A COLLISION ENDS THE MAP, shown for a moment first; so does
                // STUCK, the tour's time on one map, and [r].
                if (f.stats().collisions > collisions) why = "collision";
                else if (f.stats().stuck) why = "stuck";
                else if (o.world == "tour" && simT > kTourMapS) why = "time on this map";
                else if (nextMap.exchange(false)) why = "[r]";
                const double wall = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - t0).count();
                if (simT > wall)
                    std::this_thread::sleep_for(std::chrono::duration<double>(simT - wall));
            }
            if (why && std::string(why) == "collision")
                std::this_thread::sleep_for(std::chrono::milliseconds(1500));
            if (why) {
                std::printf("[demo] %s map %d done (%s): %.0f s, flown %.1f m, %d stops, "
                            "%d collisions\n", fp.world.c_str(), map + 1, why,
                            f.stats().timeS, f.stats().travelM, f.stats().stops,
                            f.stats().collisions);
                std::fflush(stdout);
            }
            ++map;
        }
    });

    Slot<ShowPanes> paneSlot;
    std::atomic<bool> filmLook{false};       // L: the film look, for a world with materials
    std::thread render([&] {
        kshow::FlightView view;
        kshow::ShowSnap s;
        unsigned long seen = 0;
        while (!stop.load()) {
            if (!snapSlot.take(s, seen)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            const auto t0 = std::chrono::steady_clock::now();
            view.setLook(filmLook.load() ? kshow::FlightView::Look::FILM : kshow::FlightView::Look::FAST);
            paneSlot.publish(renderShow(view, s, showLayoutFor(unit.load())));
            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            renderMs.store(renderMs.load() * 0.9 + ms * 0.1);
            // KEEP THE PICTURES MOVING: past ~6 fps, cast fewer of the flight
            // view's rays (it is most of the cost) and scale up; give them
            // back when there is room.
            const float k = view.chaseScale();
            if (ms > 160.0) view.setChaseScale(k - 0.05f);
            else if (ms < 90.0 && k < 0.75f) view.setChaseScale(k + 0.02f);
            chaseScale.store(view.chaseScale());
        }
    });

    // THE CAMERA ROW: a RealSense or a recording, when one was asked for and
    // opened -- the same stage the four-pane window runs.
    const cv::Size cz = imgSize(L.depth);
    LiveCamera live(o, cz.width, cz.height);
    if (o.source != Options::SIM && !live.ok())
        std::printf("[demo] %s -- the camera row shows the simulated D435i instead\n",
                    live.note().c_str());
    Slot<CameraFrame> camSlot;
    std::thread camera([&] {
        while (live.ok() && !stop.load()) {
            const auto t0 = std::chrono::steady_clock::now();
            CameraFrame f;
            if (live.step(f)) camSlot.publish(std::move(f));
            else std::this_thread::sleep_for(std::chrono::milliseconds(20));
            // A RECORDING IS PACED, a camera is not. A file reads as fast as
            // the disk allows, and unpaced it took the cores the flight needs
            // (0.50x real time, 2 fps, measured). A live D435i paces itself --
            // and a tracker (--pose vio|slam) must see every frame it sends.
            if (o.source == Options::REPLAY)
                std::this_thread::sleep_until(t0 + std::chrono::milliseconds(100));
        }
    });

    // PEOPLE, from the best image there is, and saying which:
    //   1  the D435i's RGB camera, with the depth re-projected into it
    //      through the device's calibration -- so a box gets a RANGE (--live)
    //   2  its left IR imager, which depth is computed in -- a range too
    //      (--infrared, a recording, or no RGB on this link)
    //   3  a webcam -- no range: it is not the camera that measured depth
    //   4  the aircraft's simulated IR -- honest, and empty: the showcase
    //      worlds have no people in them
    // At most 5 Hz: the detector shares the cores the flight needs to keep
    // real time.
    ColourSource eyes;
    std::string eyesNote;
    const bool eyesLive = o.eyes != Options::NOEYES && !live.ok() && eyes.open(o, eyesNote);
    PersonDetector det;
    std::string detNote;
    if (o.eyes == Options::NOEYES) detNote = "people pane off (--no-people)";
    else det.init(o.detector, [&](void* n, bool* c) { return applyBackend(n, o.cuda, c); },
                  detNote);
    struct Seen { cv::Mat image; std::string sub; bool warn = true; };
    Slot<Seen> pplSlot;
    std::thread people([&] {
        unsigned long seenCam = 0, seenPanes = 0;
        CameraFrame cf;
        ShowPanes sp;
        while (!stop.load() && det.available()) {
            const auto t0 = std::chrono::steady_clock::now();
            cv::Mat view, depthRaw;
            std::string from;
            bool mirror = false, aligned = false;
            if (live.ok()) {
                camSlot.take(cf, seenCam);
                if (!cf.rgb.empty()) {
                    view = cf.rgb; depthRaw = cf.rgbRange; aligned = !cf.rgbRange.empty();
                    from = "the D435i's RGB camera"; mirror = o.mirror;
                } else if (!cf.colour.empty()) {
                    view = cf.colour; depthRaw = cf.depthRaw; aligned = true;
                    from = "the D435i's IR imager"; mirror = o.mirror;
                }
            } else if (eyesLive) {
                view = eyes.grab(640, 480);
                if (eyes.live()) { from = eyesNote + " (not the depth camera: no range)"; mirror = o.mirror; }
                else view.release();
            }
            if (view.empty()) {
                paneSlot.take(sp, seenPanes);
                if (!sp.cam.empty()) { view = sp.cam; from = "sim IR, no people in it"; }
            }
            if (view.empty()) { std::this_thread::sleep_for(std::chrono::milliseconds(100)); continue; }
            // DETECT IN THE ORIENTATION THE SENSOR DELIVERED; mirror after, so a
            // box still indexes the depth frame it came with.
            std::vector<Person> ps = det.detect(view, aligned ? depthRaw : cv::Mat());
            cv::Mat shown;
            if (mirror) {
                cv::flip(view, shown, 1);
                for (Person& q : ps) q.box.x = shown.cols - q.box.x - q.box.width;
            } else {
                shown = view.clone();
            }
            drawPeople(shown, ps);
            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            peopleMs.store(peopleMs.load() * 0.8 + ms * 0.2);
            Seen out;
            out.image = shown;
            out.sub = cv::format("%s on %s   %d found   %.0f ms", det.kindName(), from.c_str(),
                                 int(ps.size()), ms);
            out.warn = !aligned;
            pplSlot.publish(out);
            std::this_thread::sleep_for(std::chrono::milliseconds(std::max(0, 200 - int(ms))));
        }
    });

    const char* WIN = "kestrel demo";
    // RESIZABLE, and [f] for full screen. AUTOSIZE pinned the window to the
    // canvas: maximising it only added grey round a fixed picture.
    cv::namedWindow(WIN, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
    cv::resizeWindow(WIN, L.canvas.width, L.canvas.height);
    bool fullScreen = false;
    ShowPanes panes;
    CameraFrame cf;
    Seen ppl;
    cv::Mat canvas;
    unsigned long seenP = 0, seenC = 0, seenH = 0;
    // HOW WELL THIS MACHINE KEEPS UP, said every 30 s: the flight's speed
    // against the wall clock, and the pictures' rate. Below 1x the aircraft
    // is not slower -- its world is; everything it decides is unchanged.
    auto tLog = std::chrono::steady_clock::now();
    int pics = 0;
    float simAtLog = 0.f;
    const std::string camName = o.source == Options::LIVE ? "live D435i" : "replay";
    while (true) {
        if (paneSlot.take(panes, seenP)) ++pics;
        camSlot.take(cf, seenC);
        pplSlot.take(ppl, seenH);
        const double since = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - tLog).count();
        if (since >= 30.0 && !panes.chase.empty()) {
            const float simNow = panes.snap.stats.timeS;
            if (simNow > simAtLog)
                std::printf("[demo] last %.0f s: flight at %.2fx real time, pictures at %.1f fps "
                            "(%.0f ms each, flight view at %.0f%% resolution)%s%s\n",
                            since, (simNow - simAtLog) / since, pics / since, renderMs.load(),
                            100.0 * chaseScale.load(),
                            live.ok() ? cv::format("; camera %.0f ms/frame",
                                                   live.msPerFrame()).c_str() : "",
                            det.available() ? cv::format("; people %.0f ms",
                                                         peopleMs.load()).c_str() : "");
            std::fflush(stdout);
            simAtLog = simNow; pics = 0;
            tLog = std::chrono::steady_clock::now();
        }
        if (panes.chase.empty()) {
            canvas = cv::Mat(showLayoutFor(unit.load()).canvas, CV_8UC3, BG);
            drawHeader(canvas, "kestrel demo", "building the world...");
        } else {
            LiveRow row = simRow(panes);
            if (live.ok() && !cf.depthVis.empty()) {
                row.depth = cf.depthVis;
                row.depthSub = live.note() + cv::format(", red 0 m .. blue 8 m   %.0f%% returned",
                                                        cf.validFrac * 100.f);
                row.depthWarn = false;
                row.fpv = cf.mapFpv;
                row.fpvSub = cv::format("5 cm near, %.0f cm on  ", kLiveCellM * 100.f) + cf.poseNote;
                row.fpvWarn = !cf.poseOk;
            }
            row.people = ppl.image;
            row.peopleSub = det.available() ? (ppl.sub.empty() ? "starting..." : ppl.sub) : detNote;
            row.peopleWarn = !det.available() || ppl.warn;
            const std::string note = "the aircraft's own autonomy, flying a simulated " +
                                     panes.snap.worldName +
                                     (live.ok() ? "   |   camera row: " + camName : "") +
                                     (panes.snap.world && panes.snap.world->hasMaterials()
                                          ? filmLook.load() ? "   |   L: fast look" : "   |   L: film look (slower)" : "");
            composeShow(canvas, showLayoutFor(panes.unit > 0 ? panes.unit : L.unit), panes, row,
                        note);
        }
        cv::imshow(WIN, canvas);
        const int k = cv::waitKey(15);
        if (k == 'q' || k == 27) break;
        if (k == 'r' || k == 'R') nextMap.store(true);
        if (k == 'l' || k == 'L') filmLook.store(!filmLook.load());
        if (k == 'f' || k == 'F') {
            fullScreen = !fullScreen;
            cv::setWindowProperty(WIN, cv::WND_PROP_FULLSCREEN,
                                  fullScreen ? cv::WINDOW_FULLSCREEN : cv::WINDOW_NORMAL);
        }
        // FOLLOW THE WINDOW: lay the panes out for the size it now is.
        try {
            const cv::Rect r = cv::getWindowImageRect(WIN);
            if (r.width > 200 && r.height > 200) {
                const int u = showUnitFor(r.size());
                if (std::abs(u - unit.load()) >= 16) unit.store(u);
            }
        } catch (const cv::Exception&) {
            // A highgui backend without window geometry keeps the layout.
        }
    }
    stop.store(true);
    flight.join();
    render.join();
    camera.join();
    people.join();
    cv::destroyAllWindows();
    return 0;
}

int run(const Options& o) {
    if (showcase(o)) return runShowcase(o);
    const Layout L = layoutFor(o.paneW, o.paneH);
    const int iw = o.paneW, ih = o.paneH;

    std::atomic<bool> stop{false};

    // --- the planner stage ---------------------------------------------------
    sim::EnvConfig cfg;
    cfg.world = worldForEpisode(o.world, 0); cfg.seed = o.seed;
    cfg.maxSteps = o.maxSteps > 0 ? o.maxSteps : 100000;
    cfg.objective = sim::EnvConfig::RANGE;
    cfg.horizonS = horizonFor(cfg.world);

    Policy pol;
    std::string polNote;
    const bool learned = pol.loadOnnx(o.model, o.cuda, polNote);
    bool fbFound = false;
    const sim::BaselinePolicy fb = baselineByName(o.fallback, &fbFound);
    const std::string polLabel =
        learned ? polNote : std::string("flying ") + sim::baselineName(fb) + " (classical)";
    if (!learned && !o.model.empty())
        std::printf("[demo] %s\n       flying %s instead, and the pane says so.\n",
                    polNote.c_str(), sim::baselineName(fb));

    Slot<PlannerFrame> planSlot;
    std::atomic<bool> nextMap{false};          // [r]: move on now
    std::thread planThread([&] {
        auto envp = std::make_unique<sim::VoxelEnv>(cfg);
        unsigned rng = o.seed * 7919u + 13u;
        unsigned seedNow = cfg.seed;
        std::string worldNow = cfg.world;
        int map = 0;
        auto mapT0 = std::chrono::steady_clock::now();
        while (!stop.load()) {
            sim::VoxelEnv& env = *envp;
            const sim::EnvStep st = env.step(
                pol.act(env.observation(), env.actionMask(), env.nPrims(), fb, rng));
            PlannerFrame f;
            f.fpv = matFrom(env.renderFrame(iw, ih, false), iw, ih);
            f.depth = matFrom(env.renderDepth(iw, ih), iw, ih);
            f.top = matFrom(env.renderFrame(ih, ih, true), ih, ih);
            f.footage = matFrom(env.renderFootage(iw, ih), iw, ih);
            f.pose = env.pose();
            f.world = worldNow;
            f.seed = seedNow;
            f.map = map;
            f.travelM = st.travelM; f.netM = st.netDispM;
            f.steps = st.steps; f.cells = st.cellsVisited; f.collisions = st.collisions;
            planSlot.publish(std::move(f));
            // A COLLISION IS NOT THE END OF THE DEMO. It is the failure the
            // whole project is about, so it is shown -- briefly -- and then the
            // next map starts, rather than the pane freezing on a dead frame
            // that a viewer reads as the program having crashed. The tour also
            // moves on after kTourMapS, so an aircraft working one room over
            // and over does not become the whole demo.
            const bool ended = st.done || st.truncated;
            const bool timeUp = o.world == "tour" &&
                std::chrono::duration<double>(std::chrono::steady_clock::now() - mapT0)
                        .count() > kTourMapS;
            if (ended || timeUp || nextMap.exchange(false)) {
                if (ended) std::this_thread::sleep_for(std::chrono::milliseconds(700));
                ++map;
                seedNow = ++rng;
                const std::string w = worldForEpisode(o.world, map);
                if (w != worldNow) {
                    // A different world may want a different lookahead, which
                    // is construction-time configuration: build afresh.
                    sim::EnvConfig c = cfg;
                    c.world = w; c.seed = seedNow; c.horizonS = horizonFor(w);
                    envp = std::make_unique<sim::VoxelEnv>(c);
                    worldNow = w;
                } else {
                    env.reset(w, seedNow);
                }
                mapT0 = std::chrono::steady_clock::now();
                std::printf("[demo] map %d: %s, layout %u (%s)\n", map + 1, worldNow.c_str(),
                            seedNow, ended ? (st.collisions ? "collision" : "episode over")
                                           : timeUp ? "time on this map" : "[r]");
                std::fflush(stdout);
            }
        }
    });

    // --- the camera stage ----------------------------------------------------
    // SIM and REPLAY exist so this runs with no hardware. LIVE is the D435i.
    LiveCamera live(o, iw, ih);
    const std::string srcNote = o.source == Options::SIM
        ? std::string("simulated D435i 424x240 on the sim aircraft") : live.note();

    Slot<CameraFrame> camSlot;
    std::thread camThread([&] {
        SimEye simEye(cfg);
        while (!stop.load()) {
            CameraFrame f;
            if (live.ok()) {
                if (!live.step(f)) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
            } else {
                // No camera: mirror the planner's own sensor, which is the
                // honest thing to show -- it IS simulated stereo from a real
                // VoxelMap, just not from a real room.
                PlannerFrame pf;
                unsigned long seen = 0;
                if (planSlot.take(pf, seen) && !pf.fpv.empty())
                    simEye.frame(pf.pose, pf.world, pf.seed, iw, ih, f.depthVis, f.mapFpv,
                                 f.validFrac);
                else
                    std::this_thread::sleep_for(std::chrono::milliseconds(33));
            }
            camSlot.publish(std::move(f));
        }
    });

    // --- the detector stage --------------------------------------------------
    ColourSource eyes;
    std::string eyesNote;
    const bool eyesLive = eyes.open(o, eyesNote);
    PersonDetector det;
    std::string detNote;
    // --no-people means NO DETECTOR, not a detector on a synthetic frame: it
    // used to run ten times a second on the placeholder image, for nobody.
    if (o.eyes == Options::NOEYES)
        detNote = eyesNote;
    else
        det.init(o.detector, [&](void* n, bool* c) { return applyBackend(n, o.cuda, c); },
                 detNote);

    Slot<PeopleFrame> pplSlot;
    std::thread detThread([&] {
        unsigned long seenCam = 0;
        CameraFrame cf;
        while (!stop.load()) {
            const auto t0 = std::chrono::steady_clock::now();
            camSlot.take(cf, seenCam);
            // PREFER THE CAMERA THAT MEASURED THE DEPTH. A webcam image is
            // not registered with the RealSense's depth frame, so a box found
            // in it cannot honestly be given a range -- rangeIn would be
            // indexing a different camera's pixels and would return a
            // confident wrong number, which is the one failure mode this tree
            // refuses everywhere else. The webcam is the fallback for when
            // there is no depth camera at all, and then boxes come back
            // without a range rather than with a guessed one.
            // RGB when the D435i streams it, its range re-projected; else its
            // IR imager, registered with depth by construction.
            const bool useRgb = !cf.rgb.empty();
            const bool aligned = useRgb || !cf.colour.empty();
            PeopleFrame pf;
            // DETECT IN THE ORIENTATION THE SENSOR DELIVERED, always. The
            // mirror is a courtesy to the person standing in front of the
            // camera -- it makes waving match -- and a mirrored image does not
            // index the same pixels as the depth frame, so detecting in it
            // would look the boxes up in the wrong half of the scene and
            // return a confident wrong range.
            cv::Mat sensorView = useRgb ? cf.rgb : aligned ? cf.colour : eyes.grab(iw, ih);
            std::vector<Person> ps =
                det.detect(sensorView, useRgb ? cf.rgbRange : aligned ? cf.depthRaw : cv::Mat());

            cv::Mat shown;
            if (o.mirror) {
                cv::flip(sensorView, shown, 1);
                for (Person& pp : ps)
                    pp.box.x = shown.cols - pp.box.x - pp.box.width;
            } else {
                shown = sensorView.clone();
            }
            drawPeople(shown, ps);
            pf.image = shown;
            pf.n = int(ps.size());
            pf.aligned = aligned;
            pf.msPerFrame = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - t0).count();
            pplSlot.publish(std::move(pf));
            if (!det.available() || !eyesLive)
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    });

    // --- the window ----------------------------------------------------------
    const char* WIN = "kestrel demo";
    cv::namedWindow(WIN, cv::WINDOW_AUTOSIZE);
    cv::Mat canvas(L.canvas, CV_8UC3, BG);
    PlannerFrame pf; CameraFrame cf; PeopleFrame hf;
    unsigned long g0 = 0, g1 = 0, g2 = 0;
    int rc = 0;
    while (true) {
        planSlot.take(pf, g0);
        camSlot.take(cf, g1);
        pplSlot.take(hf, g2);

        canvas.setTo(BG);
        drawHeader(canvas, "kestrel demo",
                   o.source == Options::LIVE ? "live D435i" :
                   o.source == Options::REPLAY ? "replay" : "simulated input");

        Pane p[4];
        p[0].title = "SIM DEMONSTRATION";
        p[0].sub = polLabel;
        p[0].subColour = learned ? OK : DIM;
        p[0].img = composeSim(pf.footage, pf.fpv, pf.top, iw, ih);
        p[1].title = "LIVE DEPTH";
        p[1].sub = srcNote + ", red 0 m .. blue 8 m" + (cf.validFrac > 0.f
                       ? cv::format("   %.0f%% of pixels returned", cf.validFrac * 100.f)
                       : std::string());
        p[1].subColour = (o.source == Options::LIVE && live.ok()) ? DIM : WARN;
        p[1].img = cf.depthVis.empty() ? pf.depth : cf.depthVis;
        p[2].title = "LIVE VOXEL -- first person";
        p[2].sub = live.ok()
                   ? cf.poseNote
                   : std::string("sim D435i: voxels to the map's reach, far tier beyond; "
                                 "grey is UNKNOWN");
        p[2].subColour = (live.ok() && cf.poseOk) ? DIM : WARN;
        p[2].img = cf.mapFpv;
        p[3].title = "HUMANS";
        p[3].sub = det.available()
                     ? cv::format("%s on %s   %d found   %.0f ms", det.kindName(),
                                  hf.aligned ? "the D435i (range from its depth)"
                                             : eyesNote.c_str(),
                                  hf.n, hf.msPerFrame)
                     : detNote;
        p[3].subColour = det.available() ? DIM : WARN;
        p[3].img = hf.image;
        for (int i = 0; i < 4; ++i) drawPane(canvas, L.pane[i], p[i]);

        txt(canvas,
            cv::format("%s #%d   step %d   travel %.0f m   net %.0f m   cells %d   "
                       "collisions %d   |  policy %s   people %s      [q] quit  [r] next map",
                       pf.world.c_str(), pf.map + 1, pf.steps, pf.travelM, pf.netM,
                       pf.cells, pf.collisions,
                       pol.backend().c_str(), det.backend().c_str()),
            L.strip.x + 4, L.strip.y + 18, 0.44, DIM, 1);

        cv::imshow(WIN, canvas);
        const int k = cv::waitKey(20);
        if (k == 'q' || k == 27) break;
        if (k == 'r' || k == 'R') nextMap.store(true);
    }
    stop.store(true);
    planThread.join();
    camThread.join();
    detThread.join();
    cv::destroyWindow(WIN);
    return rc;
}
#endif  // SIM_HAVE_HIGHGUI

}  // namespace kdemo
