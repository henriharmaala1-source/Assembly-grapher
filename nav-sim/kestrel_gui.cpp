// Point-and-click front end for kestrel. See kestrel_gui.hpp for why it is a
// separate file that only knows how to build argument lists.
//
// THE COMMAND LINE IS ALWAYS ON SCREEN. Every panel writes the exact
// `kestrel ...` invocation it is about to run into a strip along the bottom,
// so the window is a way to discover the CLI rather than a replacement for it.
// A screenshot of this window is a reproducible run; a screenshot of a GUI that
// hides its arguments is not.
#include "kestrel_gui.hpp"
#include "kestrel_python.hpp"

#include <cstdio>

#ifndef SIM_HAVE_HIGHGUI
// Headless build. Not an error: `track` and `bench` are the two commands a
// reviewer runs in CI, and neither needs a window.
namespace kgui {
int shot(const std::string&, const std::string&, const Actions*) { return 0; }
int check() { return 0; }
int run(const Actions&, const std::string&) {
    std::fprintf(stderr,
        "[kestrel] this build has no OpenCV highgui, so there is no window to open.\n"
        "          Rebuild against an OpenCV with highgui, or use the text menu\n"
        "          and the subcommands -- they do everything the GUI does.\n");
    return -1;
}
}  // namespace kgui
#else

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <system_error>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace fs = std::filesystem;

namespace kgui {
namespace {

const char* WIN = "kestrel";
const int W = 1060, H = 890;   // 890: fourteen mode buttons and RUN under them

// THE LOOK. BGR. A dark app palette: one accent (blue) for "selected", one
// (green) for the action, and everything else in greys, so colour always
// means something.
const cv::Scalar BG      {34, 30, 27};     // content
const cv::Scalar HEADER  {44, 39, 35};
const cv::Scalar SIDEBAR {40, 35, 32};
const cv::Scalar SURFACE {62, 56, 51};     // an idle button
const cv::Scalar HOVER   {80, 73, 66};
const cv::Scalar INK     {242, 240, 238};
const cv::Scalar DIM     {160, 152, 146};
const cv::Scalar LABEL   {196, 170, 132};  // section headings
const cv::Scalar EDGE    {84, 77, 70};
const cv::Scalar ACCENT  {214, 146, 60};   // selected
const cv::Scalar OFFB    = SURFACE;
const cv::Scalar ONB     = ACCENT;
const cv::Scalar GO      {92, 170, 78};    // RUN
const cv::Scalar CONSOLE {24, 21, 19};

// Layout of the chrome, shared by compose() and the check.
const int HEADER_H = 84;
const int SIDEBAR_W = 252;
const int NAV_Y0 = 100, NAV_PITCH = 46;

// ------------------------------------------------------------------ widgets
// kind: 0 a button, 1 a sidebar navigation row.
struct Btn { cv::Rect r; std::string label; int id; bool on = false; bool go = false;
             int kind = 0; };

// Every event is kept as well as the click: the GCS tab needs the drags,
// releases, right button and wheel, in order, in its own pixels.
struct MouseEv { int ev, x, y, flags; };
struct { int x = 0, y = 0; bool clicked = false; std::vector<MouseEv> events; } g_mouse;
void onMouse(int ev, int x, int y, int flags, void*) {
    g_mouse.x = x; g_mouse.y = y;
    if (ev == cv::EVENT_LBUTTONDOWN) g_mouse.clicked = true;
    if (g_mouse.events.size() < 512) g_mouse.events.push_back({ev, x, y, flags});
}

// WHAT THE LAYOUT CHECK CAN SEE. It compared buttons against buttons and
// nothing else, so a paragraph running underneath a button passed cleanly --
// which is exactly what the python status line did when the fifth mode arrived.
// Every txt() records its box here while checking, so text-over-button is now
// a violation too. Null in normal drawing; drawBtn suppresses it, since a
// button's own label is meant to be inside it.
std::vector<cv::Rect>* g_textBoxes = nullptr;

void txt(cv::Mat& im, const std::string& s, int x, int y, double sc,
         const cv::Scalar& c, int th = 1) {
    cv::putText(im, s, {x, y}, cv::FONT_HERSHEY_SIMPLEX, sc, c, th, cv::LINE_AA);
    if (g_textBoxes && !s.empty()) {
        int base = 0;
        const cv::Size ts = cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, sc, th, &base);
        g_textBoxes->push_back(cv::Rect(x, y - ts.height, ts.width, ts.height + base));
    }
}

// Truncate to fit maxPx, keeping the TAIL. Paths are what overflow here and
// the distinguishing part of a path is its end, not its beginning.
std::string fit(const std::string& s, int maxPx, double sc, bool keepTail = true) {
    int base = 0;
    if (cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, sc, 1, &base).width <= maxPx)
        return s;
    std::string t = s;
    while (t.size() > 4) {
        t = keepTail ? t.substr(1) : t.substr(0, t.size() - 1);
        const std::string probe = keepTail ? "..." + t : t + "...";
        if (cv::getTextSize(probe, cv::FONT_HERSHEY_SIMPLEX, sc, 1, &base).width <= maxPx)
            return probe;
    }
    return t;
}

// A filled rounded rectangle (OpenCV has none): two crossing rectangles and
// four anti-aliased corner discs.
void roundRect(cv::Mat& im, const cv::Rect& r, int rad, const cv::Scalar& c) {
    rad = std::max(0, std::min(rad, std::min(r.width, r.height) / 2));
    cv::rectangle(im, {r.x + rad, r.y, r.width - 2 * rad, r.height}, c, cv::FILLED);
    cv::rectangle(im, {r.x, r.y + rad, r.width, r.height - 2 * rad}, c, cv::FILLED);
    for (const cv::Point& p : {cv::Point(r.x + rad, r.y + rad),
                               cv::Point(r.x + r.width - 1 - rad, r.y + rad),
                               cv::Point(r.x + rad, r.y + r.height - 1 - rad),
                               cv::Point(r.x + r.width - 1 - rad, r.y + r.height - 1 - rad)})
        cv::circle(im, p, rad, c, cv::FILLED, cv::LINE_AA);
}

bool hovered(const cv::Rect& r) { return r.contains({g_mouse.x, g_mouse.y}); }

// A section heading: small capitals in the heading colour.
void section(cv::Mat& im, const std::string& s, int x, int y) {
    std::string u = s;
    for (char& ch : u) ch = char(std::toupper((unsigned char)ch));
    txt(im, u, x, y, 0.42, LABEL, 1);
}

void drawBtn(cv::Mat& im, const Btn& b) {
    std::vector<cv::Rect>* keep = g_textBoxes;
    g_textBoxes = nullptr;                       // a label belongs in its button
    struct Restore { std::vector<cv::Rect>*& g; std::vector<cv::Rect>* v;
                     ~Restore() { g = v; } } restore{g_textBoxes, keep};
    const bool hov = hovered(b.r);
    if (b.kind == 1) {
        // SIDEBAR ROW: no box unless selected or hovered; the selected one
        // gets a lighter row and an accent bar, like any app's navigation.
        if (b.on || hov) roundRect(im, b.r, 6, b.on ? SURFACE : HOVER);
        if (b.on) roundRect(im, {b.r.x, b.r.y + 8, 4, b.r.height - 16}, 2, ACCENT);
        std::string u = b.label;
        if (!u.empty()) u[0] = char(std::toupper((unsigned char)u[0]));
        int base = 0;
        const cv::Size ts = cv::getTextSize(u, cv::FONT_HERSHEY_SIMPLEX, 0.56, 1, &base);
        txt(im, u, b.r.x + 20, b.r.y + (b.r.height + ts.height) / 2, 0.56,
            b.on ? INK : DIM, b.on ? 2 : 1);
        return;
    }
    if (b.go) {
        // THE ACTION: green when it can run, a flat grey when it cannot.
        roundRect(im, b.r, 10, hov ? cv::Scalar(110, 190, 96) : GO);
        const int cy = b.r.y + b.r.height / 2, cx = b.r.x + b.r.width / 2 - 34;
        const std::vector<cv::Point> tri{{cx, cy - 11}, {cx, cy + 11}, {cx + 17, cy}};
        cv::fillConvexPoly(im, tri, INK, cv::LINE_AA);
        txt(im, b.label, cx + 28, cy + 9, 0.72, INK, 2);
        return;
    }
    roundRect(im, b.r, 7, b.on ? (hov ? cv::Scalar(230, 166, 86) : ONB)
                               : (hov ? HOVER : OFFB));
    const double sc = 0.52;
    // KEEP THE FRONT OF A BUTTON LABEL. fit() defaults to keeping the TAIL,
    // which is right for a file path -- you want the filename -- and exactly
    // wrong for a two-state toggle, where the FIRST word is the state. The
    // watch panel's sampling button rendered as "... (see what training does)":
    // the elision ate "sample", the only word that said which mode it was in,
    // and left the parenthetical that is identical in spirit for both states.
    const std::string label = fit(b.label, b.r.width - 16, sc, /*keepTail=*/false);
    int base = 0;
    cv::Size ts = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, sc, 1, &base);
    txt(im, label, b.r.x + (b.r.width - ts.width) / 2,
        b.r.y + (b.r.height + ts.height) / 2, sc, INK, b.go ? 2 : 1);
}

// A -/+ pair with the value between them. Returns nothing; the caller matches
// on idMinus / idPlus.
// `w` is the gap between the - and + buttons. The train panel's second row
// carries five settings and the default 130 only fits four across the panel.
void stepper(cv::Mat& im, std::vector<Btn>& bs, int x, int y, const char* label,
             const std::string& value, int idMinus, int idPlus,
             const char* hint = nullptr, int w = 130) {
    section(im, label, x, y - 10);
    bs.push_back({cv::Rect(x, y, 34, 34), "-", idMinus});
    bs.push_back({cv::Rect(x + w, y, 34, 34), "+", idPlus});
    int base = 0;
    cv::Size ts = cv::getTextSize(value, cv::FONT_HERSHEY_SIMPLEX, 0.6, 2, &base);
    txt(im, value, x + (w + 34) / 2 - ts.width / 2, y + 24, 0.6, INK, 2);
    if (hint) txt(im, hint, x, y + 54, 0.42, DIM);
}

// ------------------------------------------------------------ input scanning
bool hasExt(const fs::path& p, const std::vector<std::string>& exts) {
    std::string e = p.extension().string();
    std::transform(e.begin(), e.end(), e.begin(), ::tolower);
    return std::find(exts.begin(), exts.end(), e) != exts.end();
}

std::vector<std::string> filesIn(const std::string& dir,
                                 const std::vector<std::string>& exts, size_t cap) {
    std::vector<std::string> out;
    std::error_code ec;
    if (!fs::is_directory(dir, ec)) return out;
    for (const auto& e : fs::directory_iterator(dir, ec)) {
        if (ec) break;
        if (!e.is_regular_file() || !hasExt(e.path(), exts)) continue;
        out.push_back(e.path().string());
        if (out.size() >= cap) break;
    }
    std::sort(out.begin(), out.end());
    return out;
}

const std::vector<std::string> IMG_EXT{".png", ".jpg", ".jpeg", ".bmp", ".pgm"};
const std::vector<std::string> VID_EXT{".mp4", ".avi", ".mov", ".mkv", ".m4v"};

// What `track` can be pointed at. A DIRECTORY of images is offered as one
// entry rather than N, because a sequence is a single input -- listing the
// frames individually would let you pick one frame, which tracks nothing.
struct TrackInput {
    std::string label;
    std::vector<std::string> args;   // what goes on the command line
};

std::vector<TrackInput> findTrackInputs(const std::string& exeDir) {
    std::vector<TrackInput> v;
    const std::string roots[] = {".", "frames", "captures", "recordings",
                                 exeDir, exeDir + "/frames"};
    std::vector<std::string> seen;
    for (const std::string& r : roots) {
        std::error_code ec;
        if (!fs::is_directory(r, ec)) continue;
        const std::string canon = fs::weakly_canonical(r, ec).string();
        if (std::find(seen.begin(), seen.end(), canon) != seen.end()) continue;
        seen.push_back(canon);

        const std::vector<std::string> imgs = filesIn(r, IMG_EXT, 4096);
        if (imgs.size() >= 2) {
            // The LAST component is the name; the rest is where it happens to
            // live. exeDir is absolute, so unshortened these all read the same.
            std::string name = fs::path(r).filename().string();
            if (name.empty() || name == ".") name = "./";
            v.push_back({name + "/   " + std::to_string(imgs.size()) + " frames", imgs});
        }
        for (const std::string& f : filesIn(r, VID_EXT, 8))
            v.push_back({fs::path(f).filename().string(), {f}});
        if (v.size() >= 8) break;
    }
    return v;
}

std::vector<std::string> findRecordings(const std::string& exeDir) {
    std::vector<std::string> v = filesIn(".", {".kdr"}, 6);
    for (const std::string& f : filesIn("recordings", {".kdr"}, 6)) v.push_back(f);
    for (const std::string& f : filesIn(exeDir, {".kdr"}, 6)) v.push_back(f);
    return v;
}

// EXPORTED POLICIES. A .onnx beside the exe or under runs/ is a checkpoint
// someone has already put through export_onnx.py's agreement check, so it is
// safe to offer. Without one the demo flies a classical planner and says so --
// which is correct, and is also the single most likely reason for someone to
// come away thinking the learned policy is what they watched when it was not.
std::vector<std::string> findModels(const std::string& exeDir) {
    std::vector<std::string> v = filesIn(".", {".onnx"}, 6);
    for (const std::string& f : filesIn("runs", {".onnx"}, 6)) v.push_back(f);
    for (const std::string& f : filesIn(exeDir, {".onnx"}, 6)) v.push_back(f);
    // DEDUPE BY THE PATH THE FILESYSTEM AGREES ON. "." and exeDir are the same
    // directory whenever the exe is run from beside itself, which is the normal
    // case, so every model was listed twice -- two buttons, same file, one of
    // them lit. Comparing the strings would not catch it; comparing what they
    // resolve to does.
    std::vector<std::string> out;
    std::vector<std::string> seen;
    for (const std::string& f : v) {
        std::error_code ec;
        const std::string key = fs::weakly_canonical(f, ec).string();
        const std::string k = ec ? f : key;
        if (std::find(seen.begin(), seen.end(), k) != seen.end()) continue;
        seen.push_back(k);
        out.push_back(f);
    }
    return out;
}

// --------------------------------------------------------------- python state
// WHICH PYTHON, shown on the train panel. Discovery starts several
// interpreters, so it runs once when the window opens and again after anything
// that could change the answer -- never per frame.
struct PyState {
    std::vector<kpy::Py> pys;
    std::string abi;
    bool probed = false;
};
PyState g_py;

// FILE SCOPE, refreshed beside the python probe, for the same reason g_py is:
// threading a fifth list through compose(), panelX() and buildArgs() would
// touch every panel to serve one. Refreshed whenever a command returns, since
// running the export is exactly what creates one of these.
std::vector<std::string> g_models;
void refreshModels(const std::string& dir) { g_models = findModels(dir); }

// BEHAVIOUR SCRIPTS (.kms) for the mission panel: here, missions/, and the
// missions/ beside the exe -- deduped the way findModels is. Refreshed with
// the models, since running the editor or a compile is what makes new ones.
std::vector<std::string> g_missions;
void refreshMissions(const std::string& dir) {
    std::vector<std::string> v = filesIn(".", {".kms"}, 8);
    for (const std::string& f : filesIn("missions", {".kms"}, 12)) v.push_back(f);
    for (const std::string& f : filesIn(dir + "/missions", {".kms"}, 12)) v.push_back(f);
    std::vector<std::string> out, seen;
    for (const std::string& f : v) {
        std::error_code ec;
        const std::string key = fs::weakly_canonical(f, ec).string();
        const std::string k = ec ? f : key;
        if (std::find(seen.begin(), seen.end(), k) != seen.end()) continue;
        seen.push_back(k);
        out.push_back(f);
        if (out.size() >= 8) break;
    }
    g_missions = out;
}

// TELEMETRY LOGS (.tlog) for the ground station's replay: here and beside the
// exe. `kestrel gcs --tlog gcs.tlog` writes one where it runs.
std::vector<std::string> g_tlogs;
void refreshTlogs(const std::string& dir) {
    std::vector<std::string> v = filesIn(".", {".tlog"}, 8);
    for (const std::string& f : filesIn(dir, {".tlog"}, 8)) v.push_back(f);
    std::vector<std::string> out, seen;
    for (const std::string& f : v) {
        std::error_code ec;
        const std::string key = fs::weakly_canonical(f, ec).string();
        const std::string k = ec ? f : key;
        if (std::find(seen.begin(), seen.end(), k) != seen.end()) continue;
        seen.push_back(k);
        out.push_back(f);
        if (out.size() >= 8) break;
    }
    g_tlogs = out;
}

// MAP FOLDERS (a map.txt inside) and GeoTIFFs for the ground station's map:
// folders `kestrel gcs --fetch-map` made, and OpenDroneMap outputs to import.
// And PARAMETER FILES (.parm / .params) for --params-load.
std::vector<std::string> g_mapDirs, g_tifs, g_parms;
// DATASETS `kestrel vio export` wrote (folders with mav0/ inside), for `vio eval`.
std::vector<std::string> g_vioSets;
const char* VIO_ALT[] = {"40", "15", "25", "60"};
const char* VIO_SPEED[] = {"5", "3", "8"};
const char* VIO_WIND[] = {"0", "5", "10"};
const char* VIO_FRAMES[] = {"all", "300", "1500"};
const char* VIO_ALIGN[] = {"posyaw", "sim3", "se3"};
// Where an export goes: the world's name, so a second export of another
// world does not overwrite the first.
// AERIAL DETECTORS for `gcs --detector`: .onnx files beside the exe or in models/.
std::vector<std::string> g_aerial;
const char* SYNTH_WORLD[] = {"town", "woodland", "region"};
const int NSYNTH_WORLD = int(sizeof SYNTH_WORLD / sizeof *SYNTH_WORLD);
const char* SYNTH_SEED[] = {"101", "3", "7", "11"};   // 101: the town kestrel sitl flies
std::string detectorName(int i) {
    return i > 0 && i <= int(g_aerial.size()) ? g_aerial[size_t(i - 1)] : std::string("classic");
}
void refreshMaps(const std::string& dir) {
    std::vector<std::string> out, seen;
    auto add = [&](const std::string& f) {
        std::error_code ec;
        const std::string key = fs::weakly_canonical(f, ec).string();
        const std::string k = ec ? f : key;
        if (std::find(seen.begin(), seen.end(), k) != seen.end() || out.size() >= 8) return;
        seen.push_back(k);
        out.push_back(f);
    };
    for (const std::string& base : {std::string("."), dir}) {
        std::error_code ec;
        for (fs::directory_iterator it(base, ec), end; !ec && it != end; it.increment(ec))
            if (it->is_directory(ec) && fs::exists(it->path() / "map.txt", ec))
                add(base == "." ? it->path().filename().string() : it->path().string());
    }
    g_mapDirs = out;
    out.clear(); seen.clear();
    {
        std::error_code ec;
        for (fs::directory_iterator it(".", ec), end; !ec && it != end; it.increment(ec))
            if (it->is_directory(ec) && fs::exists(it->path() / "mav0", ec)) add(it->path().filename().string());
        g_vioSets = out;
        std::sort(g_vioSets.begin(), g_vioSets.end());
    }
    out.clear(); seen.clear();
    // Not the person detector the demo embeds: it is trained on people from
    // the ground and finds nothing from above.
    for (const std::string& f : filesIn(".", {".onnx"}, 8))
        if (f.find("yolox") == std::string::npos) add(f);
    for (const std::string& f : filesIn("models", {".onnx"}, 8))
        if (f.find("yolox") == std::string::npos) add(f);
    g_aerial = out;
    out.clear(); seen.clear();
    for (const std::string& f : filesIn(".", {".tif", ".tiff"}, 8)) add(f);
    for (const std::string& f : filesIn(dir, {".tif", ".tiff"}, 8)) add(f);
    g_tifs = out;
    out.clear(); seen.clear();
    for (const std::string& f : filesIn(".", {".parm", ".params"}, 8)) add(f);
    for (const std::string& f : filesIn(dir, {".parm", ".params"}, 8)) add(f);
    g_parms = out;
}

void refreshPy(const std::string& dir) {
    g_py.pys = kpy::discover(dir);
    g_py.abi = kpy::moduleAbi(dir);
    g_py.probed = true;
}

// ----------------------------------------------------------------- settings
enum Mode { TRACK = 0, BENCH, SIM, DEMO, TRAIN, WATCH, EVAL, REPORT, MISSION, SITL, DOCK, GEOLOC, GCS, VIO, NMODES };
const char* MODE_NAME[NMODES] = {"track", "bench", "sim", "demo", "train",
                                 "watch", "evaluate", "report", "mission", "sitl", "dock", "geoloc", "gcs", "vio"};

// 0 means FOREVER -- run until stopped by hand, saving on the way out. The
// rest are close enough together that a run can be sized without dropping to
// the command line, which the old six-entry list could not do.
const int TRAIN_STEPS[] = {20000, 50000, 100000, 250000, 500000, 1000000,
                           2000000, 5000000, 10000000, 20000000, 50000000,
                           100000000, 0};
const int NTRAIN_STEPS = int(sizeof TRAIN_STEPS / sizeof *TRAIN_STEPS);
// How often a checkpoint is written. Matters most for a forever run, where
// the checkpoints ARE the record of how it progressed.
const int SAVE_EVERY[] = {10000, 25000, 50000, 100000, 250000};
const int NSAVE_EVERY = int(sizeof SAVE_EVERY / sizeof *SAVE_EVERY);

// HOW MUCH RANDOM STUFF THE POLICY TRIES -- the PPO entropy bonus at the start
// of the run, decaying to a tenth of it over the anneal. 0 turns exploration
// pressure off. The old fixed value was 0.01 and never moved; 0.02 is the new
// default because a 210-way action space over six worlds is a lot to search.
const float EXPLORE[] = {0.f, 0.005f, 0.01f, 0.02f, 0.04f, 0.08f, 0.15f};
const int NEXPLORE = int(sizeof EXPLORE / sizeof *EXPLORE);
// Steps over which the learning rate and explore fall to a tenth. -1 is auto
// (the run length, or 20 M for a forever run); 0 holds both constant, which is
// what the 15 M run that degraded after 14 M did.
const int ANNEAL[] = {-1, 0, 1000000, 2000000, 5000000, 10000000, 20000000,
                      50000000, 100000000};
const int NANNEAL = int(sizeof ANNEAL / sizeof *ANNEAL);
// How far one update is allowed to move the policy before the rest of it is
// abandoned. 0 = off, which is what PPO does without it.
// HORIZONS IN STEPS, NOT AS 0.999. gamma = 1 - 1/steps, and the step count is
// the number that can be compared against something: a journey takes 573 to
// 2042 steps (the panel's own steps/episode, and journey_fit's table), so a
// value horizon of 200 -- which is what gamma 0.995 meant -- could not see the
// end of any of them. Naming the discount instead of the horizon is why that
// went unnoticed through a fifteen-million-step run.
const int VALUE_H[] = {100, 200, 500, 1000, 2000, 4000, 10000};
const int NVALUE_H = int(sizeof VALUE_H / sizeof *VALUE_H);
// 1/(1 - gamma*lambda): how far the credit for ONE action reaches. The old
// 0.995/0.95 pair gave 18 steps, i.e. 1.8 seconds of flight.
const int CREDIT_H[] = {20, 50, 100, 200, 500, 1000};
const int NCREDIT_H = int(sizeof CREDIT_H / sizeof *CREDIT_H);

const float TARGET_KL[] = {0.f, 0.01f, 0.02f, 0.03f, 0.05f, 0.1f};
const int NTARGET_KL = int(sizeof TARGET_KL / sizeof *TARGET_KL);

// THE SIX WORLDS, ONCE. This row was hand-written three times -- bench, watch
// and evaluate -- with three sets of typed-in offsets, three parallel six-bool
// blocks in Cfg, eighteen near-identical cases in apply() and three copies of
// the emit loop in buildArgs. The copies drifted, and the drift was not
// cosmetic: panelBench's run-count line still multiplied by (forest + maze)
// long after four more worlds existed, so with all six lit the panel said
// "32 runs" and launched 96.
//
// One row, one order, one count. WORLD_NAME is also the order buildArgs emits,
// so what the buttons say and what the command says cannot disagree again.
// Town and woodland are the high-definition worlds (navcore/voxel_world_hd.cpp).
// Last, and OFF by default in every row, so a default run is the same six
// worlds every earlier result was measured on.
const char* WORLD_NAME[8] = {"forest", "maze", "city", "road", "culdesac", "corridor", "town", "woodland"};
const char* WORLD_LABEL[8] = {"Forest", "Maze", "City", "Road", "Cul-de-sac", "Corridors", "Town", "Woodland"};
const int NWORLDS = 8;
// Pane size, in pixels of ONE of the four. The window is 2x2 of these plus
// furniture, so 640 is a 1320x1500 window -- past what a laptop lid shows,
// which is why the default is 480 and not the biggest on the list.
// THE DEMO'S OWN WORLD LIST, and gallery/hall lead it. They are built on the
// 2 m lattice the coarsest map rung uses, so the first-person view subdivides
// as you approach a wall instead of the wall appearing to move -- which is
// what the six training worlds do through that ladder, correctly and
// unwatchably. The training worlds stay on the list because the demo should be
// able to show what the policy was actually measured in; they are just not the
// default. They are deliberately NOT added to WORLD_NAME: that list is what
// bench, watch, evaluate and report sample, and adding a world nothing has
// trained on would quietly change every one of those tables.
// "tour" first, as the default: gallery and hall in turn, a new layout each
// time, until the demo is closed (kestrel_demo.hpp).
const char* DEMO_WORLD[] = {"tour", "gallery", "hall", "forest", "maze", "city",
                            "road", "culdesac", "corridor", "town", "woodland"};
const int NDEMO_WORLD = int(sizeof DEMO_WORLD / sizeof *DEMO_WORLD);

// THE TEN, in the order bench runs them and named exactly as --policies takes
// them, so the row, the command and the binary cannot disagree about what a
// planner is called.
const char* POLICY_NAME[] = {"random", "freeM", "goal", "score",
                             "freeG", "novelG", "cover", "frontRaw", "circler", "ego",
                             "freeMF", "egoF", "egoM", "freeMC"};
const int NPOLICY = int(sizeof POLICY_NAME / sizeof *POLICY_NAME);

// CORE FRACTION, AT THE REGIME BOUNDARIES rather than at round decimals.
// sphereClear walks INTEGER cell offsets, so the distances it can test are
// quantised: the core condition fires when d2 <= (robotR*coreFrac)^2 and d2 is
// k*cell^2, so the parameter only changes behaviour as it crosses
// sqrt(k)*cell/robotR. At 0.25 m cells and a 0.6 m body that is 0.417, 0.589,
// 0.722, 0.833, 0.932. Anything below 0.417 tests the centre cell alone and is
// a no-op in practice -- 0.30 is on the list to SHOW that, not because it is a
// setting anyone should pick.
const float CORE_FRAC[] = {0.f, 0.30f, 0.45f, 0.62f, 0.80f, 1.00f};
const int NCORE_FRAC = int(sizeof CORE_FRAC / sizeof *CORE_FRAC);

const int DEMO_PANE[] = {360, 480, 560, 640};
const int NDEMO_PANE = int(sizeof DEMO_PANE / sizeof *DEMO_PANE);

int nWorldsOn(const bool* w) {
    int n = 0;
    for (int i = 0; i < NWORLDS; ++i) n += w[i] ? 1 : 0;
    return n;
}

void worldRow(cv::Mat& im, std::vector<Btn>& bs, int x, int y, int idBase,
              const bool* w) {
    section(im, "worlds", x, y - 12);
    // EACH BUTTON AS WIDE AS ITS LABEL: eight equal buttons would leave
    // "Cul-de-sac" and "Woodland" cut short while "Maze" swims.
    int bx = x;
    for (int i = 0; i < NWORLDS; ++i) {
        int base = 0;
        const int tw = cv::getTextSize(WORLD_LABEL[i], cv::FONT_HERSHEY_SIMPLEX, 0.52, 1, &base).width;
        const int bw = std::max(62, tw + 24);
        bs.push_back({cv::Rect(bx, y, bw, 36), WORLD_LABEL[i], idBase + i, w[i]});
        bx += bw + 6;
    }
}

void emitWorlds(std::vector<std::string>& a, const bool* w) {
    a.push_back("--worlds");
    for (int i = 0; i < NWORLDS; ++i) if (w[i]) a.push_back(WORLD_NAME[i]);
}

// THE STRIP IS THE CONTRACT, SO IT MUST NOT LIE.
//
// It was one line through fit(), which chops CHARACTERS. At default settings
// that truncated four of the six panels, and the train panel's strip ended
// "--max-steps 30..." -- which is not a shortened command but a DIFFERENT and
// still-parseable one: typed in, it runs 30-step episodes instead of 3000 and
// silently drops --explore and --target-kl, the two flags the panel's whole
// second stepper row exists to expose. A caption that says "you can type it
// instead" above a command that means something else is worse than no caption.
//
// So wrap at ARGUMENT boundaries, never inside a token, and when even two lines
// will not hold it drop whole arguments and say how many. A reader then sees
// either the real command or an honest "(+N more)", and never a wrong one.
const int STRIP_LINES = 4;   // 4: the revisit with every option set needed it (gui --check)
std::vector<std::string> wrapCmd(const std::vector<std::string>& tok, int maxPx,
                                 double sc, int maxLines, int* dropped) {
    std::vector<std::string> lines;
    *dropped = 0;
    int base = 0;
    auto wide = [&](const std::string& t) {
        return cv::getTextSize(t, cv::FONT_HERSHEY_SIMPLEX, sc, 1, &base).width;
    };
    size_t i = 0;
    while (i < tok.size() && int(lines.size()) < maxLines) {
        std::string line = tok[i];
        // A single token longer than the whole strip still has to go somewhere;
        // it goes alone on its line rather than being silently halved.
        ++i;
        while (i < tok.size() && wide(line + " " + tok[i]) <= maxPx) {
            line += " " + tok[i];
            ++i;
        }
        lines.push_back(line);
    }
    if (i < tok.size()) {
        *dropped = int(tok.size() - i);
        const std::string tail = "(+" + std::to_string(*dropped) + " more)";
        if (!lines.empty()) {
            // Make room by giving back whole tokens, never characters.
            while (!lines.back().empty() &&
                   wide(lines.back() + " " + tail) > maxPx) {
                const size_t sp = lines.back().rfind(' ');
                if (sp == std::string::npos) break;
                lines.back().erase(sp);
                ++*dropped;
            }
            lines.back() += " " + tail;
        }
    }
    return lines;
}

std::string trimNum(float v) {
    char b[32]; std::snprintf(b, sizeof b, "%g", v);
    return std::string(b);
}

// CAMERA TILT for `sim`. Index 0 passes nothing: the sim's own default
// (-20 deg down, so the floor is inside the map's reach -- voxel_live.cpp says
// why). The rest pass --pitch explicitly, level included.
const int   NSIM_TILT = 5;
const char* SIM_TILT_ARG[NSIM_TILT]   = {nullptr, "0", "-10", "-20", "-30"};
const char* SIM_TILT_LABEL[NSIM_TILT] = {"camera tilt: default (-20)", "camera tilt: level",
                                         "camera tilt: -10 deg", "camera tilt: -20 deg",
                                         "camera tilt: -30 deg"};

// WHERE THE CAMERA IS: the three pose sources (navcore VisualPose).
const char* POSE_ARG[3]   = {"fixed", "vio", "slam"};
const char* POSE_LABEL[3] = {"Fixed", "VIO", "ORB-SLAM3"};
const char* POSE_HINT[3]  = {
    "the map is built where the camera stands; move it and the map smears",
    "DepthVio on the IR image + depth: this build, no other process",
    "ORB-SLAM3 on the stereo IR pair: start kestrel-orbslam first"};

struct Cfg {
    int mode = TRACK;

    // track
    int   input = -1;             // index into inputs, -1 = none chosen
    int   boxSize = 64;
    bool  designate = true;       // click the target on the first frame
    int   frameLimit = 0;         // 0 = all
    bool  csv = true;

    // bench
    // One array per panel, indexed like WORLD_NAME. See worldRow().
    bool  bw[NWORLDS] = {true, true, true, true, true, true};
    // 600 STEPS COULD NOT REACH THE GOAL IN FIVE OF THE SIX WORLDS, and this is
    // the panel whose whole job is measurement. journey_fit() puts the journeys
    // at 573 (maze), 1184 (corridor), 1722 (culdesac), 1944 (forest), 2000
    // (road) and 2042 (city) steps, so at 600 only the maze could finish and
    // every other row was scored on a task with an unreachable goal. Same class
    // of bug as the 1500-step training cap and the 368 m city goal, in the two
    // commands the policy is actually judged by.
    int   seed0 = 101, seed1 = 104, steps = 3000;
    bool  benchStereo = false;
    bool  benchOracle = false;    // --oracle: truth map within 8 m (a ceiling)
    bool  benchEgoKnown = false;  // --ego-known-only: ego treats unknown as an obstacle
    bool  benchBrake = false;     // --brake-mask: must be able to stop inside what was seen
    int   benchBackup = 0;        // the stopping path: BACKUP_LABEL
    // Which planners bench runs, and how much of the body's volume the veto
    // insists is CONFIRMED free. Both default to what bench has always done.
    bool  bp[14] = {true, true, true, true, true, true, true, true, true, true, true, true, true, true};
    int   coreIdx = 0;

    // sim
    int   simSource = 0;          // 0 raycaster, 1 live, 2 replay
    bool  simNear = false;        // --nearcell 0.10: the render-only near layer
    int   simTilt = 0;            // index into SIM_TILT; 0 = the sim's default
    // WHERE THE CAMERA IS (--pose): 0 fixed, 1 vio, 2 slam -- navcore's
    // VisualPose, the aircraft's own. Same meaning in the demo's live pane.
    int   simPose = 0;
    int   replay = -1;

    // train
    int   workers = 8, stepsIdx = 8, epLen = 3000, saveIdx = 2;
    // Defaults matching train.py: explore 0.02, anneal auto, target-kl 0.02,
    // clearance scaled with world size.
    int   exploreIdx = 3, annealIdx = 0, klIdx = 2;
    int   valueHIdx = 3, creditHIdx = 3;     // 1000 steps / 200 steps
    int   trainSeed = 0;                     // 0 = unseeded, as train.py
    bool  rawClear = false;
    // OFF by default, matching train.py: normalising the return was measured
    // and did not help -- see --norm-reward in train.py for the numbers.
    // THE DEFINING SETTING ON THIS PANEL, as a three-way cycle rather than a
    // toggle. 0 safe travel, 1 the same with the coverage reward tripled,
    // 2 the same charged for flying through unseen space, 3 reach a goal.
    // The two travel variants live here rather than in steppers of their own
    // because they are not independent knobs -- each trades one term of the
    // travel objective against another, and both are meaningless under the
    // goal one. There is also no free stepper slot: both rows are five wide
    // and the button grid is four by two.
    int   objMode = 0;
    bool  normReward = false;
    bool  clipVf = true;          // 0.2, and only applied with normReward
    bool  trainStereo = true;
    bool  cuda = false;
    bool  resume = false;
    bool  noVeto = false, varyGoal = false;

    // watch
    int   panes = 4, paneIdx = 1, layout = 0;   // layout 0 both, 1 fpv, 2 top
    bool  wDet = false;
    bool  ww[NWORLDS] = {true, true, true, true, true, true};

    // evaluate
    bool  ew[NWORLDS] = {true, true, true, true, true, true};
    bool  eRandom = false, eStereo = false;
    bool  eBaselines = true, eReward = false, eProgress = false, eNoVeto = false;
    bool  eVary = false;
    int   eSeed0 = 101, eSeed1 = 108, eSteps = 3000;   // see Cfg::steps

    // report
    bool  rw[NWORLDS] = {true, true, true, true, true, true};
    int   rSeed0 = 101, rSeed1 = 104, rSteps = 3000, rRepeats = 3;
    // demo: the showcase. Four panes, and the only choices that change what
    // it SHOWS rather than how fast it runs.
    int   dSource = 0;          // 0 sim, 1 live RealSense, 2 replay
    int   dWorld = 0;           // index into WORLD_NAME
    int   dPane = 1;            // index into DEMO_PANE
    // STORED AS THE FLAG, not as the feature. Green means the flag is on the
    // command line everywhere in this window, so a toggle whose ON state emits
    // NOTHING is the --raw-clear inversion again. Naming the field after the
    // argument makes the button, the flag and the green light one fact.
    // The people pane: 0 YOLOX-nano (built in), 1 HOG, 2 off.
    int   dPeople = 0;
    bool  dNoMirror = false, dNoEmitter = false;
    // 0 auto, 1 --cuda, 2 --no-cuda. Three states rather than a toggle because
    // "take the GPU if it is there" and "I am relying on the GPU" are different
    // intentions, and only the second should refuse to start without one.
    int   dCuda = 0;
    int   dPose = 0;            // 0 fixed, 1 vio, 2 slam (--pose)
    // -1 means "no model": fly the classical fallback, captioned as one.
    int   dModel = -1;
    bool  rDet = false, rProgress = false, rBaselines = false, rRandom = false;
    bool  rNoHome = false;
    bool  rStereo = false, rNoVeto = false, rVary = false;
    // mission: what to do with a behaviour script, and which one.
    int   mAction = 0;          // 0 check, 1 compile, 2 fly it in the sim, 3 the editor, 4 the 3D playground
    int   mFile = 0;            // index into g_missions
    int   mWorld = 0;           // 0 gallery, 1 hall (sim)
    bool  mLowres = false;      // --lowres: 424x240, about twice as fast
    bool  mShot = true;         // --shot mission: the map from above, with its places
    // scenarios: randomised encounters as FPV video (kestrel_scenarios.cpp)
    int   mRuns = 6, mSeed = 1, mTarget = 0;   // mTarget: index into SCEN_TARGET
    bool  mVideo = true, mShow = false;
    int   mAlt = 0, mDist = 0, mWind = 0, mDrop = 0, mLat = 0;   // indices into the presets
    // sitl: ArduPilot SITL as the airframe (kestrel_sitl.cpp). Indices into
    // the SITL_* presets; sScript -1 is AUTONOMY, else an index into g_missions.
    int   sConn = 0, sWorld = 0, sSeed = 101, sSecs = 1, sAlt = 0, sSpeed = 0;
    int   sScript = -1;
    bool  sLowres = false, sKeep = false, sCsv = true, sShot = true;
    // The FC's position: 0 SITL's GPS, 1 --vio (DepthVio), 2 --slam (ORB-SLAM3
    // stereo), 3 --slam-inertial (ORB-SLAM3 on ArduPilot's IMU too).
    int   sEst = 0;
    bool  sRealtime = false;      // --realtime: no soft lockstep
    bool  sOa = false;            // --oa: ArduPilot's path planner flies the legs
    bool  sPrxHold = false;       // --prx-hold: the ring is "no reading" on the ground
    int   sFault = 0, sFaultLimit = 1;   // --fault (SITL_FAULT), --fault-limit (SITL_FLIMIT)
    int   sFaultWhen = 0;                // --fault-when: 0 the fault's own, 1 moving, 2 still
    int   sDock = 0;                     // 0 none, 1 --dock, 2 + --tour, 3 + --intruder
    int   sVideo = 0;                    // --video sitl.mp4: 1 the film look, 2 both (--look), 3 the blocks
    bool  sGcsMap = false;               // --gcs-map sitl_map: the flight's map, for the GCS tab
    // --ardupilot auto: kestrel starts ArduPilot SITL itself (the one in
    // ardupilot\ beside it), else connects to one already running.
    // sHome: -1 SITL's own home, else --home-map g_mapDirs[sHome].
    bool  sAp = true;
    int   sHome = -1;
    int   sGps = 0;                      // --gps-error: SITL_GPS (0: the command's own)
    // SORTIES ARDUPILOT FLIES (kestrel_sortie.hpp): 0 none, 1 --gcs-mission
    // default --photos photos (the mission from the ground station, photos of
    // cars), 2 --revisit (GNSS-denied, find the learned spot by camera), 3 the
    // mission with --photos off.
    int   sSortie = 0;
    bool  sNoSearch = false;             // --home-search off (the station's mission without GPS; on is the default)
    int   sTrip = 0;                     // --trip: SITL_TRIP (0: the command's own)
    bool  sVioFused = false;             // --vio-depth fused (the revisit: plane is the default)
    bool  sVioOwnHdg = false;            // --vio-heading vio (the revisit: compass is the default)
    bool  sVioNoScale = false;           // --vio-scale off (the revisit: measured against the IMU is the default)
    bool  sTourReal = false;             // --sensors real for a tour on the belly VIO (ideal is its default)
    // A tour with no GPS: it takes the sorties' wind and sensors.
    bool  tourVio() const { return !sSortie && sDock >= 2 && sEst == 4; }
    bool  sIdeal = false;                // --sensors ideal (the sorties: no camera/sensor realism)
    bool  sPiProg = false;               // --companion auto (a station trip with --belly-vio)
    bool  sLean = false;                 // --lean-speed on (the same)
    bool  sNoAhead = false;              // --look-ahead off (the same)
    int   sTFault = 0, sBatt = 0;        // --fault (SITL_TFAULT), --battery (SITL_BATT): a station trip's
    bool  trip() const { return (sSortie == 1 || sSortie == 3) && sEst == 4; }   // the station's mission, no GPS
    int   sWind = 0;                     // --wind: SITL_WIND (the sorties)
    // geoloc: GNSS-denied flight home on the ground's appearance. Indices into
    // the GEO_* presets; index 0 is kestrel's own default and emits nothing.
    // vio: export a EuRoC dataset (vAction 0) or score trajectories (1).
    // vWorld 0 region (seed vSeed), 1 place (g_mapDirs[vPlace]); vSet: the
    // dataset scored, g_vioSets.
    int   vAction = 0, vWorld = 0, vPlace = -1, vSeed = 1, vAlt = 0, vSpeed = 0, vWind = 0, vFrames = 0;
    bool  vReal = false, vStereo = false, vBase = true, vPlot = true, vSnow = false;
    int   vSet = -1, vAlign = 0;
    int   mPlace = -1;                  // mission sim's place folder
    int   gOsmOnly = -1;                // fetch: -1 a whole new folder, else OSM only into g_mapDirs[i]
    int   loSeed = 1, loSeeds = 0, loMemory = 0, loTeach = 1, loSeason = 0, loSatSeason = 0;
    int   loYears = 1, loSun = 0, loAlt = 1;
    bool  loCsv = true, loShot = true, loQuiet = false;
    int   loTeachSeason = 0;            // 0: as the test flight; else GEO_SEASON[k - 1]
    int   loSize = 0, loOut = 0, loEvery = 0;
    int   loMap = -1;                   // -1 the procedural landscape, else g_mapDirs
    int   loMapLayer = 0, loCamLayer = 0;   // GEO_MAPLAYER, GEO_CAMLAYER
    // dock: drone in a box on SITL. Indices into the DOCK_* presets (0 = the
    // command's own default, which emits nothing).
    int   dConn = 0, dSeed = 1, dOut = 0, dAlt = 0, dApproach = 0, dGps = 0, dWind = 0;
    int   dSun = 0, dBoxYaw = 0, dRadius = 0, dFps = 0, dTimeout = 0;
    bool  dCamera = true, dCsv = true, dShot = true;
    // gcs: a MAVLink ground station (kestrel_gcs.cpp). Indices into the GCS_*
    // presets. gSrc: 0 the live link, 1 replay g_tlogs[gFile], 2 fetch a map.
    int   gSrc = 0, gFile = 0;
    int   gConn = 0, gBaud = 0, gSysid = 0, gSpeed = 0, gHeadless = 0;
    bool  gTlog = true;
    int   gShot = 0;                     // 0 none, 1 --shot gcs.png, 2 --video gcs.mp4, 3 both
    int   gMapMode = 0, gMapDir = -1, gDrift = 1;   // gMapDir: -1 none, else g_mapDirs
    bool  gCommands = false;                        // --allow-commands
    int   gScript = 0;                              // GCS_SCRIPT: 0 none
    // parameters: --params-save params.parm, --params-load g_parms[gPLoad]
    // (-1 none), --check-gnss-denied.
    bool  gPSave = false, gCheck = false;
    int   gPLoad = -1;
    // fetch: gAt 0 is SITL's home (CMAC), k > 0 the home in g_tlogs[k-1];
    // gOrtho / gDsm -1 none, else g_tifs.
    int   gAt = 0, gRadius = 1, gHires = 0, gHiresZoom = 1, gChanges = 0, gOrtho = -1, gDsm = -1;
    // OBJECTS FROM THE SATELLITE VIEW: the window's layer and detector, and
    // the "map objects" source -- a headless scan of a folder, or a
    // synthetic map folder to try it on.
    bool  gObjects = false, gDetShot = true;
    // THE GCS IS A TAB: with a live link or a replay (and a window), the
    // panel IS the running station; SETUP shows these settings, CONNECT
    // applies them.
    bool  gSetup = false;
    int   gDetector = 0;                            // 0 classic, else g_aerial[gDetector - 1]
    int   gObjAct = 0, gSynthWorld = 0, gSynthSeed = 0;   // gObjAct: detect, synth, score, tune
    // --score-map / --tune-map: --squares GCS_SQUARES[i], --tolerance GCS_TOL[i]
    // (index 0 is the default and emits nothing), --defaults.
    int   gSquares = 0, gTol = 0;
    bool  gScoreDefaults = false;
};

const char* MISSION_ACTION[] = {"check", "compile", "sim", "editor", "playground", "scenarios"};
const char* MISSION_ACTION_LABEL[] = {"Check", "Compile", "Fly in sim", "Editor",
                                      "Playground", "Scenarios"};
const int NMISSION_ACTION = 6;
const char* SCEN_TARGET[] = {"random", "door", "person", "crate", "lightpole"};
// The encounter's knobs, as presets the window cycles through (index 0 is
// kestrel's own default and emits nothing).
const char* SCEN_ALT[][2]  = {{"3", "25"}, {"3", "8"}, {"10", "25"}, {"20", "30"}};
const char* SCEN_DIST[][2] = {{"70", "110"}, {"40", "70"}, {"100", "130"}};
const char* SCEN_WIND[]    = {"0", "1", "2", "3"};
const char* SCEN_DROP[]    = {"0", "0.1", "0.3"};
const char* SCEN_LAT[]     = {"0", "2", "4"};
// Actions that open a page in the browser and take no mission file.
bool missionOpensPage(int a) { return a == 3 || a == 4; }
// "region": a kilometre of country (genRegion), built in about a minute and a half.
// "place": a world built from a map folder (place_world.hpp) -- the folder is
// picked beside it, and the line says --place DIR, not --world place.
const char* MISSION_WORLD[] = {"gallery", "hall", "town", "woodland", "region", "place"};
const int NMISSION_WORLD = int(sizeof MISSION_WORLD / sizeof *MISSION_WORLD);
// `kestrel sitl` presets. SERIAL0 of a plain arducopter is tcp:5760; MAVProxy
// and Mission Planner's simulator hand out udp:14550 / tcp:5762 instead.
const char* SITL_CONN[] = {"tcp:127.0.0.1:5760", "tcp:127.0.0.1:5762", "udp:14550"};
const int NSITL_CONN = 3;
const char* SITL_SECS[] = {"60", "120", "300", "600"};
const char* SITL_ALT[] = {"1.5", "2", "3"};
const char* SITL_SPEED[] = {"1", "2", "4"};
// --fault: what to break mid-flight (kestrel_sitl.cpp FAULTS), and how long
// the aircraft has to be safe.
const char* SITL_FAULT[] = {"", "camera-stop", "depth-freeze", "gps-lost", "vio-lost", "companion-crash",
                            "link-stall", "gust", "gps-log-lost"};
constexpr int NSITL_FAULT = 9;
// A station trip's own: for 20 s, or for good; and a pack that runs out.
const char* SITL_TFAULT[] = {"", "belly-stop@60:20", "belly-stop@60", "companion-crash@60"};
const char* SITL_TFAULT_NAME[] = {"nothing breaks", "camera dead 20 s", "camera dead for good", "the Pi dies"};
const char* SITL_BATT[] = {"", "3300", "1200", "800"};
const char* SITL_FLIMIT[] = {"5", "10", "15"};
const char* SITL_FWHEN[] = {"", "moving", "still"};
const char* SITL_GPS[] = {"", "0", "1", "2.5"};
const char* SITL_WIND[] = {"0", "5", "8"};
const char* SITL_SORTIE[] = {"no sortie", "GCS mission + photos", "revisit: find the spot", "GCS mission, no photos"};
const char* SITL_TRIP[] = {"", "0,-60;-40,-60;-40,0", "0,-160;-100,-160;-100,0"};
const char* SITL_TRIP_NAME[] = {"trip: 320 m", "trip: 200 m", "trip: 520 m"};
// `kestrel geoloc` presets (kestrel_geoloc.cpp). The first of each is its default.
const char* GEO_SEEDS[] = {"1", "4"};
const char* GEO_MEMORY[] = {"both", "sat", "flight"};
const char* GEO_MEMORY_LABEL[] = {"satellite + learned", "satellite only", "learned only"};   // drawn bare: "memory:" did not fit
const char* GEO_TEACH[] = {"0", "1", "3"};
const char* GEO_SEASON[] = {"summer", "autumn", "winter", "snow", "spring"};
constexpr int NGEO_SEASON = 5;
const char* GEO_YEARS[] = {"0", "1", "3"};
const char* GEO_SUN[] = {"35,230", "60,180", "15,250"};
const char* GEO_SUN_LABEL[] = {"afternoon sun", "noon sun", "low evening sun"};
const char* GEO_ALT[] = {"40", "60", "90", "120"};
const char* GEO_SIZE[] = {"1500", "1000", "2500"};
const char* GEO_OUT[] = {"700", "400", "1000"};
const char* GEO_EVERY[] = {"2", "1", "4"};
const char* GEO_MAPLAYER[] = {"", "2"};               // sharpest (default) / second sharpest
const char* GEO_CAMLAYER[] = {"", "same"};            // another layer (default) / the memory's own
// `kestrel dock` presets (kestrel_dock.cpp); the first of each is its default.
const char* DOCK_OUT[] = {"120", "60", "300"};
const char* DOCK_ALT[] = {"20", "10", "40"};
const char* DOCK_APPROACH[] = {"8", "5", "12"};
const char* DOCK_GPS[] = {"2.5", "0", "5"};
const char* DOCK_WIND[] = {"3", "0", "8"};
const char* DOCK_SUN[] = {"", "70,180", "15,260"};
const char* DOCK_SUN_LABEL[] = {"sun from the seed", "sun high (noon)", "sun low (evening)"};
const char* DOCK_BOXYAW[] = {"", "0", "45"};
const char* DOCK_RADIUS[] = {"0.33", "0.25", "0.45"};
const char* DOCK_RADIUS_LABEL[] = {"7-inch quad", "5-inch quad", "10-inch quad"};
const char* DOCK_FPS[] = {"20", "10", "30"};
const char* DOCK_TIMEOUT[] = {"300", "600"};
// `kestrel gcs` presets. tcp:5762 is SITL's SERIAL1, so `kestrel sitl` keeps
// 5760 and both can run at once; udp:14550 is MAVProxy's and Mission
// Planner's out port; the last two are a SiK radio on Linux and on Windows.
// 5763 is SERIAL2: with Mission Planner's simulator on 5760 and kestrel sitl
// on 5762, the station takes the next one.
const char* GCS_CONN[] = {"tcp:127.0.0.1:5762", "tcp:127.0.0.1:5763", "tcp:127.0.0.1:5760", "udp:14550",
                          "/dev/ttyUSB0", "COM3"};
const int NGCS_CONN = 6;
const char* GCS_BAUD[] = {"57600", "115200", "921600"};
const char* GCS_SYSID[] = {"255", "254", "250"};
const char* GCS_SPEED[] = {"1", "4", "10", "0"};
const char* GCS_HEADLESS[] = {"", "30", "60"};
const char* GCS_MAPMODE[] = {"local", "gps", "3d", "params"};
const char* GCS_DRIFT[] = {"1", "3", "5"};               // index 1 is the default
const char* GCS_RADIUS[] = {"1", "2", "5"};              // km; index 1 is the default
const char* GCS_HIRES[] = {"esri", "none"};
const char* GCS_HIRESZ[] = {"16", "17", "18"};           // index 1 is the default
const char* GCS_CHANGES[] = {"auto", "off", "sentinel:365"};
const char* GCS_SQUARES[] = {"120", "60", "240"};
const char* GCS_TOL[] = {"3", "2", "5"};
const char* GCS_OBJACT_LABEL[] = {"detect objects in a folder", "make a synthetic map", "score against the map",
                                  "tune to this folder"};
// --do presets. Short on purpose: the strip must show the whole command, and
// the station window stays open after a script, for whatever comes next.
const char* GCS_SCRIPT[] = {"", "wait-link; wait position; arm; sleep 3; disarm",
                            "wait-link; wait position; mode GUIDED; arm; takeoff 5; wait alt>4; mode LAND"};
const char* GCS_SCRIPT_LABEL[] = {"no script", "script: arm check", "script: hop to 5 m"};
const char* GCS_CHANGES_LABEL[] = {"changes vs older picture", "no change outlines", "changes vs a year ago"};
// SITL's default home, so a map fetched from the window lines up with SITL.
const char* CMAC_LAT = "-35.3632621";
const char* CMAC_LON = "149.1652374";
std::string fetchDir(int at) {
    if (at <= 0 || at > int(g_tlogs.size())) return "map_cmac";
    return "map_" + fs::path(g_tlogs[size_t(at - 1)]).stem().string().substr(0, 16);
}

// Where `vio export` writes: named for its world, so two exports do not collide.
std::string vioOut(const Cfg& c) {
    if (c.vWorld == 1 && c.vPlace >= 0 && c.vPlace < int(g_mapDirs.size()))
        return "vio_" + fs::path(g_mapDirs[size_t(c.vPlace)]).filename().string().substr(0, 24);
    return "vio_region_" + std::to_string(c.vSeed);
}
// The world as arguments: --place DIR for a place (its folder beside it), else --world NAME.
void emitWorld(std::vector<std::string>& a, int world, int place) {
    if (std::string(MISSION_WORLD[world]) == "place") {
        a.push_back("--place");
        a.push_back(place >= 0 && place < int(g_mapDirs.size()) ? g_mapDirs[size_t(place)] : std::string("?"));
    } else {
        a.push_back("--world"); a.push_back(MISSION_WORLD[world]);
    }
}

const int PANE_PX[] = {240, 320, 420, 520};
const int NPANE_PX = int(sizeof PANE_PX / sizeof *PANE_PX);
// Matches watch.py --layout. "all" first because it is the default and
// the only one that shows depth, which is what an open world needs: the
// fpv there is mostly fog and correctly so.
const char* LAYOUT_NAME[5] = {"all", "both", "fpv", "top", "depth"};
const int NLAYOUT = 5;

std::string humanSteps(int n) {
    if (n == 0) return "forever";
    if (n >= 1000000) return std::to_string(n / 1000000) + " M";
    return std::to_string(n / 1000) + " k";
}

// The single source of truth for what RUN does. The strip along the bottom
// prints exactly this, so what you see is what executes.
std::vector<std::string> buildArgs(const Cfg& c,
                                   const std::vector<TrackInput>& inputs,
                                   const std::vector<std::string>& recs) {
    std::vector<std::string> a;
    switch (c.mode) {
        case TRACK:
            if (c.frameLimit) { a.push_back("--frames"); a.push_back(std::to_string(c.frameLimit)); }
            if (c.csv) { a.push_back("--csv"); a.push_back("track.csv"); }
            if (c.input >= 0 && c.input < int(inputs.size()))
                for (const std::string& f : inputs[c.input].args) a.push_back(f);
            break;
        case BENCH:
            emitWorlds(a, c.bw);
            a.push_back("--seeds"); a.push_back(std::to_string(c.seed0));
            a.push_back(std::to_string(c.seed1));
            a.push_back("--steps"); a.push_back(std::to_string(c.steps));
            if (c.benchStereo) a.push_back("--stereo");
            if (c.benchOracle) a.push_back("--oracle");
            if (c.benchEgoKnown) a.push_back("--ego-known-only");
            if (c.benchBrake) a.push_back("--brake-mask");
            // THE STOPPING PATH (EnvConfig::backupCore), as measured in
            // nav-sim/docs/backup_bench.md: a disc everywhere, in clutter only,
            // a ball, or near occupied cells only.
            if (c.benchBackup) { a.push_back("--backup"); a.push_back("0.5"); }
            if (c.benchBackup == 2) { a.push_back("--backup-clutter"); a.push_back("0.15"); }
            if (c.benchBackup == 3) a.push_back("--backup-ball");
            if (c.benchBackup == 4) { a.push_back("--backup-near"); a.push_back("1.5"); }
            // Only when it is a SUBSET. Emitting all ten would be the same run
            // with a longer command line, and the strip is meant to be typed.
            {
                int on = 0;
                for (int i = 0; i < NPOLICY; ++i) on += c.bp[i] ? 1 : 0;
                if (on && on < NPOLICY) {
                    a.push_back("--policies");
                    for (int i = 0; i < NPOLICY; ++i)
                        if (c.bp[i]) a.push_back(POLICY_NAME[i]);
                }
            }
            if (CORE_FRAC[c.coreIdx] > 0.f) {
                a.push_back("--corefrac");
                a.push_back(trimNum(CORE_FRAC[c.coreIdx]));
            }
            break;
        case SIM:
            if (c.simSource == 0) a.push_back("--sim");
            else if (c.simSource == 1) a.push_back("--live");
            else if (c.replay >= 0 && c.replay < int(recs.size())) {
                a.push_back("--replay"); a.push_back(recs[c.replay]);
            }
            if (c.simNear) { a.push_back("--nearcell"); a.push_back("0.10"); }
            if (c.simTilt > 0 && c.simTilt < NSIM_TILT) {
                a.push_back("--pitch"); a.push_back(SIM_TILT_ARG[c.simTilt]);
            }
            if (c.simPose > 0) { a.push_back("--pose"); a.push_back(POSE_ARG[c.simPose]); }
            break;
        case DEMO:
            if (c.dSource == 1) a.push_back("--live");
            else if (c.dSource == 2) {
                a.push_back("--replay");
                a.push_back(c.replay >= 0 && c.replay < int(recs.size())
                                ? recs[c.replay] : std::string("(no recording)"));
            } else a.push_back("--sim");
            a.push_back("--world"); a.push_back(DEMO_WORLD[c.dWorld]);
            a.push_back("--pane");  a.push_back(std::to_string(DEMO_PANE[c.dPane]));
            // PEOPLE: YOLOX on the D435i's RGB (default, nothing emitted), on
            // its IR, on a webcam; HOG; or off.
            if (c.dPeople == 1) a.push_back("--infrared");
            else if (c.dPeople == 2) { a.push_back("--webcam"); a.push_back("0"); }
            else if (c.dPeople == 3) { a.push_back("--detector"); a.push_back("hog"); }
            else if (c.dPeople == 4) a.push_back("--no-people");
            if (c.dNoMirror)  a.push_back("--no-mirror");
            if (c.dNoEmitter) a.push_back("--no-emitter");
            if (c.dPose > 0) { a.push_back("--pose"); a.push_back(POSE_ARG[c.dPose]); }
            if (c.dModel >= 0 && c.dModel < int(g_models.size())) {
                a.push_back("--model"); a.push_back(g_models[c.dModel]);
            }
            if (c.dCuda == 1) a.push_back("--cuda");
            else if (c.dCuda == 2) a.push_back("--no-cuda");
            break;
        case EVAL:
            // No --model: evaluate.py takes the newest checkpoint itself when
            // one is not named, which is what you want right after training.
            if (c.eRandom) a.push_back("--random");
            emitWorlds(a, c.ew);
            a.push_back("--seeds");
            for (int sd = c.eSeed0; sd <= c.eSeed1; ++sd) a.push_back(std::to_string(sd));
            a.push_back("--max-steps"); a.push_back(std::to_string(c.eSteps));
            if (c.eStereo) a.push_back("--stereo");
            if (c.eBaselines) a.push_back("--baselines");
            if (c.eReward) a.push_back("--reward");
            if (c.eProgress) a.push_back("--progress");
            if (c.eNoVeto) a.push_back("--no-veto");
            if (c.eVary) a.push_back("--vary-goal");
            break;
        case REPORT:
            emitWorlds(a, c.rw);
            a.push_back("--seeds");
            for (int sd = c.rSeed0; sd <= c.rSeed1; ++sd)
                a.push_back(std::to_string(sd));
            a.push_back("--max-steps"); a.push_back(std::to_string(c.rSteps));
            a.push_back("--repeats");   a.push_back(std::to_string(c.rRepeats));
            if (c.rDet) a.push_back("--deterministic");
            if (c.rProgress) a.push_back("--progress");
            if (c.rBaselines) a.push_back("--baselines");
            if (c.rNoHome)    a.push_back("--no-homeward");
            if (c.rRandom) a.push_back("--random");
            if (c.rStereo) a.push_back("--stereo");
            if (c.rNoVeto) a.push_back("--no-veto");
            if (c.rVary) a.push_back("--vary-goal");
            break;
        case MISSION:
            a.push_back(MISSION_ACTION[c.mAction]);
            if (missionOpensPage(c.mAction)) break;       // the pages take no file
            a.push_back(c.mFile >= 0 && c.mFile < int(g_missions.size())
                            ? g_missions[size_t(c.mFile)] : std::string("(no mission)"));
            if (c.mAction == 5) {
                a.push_back("--runs"); a.push_back(std::to_string(c.mRuns));
                a.push_back("--seed"); a.push_back(std::to_string(c.mSeed));
                if (c.mTarget > 0) { a.push_back("--target"); a.push_back(SCEN_TARGET[c.mTarget]); }
                if (!c.mVideo) a.push_back("--no-video");
                if (c.mShow) a.push_back("--show");
                if (c.mAlt)  { a.push_back("--alt"); a.push_back(SCEN_ALT[c.mAlt][0]); a.push_back(SCEN_ALT[c.mAlt][1]); }
                if (c.mDist) { a.push_back("--dist"); a.push_back(SCEN_DIST[c.mDist][0]); a.push_back(SCEN_DIST[c.mDist][1]); }
                if (c.mWind) { a.push_back("--wind"); a.push_back(SCEN_WIND[c.mWind]); }
                if (c.mDrop) { a.push_back("--dropout"); a.push_back(SCEN_DROP[c.mDrop]); }
                if (c.mLat)  { a.push_back("--latency"); a.push_back(SCEN_LAT[c.mLat]); }
            }
            if (c.mAction == 2) {
                emitWorld(a, c.mWorld, c.mPlace);
                if (c.mLowres) a.push_back("--lowres");
                if (c.mShot) { a.push_back("--shot"); a.push_back("mission"); }
            }
            break;
        case SITL:
            a.push_back("--connect"); a.push_back(SITL_CONN[c.sConn]);
            emitWorld(a, c.sWorld, c.sHome);
            a.push_back("--seed");    a.push_back(std::to_string(c.sSeed));
            a.push_back("--seconds"); a.push_back(SITL_SECS[c.sSecs]);
            a.push_back("--alt");     a.push_back(SITL_ALT[c.sAlt]);
            if (c.sSpeed) { a.push_back("--speedup"); a.push_back(SITL_SPEED[c.sSpeed]); }
            if (c.sScript >= 0 && c.sScript < int(g_missions.size())) {
                a.push_back("--script"); a.push_back(g_missions[size_t(c.sScript)]);
            }
            if (c.sLowres) a.push_back("--lowres");
            if (c.sEst == 1) a.push_back("--vio");
            if (c.sEst == 2) a.push_back("--slam");
            if (c.sEst == 3) a.push_back("--slam-inertial");
            if (c.sEst == 4) a.push_back("--belly-vio");      // implies --dock
            if (c.sRealtime) a.push_back("--realtime");
            if (c.sOa) a.push_back("--oa");
            if (c.sPrxHold) a.push_back("--prx-hold");
            if (c.sFault) { a.push_back("--fault"); a.push_back(SITL_FAULT[c.sFault]); }
            if (c.sFault && c.sFaultLimit != 1) { a.push_back("--fault-limit"); a.push_back(SITL_FLIMIT[c.sFaultLimit]); }
            if (c.sFault && c.sFaultWhen) { a.push_back("--fault-when"); a.push_back(SITL_FWHEN[c.sFaultWhen]); }
            if (c.sDock) a.push_back("--dock");
            if (c.sDock >= 2) a.push_back("--tour");
            if (c.sDock == 3) a.push_back("--intruder");
            if (c.sSortie == 1 || c.sSortie == 3) {
                a.push_back("--gcs-mission"); a.push_back("default");
                a.push_back("--photos"); a.push_back(c.sSortie == 3 ? "off" : "photos");
                a.push_back("--spots"); a.push_back("spots.csv");      // where it touched something
            }
            if (c.sEst == 4 && c.sNoSearch && c.sSortie != 2) { a.push_back("--home-search"); a.push_back("off"); }
            if (c.sSortie == 2) a.push_back("--revisit");
            if (c.sSortie == 2 && c.sTrip) { a.push_back("--trip"); a.push_back(SITL_TRIP[c.sTrip]); }
            if (c.sSortie == 2 && c.sVioFused) { a.push_back("--vio-depth"); a.push_back("fused"); }
            if (c.sSortie == 2 && c.sVioOwnHdg) { a.push_back("--vio-heading"); a.push_back("vio"); }
            if (c.sSortie == 2 && c.sVioNoScale) { a.push_back("--vio-scale"); a.push_back("off"); }
            if (c.sSortie && c.sIdeal) { a.push_back("--sensors"); a.push_back("ideal"); }
            if (c.tourVio() && c.sTourReal) { a.push_back("--sensors"); a.push_back("real"); }
            if ((c.sSortie || c.tourVio()) && c.sWind) { a.push_back("--wind"); a.push_back(SITL_WIND[c.sWind]); }
            if (c.trip() && c.sPiProg) { a.push_back("--companion"); a.push_back("auto"); }
            if (c.trip() && c.sLean) { a.push_back("--lean-speed"); a.push_back("on"); }
            if (c.trip() && c.sNoAhead) { a.push_back("--look-ahead"); a.push_back("off"); }
            if (c.trip() && c.sTFault) { a.push_back("--fault"); a.push_back(SITL_TFAULT[c.sTFault]); }
            if (c.trip() && c.sBatt) { a.push_back("--battery"); a.push_back(SITL_BATT[c.sBatt]); }
            if (c.sGps && !c.trip()) { a.push_back("--gps-error"); a.push_back(SITL_GPS[c.sGps]); }
            if (c.sVideo) { a.push_back("--video"); a.push_back("sitl.mp4"); }
            if (c.sVideo >= 2) { a.push_back("--look"); a.push_back(c.sVideo == 2 && !c.sSortie ? "both" : "blocks"); }
            if (c.sGcsMap) { a.push_back("--gcs-map"); a.push_back("sitl_map"); }
            if (c.sAp) { a.push_back("--ardupilot"); a.push_back("auto"); }
            if (c.sAp && c.sHome >= 0 && c.sHome < int(g_mapDirs.size()) &&
                std::string(MISSION_WORLD[c.sWorld]) != "place") {
                a.push_back("--home-map"); a.push_back(g_mapDirs[size_t(c.sHome)]);
            }
            if (c.sKeep) a.push_back("--keep-going");
            if (c.sCsv) { a.push_back("--csv"); a.push_back("sitl.csv"); }
            if (c.sShot) { a.push_back("--shot"); a.push_back("sitl"); }
            break;
        case DOCK:
            a.push_back("--connect"); a.push_back(SITL_CONN[c.dConn]);
            a.push_back("--seed"); a.push_back(std::to_string(c.dSeed));
            if (c.dOut) { a.push_back("--out"); a.push_back(DOCK_OUT[c.dOut]); }
            if (c.dAlt) { a.push_back("--alt"); a.push_back(DOCK_ALT[c.dAlt]); }
            if (c.dApproach) { a.push_back("--approach"); a.push_back(DOCK_APPROACH[c.dApproach]); }
            if (c.dGps) { a.push_back("--gps-error"); a.push_back(DOCK_GPS[c.dGps]); }
            if (c.dWind) { a.push_back("--wind"); a.push_back(DOCK_WIND[c.dWind]); }
            if (!c.dCamera) a.push_back("--no-camera");
            if (c.dSun) { a.push_back("--sun"); a.push_back(DOCK_SUN[c.dSun]); }
            if (c.dBoxYaw) { a.push_back("--box-yaw"); a.push_back(DOCK_BOXYAW[c.dBoxYaw]); }
            if (c.dRadius) { a.push_back("--radius"); a.push_back(DOCK_RADIUS[c.dRadius]); }
            if (c.dFps) { a.push_back("--fps"); a.push_back(DOCK_FPS[c.dFps]); }
            if (c.dTimeout) { a.push_back("--timeout"); a.push_back(DOCK_TIMEOUT[c.dTimeout]); }
            if (c.dCsv) { a.push_back("--csv"); a.push_back("dock.csv"); }
            if (c.dShot) { a.push_back("--shot"); a.push_back("dock"); }
            break;
        case GEOLOC:
            a.push_back("--seed"); a.push_back(std::to_string(c.loSeed));
            if (c.loSeeds) { a.push_back("--seeds"); a.push_back(GEO_SEEDS[c.loSeeds]); }
            if (c.loMemory) { a.push_back("--memory"); a.push_back(GEO_MEMORY[c.loMemory]); }
            if (c.loTeach != 1) { a.push_back("--teach"); a.push_back(GEO_TEACH[c.loTeach]); }
            if (c.loSeason) { a.push_back("--season"); a.push_back(GEO_SEASON[c.loSeason]); }
            if (c.loSatSeason) { a.push_back("--sat-season"); a.push_back(GEO_SEASON[c.loSatSeason]); }
            if (c.loYears != 1) { a.push_back("--years"); a.push_back(GEO_YEARS[c.loYears]); }
            if (c.loSun) { a.push_back("--sun"); a.push_back(GEO_SUN[c.loSun]); }
            if (c.loAlt != 1) { a.push_back("--alt"); a.push_back(GEO_ALT[c.loAlt]); }
            if (c.loTeachSeason) { a.push_back("--teach-season"); a.push_back(GEO_SEASON[c.loTeachSeason - 1]); }
            if (c.loSize) { a.push_back("--size"); a.push_back(GEO_SIZE[c.loSize]); }
            if (c.loOut) { a.push_back("--out"); a.push_back(GEO_OUT[c.loOut]); }
            if (c.loEvery) { a.push_back("--every"); a.push_back(GEO_EVERY[c.loEvery]); }
            if (c.loMap >= 0 && c.loMap < int(g_mapDirs.size())) {
                a.push_back("--map"); a.push_back(g_mapDirs[size_t(c.loMap)]);
                if (c.loMapLayer) { a.push_back("--map-layer"); a.push_back(GEO_MAPLAYER[c.loMapLayer]); }
                if (c.loCamLayer) { a.push_back("--camera-layer"); a.push_back(GEO_CAMLAYER[c.loCamLayer]); }
            }
            if (c.loCsv) { a.push_back("--csv"); a.push_back("geoloc.csv"); }
            if (c.loShot) { a.push_back("--shot"); a.push_back("geoloc"); }
            if (c.loQuiet) a.push_back("--quiet");
            break;
        case GCS:
            if (c.gSrc == 3) {
                if (c.gObjAct == 2 || c.gObjAct == 3) {
                    a.push_back(c.gObjAct == 2 ? "--score-map" : "--tune-map");
                    a.push_back(c.gMapDir >= 0 && c.gMapDir < int(g_mapDirs.size()) ? g_mapDirs[size_t(c.gMapDir)]
                                                                                    : std::string("?"));
                    if (c.gSquares) { a.push_back("--squares"); a.push_back(GCS_SQUARES[c.gSquares]); }
                    if (c.gTol) { a.push_back("--tolerance"); a.push_back(GCS_TOL[c.gTol]); }
                    if (c.gObjAct == 2 && c.gScoreDefaults) a.push_back("--defaults");
                } else if (c.gObjAct == 1) {
                    a.push_back("--synth-map");
                    a.push_back(std::string("synth_") + SYNTH_WORLD[c.gSynthWorld] + SYNTH_SEED[c.gSynthSeed]);
                    a.push_back("--world"); a.push_back(SYNTH_WORLD[c.gSynthWorld]);
                    a.push_back("--seed"); a.push_back(SYNTH_SEED[c.gSynthSeed]);
                } else {
                    a.push_back("--detect-map");
                    a.push_back(c.gMapDir >= 0 && c.gMapDir < int(g_mapDirs.size()) ? g_mapDirs[size_t(c.gMapDir)]
                                                                                    : std::string("?"));
                    a.push_back("--box"); a.push_back("all");
                    if (c.gDetector) { a.push_back("--detector"); a.push_back(detectorName(c.gDetector)); }
                    if (c.gDetShot) { a.push_back("--shot"); a.push_back("detect.png"); }
                }
                break;
            }
            if (c.gSrc == 2 && c.gOsmOnly >= 0 && c.gOsmOnly < int(g_mapDirs.size())) {
                // OpenStreetMap only, into a folder fetched before (its own area).
                a.push_back("--fetch-map"); a.push_back(g_mapDirs[size_t(c.gOsmOnly)]);
                a.push_back("--osm-only");
                break;
            }
            if (c.gSrc == 2) {
                a.push_back("--fetch-map"); a.push_back(fetchDir(c.gAt));
                if (c.gAt > 0 && c.gAt <= int(g_tlogs.size())) {
                    a.push_back("--at-tlog"); a.push_back(g_tlogs[size_t(c.gAt - 1)]);
                } else {
                    a.push_back("--at"); a.push_back(CMAC_LAT); a.push_back(CMAC_LON);
                }
                // The tool's defaults (2 km, Esri, zoom 17, changes auto) are
                // not spelled out: the strip shows the choices made.
                if (c.gRadius != 1) { a.push_back("--radius"); a.push_back(GCS_RADIUS[c.gRadius]); }
                if (c.gHires != 0) { a.push_back("--hires"); a.push_back(GCS_HIRES[c.gHires]); }
                if (c.gHires == 0 && c.gHiresZoom != 1) { a.push_back("--hires-zoom"); a.push_back(GCS_HIRESZ[c.gHiresZoom]); }
                if (c.gChanges) { a.push_back("--changes"); a.push_back(GCS_CHANGES[c.gChanges]); }
                if (c.gOrtho >= 0 && c.gOrtho < int(g_tifs.size())) { a.push_back("--ortho"); a.push_back(g_tifs[size_t(c.gOrtho)]); }
                if (c.gDsm >= 0 && c.gDsm < int(g_tifs.size())) { a.push_back("--dsm"); a.push_back(g_tifs[size_t(c.gDsm)]); }
                break;
            }
            if (c.gSrc == 1 && c.gFile < int(g_tlogs.size())) {
                a.push_back("--replay"); a.push_back(g_tlogs[size_t(c.gFile)]);
                if (c.gSpeed) { a.push_back("--speed"); a.push_back(GCS_SPEED[c.gSpeed]); }
            } else if (c.gSrc == 0) {
                a.push_back("--connect"); a.push_back(GCS_CONN[c.gConn]);
                if (c.gBaud) { a.push_back("--baud"); a.push_back(GCS_BAUD[c.gBaud]); }
                if (c.gTlog) { a.push_back("--tlog"); a.push_back("gcs.tlog"); }
            }
            if (c.gSysid) { a.push_back("--sysid"); a.push_back(GCS_SYSID[c.gSysid]); }
            if (c.gMapMode) { a.push_back("--map"); a.push_back(GCS_MAPMODE[c.gMapMode]); }
            if (c.gMapDir >= 0 && c.gMapDir < int(g_mapDirs.size())) { a.push_back("--tiles"); a.push_back(g_mapDirs[size_t(c.gMapDir)]); }
            if (c.gDrift != 1) { a.push_back("--drift-pct"); a.push_back(GCS_DRIFT[c.gDrift]); }
            if (c.gObjects) a.push_back("--objects");
            if (c.gDetector) { a.push_back("--detector"); a.push_back(detectorName(c.gDetector)); }
            if (c.gSrc == 0 && c.gCommands) a.push_back("--allow-commands");
            if (c.gSrc == 0 && c.gScript) { a.push_back("--do"); a.push_back(GCS_SCRIPT[c.gScript]); }
            // After --do on the line (the script is one long token), though
            // they RUN before it.
            if (c.gSrc == 0 && c.gPLoad >= 0 && c.gPLoad < int(g_parms.size())) {
                a.push_back("--params-load"); a.push_back(g_parms[size_t(c.gPLoad)]);
            }
            if (c.gSrc == 0 && c.gPSave) { a.push_back("--params-save"); a.push_back("params.parm"); }
            if (c.gSrc == 0 && c.gCheck) a.push_back("--check-gnss-denied");
            if (c.gHeadless) { a.push_back("--headless"); a.push_back(GCS_HEADLESS[c.gHeadless]); }
            if (c.gShot & 1) { a.push_back("--shot"); a.push_back("gcs.png"); }
            if (c.gShot & 2) { a.push_back("--video"); a.push_back("gcs.mp4"); }
            break;
        case VIO:
            if (c.vAction == 0) {
                a.push_back("export");
                a.push_back("--out"); a.push_back(vioOut(c));
                if (c.vWorld == 1) {
                    a.push_back("--place");
                    a.push_back(c.vPlace >= 0 && c.vPlace < int(g_mapDirs.size()) ? g_mapDirs[size_t(c.vPlace)] : std::string("?"));
                } else if (c.vSeed != 1) {
                    a.push_back("--seed"); a.push_back(std::to_string(c.vSeed));
                }
                if (c.vAlt) { a.push_back("--alt"); a.push_back(VIO_ALT[c.vAlt]); }
                if (c.vSpeed) { a.push_back("--speed"); a.push_back(VIO_SPEED[c.vSpeed]); }
                if (c.vReal) a.push_back("--real");
                if (c.vWind) { a.push_back("--wind"); a.push_back(VIO_WIND[c.vWind]); }
                if (c.vStereo) a.push_back("--stereo");
                if (c.vSnow) a.push_back("--snow");
                if (c.vFrames) { a.push_back("--frames"); a.push_back(VIO_FRAMES[c.vFrames]); }
                if (!c.vBase) a.push_back("--no-baseline");
            } else {
                a.push_back("eval");
                if (!(c.vSet >= 0 && c.vSet < int(g_vioSets.size()))) break;   // blocked: no dataset
                const std::string d = g_vioSets[size_t(c.vSet)];
                a.push_back("--truth"); a.push_back(d);
                // Every trajectory in the folder: ours, and any other system's
                // (a .tum, ORB-SLAM3's f_*.txt, slam-rs's .csv) put beside it.
                std::vector<std::string> est;
                std::error_code ec;
                for (fs::directory_iterator it(d, ec), end; !ec && it != end; it.increment(ec)) {
                    const fs::path f = it->path();
                    const std::string n = f.filename().string(), x = f.extension().string();
                    if (n == "groundtruth.tum" || n == "timestamps.txt" || n == "README.txt") continue;
                    if (x == ".tum" || (x == ".txt" && n.rfind("f_", 0) == 0) || x == ".csv") est.push_back(f.string());
                }
                std::sort(est.begin(), est.end());
                if (est.empty()) est.push_back(d + "/est_kestrel_plane.tum");
                for (const std::string& e : est) { a.push_back("--est"); a.push_back(e); }
                if (c.vAlign) { a.push_back("--align"); a.push_back(VIO_ALIGN[c.vAlign]); }
                if (c.vPlot) { a.push_back("--plot"); a.push_back(d + "_eval.png"); }
            }
            break;
        case WATCH:
            a.push_back("--panes");  a.push_back(std::to_string(c.panes));
            a.push_back("--px");     a.push_back(std::to_string(PANE_PX[c.paneIdx]));
            a.push_back("--layout"); a.push_back(LAYOUT_NAME[c.layout]);
            if (c.wDet) a.push_back("--deterministic");
            emitWorlds(a, c.ww);
            break;
        case TRAIN:
            a.push_back("--workers"); a.push_back(std::to_string(c.workers));
            if (TRAIN_STEPS[c.stepsIdx] == 0) {
                a.push_back("--forever");
            } else {
                a.push_back("--steps");
                a.push_back(std::to_string(TRAIN_STEPS[c.stepsIdx]));
            }
            a.push_back("--save-every");
            a.push_back(std::to_string(SAVE_EVERY[c.saveIdx]));
            if (c.trainStereo) a.push_back("--stereo");
            if (c.cuda) { a.push_back("--device"); a.push_back("cuda"); }
            if (c.resume) a.push_back("--resume");
            if (c.noVeto) a.push_back("--no-veto");
            a.push_back("--max-steps"); a.push_back(std::to_string(c.epLen));
            if (c.varyGoal) a.push_back("--vary-goal");
            a.push_back("--explore");
            a.push_back(trimNum(EXPLORE[c.exploreIdx]));
            // -1 is train.py's own default, so leaving it out keeps the printed
            // command as short as what a person would actually type.
            if (ANNEAL[c.annealIdx] >= 0) {
                a.push_back("--anneal");
                a.push_back(std::to_string(ANNEAL[c.annealIdx]));
            }
            a.push_back("--target-kl");
            a.push_back(trimNum(TARGET_KL[c.klIdx]));
            if (c.rawClear) a.push_back("--raw-clear");
            // range is train.py's default, so only the deviation prints.
            if (c.objMode == 3) {
                a.push_back("--objective"); a.push_back("goal");
            } else if (c.objMode == 1) {
                a.push_back("--coverage"); a.push_back("0.45");
            } else if (c.objMode == 2) {
                a.push_back("--seen"); a.push_back("0.3");
            }
            if (c.normReward) a.push_back("--norm-reward");
            // Inert without --norm-reward, and 0.2 is train.py's own
            // default, so it is only printed when it deviates AND applies --
            // the strip has to hold the whole command.
            if (c.normReward && !c.clipVf) {
                a.push_back("--clip-vf"); a.push_back("0");
            }
            if (c.trainSeed) {
                a.push_back("--seed");
                a.push_back(std::to_string(c.trainSeed));
            }
            // The panel names horizons; train.py takes the discounts. One
            // conversion, here, so the two can never mean different things.
            {
                const double g = 1.0 - 1.0 / double(VALUE_H[c.valueHIdx]);
                const double lam = (1.0 - 1.0 / double(CREDIT_H[c.creditHIdx])) / g;
                a.push_back("--gamma");      a.push_back(trimNum(float(g)));
                // Four decimals: the command strip is meant to be typed, and
                // 0.995996 is noise on a number whose whole meaning is
                // "about 200 steps".
                const double lr = std::round(std::min(0.9999, std::max(0.5, lam))
                                             * 10000.0) / 10000.0;
                a.push_back("--gae-lambda"); a.push_back(trimNum(float(lr)));
            }
            break;
    }
    return a;
}

// Why RUN is refused, or empty if it is not. Saying it beside a greyed button
// beats letting the click do nothing.
std::string blocker(const Cfg& c, const std::vector<TrackInput>& inputs,
                    const std::vector<std::string>& recs) {
    if (c.mode == TRACK && (c.input < 0 || inputs.empty()))
        return inputs.empty()
             ? "no frames or video found - put a folder of images beside this exe"
             : "pick an input first";
    if (c.mode == BENCH && !nWorldsOn(c.bw)) return "pick at least one world";
    if (c.mode == WATCH && !nWorldsOn(c.ww)) return "pick at least one world";
    if (c.mode == EVAL  && !nWorldsOn(c.ew)) return "pick at least one world";
    if (c.mode == REPORT && !nWorldsOn(c.rw)) return "pick at least one world";
    if (c.mode == SIM && c.simSource == 2 && (c.replay < 0 || recs.empty()))
        return recs.empty() ? "no .kdr recordings found here" : "pick a recording";
    if (c.mode == DEMO && c.dSource == 2 && (c.replay < 0 || recs.empty()))
        return recs.empty() ? "no .kdr recordings found here" : "pick a recording";
    if (c.mode == GCS && c.gSrc == 1 && c.gFile >= int(g_tlogs.size()))
        return g_tlogs.empty() ? "no .tlog here: record one ('log gcs.tlog')" : "that .tlog is gone";
    if (c.mode == SITL && c.sOa && c.sScript >= 0 && c.sScript < int(g_missions.size()))
        return "ArduPilot flies AUTONOMY's legs: pick no script";
    if (c.mode == GCS && c.gSrc == 0 && c.gPLoad >= int(g_parms.size()))
        return "that .parm is gone - pick another, or none";
    if (c.mode == GEOLOC && c.loMemory == 2 && c.loTeach == 0)
        return "learned only needs a teach flight to learn from";
    if (c.mode == SITL && c.sFault == 4 && c.sEst == 0)
        return "vio-lost needs no GPS: pick the VIO (or SLAM) estimator";
    if (c.mode == SITL && c.sFault == 8 && c.sEst == 0)
        return "gps-log-lost: the GPS is only logged - pick the VIO (or SLAM) estimator";
    if (c.mode == SITL && c.sSortie && std::string(MISSION_WORLD[c.sWorld]) != "region" &&
        std::string(MISSION_WORLD[c.sWorld]) != "place")
        return std::string(SITL_SORTIE[c.sSortie]) + " flies the kilometre of country: pick world: region or place";
    if (c.mode == SITL && std::string(MISSION_WORLD[c.sWorld]) == "place" && !(c.sHome >= 0 && c.sHome < int(g_mapDirs.size())))
        return g_mapDirs.empty() ? "a place is built from a map folder: fetch one (gcs: fetch a map) first"
                                 : "pick the place's map folder";
    if (c.mode == MISSION && c.mAction == 2 && std::string(MISSION_WORLD[c.mWorld]) == "place" &&
        !(c.mPlace >= 0 && c.mPlace < int(g_mapDirs.size())))
        return g_mapDirs.empty() ? "a place is built from a map folder: fetch one (gcs: fetch a map) first"
                                 : "pick the place's map folder";
    if (c.mode == VIO && c.vAction == 0 && c.vWorld == 1 && !(c.vPlace >= 0 && c.vPlace < int(g_mapDirs.size())))
        return g_mapDirs.empty() ? "a place is built from a map folder: fetch one (gcs: fetch a map) first"
                                 : "pick the place's map folder";
    if (c.mode == VIO && c.vAction == 1 && !(c.vSet >= 0 && c.vSet < int(g_vioSets.size())))
        return g_vioSets.empty() ? "no dataset here yet: export one first" : "pick a dataset";
    if (c.mode == SITL && c.sSortie &&
        (c.sDock >= 2 || (c.sEst && !(c.sEst == 4 && c.sSortie != 2)) || c.sOa || c.sFault || (c.sScript >= 0 && c.sScript < int(g_missions.size()))))
        return std::string(SITL_SORTIE[c.sSortie]) +
               " is ArduPilot's own sortie: no tour, script, VIO/SLAM (the mission may: belly VIO), 'ArduPilot flies legs' or fault";
    if (c.mode == SITL && c.sEst == 4 && c.sFault)
        return "the faults are judged on --vio: pick no fault, or another estimate";
    if (c.mode == SITL && c.sDock == 3 && std::string(MISSION_WORLD[c.sWorld]) == "region")
        return "the intruder is for the town's tour: no room beside a track among trees";
    if (c.mode == GCS && c.gSrc == 3 && c.gObjAct != 1 && !(c.gMapDir >= 0 && c.gMapDir < int(g_mapDirs.size())))
        return c.gObjAct == 0 ? "detect needs a map folder: fetch one, or make a synthetic one here first"
                              : "pick a map folder: one fetched (with its mapped roads) or synthetic";
    if (c.mode == GCS && c.gSrc == 2 && c.gAt > int(g_tlogs.size()))
        return "that .tlog is gone - pick another area";
    if (c.mode == MISSION && !missionOpensPage(c.mAction) &&
        (c.mFile < 0 || c.mFile >= int(g_missions.size())))
        return g_missions.empty() ? "no .kms found: open the editor" : "pick a mission";
    return "";
}

// ------------------------------------------------------------------- panels
// Button ids. Kept in blocks of 100 per panel so a stray id cannot mean two
// things in two modes.
enum {
    // ID_MODE OWNS ONE ID PER MODE. RUN sat at 10, right after the tenth
    // mode -- so the eleventh (gcs) WAS the RUN button. `gui --check` caught
    // it; RUN now lives well clear of the range.
    ID_MODE = 0,          // +0..NMODES-1
    ID_RUN = 90,
    ID_TRACK_INPUT = 100, // +index
    ID_TRACK_SIZE_M = 130, ID_TRACK_SIZE_P, ID_TRACK_DESIG,
    ID_TRACK_LIM_M, ID_TRACK_LIM_P, ID_TRACK_CSV,
    ID_BENCH_S0M = 200, ID_BENCH_S0P,
    ID_BENCH_S1M, ID_BENCH_S1P, ID_BENCH_STM, ID_BENCH_STP, ID_BENCH_STEREO,
    // Six CONTIGUOUS ids per world row, so apply() is a range test rather than
    // six cases that can be typed wrong. The old bench ids were split either
    // side of the seed steppers -- FOREST/MAZE at 200-201 and CITY..CORR at
    // 209-212 -- which is exactly the shape that made a six-world row look
    // like a two-world row to the code that counted it.
    ID_BW = 250,          // +0..7, the order of WORLD_NAME
    // +0..13, the order of POLICY_NAME. It was 260, with room for ten: the
    // eleventh would have been ID_BENCH_CFM (270).
    ID_BENCH_POL = 1200,
    ID_BENCH_CFM = 270, ID_BENCH_CFP, ID_BENCH_ORACLE, ID_BENCH_EGOK, ID_BENCH_BRAKE, ID_BENCH_BACKUP,
    ID_WW = 560,          // +0..5
    ID_EW = 660,          // +0..5
    ID_RW = 760,          // +0..5
    ID_SIM_SRC = 300,     // +0..2
    ID_SIM_REPLAY = 310,  // +index
    ID_SIM_NEAR = 335,
    ID_SIM_TILT = 336,
    ID_SIM_POSE = 340,    // +0..2
    ID_TRAIN_WM = 400, ID_TRAIN_WP, ID_TRAIN_SM, ID_TRAIN_SP,
    ID_TRAIN_STEREO, ID_TRAIN_CUDA, ID_TRAIN_INSTALL, ID_TRAIN_PYTHONS,
    ID_TRAIN_RESUME, ID_TRAIN_NOVETO, ID_TRAIN_EPM, ID_TRAIN_EPP, ID_TRAIN_VARY, ID_TRAIN_SVM, ID_TRAIN_SVP,
    ID_TRAIN_EXM, ID_TRAIN_EXP, ID_TRAIN_ANM, ID_TRAIN_ANP, ID_TRAIN_KLM,
    ID_TRAIN_KLP, ID_TRAIN_RAWCLR, ID_TRAIN_VHM, ID_TRAIN_VHP,
    ID_TRAIN_CHM, ID_TRAIN_CHP, ID_TRAIN_SEEDM, ID_TRAIN_SEEDP,
    ID_TRAIN_NORMR, ID_TRAIN_CLIPVF, ID_TRAIN_OBJ,
    ID_W_PANES_M = 500, ID_W_PANES_P, ID_W_PX_M, ID_W_PX_P,
    ID_W_LAYOUT, ID_W_DET,
    ID_E_S0M = 600, ID_E_S0P, ID_E_S1M, ID_E_S1P,
    ID_E_STM, ID_E_STP, ID_E_RANDOM, ID_E_STEREO, ID_E_BASE, ID_E_REWARD,
    ID_E_PROGRESS, ID_E_NOVETO, ID_E_VARY,
    ID_R_S0M = 700, ID_R_S0P, ID_R_S1M, ID_R_S1P, ID_R_STM, ID_R_STP,
    ID_R_RPM, ID_R_RPP, ID_R_DET, ID_R_PROGRESS, ID_R_BASE, ID_R_RANDOM,
    ID_R_STEREO, ID_R_NOVETO, ID_R_VARY, ID_R_NOHOME,
    // ID_D_SOURCE OWNS THREE IDS, one per source button, because the buttons
    // are emitted as ID_D_SOURCE + i. The next name therefore starts at 810
    // rather than following on: written as a bare successor it WAS
    // ID_D_SOURCE + 1, so clicking "Live D435i" also cycled the world. This is
    // the duplicate-id case `gui --check` exists to catch, and it caught it.
    ID_D_SOURCE = 800,
    ID_D_WORLD = 810, ID_D_PANEM, ID_D_PANEP,
    ID_D_PEOPLE, ID_D_MIRROR, ID_D_EMITTER, ID_D_SHOT, ID_D_CUDA,
    ID_D_EXPORT,
    // A RANGE, like ID_SIM_REPLAY: one id per .onnx found, plus one for "none".
    // apply() claims 830..859 for it -- so nothing else may live there. The
    // pose buttons did (840..842), and apply() handed every click on "VIO" or
    // "SLAM" to the model list: the buttons did nothing. gui --check now
    // clicks every button and fails one that changes nothing.
    ID_D_MODEL = 830,
    ID_D_POSE = 870,      // +0..2
    ID_M_ACT = 900,       // +0..5, the order of MISSION_ACTION
    ID_M_FILE = 910,      // +index, up to 8
    ID_M_WORLD = 930, ID_M_LOWRES, ID_M_SHOT,
    ID_M_RUNS_M = 940, ID_M_RUNS_P, ID_M_SEED_M, ID_M_SEED_P, ID_M_TARGET, ID_M_VIDEO, ID_M_SHOW,
    ID_M_ALT = 950, ID_M_DIST, ID_M_WIND, ID_M_DROP, ID_M_LAT,
    ID_S_CONN = 1000, ID_S_WORLD, ID_S_SEED_M, ID_S_SEED_P, ID_S_SECS, ID_S_ALT,
    ID_S_SPEED, ID_S_SCRIPT, ID_S_LOWRES, ID_S_KEEP, ID_S_CSV, ID_S_SHOT, ID_S_VIO, ID_S_RT, ID_S_OA, ID_S_PRX, ID_S_FAULT, ID_S_FLIMIT, ID_S_FWHEN, ID_S_DOCK, ID_S_VIDEO, ID_S_GPS, ID_S_GCSMAP,
    ID_S_AP, ID_S_HOME, ID_S_GETAP, ID_S_SORTIE, ID_S_TRIP, ID_S_HSEARCH, ID_S_VIODEPTH, ID_S_SENSORS, ID_S_WIND, ID_S_TFAULT, ID_S_BATT, ID_S_AHEAD, ID_S_LEAN, ID_S_PIPROG,
    ID_L_SEED_M = 1300, ID_L_SEED_P, ID_L_SEEDS, ID_L_MEMORY, ID_L_TEACH, ID_L_SEASON, ID_L_SATSEASON,
    ID_L_YEARS, ID_L_SUN, ID_L_ALT, ID_L_CSV, ID_L_SHOT,
    ID_L_TSEASON, ID_L_SIZE, ID_L_OUT, ID_L_EVERY, ID_L_QUIET, ID_L_MAP, ID_L_MAPLAYER, ID_L_CAMLAYER,
    ID_V_ACT = 1500,      // +0..1: export, eval
    ID_V_WORLD = 1510, ID_V_PLACE, ID_V_ALT, ID_V_SPEED, ID_V_REAL, ID_V_WIND,
    ID_V_STEREO, ID_V_FRAMES, ID_V_BASE, ID_V_SET, ID_V_ALIGN, ID_V_PLOT, ID_M_PLACE, ID_G_OSMONLY, ID_S_PLACE, ID_S_VIOHDG, ID_S_VIOSCALE, ID_V_SNOW,
    // apart from the world button: the check's "move a neighbour first" must
    // not turn the stepper into the place button.
    ID_V_SEED_M = 1540, ID_V_SEED_P,
    ID_K_CONN = 1400, ID_K_SEED_M, ID_K_SEED_P, ID_K_OUT, ID_K_ALT, ID_K_APPROACH, ID_K_GPS, ID_K_WIND,
    ID_K_CAMERA, ID_K_SUN, ID_K_BOXYAW, ID_K_RADIUS, ID_K_FPS, ID_K_TIMEOUT, ID_K_CSV, ID_K_SHOT,
    ID_G_SRC = 1100,      // +0..2: live link, replay, fetch a map
    ID_G_CONN = 1110, ID_G_BAUD, ID_G_SYSID, ID_G_TLOG, ID_G_FILE, ID_G_SPEED, ID_G_HEADLESS,
    ID_G_SHOT, ID_G_MAPMODE, ID_G_MAPDIR, ID_G_DRIFT, ID_G_COMMANDS, ID_G_SCRIPT,
    ID_G_AT = 1130, ID_G_RADIUS, ID_G_HIRES, ID_G_HIRESZ, ID_G_CHANGES, ID_G_ORTHO, ID_G_DSM,
    ID_G_PSAVE = 1140, ID_G_PLOAD, ID_G_CHECK,
    ID_G_OBJECTS = 1150, ID_G_DETECTOR, ID_G_OBJACT, ID_G_SYNTHW, ID_G_SYNTHSEED, ID_G_DETSHOT,
    ID_G_SQUARES, ID_G_TOL, ID_G_DEFAULTS,
};

void panelTrack(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c,
                const std::vector<TrackInput>& inputs) {
    const int x = 266;
    txt(im, "object lock over recorded frames", x, 112, 0.66, INK, 2);
    txt(im, "The tracker that runs on the aircraft, over frames you already have.",
        x, 136, 0.44, DIM);

    section(im, "input", x, 176);
    if (inputs.empty()) {
        txt(im, "nothing found in ./ , ./frames , ./captures", x, 206, 0.46, DIM);
        txt(im, "a folder of .png/.jpg is a sequence; a .mp4 needs a videoio build",
            x, 228, 0.42, DIM);
    } else {
        int y = 188;
        for (size_t i = 0; i < inputs.size() && i < 5; ++i) {
            bs.push_back({cv::Rect(x, y, 470, 34), inputs[i].label,
                          ID_TRACK_INPUT + int(i), c.input == int(i)});
            y += 40;
        }
    }

    stepper(im, bs, x, 400, "box size (px)", std::to_string(c.boxSize),
            ID_TRACK_SIZE_M, ID_TRACK_SIZE_P, "how big the target is");
    stepper(im, bs, x + 220, 400, "frame limit",
            c.frameLimit ? std::to_string(c.frameLimit) : "all",
            ID_TRACK_LIM_M, ID_TRACK_LIM_P, "0 = the whole sequence");

    bs.push_back({cv::Rect(x, 480, 230, 36),
                  c.designate ? "Click the target" : "Use frame centre",
                  ID_TRACK_DESIG, c.designate});
    txt(im, c.designate ? "click it on frame 1" : "only if it IS centred",
        x, 534, 0.42, DIM);
    bs.push_back({cv::Rect(x + 250, 480, 230, 36),
                  c.csv ? "Write track.csv" : "No CSV", ID_TRACK_CSV, c.csv});
    txt(im, c.csv ? "per-frame state timeline" : "lock rate to the console",
        x + 250, 534, 0.42, DIM);
}

void panelBench(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "path-planner baselines", x, 112, 0.66, INK, 2);
    txt(im, "14 classical planners through the SAME environment a learned policy",
        x, 136, 0.44, DIM);
    txt(im, "uses: goal-seekers, five matched to safe travel, EGO-Planner-style",
        x, 156, 0.44, DIM);
    txt(im, "optimisers, and freeM toward frontiers. RUN_ME says what each does.",
        x, 176, 0.44, DIM);

    worldRow(im, bs, x, 206, ID_BW, c.bw);        // label 194, buttons 206-242

    section(im, "planners", x, 268);
    for (int i = 0; i < NPOLICY; ++i)             // two rows of 7, 280-314 and 320-354
        bs.push_back({cv::Rect(x + (i % 7) * 112, 280 + (i / 7) * 40, 106, 34),
                      POLICY_NAME[i], ID_BENCH_POL + i, c.bp[i]});

    stepper(im, bs, x, 386, "first seed", std::to_string(c.seed0),
            ID_BENCH_S0M, ID_BENCH_S0P, nullptr, 100);
    stepper(im, bs, x + 190, 386, "last seed", std::to_string(c.seed1),
            ID_BENCH_S1M, ID_BENCH_S1P, nullptr, 100);
    stepper(im, bs, x + 380, 386, "steps/run", std::to_string(c.steps),
            ID_BENCH_STM, ID_BENCH_STP, nullptr, 100);
    // THE VETO'S ATTITUDE TO UNKNOWN SPACE. 0 lets a primitive sweep through
    // air nothing has measured, which is why every collision ever measured in
    // this tree has been into unmapped space. Quantised by the voxel size --
    // see CORE_FRAC for why the list is not round numbers.
    stepper(im, bs, x + 570, 386, "corefrac", trimNum(CORE_FRAC[c.coreIdx]),
            ID_BENCH_CFM, ID_BENCH_CFP, "unknown is not free", 100);

    // FROM THE SAME ARRAYS the row and the command are built from. This line
    // once multiplied by (forest + maze) and reported "32 runs" for a job that
    // launched 96, and later still said "4 policies" when bench ran nine.
    const int nseeds = std::max(0, c.seed1 - c.seed0 + 1);
    const int nw = nWorldsOn(c.bw);
    int npol = 0;
    for (int i = 0; i < NPOLICY; ++i) npol += c.bp[i] ? 1 : 0;
    txt(im, std::to_string(nw * nseeds * npol) + " runs (" +
            std::to_string(npol) + " planner(s) x " + std::to_string(nw) +
            " world(s) x " + std::to_string(nseeds) + " seed(s))",
        x, 470, 0.46, DIM);

    bs.push_back({cv::Rect(x, 486, 250, 36),
                  c.benchStereo ? "Simulated stereo" : "Perfect depth (control)",
                  ID_BENCH_STEREO, c.benchStereo});
    // THE CEILING, not a planner: the fine map is the TRUTH within 8 m, so
    // the row says what perfect map knowledge would be worth.
    bs.push_back({cv::Rect(x + 270, 486, 250, 36),
                  c.benchOracle ? "Oracle map: ON (ceiling)" : "Oracle map: off",
                  ID_BENCH_ORACLE, c.benchOracle});
    // ego's view of UNKNOWN: EGO-Planner's own (free) or this tree's rule.
    bs.push_back({cv::Rect(x + 540, 486, 230, 36),
                  c.benchEgoKnown ? "ego: unknown = wall" : "ego: unknown = free",
                  ID_BENCH_EGOK, c.benchEgoKnown});
    // The speed law as a veto: every planner must be able to stop inside what
    // it has seen (EnvConfig::brakeMask).
    bs.push_back({cv::Rect(x, 530, 360, 34),
                  c.benchBrake ? "Brake mask: ON (stop inside seen)" : "Brake mask: off",
                  ID_BENCH_BRAKE, c.benchBrake});
    // A STOP IN CONFIRMED-FREE AIR from the next replan point (SUPER-style).
    static const char* BACKUP_LABEL[5] = {"Stop path: off", "Stop path: disc", "Stop path: disc, in clutter",
                                          "Stop path: ball", "Stop path: disc, near occupied"};
    bs.push_back({cv::Rect(x + 370, 530, 400, 34), BACKUP_LABEL[c.benchBackup], ID_BENCH_BACKUP,
                  c.benchBackup != 0});
    txt(im, "Run both: a failure on perfect depth is the planner, a failure only on "
            "stereo is the sensor.", x, 584, 0.42, DIM);
}
void panelDemo(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c,
               const std::vector<std::string>& recs) {
    const int x = 266;
    txt(im, "the demo -- the aircraft, flying", x, 112, 0.66, INK, 2);
    txt(im, "The aircraft's OWN autonomy (onboard's voxel module and mission, compiled",
        x, 144, 0.44, DIM);
    txt(im, "in) flying the showcase worlds, and the camera row: live depth, its voxel",
        x, 162, 0.44, DIM);
    txt(im, "map and people -- from a D435i, a recording, or the simulated one.",
        x, 180, 0.44, DIM);

    section(im, "the camera row", x, 208);
    const char* src[3] = {"Simulated raycaster", "Live D435i", "Replay a recording"};
    for (int i = 0; i < 3; ++i)
        bs.push_back({cv::Rect(x + i * 260, 220, 250, 38), src[i],
                      ID_D_SOURCE + i, c.dSource == i});

    // WHICH WORLD THE POLICY FLIES IN, and it is a single choice rather than
    // the multi-select the measuring panels use: a demo shows one thing at a
    // time and a checklist would imply otherwise.
    section(im, "world for the SIM pane", x, 292);
    bs.push_back({cv::Rect(x, 304, 250, 38),
                  std::string("world: ") + DEMO_WORLD[c.dWorld], ID_D_WORLD, true});
    txt(im, c.dWorld == 0 ? "gallery + hall in turn, forever" : "click to cycle",
        x, 358, 0.42, DIM);

    // WHERE THE CAMERA IS for the live voxel pane (--pose): fixed, DepthVio,
    // or ORB-SLAM3 through kestrel-orbslam. Only a real source is tracked.
    section(im, "live pane position", x + 520, 292);
    const char* poseShort[3] = {"Fixed", "VIO", "SLAM"};
    for (int i = 0; i < 3; ++i)
        bs.push_back({cv::Rect(x + 520 + i * 84, 304, 80, 38), poseShort[i],
                      ID_D_POSE + i, c.dPose == i});
    stepper(im, bs, x + 300, 304, "pane px",
            std::to_string(DEMO_PANE[c.dPane]), ID_D_PANEM, ID_D_PANEP,
            "one of the four", 100);

    // PEOPLE: the built-in YOLOX-nano (Apache-2.0, compiled into this exe) on
    // the D435i's RGB camera -- range from its depth -- or its IR imager, or a
    // webcam (no range); OpenCV's HOG; or the pane off.
    const char* PEOPLE_LABEL[5] = {"people: YOLOX on RGB", "people: YOLOX on IR",
                                   "people: YOLOX, webcam", "people: HOG",
                                   "people pane OFF"};
    bs.push_back({cv::Rect(x, 382, 250, 36), PEOPLE_LABEL[c.dPeople % 5],
                  ID_D_PEOPLE, c.dPeople != 0});
    bs.push_back({cv::Rect(x + 260, 382, 250, 36),
                  c.dNoMirror ? "camera as-is" : "mirror the camera",
                  ID_D_MIRROR, c.dNoMirror});
    // The projector is what makes a D435i work on a blank wall, and it is also
    // what puts a dot pattern in the infrared image the detector reads. It
    // matters here and nowhere else in this window.
    bs.push_back({cv::Rect(x + 520, 382, 250, 36),
                  c.dNoEmitter ? "IR emitter off" : "IR emitter on",
                  ID_D_EMITTER, c.dNoEmitter});

    // THE GPU, FOR THE TWO NETWORKS AND NOTHING ELSE. It does not touch the
    // sim's depth renderer: that has its own build switch guarding a kernel
    // its own header says has never been compiled or run.
    bs.push_back({cv::Rect(x, 428, 250, 36),
                  c.dCuda == 1 ? "gpu: required"
                : c.dCuda == 2 ? "gpu: off"
                               : "gpu: cuda if present",
                  ID_D_CUDA, c.dCuda != 0});
    bs.push_back({cv::Rect(x + 260, 428, 250, 36), "Write the panes as PNG",
                  ID_D_SHOT, false});
    // EXPORT IS ONE BUTTON because the script defaults to the newest
    // checkpoint in the newest run, the same convention report and evaluate
    // use. It runs through train, which is where the interpreter is chosen.
    bs.push_back({cv::Rect(x + 520, 428, 250, 36), "Export newest -> .onnx",
                  ID_D_EXPORT, false});

    // WHICH POLICY, and "none" is a real choice rather than the absence of one:
    // it is the aircraft's own autonomy flying. A learned policy switches to
    // the research window, captioned as the policy it is.
    section(im, "who flies the SIM", x, 486);
    {
        const int n = std::min<int>(3, int(g_models.size()));
        bs.push_back({cv::Rect(x, 494, 180, 32), "the aircraft",
                      ID_D_MODEL, c.dModel < 0});
        for (int i = 0; i < n; ++i)
            bs.push_back({cv::Rect(x + 190 + i * 200, 494, 190, 32),
                          fs::path(g_models[i]).filename().string(),
                          ID_D_MODEL + 1 + i, c.dModel == i});
    }

    // BELOW the buttons, not beside them: at x+520 four lines of this length
    // ran 200 px off a 1060 px canvas, and gui --check caught it.
    txt(im, "gpu: POLICY and YOLOX on CUDA, or OpenCL on this OpenCV; HOG stays on cpu.", x, 541, 0.42, DIM);

    if (c.dSource == 1) {
        txt(im, "librealsense loads at RUN time; with no camera the two live panes "
                "fall back to the sim.", x, 557, 0.42, DIM);
    } else if (c.dSource == 2 && recs.empty()) {
        txt(im, "no .kdr recordings found in ./ or ./recordings", x, 557, 0.42, DIM);
    } else {
        txt(im, "q quit, r next map. Every pane names what it is ACTUALLY showing.",
            x, 557, 0.42, DIM);
    }
}

void panelSim(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c,
              const std::vector<std::string>& recs) {
    const int x = 266;
    txt(im, "live voxel sim", x, 112, 0.66, INK, 2);
    txt(im, "The real map, planner and veto over depth, in THIS process -- the same",
        x, 142, 0.44, DIM);
    txt(im, "pipeline the aircraft flies (navcore), not a copy.", x, 160, 0.44, DIM);

    // THREE CHOICES, one row each, as segmented controls: where the depth
    // comes from, where the camera is, and how it is drawn.
    section(im, "depth source", x, 194);
    const char* src[3] = {"Simulated", "Live D435i", "Replay"};
    for (int i = 0; i < 3; ++i)
        bs.push_back({cv::Rect(x + i * 172, 204, 168, 36), src[i], ID_SIM_SRC + i,
                      c.simSource == i});

    section(im, "camera position", x, 268);
    for (int i = 0; i < 3; ++i)
        bs.push_back({cv::Rect(x + i * 172, 278, 168, 36), POSE_LABEL[i], ID_SIM_POSE + i,
                      c.simPose == i});
    txt(im, POSE_HINT[c.simPose], x, 334, 0.42, DIM);

    section(im, "display", x, 368);
    // OFF BY DEFAULT. The 0.10 m near layer is drawn but never planned on, and
    // its seam with the 0.25 m map put a round blind spot in the middle of the
    // first-person pane whenever a surface sat just past 2.2 m.
    bs.push_back({cv::Rect(x, 378, 252, 36),
                  c.simNear ? "0.10 m near layer: ON" : "0.10 m near layer: off",
                  ID_SIM_NEAR, c.simNear});
    // The DEFAULT differs by source: the sim looks 20 deg down; a real camera's
    // tilt is measured by its IMU, and nothing is assumed.
    bs.push_back({cv::Rect(x + 260, 378, 252, 36),
                  c.simTilt == 0 && c.simSource != 0 ? "camera tilt: from its IMU"
                                                     : SIM_TILT_LABEL[c.simTilt],
                  ID_SIM_TILT, c.simTilt != 0});
    txt(im, "the near layer is render only -- the planner never reads it", x, 432,
        0.4, DIM);

    if (c.simSource == 1) {
        txt(im, "librealsense loads at RUN time, so this build needs no SDK;",
            x, 470, 0.42, DIM);
        txt(im, "if it is missing, the sim says where it looked.", x, 490, 0.42, DIM);
    } else if (c.simSource == 2) {
        if (recs.empty()) {
            txt(im, "no .kdr files in ./ or ./recordings", x, 470, 0.44, DIM);
        } else {
            // Three at most, so the list cannot run into the key line below.
            section(im, "recording", x, 452);
            for (size_t i = 0; i < recs.size() && i < 3; ++i)
                bs.push_back({cv::Rect(x + int(i) * 172, 462, 168, 34),
                              fs::path(recs[i]).filename().string(),
                              ID_SIM_REPLAY + int(i), c.replay == int(i)});
        }
    } else {
        txt(im, "No camera needed. The raycaster is the control case: if the planner",
            x, 470, 0.42, DIM);
        txt(im, "fails here, the sensor is not what is wrong.", x, 490, 0.42, DIM);
    }
    txt(im, "In the sim window:  space pause   v view   s save PNG   m menu   q back",
        x, 540, 0.42, DIM);
}

void panelTrain(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "RL path-policy training", x, 106, 0.66, INK, 2);
    // BESIDE THE TITLE, not buried in the switch grid. This decides what the
    // policy is being paid for, and every other control on the panel is a
    // detail by comparison. The blurb below runs to about x+400, so this sits
    // clear of it.
    bs.push_back({cv::Rect(x + 540, 96, 240, 40),
                  c.objMode == 3 ? "objective: reach a goal"
                : c.objMode == 2 ? "safe travel: look first"
                : c.objMode == 1 ? "safe travel: explore+"
                                 : "objective: safe travel",
                  ID_TRAIN_OBJ, c.objMode != 0});
    txt(im, "PyTorch and stable-baselines3 driving the C++ environment. This is",
        x, 128, 0.44, DIM);
    txt(im, "the one command that runs python -- see the note at the bottom.",
        x, 146, 0.44, DIM);

    // ROW ONE: how big the run is.
    // BOTH ROWS ARE FIVE WIDE at the same pitch, so the panel reads as a grid
    // rather than as two different layouts stacked.
    const int P = 150, SW = 100;
    stepper(im, bs, x, 182, "workers", std::to_string(c.workers),
            ID_TRAIN_WM, ID_TRAIN_WP, "parallel envs", SW);
    stepper(im, bs, x + P, 182, "steps", humanSteps(TRAIN_STEPS[c.stepsIdx]),
            ID_TRAIN_SM, ID_TRAIN_SP, "saved as it goes", SW);
    // THE GOAL HAS TO FIT INSIDE AN EPISODE. At 1500 it did not: the forest
    // goal needs ~2500 steps, so every episode was cut off before arrival was
    // possible and the goal bonus was unreachable.
    stepper(im, bs, x + 2 * P, 182, "steps/episode", std::to_string(c.epLen),
            ID_TRAIN_EPM, ID_TRAIN_EPP,
            c.objMode == 3 ? "the goal must fit" : "caps how far it gets", SW);
    stepper(im, bs, x + 3 * P, 182, "save every",
            humanSteps(SAVE_EVERY[c.saveIdx]),
            ID_TRAIN_SVM, ID_TRAIN_SVP, "checkpoint interval", SW);
    // TWO RUNS THAT DIFFER ONLY IN ONE SETTING. Without a seed they also differ
    // by whatever the initialisation happened to be, which over a short run is
    // most of the difference -- so an A/B of a training change would be two
    // samples from a noisy distribution rather than a comparison.
    stepper(im, bs, x + 4 * P, 182, "seed",
            c.trainSeed ? std::to_string(c.trainSeed) : std::string("off"),
            ID_TRAIN_SEEDM, ID_TRAIN_SEEDP, "0 = unseeded", SW);

          // five across the panel
    stepper(im, bs, x, 268, "explore", trimNum(EXPLORE[c.exploreIdx]),
            ID_TRAIN_EXM, ID_TRAIN_EXP, "how random it stays", SW);
    stepper(im, bs, x + P, 268, "anneal",
            ANNEAL[c.annealIdx] < 0 ? std::string("auto")
          : ANNEAL[c.annealIdx] == 0 ? std::string("off")
          : humanSteps(ANNEAL[c.annealIdx]),
            ID_TRAIN_ANM, ID_TRAIN_ANP, "lr + explore decay", SW);
    stepper(im, bs, x + 2 * P, 268, "target-kl", trimNum(TARGET_KL[c.klIdx]),
            ID_TRAIN_KLM, ID_TRAIN_KLP, "cap on one update", SW);
    // IN STEPS, so it can be compared with steps/episode directly above it.
    // As a discount this was 0.995 and nobody noticed it meant 200.
    stepper(im, bs, x + 3 * P, 268, "value horizon",
            std::to_string(VALUE_H[c.valueHIdx]),
            ID_TRAIN_VHM, ID_TRAIN_VHP, "steps it sees ahead", SW);
    stepper(im, bs, x + 4 * P, 268, "credit horizon",
            std::to_string(CREDIT_H[c.creditHIdx]),
            ID_TRAIN_CHM, ID_TRAIN_CHP, "steps one act owns", SW);

    // FOUR ACROSS, not three. Two more settings had to land here and the panel
    // has no vertical room left -- the python block already ends 10 px above
    // the command strip. 184 wide at a 202 pitch fills the 794 px exactly.
    const int BW = 184, BP = 202;
    bs.push_back({cv::Rect(x, 356, BW, 38),
                  c.trainStereo ? "Simulated stereo" : "Perfect depth",
                  ID_TRAIN_STEREO, c.trainStereo});
    // WITHOUT THIS A RUN ALWAYS STARTS FROM ZERO. The trainer checkpoints as it
    // goes but had no way to read one back, so an interrupted overnight run
    // could only be started again from scratch with its weights on disk.
    bs.push_back({cv::Rect(x + BP, 356, BW, 38),
                  c.resume ? "resume newest" : "from scratch",
                  ID_TRAIN_RESUME, c.resume});
    bs.push_back({cv::Rect(x + 2 * BP, 356, BW, 38),
                  c.cuda ? "device: cuda" : "device: cpu",
                  ID_TRAIN_CUDA, c.cuda});
    // OFF, AND MEASURED. Normalising the return was added to rescue a critic
    // that looked broken at a 1000-step horizon, and did not rescue it:
    // explained_variance +0.286 -> +0.250 while the worst update went -8.75 ->
    // -75.60. explained_variance is 1 - Var(y-yhat)/Var(y) and therefore
    // scale-invariant by construction, so rescaling the targets could never
    // have moved it. Kept as a switch, not a default.
    //
    // GREEN MEANS THE FLAG IS ON THE COMMAND LINE, here as everywhere -- even
    // though "green = the good setting is on" reads more naturally on a button
    // like this. That reading is exactly the inversion --raw-clear shipped
    // with, and one rule that always holds beats two that each feel right on
    // their own button.
    bs.push_back({cv::Rect(x + 3 * BP, 356, BW, 38),
                  c.normReward ? "normalised returns" : "raw returns",
                  ID_TRAIN_NORMR, c.normReward});

    // THE SAFETY MASK, AS A SWITCH. On, the policy chooses among primitives the
    // geometry already approved and cannot collide by choosing. Off, it must
    // learn avoidance from the collision terminal: a measurement of what the
    // veto is worth, not a way to fly.
    bs.push_back({cv::Rect(x, 400, BW, 36),
                  c.noVeto ? "learn by crashing" : "geometric veto on",
                  ID_TRAIN_NOVETO, c.noVeto});
    bs.push_back({cv::Rect(x + BP, 400, BW, 36),
                  c.varyGoal ? "varied journey" : "one fixed journey",
                  ID_TRAIN_VARY, c.varyGoal});
    // The near-miss penalty is the only avoidance signal that arrives BEFORE
    // contact. Left in absolute units it was ~5x weaker against progress in a
    // tight world than an open one -- the wrong way round.
    bs.push_back({cv::Rect(x + 2 * BP, 400, BW, 36),
                  c.rawClear ? "raw clearance" : "scaled clearance",
                  ID_TRAIN_RAWCLR, c.rawClear});
    // PPO clips the policy update and, by default in SB3, not the value one --
    // which is the update that matters when the targets are large.
    // GREY WHEN IT DOES NOTHING. clip_range_vf is only applied with
    // --norm-reward, so lighting it up on its own claims an effect the run
    // will not have -- the same species of lie as a toggle whose green means
    // the opposite of its neighbour's.
    bs.push_back({cv::Rect(x + 3 * BP, 400, BW, 36),
                  !c.normReward ? "value clip: n/a"
                                : (c.clipVf ? "clip value updates"
                                            : "value clip off"),
                  ID_TRAIN_CLIPVF, c.clipVf && c.normReward});

    txt(im, "explore is the entropy bonus -- how much random stuff it tries. "
            "High early, a tenth of it after the anneal.", x, 452, 0.42, DIM);
    txt(im, c.objMode == 3
            ? "A goal beyond the value horizon is invisible to the value "
              "function; only the progress shaping reaches it."
            : "safe travel pays for DISPLACEMENT and NEW GROUND, not metres "
              "flown: a hoverer scores -34, freeM +132.",
        x, 470, 0.42, DIM);
    txt(im, "stereo is honest and ~3x slower. cuda will look idle: the "
            "bottleneck is environment steps, in C++.", x, 488, 0.42, DIM);

    // WHICH INTERPRETER, by absolute path. "python" is ambiguous on a machine
    // with several, and installing into the wrong one SUCCEEDS -- leaving the
    // packages present and the import still failing, which is the most
    // confusing state available. Naming the path removes the question.
    const kpy::Py* b = g_py.probed ? kpy::best(g_py.pys) : nullptr;
    // The buttons to the right start at x+266, so this column is 250 px wide.
    // Fitting to it rather than trusting the text to be short is the fix for a
    // status line that ran straight under "Install the RL stack".
    const int col = 250;
    section(im, "python", x, 506);
    if (!g_py.probed) {
        txt(im, fit("not checked yet", col, 0.44, false), x, 524, 0.44, DIM);
    } else if (b && b->rl) {
        txt(im, fit("ready: " + b->exe, col, 0.44), x, 524, 0.44, INK);
        txt(im, fit("CPython " + std::to_string(b->major) + "." +
                    std::to_string(b->minor) + " loads voxelenv", col, 0.42, false),
        x, 540, 0.42, DIM);
    } else if (b) {
        txt(im, fit("needs the RL stack: " + b->exe, col, 0.44), x, 524, 0.44, INK);
        txt(im, fit("Install targets THAT interpreter,", col, 0.42, false), x, 540, 0.42, DIM);
        txt(im, fit("not whatever 'python' means.", col, 0.42, false), x, 556, 0.42, DIM);
    } else if (!g_py.abi.empty()) {
        txt(im, fit("none can load voxelenv (needs " + g_py.abi + ")", col, 0.44, false),
            x, 524, 0.44, INK);
        txt(im, fit("a version mismatch, not a missing file", col, 0.42, false),
            x, 540, 0.42, DIM);
    } else {
        txt(im, fit("voxelenv is not beside this exe", col, 0.44, false), x, 524, 0.44, INK);
        txt(im, fit("the C++ env the trainer steps", col, 0.42, false), x, 544, 0.42, DIM);
    }
    bs.push_back({cv::Rect(x + 266, 508, 230, 34), "Install the RL stack",
                  ID_TRAIN_INSTALL, b && !b->rl});
    // The full listing, for when the one line above is not enough -- which is
    // whenever the machine has several pythons and the wrong one is winning.
    // Beside Install rather than under it: the panel has no vertical room left
    // and a row at 546 would reach 576, through the command strip at 564.
    bs.push_back({cv::Rect(x + 512, 508, 230, 34), "List every python",
                  ID_TRAIN_PYTHONS, false});
}

void panelWatch(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "watch the policy fly while it trains", x, 112, 0.66, INK, 2);
    txt(im, "A grid of live episodes in the FIRST-PERSON VOXEL VIEW -- what the",
        x, 136, 0.44, DIM);
    txt(im, "aircraft believes it can see. Run this beside a training run.",
        x, 156, 0.44, DIM);

worldRow(im, bs, x, 208, ID_WW, c.ww);

    stepper(im, bs, x, 300, "panes", std::to_string(c.panes),
            ID_W_PANES_M, ID_W_PANES_P, "one episode each");
    stepper(im, bs, x + 220, 300, "pane px", std::to_string(PANE_PX[c.paneIdx]),
            ID_W_PX_M, ID_W_PX_P, "bigger costs more CPU");

    bs.push_back({cv::Rect(x + 440, 300, 240, 36),
                  c.layout == 0 ? "fpv + plan + DEPTH"
                : c.layout == 1 ? "fpv + plan inset"
                : c.layout == 2 ? "fpv only"
                : c.layout == 3 ? "plan view only" : "depth only",
                  ID_W_LAYOUT, true});
    txt(im, "click to cycle", x + 440, 354, 0.42, DIM);

    // Early in training an argmaxed policy picks one primitive whatever it
    // sees, so every pane flies the same arc and the view looks frozen.
    // SHORT ENOUGH TO SURVIVE ITS BUTTON. Both labels used to carry their
    // reason in a parenthetical, ran past 250 px, and were elided from the
    // front -- so the button read "... (see what training does)" and the word
    // that named the state was the one thrown away. The reason moved to the
    // hint line, which has the whole panel width to spend.
    bs.push_back({cv::Rect(x, 360, 250, 34),
                  c.wDet ? "argmax (deterministic)" : "sampled (stochastic)",
                  ID_W_DET, c.wDet});
    txt(im, c.wDet ? "judging a finished policy"
                   : "what training actually does", x + 266, 382, 0.42, DIM);

    txt(im, "PALE IS UNKNOWN, drawn as fog and never as air. In an open world a",
        x, 404, 0.42, DIM);
    txt(im, "pane is mostly WHITE and that is correct: at 0.25 m voxels the map",
        x, 422, 0.42, DIM);
    txt(im, "only marks obstacles to about 3.5 m. The DEPTH strip is what shows",
        x, 440, 0.42, DIM);
    txt(im, "the sensor is returning anything at all.", x, 458, 0.42, DIM);

    txt(im, "It reloads the newest checkpoint as training writes them, on seeds", x, 492, 0.42, DIM);
    txt(im, "training never uses. Before the first one it flies random-legal --", x, 510, 0.42, DIM);
    txt(im, "the same baseline `bench` reports, so pane one is a fair 'before'.", x, 528, 0.42, DIM);
    txt(im, "q in the watch window closes it and comes back here.", x, 552, 0.42, DIM);
}

void panelEval(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "score a trained policy", x, 112, 0.66, INK, 2);
    txt(im, "The SAME columns `bench` reports the classical planners in, on",
        x, 136, 0.44, DIM);
    txt(im, "seeds held out from training. A comparison on new metrics is worth",
        x, 156, 0.44, DIM);
    txt(im, "nothing, so the scorecard is deliberately identical.", x, 176, 0.44, DIM);

worldRow(im, bs, x, 228, ID_EW, c.ew);

    stepper(im, bs, x, 320, "first seed", std::to_string(c.eSeed0),
            ID_E_S0M, ID_E_S0P);
    stepper(im, bs, x + 220, 320, "last seed", std::to_string(c.eSeed1),
            ID_E_S1M, ID_E_S1P);
    stepper(im, bs, x + 440, 320, "steps/run", std::to_string(c.eSteps),
            ID_E_STM, ID_E_STP);

    bs.push_back({cv::Rect(x, 420, 250, 36),
                  c.eRandom ? "random (the floor)" : "the trained policy",
                  ID_E_RANDOM, c.eRandom});
    bs.push_back({cv::Rect(x + 266, 420, 250, 36),
                  c.eStereo ? "Simulated stereo" : "Perfect depth",
                  ID_E_STEREO, c.eStereo});

    bs.push_back({cv::Rect(x, 476, 250, 34),
                  c.eBaselines ? "with the 9 baselines" : "the policy alone",
                  ID_E_BASE, c.eBaselines});
    bs.push_back({cv::Rect(x + 266, 476, 250, 34),
                  c.eReward ? "show reward per term" : "scorecard only",
                  ID_E_REWARD, c.eReward});

    // Which world the policy is being scored in. A --no-veto policy scored
    // with the veto on is measured in an easier world than it trained in.
    bs.push_back({cv::Rect(x + 266, 516, 250, 32),
                  c.eNoVeto ? "veto OFF while scoring" : "veto on while scoring",
                  ID_E_NOVETO, c.eNoVeto});
    bs.push_back({cv::Rect(x, 516, 250, 32),
                  c.eProgress ? "EVERY checkpoint" : "newest checkpoint",
                  ID_E_PROGRESS, c.eProgress});
    // Third column, not a fourth row: a row at 556 reaches y=588 and the
    // command strip's text starts at 582.
    bs.push_back({cv::Rect(x + 532, 516, 210, 32),
                  c.eVary ? "varied journey" : "fixed journey",
                  ID_E_VARY, c.eVary});

}

// GREEN MEANS THIS FLAG IS ON THE COMMAND LINE -- and now the check says so.
//
// Btn carries one `on` bool and the panels used it for several unrelated ideas:
// a flag being present, an item being selected out of N, the current value of a
// cycler, and "click me". The polarity of one of them was simply inverted --
// ID_TRAIN_RAWCLR lit green when --raw-clear was ABSENT -- and nothing could
// catch it, because "green" had no definition to check against.
//
// For the plain flag toggles it does now. Each row below names a button and the
// argument it is responsible for; check() builds the command for every mode and
// variant and asserts the button is green exactly when its flag is emitted. The
// cyclers, the radio lists and the Install button are deliberately absent: they
// are not flags, and claiming they were would make this table a lie rather than
// a test.
struct FlagBtn { int mode; int id; const char* flag; };
const FlagBtn FLAG_BTNS[] = {
    {BENCH, ID_BENCH_STEREO,  "--stereo"},
    {BENCH, ID_BENCH_ORACLE,  "--oracle"},
    {BENCH, ID_BENCH_EGOK,    "--ego-known-only"},
    {BENCH, ID_BENCH_BRAKE,   "--brake-mask"},
    {BENCH, ID_BENCH_BACKUP,  "--backup"},
    {TRAIN, ID_TRAIN_STEREO,  "--stereo"},
    {TRAIN, ID_TRAIN_RESUME,  "--resume"},
    {TRAIN, ID_TRAIN_NOVETO,  "--no-veto"},
    {TRAIN, ID_TRAIN_VARY,    "--vary-goal"},
    {TRAIN, ID_TRAIN_RAWCLR,  "--raw-clear"},
    {TRAIN, ID_TRAIN_NORMR,   "--norm-reward"},
    {WATCH, ID_W_DET,         "--deterministic"},
    {EVAL,  ID_E_RANDOM,      "--random"},
    {EVAL,  ID_E_STEREO,      "--stereo"},
    {EVAL,  ID_E_BASE,        "--baselines"},
    {EVAL,  ID_E_REWARD,      "--reward"},
    {EVAL,  ID_E_PROGRESS,    "--progress"},
    {EVAL,  ID_E_NOVETO,      "--no-veto"},
    {EVAL,  ID_E_VARY,        "--vary-goal"},
    {REPORT, ID_R_DET,      "--deterministic"},
    {REPORT, ID_R_PROGRESS, "--progress"},
    {REPORT, ID_R_BASE,     "--baselines"},
    {REPORT, ID_R_RANDOM,   "--random"},
    {REPORT, ID_R_STEREO,   "--stereo"},
    {DEMO,  ID_D_MIRROR,    "--no-mirror"},
    {MISSION, ID_M_LOWRES,  "--lowres"},
    {SITL,  ID_S_LOWRES,    "--lowres"},
    {SITL,  ID_S_KEEP,      "--keep-going"},
    // Four-state (GPS / --vio / --slam / --slam-inertial): lit for any, no one name.
    {SITL,  ID_S_VIO,       ""},
    {SITL,  ID_S_RT,        "--realtime"},
    {SITL,  ID_S_OA,        "--oa"},
    {SITL,  ID_S_PRX,       "--prx-hold"},
    {SITL,  ID_S_FAULT,     "--fault"},
    {SITL,  ID_S_FLIMIT,    "--fault-limit"},
    {SITL,  ID_S_FWHEN,     "--fault-when"},
    {SITL,  ID_S_DOCK,      "--dock"},
    {SITL,  ID_S_VIDEO,     "--video"},
    {SITL,  ID_S_GPS,       "--gps-error"},
    {SITL,  ID_S_GCSMAP,    "--gcs-map"},
    {SITL,  ID_S_TRIP,      "--trip"},
    {SITL,  ID_S_HSEARCH,   "--home-search"},
    {SITL,  ID_S_VIODEPTH,  "--vio-depth"},
    {SITL,  ID_S_SENSORS,   "--sensors"},
    {SITL,  ID_S_WIND,      "--wind"},
    {SITL,  ID_S_TFAULT,    "--fault"},
    {SITL,  ID_S_BATT,      "--battery"},
    {SITL,  ID_S_AHEAD,     "--look-ahead"},
    {SITL,  ID_S_LEAN,      "--lean-speed"},
    {SITL,  ID_S_PIPROG,    "--companion"},
    {SITL,  ID_S_AP,        "--ardupilot"},
    {SITL,  ID_S_HOME,      "--home-map"},
    {SITL,  ID_S_PLACE,     "--place"},
    {SITL,  ID_S_VIOHDG,    "--vio-heading"},
    {SITL,  ID_S_VIOSCALE,  "--vio-scale"},
    {MISSION, ID_M_PLACE,   "--place"},
    {DOCK,  ID_K_OUT,       "--out"},
    {DOCK,  ID_K_ALT,       "--alt"},
    {DOCK,  ID_K_APPROACH,  "--approach"},
    {DOCK,  ID_K_GPS,       "--gps-error"},
    {DOCK,  ID_K_WIND,      "--wind"},
    {DOCK,  ID_K_CAMERA,    "--no-camera"},   // lit = the baseline, which is the change
    {DOCK,  ID_K_SUN,       "--sun"},
    {DOCK,  ID_K_BOXYAW,    "--box-yaw"},
    {DOCK,  ID_K_RADIUS,    "--radius"},
    {DOCK,  ID_K_FPS,       "--fps"},
    {DOCK,  ID_K_TIMEOUT,   "--timeout"},
    {DOCK,  ID_K_CSV,       "--csv"},
    {DOCK,  ID_K_SHOT,      "--shot"},
    {VIO,   ID_V_ALT,       "--alt"},
    {VIO,   ID_V_SPEED,     "--speed"},
    {VIO,   ID_V_REAL,      "--real"},
    {VIO,   ID_V_WIND,      "--wind"},
    {VIO,   ID_V_STEREO,    "--stereo"},
    {VIO,   ID_V_SNOW,      "--snow"},
    {VIO,   ID_V_FRAMES,    "--frames"},
    {VIO,   ID_V_BASE,      "--no-baseline"},   // lit = no baseline run
    {VIO,   ID_V_ALIGN,     "--align"},
    {VIO,   ID_V_PLOT,      "--plot"},
    {VIO,   ID_V_PLACE,     "--place"},
    {VIO,   ID_V_SET,       "--truth"},
    {GCS,   ID_G_OSMONLY,   "--osm-only"},
    {GEOLOC, ID_L_SEEDS,    "--seeds"},
    {GEOLOC, ID_L_MEMORY,   "--memory"},
    {GEOLOC, ID_L_TEACH,    "--teach"},
    {GEOLOC, ID_L_SEASON,   "--season"},
    {GEOLOC, ID_L_SATSEASON, "--sat-season"},
    {GEOLOC, ID_L_YEARS,    "--years"},
    {GEOLOC, ID_L_SUN,      "--sun"},
    {GEOLOC, ID_L_ALT,      "--alt"},
    {GEOLOC, ID_L_CSV,      "--csv"},
    {GEOLOC, ID_L_SHOT,     "--shot"},
    {GEOLOC, ID_L_TSEASON,  "--teach-season"},
    {GEOLOC, ID_L_SIZE,     "--size"},
    {GEOLOC, ID_L_OUT,      "--out"},
    {GEOLOC, ID_L_EVERY,    "--every"},
    {GEOLOC, ID_L_QUIET,    "--quiet"},
    {GEOLOC, ID_L_MAP,      "--map"},
    {GEOLOC, ID_L_MAPLAYER, "--map-layer"},
    {GEOLOC, ID_L_CAMLAYER, "--camera-layer"},
    // Multi-state choices (connection, baud, sysid, file, speed, headless):
    // lit for any non-default, no one flag name.
    {GCS,   ID_G_TLOG,      "--tlog"},
    // Four-state (none / --shot / --video / both): lit for any, no one flag.
    {GCS,   ID_G_SHOT,      ""},
    {GCS,   ID_G_COMMANDS,  "--allow-commands"},
    {GCS,   ID_G_PSAVE,     "--params-save"},
    {GCS,   ID_G_PLOAD,     "--params-load"},
    {GCS,   ID_G_CHECK,     "--check-gnss-denied"},
    {GCS,   ID_G_OBJECTS,   "--objects"},
    {GCS,   ID_G_DETECTOR,  "--detector"},
    {GCS,   ID_G_DETSHOT,   "--shot"},
    {GCS,   ID_G_DEFAULTS,  "--defaults"},
    {MISSION, ID_M_SHOW,    "--show"},
    {DEMO,  ID_D_EMITTER,   "--no-emitter"},
    {BENCH, ID_BENCH_STEREO, "--stereo"},
    // Three-state, so the table cannot name one flag: lit for --cuda AND for
    // --no-cuda, dark only for auto, which emits nothing. Checking it against
    // a single flag would fail whichever of the two was not named.
    {DEMO,  ID_D_CUDA,      ""},
    {REPORT, ID_R_NOVETO,   "--no-veto"},
    {REPORT, ID_R_NOHOME,   "--no-homeward"},
    {REPORT, ID_R_VARY,     "--vary-goal"},
};
const int NFLAG_BTNS = int(sizeof FLAG_BTNS / sizeof *FLAG_BTNS);

void panelReport(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "how it fails, as pictures", x, 106, 0.66, INK, 2);
    txt(im, "Every other view here reports the policy as numbers, and a table "
            "cannot say", x, 128, 0.44, DIM);
    txt(im, "WHY. Six episodes came back as five rows all reading 'ran out of "
            "steps':", x, 146, 0.44, DIM);
    txt(im, "one never left the spawn, one flew the wrong way, one was still "
            "closing.", x, 164, 0.44, DIM);

    worldRow(im, bs, x, 194, ID_RW, c.rw);

    stepper(im, bs, x, 268, "first seed", std::to_string(c.rSeed0),
            ID_R_S0M, ID_R_S0P, "world instance", 100);
    stepper(im, bs, x + 150, 268, "last seed", std::to_string(c.rSeed1),
            ID_R_S1M, ID_R_S1P, nullptr, 100);
    stepper(im, bs, x + 300, 268, "steps/run", std::to_string(c.rSteps),
            ID_R_STM, ID_R_STP, "the goal must fit", 100);
    // A DETERMINISTIC POLICY GIVES ONE TRAIL PER WORLD however many times you
    // ask, and one trail says nothing about where failures cluster. Repeats
    // above 1 sample instead, which is what turns the map into a distribution.
    stepper(im, bs, x + 450, 268, "repeats", std::to_string(c.rRepeats),
            ID_R_RPM, ID_R_RPP, "runs per instance", 100);

    const int nrun = nWorldsOn(c.rw) * std::max(0, c.rSeed1 - c.rSeed0 + 1)
    // 10, NOT 5: one policy plus the NINE classical planners. This number is
    // the only warning before a 20-minute run, and it under-counted by half
    // the moment the bar stopped being four planners.
                   * std::max(1, c.rRepeats) * (c.rBaselines ? 10 : 1);
    txt(im, std::to_string(nrun) + " episodes", x + 610, 292, 0.5, INK);

    bs.push_back({cv::Rect(x, 356, 250, 36),
                  c.rDet ? "argmax (one trail each)" : "sampled (a spread)",
                  ID_R_DET, c.rDet});
    bs.push_back({cv::Rect(x + 266, 356, 250, 36),
                  c.rProgress ? "EVERY checkpoint" : "newest checkpoint",
                  ID_R_PROGRESS, c.rProgress});
    bs.push_back({cv::Rect(x + 532, 356, 210, 36),
                  c.rBaselines ? "with the 9 baselines" : "the policy alone",
                  ID_R_BASE, c.rBaselines});

    bs.push_back({cv::Rect(x, 400, 250, 36),
                  c.rRandom ? "random (the floor)" : "the trained policy",
                  ID_R_RANDOM, c.rRandom});
    bs.push_back({cv::Rect(x + 266, 400, 250, 36),
                  c.rStereo ? "Simulated stereo" : "Perfect depth",
                  ID_R_STEREO, c.rStereo});
    bs.push_back({cv::Rect(x + 532, 400, 210, 36),
                  c.rNoVeto ? "veto OFF" : "veto on", ID_R_NOVETO, c.rNoVeto});
    bs.push_back({cv::Rect(x, 444, 250, 36),
                  c.rVary ? "varied journey" : "fixed journey",
                  ID_R_VARY, c.rVary});
    // THE ONLY SETTING HERE THAT CAN MAKE A NUMBER MEANINGLESS RATHER THAN BAD.
    // g[22],g[23] say how far the aircraft is from its spawn and which way that
    // lies. A checkpoint trained before they carried signal has first-layer
    // weights on them that never saw a gradient, so scoring it with them live
    // feeds two untrained weights real numbers -- the run is noise, and it does
    // not look like noise, it looks like a bad policy.
    //
    // report reads the right answer out of the run's run.json and this button
    // is the override for a checkpoint that arrived without one (--model
    // pointing somewhere else). It does not touch the baselines: they read only
    // the per-primitive block.
    bs.push_back({cv::Rect(x + 266, 444, 250, 36),
                  c.rNoHome ? "spawn bearing OFF" : "spawn bearing on",
                  ID_R_NOHOME, c.rNoHome});

    txt(im, "Writes report.csv beside the weights and draws five panels from "
            "it: which failure is each", x, 494, 0.42, DIM);
    txt(im, "world's failure, every episode's distance-to-goal curve, where "
            "the reward went, and the", x, 512, 0.42, DIM);
    txt(im, "trails laid over the world they were flown in.", x, 530, 0.42, DIM);
    txt(im, "Redraw without flying again:  kestrel report --plot <dir>",
        x, 552, 0.42, DIM);
}

void panelMission(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "behaviour scripts for the aircraft", x, 106, 0.66, INK, 2);
    txt(im, "States and triggers: the detector sees a door, the tracker takes it, a "
            "state fires and", x, 128, 0.44, DIM);
    txt(im, "the steps you wrote fly. Written and COMPILED here; the Pi only gets the "
            ".kmb and runs", x, 146, 0.44, DIM);
    txt(im, "it in SCRIPT mode, every leg still certified by its own planner.", x, 164, 0.44, DIM);

    for (int i = 0; i < NMISSION_ACTION; ++i)
        bs.push_back({cv::Rect(x + i * 127, 184, 120, 36), MISSION_ACTION_LABEL[i],
                      ID_M_ACT + i, c.mAction == i});

    if (c.mAction == 4) {
        txt(im, "A 3D world: put a crosshair in the quad's camera view, set the throttle,",
            x, 252, 0.46, INK);
        txt(im, "and it flies along the line through the crosshair -- low in the view takes",
            x, 272, 0.46, INK);
        txt(im, "it down. Pin it to a lock to fly relative to an object. Record the moves;",
            x, 292, 0.46, INK);
        txt(im, "they export as fly crosshair / steer lines. control_playground.html.",
            x, 312, 0.46, INK);
        return;
    }
    if (c.mAction == 3) {
        txt(im, "Builds a mission from blocks -- states, triggers, move / yaw / track /",
            x, 252, 0.46, INK);
        txt(im, "approach -- and writes the .kms text. Save it into missions/ beside",
            x, 272, 0.46, INK);
        txt(im, "this exe and it appears in the list here to check, fly and compile.",
            x, 292, 0.46, INK);
        txt(im, "It opens in your browser: mission_editor.html, no install, works offline.",
            x, 324, 0.42, DIM);
        return;
    }
    txt(im, "MISSION", x, 248, 0.42, DIM);
    if (g_missions.empty())
        txt(im, "no .kms in ./, ./missions or missions/ beside the exe -- open the editor",
            x, 274, 0.44, DIM);
    for (size_t i = 0; i < g_missions.size(); ++i) {
        const int col = int(i % 2), row = int(i / 2);
        bs.push_back({cv::Rect(x + col * 380, 258 + row * 42, 370, 36),
                      fs::path(g_missions[i]).filename().string(), ID_M_FILE + int(i),
                      c.mFile == int(i)});
    }
    const int rows = std::max(1, int(g_missions.size() + 1) / 2);
    const int y = 258 + rows * 42 + 14;
    if (c.mAction == 5) {
        stepper(im, bs, x, y + 12, "runs", std::to_string(c.mRuns), ID_M_RUNS_M, ID_M_RUNS_P, nullptr, 90);
        stepper(im, bs, x + 150, y + 12, "first seed", std::to_string(c.mSeed), ID_M_SEED_M,
                ID_M_SEED_P, nullptr, 90);
        bs.push_back({cv::Rect(x + 300, y + 12, 170, 34), std::string("target: ") + SCEN_TARGET[c.mTarget],
                      ID_M_TARGET, c.mTarget != 0});
        bs.push_back({cv::Rect(x + 480, y + 12, 150, 34), c.mVideo ? "FPV videos" : "no videos",
                      ID_M_VIDEO, c.mVideo});
        bs.push_back({cv::Rect(x + 640, y + 12, 120, 34), c.mShow ? "watch live" : "no window",
                      ID_M_SHOW, c.mShow});
        bs.push_back({cv::Rect(x, y + 56, 146, 32),
                      cv::format("height %s-%s m", SCEN_ALT[c.mAlt][0], SCEN_ALT[c.mAlt][1]), ID_M_ALT, c.mAlt != 0});
        bs.push_back({cv::Rect(x + 152, y + 56, 146, 32),
                      cv::format("at %s-%s m", SCEN_DIST[c.mDist][0], SCEN_DIST[c.mDist][1]), ID_M_DIST, c.mDist != 0});
        bs.push_back({cv::Rect(x + 304, y + 56, 146, 32), cv::format("wind %s m/s", SCEN_WIND[c.mWind]),
                      ID_M_WIND, c.mWind != 0});
        bs.push_back({cv::Rect(x + 456, y + 56, 146, 32),
                      cv::format("misses %d%%", int(std::lround(std::atof(SCEN_DROP[c.mDrop]) * 100))), ID_M_DROP, c.mDrop != 0});
        bs.push_back({cv::Rect(x + 608, y + 56, 146, 32),
                      cv::format("late %d ms", std::atoi(SCEN_LAT[c.mLat]) * 50), ID_M_LAT, c.mLat != 0});
        txt(im, "Cruise from a random height; a target comes into view at a random point. Flown on the",
            x, y + 108, 0.42, DIM);
        txt(im, "real SCRIPT mode; FPV video + contact sheet per run, report.csv in scenarios/.",
            x, y + 126, 0.42, DIM);
    } else if (c.mAction == 2) {
        bs.push_back({cv::Rect(x, y, 180, 36), std::string("world: ") + MISSION_WORLD[c.mWorld],
                      ID_M_WORLD, c.mWorld != 0});
        bs.push_back({cv::Rect(x + 190, y, 180, 36), c.mLowres ? "424x240 (sees less)" : "848x480 (as flown)",
                      ID_M_LOWRES, c.mLowres});
        bs.push_back({cv::Rect(x + 380, y, 220, 36), c.mShot ? "write the pictures" : "no pictures",
                      ID_M_SHOT, c.mShot});
        if (std::string(MISSION_WORLD[c.mWorld]) == "place") {
            const bool h = c.mPlace >= 0 && c.mPlace < int(g_mapDirs.size());
            bs.push_back({cv::Rect(x + 610, y, 150, 36),
                          h ? fit(fs::path(g_mapDirs[size_t(c.mPlace)]).filename().string(), 130, 0.5)
                            : std::string("pick a folder"),
                          ID_M_PLACE, h});
        }
        txt(im, "On the aircraft's own SCRIPT mode, MissionController and voxel module. No "
                "detector in the sim:", x, y + 60, 0.42, DIM);
        txt(im, "seen/track never fire, so their else branches run. Pictures: "
                "mission_mission.png, _chase.png", x, y + 78, 0.42, DIM);
    } else if (c.mAction == 1) {
        txt(im, "Writes FILE.kmb beside it and reads it back as the Pi will. On the "
                "aircraft:", x, y + 14, 0.44, INK);
        txt(im, "kestrel --script FILE.kmb, then select SCRIPT and GO.", x, y + 34, 0.44, INK);
    } else {
        txt(im, "Every error with its line and column, then the instructions the aircraft "
                "will run.", x, y + 14, 0.44, INK);
        txt(im, "Language: onboard/docs/mission-scripts.md", x, y + 34, 0.42, DIM);
    }
}

void panelSitl(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "ArduPilot SITL as the airframe", x, 106, 0.66, INK, 2);
    txt(im, "The aircraft's own autonomy, as in demo and mission sim -- but the commands",
        x, 128, 0.44, DIM);
    txt(im, "go to ArduCopter over onboard's MAVLink backend, and the simulated D435i is",
        x, 146, 0.44, DIM);
    txt(im, c.sAp ? "rendered from ArduPilot's TRUE pose. ArduPilot SITL is started for you."
                  : "rendered from ArduPilot's TRUE pose. Start SITL first: RUN_ME_windows.txt.",
        x, 164, 0.44, DIM);

    bs.push_back({cv::Rect(x, 200, 250, 36), std::string("FC at ") + SITL_CONN[c.sConn],
                  ID_S_CONN, c.sConn != 0});
    bs.push_back({cv::Rect(x + 260, 200, 160, 36), std::string("world: ") + MISSION_WORLD[c.sWorld],
                  ID_S_WORLD, c.sWorld != 0});
    stepper(im, bs, x + 452, 200, "seed", std::to_string(c.sSeed), ID_S_SEED_M, ID_S_SEED_P,
            nullptr, 90);
    bs.push_back({cv::Rect(x, 250, 160, 36), std::string("fly ") + SITL_SECS[c.sSecs] + " s",
                  ID_S_SECS, c.sSecs != 1});
    bs.push_back({cv::Rect(x + 170, 250, 160, 36), std::string("height ") + SITL_ALT[c.sAlt] + " m",
                  ID_S_ALT, c.sAlt != 0});
    bs.push_back({cv::Rect(x + 340, 250, 200, 36),
                  std::string("SITL speedup x") + SITL_SPEED[c.sSpeed], ID_S_SPEED, c.sSpeed != 0});
    if (c.sSortie || c.tourVio())  // the sorties are ArduPilot's own flying: the wind they fly in here instead
        bs.push_back({cv::Rect(x + 550, 250, 210, 36),
                      c.sWind ? std::string("wind ") + SITL_WIND[c.sWind] + " m/s, gusting" : std::string("no wind"),
                      ID_S_WIND, c.sWind != 0});
    else
        bs.push_back({cv::Rect(x + 550, 250, 210, 36), c.sOa ? "ArduPilot flies legs" : "the Pi flies legs",
                      ID_S_OA, c.sOa});
    const bool haveScript = c.sScript >= 0 && c.sScript < int(g_missions.size());
    if (c.sSortie == 2) {        // the revisit flies no script: its VIO's heading and scale here instead
        bs.push_back({cv::Rect(x, 300, 175, 36), c.sVioOwnHdg ? "heading: VIO's own" : "heading: compass",
                      ID_S_VIOHDG, c.sVioOwnHdg});
        bs.push_back({cv::Rect(x + 185, 300, 175, 36), c.sVioNoScale ? "scale: raw" : "scale: IMU-checked",
                      ID_S_VIOSCALE, c.sVioNoScale});
    } else
        bs.push_back({cv::Rect(x, 300, 360, 36),
                      haveScript ? "script: " + fs::path(g_missions[size_t(c.sScript)]).filename().string()
                                 : std::string("AUTONOMY (no script)"),
                      ID_S_SCRIPT, haveScript});
    bs.push_back({cv::Rect(x + 370, 300, 180, 36), c.sLowres ? "424x240 (sees less)" : "848x480 (as flown)",
                  ID_S_LOWRES, c.sLowres});
    bs.push_back({cv::Rect(x + 560, 300, 200, 36),
                  c.sEst == 4 ? "no GPS: belly VIO" : c.sEst == 3 ? "no GPS: SLAM + IMU" : c.sEst == 2 ? "no GPS: ORB-SLAM3"
                  : c.sEst == 1 ? "no GPS: VIO" : "FC on SITL's GPS",
                  ID_S_VIO, c.sEst != 0});
    bs.push_back({cv::Rect(x, 350, 250, 36), c.sKeep ? "fly on through contact" : "first contact ends it",
                  ID_S_KEEP, c.sKeep});
    bs.push_back({cv::Rect(x + 260, 350, 140, 36), c.sCsv ? "sitl.csv row" : "no csv", ID_S_CSV, c.sCsv});
    bs.push_back({cv::Rect(x + 410, 350, 190, 36), c.sShot ? "write the pictures" : "no pictures",
                  ID_S_SHOT, c.sShot});
    bs.push_back({cv::Rect(x + 610, 350, 150, 36), c.sRealtime ? "real time" : "soft lockstep",
                  ID_S_RT, c.sRealtime});
    if (c.trip()) {
        bs.push_back({cv::Rect(x, 400, 82, 36), c.sNoAhead ? "no stop" : "stops", ID_S_AHEAD, c.sNoAhead});
        bs.push_back({cv::Rect(x + 89, 400, 82, 36), c.sLean ? "lean aid" : "no lean", ID_S_LEAN, c.sLean});
        bs.push_back({cv::Rect(x + 178, 400, 82, 36), c.sPiProg ? "Pi's own" : "built in", ID_S_PIPROG, c.sPiProg});
    } else bs.push_back({cv::Rect(x, 400, 260, 36),
                  c.sPrxHold ? "ring held on the ground" : "ring live on the ground",
                  ID_S_PRX, c.sPrxHold});
    // BREAK SOMETHING mid-flight and judge it (--fault; nav-sim/sitl/ci_faults.sh).
    if (c.trip() && !c.sFault)
        bs.push_back({cv::Rect(x + 270, 400, 300, 36), c.sTFault ? std::string(SITL_TFAULT_NAME[c.sTFault]) + ", 60 s out"
                                                                 : std::string(SITL_TFAULT_NAME[0]), ID_S_TFAULT, c.sTFault != 0});
    else bs.push_back({cv::Rect(x + 270, 400, 300, 36),
                  c.sFault ? std::string("fault: ") + SITL_FAULT[c.sFault] + " at 20 s" : std::string("no fault"),
                  ID_S_FAULT, c.sFault != 0});
    if (!c.sFault && c.sSortie)
        bs.push_back({cv::Rect(x + 580, 400, 180, 36), c.sIdeal ? "sensors: ideal" : "sensors: real",
                      ID_S_SENSORS, c.sIdeal});
    else if (!c.sFault && c.tourVio())
        bs.push_back({cv::Rect(x + 580, 400, 180, 36), c.sTourReal ? "sensors: real" : "sensors: ideal",
                      ID_S_SENSORS, c.sTourReal});
    if (c.sFault) {
        bs.push_back({cv::Rect(x + 580, 400, 180, 36), std::string("safe within ") + SITL_FLIMIT[c.sFaultLimit] + " s",
                      ID_S_FLIMIT, c.sFaultLimit != 1});
        bs.push_back({cv::Rect(x + 270, 446, 300, 36),
                      c.sFaultWhen == 2 ? "strikes while it hovers" : c.sFaultWhen == 1 ? "strikes mid-leg"
                                                                        : "strikes when the fault says",
                      ID_S_FWHEN, c.sFaultWhen != 0});
    } else {
        // SORTIES ARDUPILOT FLIES (kestrel_sortie.hpp), in the fault's place --
        // a fault is not part of either: the mission from the ground station
        // (photos of cars), or GNSS-denied, find the learned spot by camera.
        bs.push_back({cv::Rect(x + 270, 446, 180, 36), SITL_SORTIE[c.sSortie], ID_S_SORTIE, c.sSortie != 0});
        if (c.sSortie == 2)
            bs.push_back({cv::Rect(x + 455, 446, 120, 36), SITL_TRIP_NAME[c.sTrip], ID_S_TRIP, c.sTrip != 0});
        else if (c.sEst == 4 && (c.sSortie || c.sDock >= 1))   // no GPS and a box: who finds it
            bs.push_back({cv::Rect(x + 455, 446, 120, 36), c.sNoSearch ? "no box search" : "finds the box", ID_S_HSEARCH,
                          !c.sNoSearch});
    }
    // DRONE IN A BOX (--dock; start SITL with kestrel_dock.parm too) and the
    // whole sortie filmed (--video).
    // Four states: no dock; a short patrol round it; a ~180 m tour of the town
    // (--tour); the tour with a drone flying into its track (--intruder).
    // In the region the tour is the woods and the town.
    const bool region = std::string(MISSION_WORLD[c.sWorld]) == "region";
    const char* const DOCKS[4] = {"no dock", "dock: patrol, land in the box",
                                  region ? "dock: woods and town" : "dock: a tour of the town", "dock: tour + an intruder"};
    // ARDUPILOT ITSELF: started by kestrel (the SITL it carries), or one that
    // is already running; and where it takes off.
    bs.push_back({cv::Rect(x, 446, 260, 36), c.sAp ? "start ArduPilot SITL" : "SITL already running", ID_S_AP,
                  c.sAp});
    // ArduPilot's own Windows SITL, fetched once into ardupilot\ (an action,
    // like train's install: it runs at once, in the console).
    bs.push_back({cv::Rect(x + 580, 446, 180, 36), "get ArduPilot SITL", ID_S_GETAP, false});
    if (std::string(MISSION_WORLD[c.sWorld]) == "place") {
        // A PLACE: the world built from this map folder, and SITL's home on it.
        const bool h = c.sHome >= 0 && c.sHome < int(g_mapDirs.size());
        bs.push_back({cv::Rect(x + 580, 200, 180, 36),
                      h ? fit("place: " + fs::path(g_mapDirs[size_t(c.sHome)]).filename().string(), 160, 0.5)
                        : std::string("place: pick a folder"),
                      ID_S_PLACE, h});
    } else if (c.sAp) {
        const bool h = c.sHome >= 0 && c.sHome < int(g_mapDirs.size());
        bs.push_back({cv::Rect(x + 580, 200, 180, 36),
                      h ? fit("home: " + fs::path(g_mapDirs[size_t(c.sHome)]).filename().string(), 160, 0.5)
                        : std::string("home: SITL's own"),
                      ID_S_HOME, h});
    }
    bs.push_back({cv::Rect(x, 492, 200, 36), DOCKS[c.sDock], ID_S_DOCK, c.sDock != 0});
    if (c.sSortie == 2)            // the revisit has no GNSS at all: its VIO's depth model goes here instead
        bs.push_back({cv::Rect(x + 210, 492, 180, 36), c.sVioFused ? "VIO depth: fused" : "VIO depth: plane",
                      ID_S_VIODEPTH, c.sVioFused});
    else if (c.trip())             // nor has the station's trip on the VIO: its battery
        bs.push_back({cv::Rect(x + 210, 492, 180, 36), c.sBatt ? std::string("battery ") + SITL_BATT[c.sBatt] + " mAh"
                                                               : std::string("battery: 6000 mAh"), ID_S_BATT, c.sBatt != 0});
    else
        bs.push_back({cv::Rect(x + 210, 492, 180, 36),
                      c.sGps ? std::string("GNSS drift ") + SITL_GPS[c.sGps] + " m" : std::string("GNSS drift: default"),
                      ID_S_GPS, c.sGps != 0});
    bs.push_back({cv::Rect(x + 400, 492, 190, 36), c.sVideo == 0 ? "no video"
                  : c.sVideo == 1 ? "record: film look" : c.sVideo == 2 && !c.sSortie ? "record: film + blocks"
                                                                                       : "record: blocks look",
                  ID_S_VIDEO, c.sVideo != 0});
    // THE FLIGHT'S MAP for the ground station (--gcs-map): the world from above
    // with the dock, take-off at SITL's home -- the GCS tab finds sitl_map.
    bs.push_back({cv::Rect(x + 600, 492, 180, 36), c.sGcsMap ? "map for the GCS" : "no GCS map", ID_S_GCSMAP,
                  c.sGcsMap});

    txt(im, "Scored as everything here is: metres flown before a collision, the "
            "collision, net", x, 542, 0.42, DIM);
    txt(im, "displacement and cells. SITL knows nothing of the walls, so contact is "
            "judged against the", x, 560, 0.42, DIM);
    txt(im, "true voxels and proximity goes to ArduPilot's own avoidance. Contact cuts "
            "the motors.", x, 578, 0.42, DIM);
    txt(im, "Pictures: sitl_mission.png, _chase.png, _depth.png. The script button "
            "cycles ./missions.", x, 604, 0.42, DIM);
    txt(im, "No GPS: start SITL with nav-sim/sitl/kestrel_vio.parm too; the VIO (or "
            "ORB-SLAM3, via a", x, 630, 0.42, DIM);
    txt(im, "running kestrel-orbslam --fast 12 5) is then all ArduPilot navigates on. "
            "Lockstep slows SITL", x, 648, 0.42, DIM);
    txt(im, "(SIM_SPEEDUP) to what this machine renders, so no frame is late.",
        x, 666, 0.42, DIM);
    txt(im, c.sOa ? "ArduPilot flies legs: start SITL with nav-sim/sitl/kestrel_oa.parm too (BendyRuler)."
                  : "'ArduPilot flies legs': its own planner, on kestrel's depth, instead of the Pi.",
        x, 692, 0.42, c.sOa ? cv::Scalar(60, 170, 235) : DIM);
}

void panelDock(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "Drone in a box, on ArduPilot SITL", x, 106, 0.66, INK, 2);
    txt(im, "Take off from the dock, fly out, come home on DRIFTED GNSS, and land back in the box",
        x, 128, 0.44, DIM);
    txt(im, "with ArduPilot's precision landing steered by ONE downward camera's fix on the pad's",
        x, 146, 0.44, DIM);
    txt(im, "marker. The rim and the pushers are judged on SITL's true position.", x, 164, 0.44, DIM);

    bs.push_back({cv::Rect(x, 200, 250, 36), std::string("FC at ") + SITL_CONN[c.dConn], ID_K_CONN, c.dConn != 0});
    stepper(im, bs, x + 262, 200, "seed", std::to_string(c.dSeed), ID_K_SEED_M, ID_K_SEED_P, nullptr, 90);
    bs.push_back({cv::Rect(x + 500, 200, 260, 36),
                  c.dCamera ? "camera -> precision landing" : "no camera: GNSS alone", ID_K_CAMERA, !c.dCamera});
    bs.push_back({cv::Rect(x, 250, 180, 36), std::string("out ") + DOCK_OUT[c.dOut] + " m", ID_K_OUT, c.dOut != 0});
    bs.push_back({cv::Rect(x + 190, 250, 180, 36), std::string("cruise ") + DOCK_ALT[c.dAlt] + " m", ID_K_ALT, c.dAlt != 0});
    bs.push_back({cv::Rect(x + 380, 250, 180, 36), std::string("hold at ") + DOCK_APPROACH[c.dApproach] + " m",
                  ID_K_APPROACH, c.dApproach != 0});
    bs.push_back({cv::Rect(x + 570, 250, 190, 36), std::string("GNSS drift ") + DOCK_GPS[c.dGps] + " m", ID_K_GPS,
                  c.dGps != 0});
    bs.push_back({cv::Rect(x, 300, 180, 36), std::string("wind ") + DOCK_WIND[c.dWind] + " m/s", ID_K_WIND, c.dWind != 0});
    bs.push_back({cv::Rect(x + 190, 300, 210, 36), DOCK_SUN_LABEL[c.dSun], ID_K_SUN, c.dSun != 0});
    bs.push_back({cv::Rect(x + 410, 300, 170, 36),
                  c.dBoxYaw ? std::string("box at ") + DOCK_BOXYAW[c.dBoxYaw] + " deg" : std::string("box from seed"),
                  ID_K_BOXYAW, c.dBoxYaw != 0});
    bs.push_back({cv::Rect(x + 590, 300, 170, 36), DOCK_RADIUS_LABEL[c.dRadius], ID_K_RADIUS, c.dRadius != 0});
    bs.push_back({cv::Rect(x, 350, 180, 36), std::string("camera ") + DOCK_FPS[c.dFps] + " fps", ID_K_FPS, c.dFps != 0});
    bs.push_back({cv::Rect(x + 190, 350, 180, 36), std::string("give up at ") + DOCK_TIMEOUT[c.dTimeout] + " s",
                  ID_K_TIMEOUT, c.dTimeout != 0});
    bs.push_back({cv::Rect(x + 380, 350, 180, 36), c.dCsv ? "dock.csv row" : "no csv", ID_K_CSV, c.dCsv});
    bs.push_back({cv::Rect(x + 570, 350, 190, 36), c.dShot ? "write the pictures" : "no pictures", ID_K_SHOT, c.dShot});

    txt(im, "Start SITL with nav-sim/sitl/kestrel_dock.parm too (precision landing on, PLND_TYPE 1;", x, 410, 0.42, DIM);
    txt(im, "RUN_ME_windows.txt, DOCK). nav-sim/sitl/ci_dock.sh runs seeds with and without the camera.",
        x, 428, 0.42, DIM);
    txt(im, "DOCKED = inside the box, the rotors never touched the rim, and the pushers could square", x, 454, 0.42,
        DIM);
    txt(im, "it onto the contacts. Pictures: dock_top.png, and what the camera saw at 8, 3 and 1 m.", x, 472, 0.42,
        DIM);
    txt(im, "The marker: navcore/fiducial.hpp -- a big code readable from ~15 m, a small one nested in", x, 498,
        0.42, DIM);
    txt(im, "its centre for the last metre. Results: nav-sim/docs/dock.md.", x, 516, 0.42, DIM);
}

void panelGeoloc(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "Fly home without GNSS, on what the ground looks like", x, 106, 0.66, INK, 2);
    txt(im, "A belly camera matched against SATELLITE imagery and against places LEARNED on",
        x, 128, 0.44, DIM);
    txt(im, "earlier flights -- home at every height of the climb out. A teach flight with GNSS,",
        x, 146, 0.44, DIM);
    txt(im, "then a test flight that loses it far out and steers home on VIO + map fixes.",
        x, 164, 0.44, DIM);

    stepper(im, bs, x, 200, "seed", std::to_string(c.loSeed), ID_L_SEED_M, ID_L_SEED_P, nullptr, 90);
    bs.push_back({cv::Rect(x + 230, 200, 150, 36), std::string(GEO_SEEDS[c.loSeeds]) + (c.loSeeds ? " seeds" : " seed"),
                  ID_L_SEEDS, c.loSeeds != 0});
    bs.push_back({cv::Rect(x + 390, 200, 230, 36), GEO_MEMORY_LABEL[c.loMemory],
                  ID_L_MEMORY, c.loMemory != 0});
    bs.push_back({cv::Rect(x + 630, 200, 130, 36), std::string("teach x") + GEO_TEACH[c.loTeach],
                  ID_L_TEACH, c.loTeach != 1});
    bs.push_back({cv::Rect(x, 250, 200, 36), std::string("flight: ") + GEO_SEASON[c.loSeason],
                  ID_L_SEASON, c.loSeason != 0});
    bs.push_back({cv::Rect(x + 210, 250, 220, 36), std::string("satellite: ") + GEO_SEASON[c.loSatSeason],
                  ID_L_SATSEASON, c.loSatSeason != 0});
    bs.push_back({cv::Rect(x + 440, 250, 320, 36),
                  std::string("satellite ") + GEO_YEARS[c.loYears] + (c.loYears == 1 ? " year older" : " years older"),
                  ID_L_YEARS, c.loYears != 1});
    bs.push_back({cv::Rect(x, 300, 220, 36), GEO_SUN_LABEL[c.loSun], ID_L_SUN, c.loSun != 0});
    bs.push_back({cv::Rect(x + 230, 300, 170, 36), std::string("cruise ") + GEO_ALT[c.loAlt] + " m",
                  ID_L_ALT, c.loAlt != 1});
    bs.push_back({cv::Rect(x + 410, 300, 160, 36), c.loCsv ? "geoloc.csv row" : "no csv", ID_L_CSV, c.loCsv});
    bs.push_back({cv::Rect(x + 580, 300, 180, 36), c.loShot ? "write the pictures" : "no pictures",
                  ID_L_SHOT, c.loShot});

    bs.push_back({cv::Rect(x, 350, 200, 36),
                  c.loTeachSeason ? std::string("teach: ") + GEO_SEASON[c.loTeachSeason - 1] : std::string("teach: as flight"),
                  ID_L_TSEASON, c.loTeachSeason != 0});
    bs.push_back({cv::Rect(x + 210, 350, 150, 36), std::string("area ") + GEO_SIZE[c.loSize] + " m",
                  ID_L_SIZE, c.loSize != 0});
    bs.push_back({cv::Rect(x + 370, 350, 200, 36), std::string("GNSS lost ") + GEO_OUT[c.loOut] + " m out",
                  ID_L_OUT, c.loOut != 0});
    bs.push_back({cv::Rect(x + 580, 350, 180, 36), std::string("a frame every ") + GEO_EVERY[c.loEvery] + " s",
                  ID_L_EVERY, c.loEvery != 0});
    // REAL IMAGERY: a map folder found here (kestrel gcs --fetch-map DIR).
    const bool haveMap = c.loMap >= 0 && c.loMap < int(g_mapDirs.size());
    bs.push_back({cv::Rect(x, 400, 300, 36),
                  haveMap ? "ground: " + fs::path(g_mapDirs[size_t(c.loMap)]).filename().string()
                          : std::string("ground: procedural landscape"),
                  ID_L_MAP, haveMap});
    if (haveMap) {
        bs.push_back({cv::Rect(x + 310, 400, 220, 36),
                      c.loMapLayer ? "memory: 2nd sharpest" : "memory: sharpest layer", ID_L_MAPLAYER, c.loMapLayer != 0});
        bs.push_back({cv::Rect(x + 540, 400, 220, 36),
                      c.loCamLayer ? "camera: same pixels" : "camera: another layer", ID_L_CAMLAYER, c.loCamLayer != 0});
    }
    bs.push_back({cv::Rect(x, 450, 200, 36), c.loQuiet ? "summary only" : "log every event", ID_L_QUIET, c.loQuiet});

    txt(im, "Scored on where it LANDS against home, on VIO alone and with the map, and on WRONG",
        x, 512, 0.42, DIM);
    txt(im, "fixes the estimate took in (exit 7 if any): a wrong fix is worse than none -- it flies",
        x, 530, 0.42, DIM);
    txt(im, "the aircraft confidently to the wrong place. Seasons, sun and years are what break it.",
        x, 548, 0.42, DIM);
    txt(im, haveMap ? "Real imagery: memory from one layer, the camera seeing another. Flat; home is the centre."
                    : "Ground: a map folder found here (kestrel gcs --fetch-map) flies over REAL imagery instead.",
        x, 574, 0.42, haveMap ? cv::Scalar(60, 170, 235) : DIM);
    txt(im, "Pictures: geoloc_map.png (truth, estimates, every fix), geoloc_frame.png. Results:",
        x, 600, 0.42, DIM);
    txt(im, "nav-sim/docs/geoloc.md. The localiser is navcore's: the one the Pi would run.",
        x, 618, 0.42, DIM);
}

void panelVio(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "The other VIO systems: datasets they read, and their scores", x, 106, 0.66, INK, 2);
    txt(im, "A flight of the downward camera over a world -- or your own place -- written as a EuRoC",
        x, 128, 0.44, DIM);
    txt(im, "dataset: images, a 200 Hz IMU, the truth, and configs for ORB-SLAM3, OpenVINS, VINS-Fusion,",
        x, 146, 0.44, DIM);
    txt(im, "Basalt and slam-rs. Then every trajectory put beside it scored against the truth.",
        x, 164, 0.44, DIM);
    static const char* const ACT[2] = {"export a dataset", "score trajectories"};
    for (int i = 0; i < 2; ++i)
        bs.push_back({cv::Rect(x + i * 230, 200, 220, 36), ACT[i], ID_V_ACT + i, c.vAction == i});
    if (c.vAction == 0) {
        bs.push_back({cv::Rect(x, 262, 200, 36), c.vWorld ? "world: a place" : "world: region",
                      ID_V_WORLD, c.vWorld != 0});
        if (c.vWorld == 1) {
            const bool h = c.vPlace >= 0 && c.vPlace < int(g_mapDirs.size());
            bs.push_back({cv::Rect(x + 210, 262, 300, 36),
                          h ? fit("place: " + fs::path(g_mapDirs[size_t(c.vPlace)]).filename().string(), 280, 0.5)
                            : std::string("place: pick a map folder"),
                          ID_V_PLACE, h});
        } else {
            stepper(im, bs, x + 210, 262, "seed", std::to_string(c.vSeed), ID_V_SEED_M, ID_V_SEED_P, nullptr, 90);
        }
        bs.push_back({cv::Rect(x, 312, 160, 36), std::string("height ") + VIO_ALT[c.vAlt] + " m", ID_V_ALT, c.vAlt != 0});
        bs.push_back({cv::Rect(x + 170, 312, 160, 36), std::string("speed ") + VIO_SPEED[c.vSpeed] + " m/s",
                      ID_V_SPEED, c.vSpeed != 0});
        bs.push_back({cv::Rect(x + 340, 312, 200, 36), c.vReal ? "camera: real (rolling)" : "camera: ideal",
                      ID_V_REAL, c.vReal});
        bs.push_back({cv::Rect(x + 550, 312, 210, 36),
                      c.vWind ? std::string("wind ") + VIO_WIND[c.vWind] + " m/s" : std::string("no wind"),
                      ID_V_WIND, c.vWind != 0});
        bs.push_back({cv::Rect(x, 362, 200, 36), c.vStereo ? "stereo pair" : "one camera", ID_V_STEREO, c.vStereo});
        bs.push_back({cv::Rect(x + 210, 362, 200, 36),
                      c.vFrames ? std::string("first ") + VIO_FRAMES[c.vFrames] + " frames" : std::string("the whole trip"),
                      ID_V_FRAMES, c.vFrames != 0});
        bs.push_back({cv::Rect(x + 420, 362, 240, 36), c.vBase ? "with our VIO's run" : "no baseline run",
                      ID_V_BASE, !c.vBase});
        bs.push_back({cv::Rect(x, 412, 200, 36), c.vSnow ? "snow on the ground" : "summer", ID_V_SNOW, c.vSnow});
        txt(im, "Into " + vioOut(c) + "/: mav0/cam0 (20 Hz), imu0 (200 Hz, EuRoC's noise), the truth,",
            x, 482, 0.42, DIM);
        txt(im, "configs/ and README.txt with each system's command line. 12 s of wiggle first, so a VIO",
            x, 500, 0.42, DIM);
        txt(im, "can initialise. Stereo for Basalt. The flight is the revisit trip: out and back to the spot.",
            x, 518, 0.42, DIM);
    } else {
        const bool h = c.vSet >= 0 && c.vSet < int(g_vioSets.size());
        bs.push_back({cv::Rect(x, 262, 494, 36),
                      h ? fit("dataset: " + g_vioSets[size_t(c.vSet)], 474, 0.5) : std::string("dataset: none here yet"),
                      ID_V_SET, h});
        if (h) {        // nothing to score: nothing to choose about scoring it
            bs.push_back({cv::Rect(x, 312, 170, 36), std::string("align: ") + VIO_ALIGN[c.vAlign], ID_V_ALIGN,
                          c.vAlign != 0});
            bs.push_back({cv::Rect(x + 180, 312, 210, 36), c.vPlot ? "draw the tracks" : "numbers only", ID_V_PLOT,
                          c.vPlot});
        }
        txt(im, "Every trajectory in the folder is scored: ours (est_kestrel_*.tum) and any other system's", x, 380,
            0.42, DIM);
        txt(im, "put beside it -- a .tum, ORB-SLAM3's f_*.txt, slam-rs's .csv (read by its column names).",
            x, 398, 0.42, DIM);
        txt(im, "ATE after aligning what a VIO cannot observe (posyaw; sim3 adds scale for mono without an",
            x, 424, 0.42, DIM);
        txt(im, "IMU), and the error at the END with only the first 10 s aligned: back at the spot, how far", x, 442,
            0.42, DIM);
        txt(im, "off does it think it is.", x, 460, 0.42, DIM);
    }
}

void panelGcs(cv::Mat& im, std::vector<Btn>& bs, const Cfg& c) {
    const int x = 266;
    txt(im, "A MAVLink ground station for ArduPilot", x, 106, 0.66, INK, 2);
    txt(im, "HUD, a map (local, GPS or 3D), EKF / GNSS / battery, pre-arm failures, messages and",
        x, 128, 0.44, DIM);
    txt(im, "the companion's K line, and commands when you allow them: onboard's own MAVLink",
        x, 146, 0.44, DIM);
    txt(im, "codec (onboard/docs/GCS_PLAN.md). Start SITL first: RUN_ME_windows.txt.",
        x, 164, 0.44, DIM);

    auto name = [](const std::string& p) { return fs::path(p).filename().string(); };
    bs.push_back({cv::Rect(x, 196, 160, 36), "live link", ID_G_SRC + 0, c.gSrc == 0});
    bs.push_back({cv::Rect(x + 170, 196, 170, 36), "replay a .tlog", ID_G_SRC + 1, c.gSrc == 1});
    bs.push_back({cv::Rect(x + 350, 196, 160, 36), "fetch a map", ID_G_SRC + 2, c.gSrc == 2});
    bs.push_back({cv::Rect(x + 520, 196, 170, 36), "map objects", ID_G_SRC + 3, c.gSrc == 3});

    if (c.gSrc == 3) {
        bs.push_back({cv::Rect(x, 246, 300, 36), GCS_OBJACT_LABEL[c.gObjAct], ID_G_OBJACT, c.gObjAct != 0});
        if (c.gObjAct == 2 || c.gObjAct == 3) {
            const bool haveMap = c.gMapDir >= 0 && c.gMapDir < int(g_mapDirs.size());
            bs.push_back({cv::Rect(x, 296, 380, 36),
                          haveMap ? "folder: " + name(g_mapDirs[size_t(c.gMapDir)]) : std::string("no map folder"),
                          ID_G_MAPDIR, haveMap});
            bs.push_back({cv::Rect(x, 346, 170, 36), std::string("squares ") + GCS_SQUARES[c.gSquares], ID_G_SQUARES,
                          c.gSquares != 0});
            bs.push_back({cv::Rect(x + 180, 346, 190, 36), std::string("tolerance ") + GCS_TOL[c.gTol] + " m",
                          ID_G_TOL, c.gTol != 0});
            if (c.gObjAct == 2)
                bs.push_back({cv::Rect(x + 380, 346, 260, 36),
                              c.gScoreDefaults ? "the default rules" : "the folder's own rules", ID_G_DEFAULTS,
                              c.gScoreDefaults});
            const int ty = 412;
            if (c.gObjAct == 2) {
                txt(im, "The classic rules on the folder's imagery, scored against what is MAPPED there:", x, ty, 0.42, DIM);
                txt(im, "OpenStreetMap's roads and buildings (fetched with the map), or a synthetic world's truth.",
                    x, ty + 18, 0.42, DIM);
                txt(im, "Buildings one to one, paved roads by area, within the tolerance. Where the map is", x,
                    ty + 36, 0.42, DIM);
                txt(im, "incomplete a right find counts as wrong: precision is a lower bound.", x, ty + 54, 0.42, DIM);
            } else {
                txt(im, "TUNES the classic rules to this folder's imagery: a search over their cut-offs (asphalt's",
                    x, ty, 0.42, DIM);
                txt(im, "brightness and colour, shadows, roofs) on half the squares against the map, reported on",
                    x, ty + 18, 0.42, DIM);
                txt(im, "the OTHER half, kept in the folder's classic.txt only if better there. DETECT then", x,
                    ty + 36, 0.42, DIM);
                txt(im, "uses it. Minutes, on this machine; nothing is sent anywhere.", x, ty + 54, 0.42, DIM);
            }
        } else if (c.gObjAct == 0) {
            const bool haveMap = c.gMapDir >= 0 && c.gMapDir < int(g_mapDirs.size());
            bs.push_back({cv::Rect(x, 296, 380, 36),
                          haveMap ? "folder: " + name(g_mapDirs[size_t(c.gMapDir)]) : std::string("no map folder"),
                          ID_G_MAPDIR, haveMap});
            bs.push_back({cv::Rect(x, 346, 520, 36),
                          c.gDetector ? "model: " + name(detectorName(c.gDetector)) : std::string("classic rules"),
                          ID_G_DETECTOR, c.gDetector != 0});
            bs.push_back({cv::Rect(x + 530, 346, 180, 36), c.gDetShot ? "write detect.png" : "no picture",
                          ID_G_DETSHOT, c.gDetShot});
            txt(im, "The whole folder's area, cut into squares of its sharpest imagery and read by the",
                x, 412, 0.42, DIM);
            txt(im, "detector; buildings, cars, roads, trees and water saved to FOLDER/objects/objects.geojson",
                x, 430, 0.42, DIM);
            txt(im, "(any GIS opens it). Squares with no imagery are saved as NOT LOOKED AT, never as empty.",
                x, 448, 0.42, DIM);
            txt(im, "In the station: the GPS tab's DETECT draws a box and scans it as you watch; OBJECTS",
                x, 474, 0.42, DIM);
            txt(im, "draws what is saved. Models: aerial .onnx beside the exe or in models/ (YOLOv8/11).",
                x, 492, 0.42, DIM);
            txt(im, "'classic rules' is built in, and scored in nav-sim/docs/map_detect.md.", x, 510, 0.42, DIM);
        } else {
            bs.push_back({cv::Rect(x, 296, 200, 36), std::string("world: ") + SYNTH_WORLD[c.gSynthWorld],
                          ID_G_SYNTHW, c.gSynthWorld != 0});
            bs.push_back({cv::Rect(x + 210, 296, 120, 36), std::string("seed ") + SYNTH_SEED[c.gSynthSeed],
                          ID_G_SYNTHSEED, c.gSynthSeed != 0});
            txt(im, "A simulated world rendered from straight above into the tiles a fetch writes, placed",
                x, 362, 0.42, DIM);
            txt(im, "at SITL's home: the GPS map, DETECT and OBJECTS can be tried with no internet, and a",
                x, 380, 0.42, DIM);
            txt(im, "SITL flight appears over it. Not a place on earth -- its legend says so.", x, 398, 0.42, DIM);
        }
        return;
    }

    if (c.gSrc == 2) {
        const bool tlogArea = c.gAt > 0 && c.gAt <= int(g_tlogs.size());
        bs.push_back({cv::Rect(x, 246, 520, 36),
                      tlogArea ? "home in " + name(g_tlogs[size_t(c.gAt - 1)])
                               : std::string("around SITL's home (CMAC)"),
                      ID_G_AT, tlogArea});
        bs.push_back({cv::Rect(x + 530, 246, 150, 36), std::string("radius ") + GCS_RADIUS[c.gRadius] + " km",
                      ID_G_RADIUS, c.gRadius != 1});
        bs.push_back({cv::Rect(x, 296, 220, 36), c.gHires == 0 ? "sharp layer: Esri" : "no sharp layer",
                      ID_G_HIRES, c.gHires != 0});
        if (c.gHires == 0)
            bs.push_back({cv::Rect(x + 230, 296, 190, 36), std::string("sharp to zoom ") + GCS_HIRESZ[c.gHiresZoom],
                          ID_G_HIRESZ, c.gHiresZoom != 1});
        bs.push_back({cv::Rect(x + 430, 296, 270, 36), GCS_CHANGES_LABEL[c.gChanges], ID_G_CHANGES, c.gChanges != 0});
        const bool haveO = c.gOrtho >= 0 && c.gOrtho < int(g_tifs.size());
        const bool haveD = c.gDsm >= 0 && c.gDsm < int(g_tifs.size());
        bs.push_back({cv::Rect(x, 346, 520, 36),
                      haveO ? "ortho: " + name(g_tifs[size_t(c.gOrtho)]) : std::string("no orthophoto of yours"),
                      ID_G_ORTHO, haveO});
        bs.push_back({cv::Rect(x, 396, 520, 36),
                      haveD ? "DSM: " + name(g_tifs[size_t(c.gDsm)]) : std::string("no surface model of yours"),
                      ID_G_DSM, haveD});
        // OSM ONLY, into a folder fetched before: its roads, buildings and land
        // use (what `sitl --place` builds from) without fetching the imagery again.
        {
            const bool o = c.gOsmOnly >= 0 && c.gOsmOnly < int(g_mapDirs.size());
            bs.push_back({cv::Rect(x + 530, 346, 230, 86),
                          o ? fit("OSM only into " + name(g_mapDirs[size_t(c.gOsmOnly)]), 210, 0.5)
                            : std::string("whole new folder"),
                          ID_G_OSMONLY, o});
        }
        txt(im, "Into " + fetchDir(c.gAt) + "/: the newest CLEAR Sentinel-2 pass (10 m, free), the sharp",
            x, 462, 0.42, DIM);
        txt(im, "older layer, elevation for 3D, and outlines where the fresh pass and the older picture",
            x, 480, 0.42, DIM);
        txt(im, "disagree. Your OpenDroneMap .tif files appear above when they sit beside the exe.",
            x, 498, 0.42, DIM);
        txt(im, "Needs a python with rasterio, numpy and pillow; if none has them it prints the pip line.",
            x, 524, 0.42, DIM);
        txt(im, "Then: live link or replay, 'map: gps' or '3d', and pick the folder.", x, 542, 0.42, DIM);
        return;
    }
    if (c.gSrc == 0) {
        bs.push_back({cv::Rect(x, 246, 260, 36), std::string("link ") + GCS_CONN[c.gConn], ID_G_CONN,
                      c.gConn != 0});
        bs.push_back({cv::Rect(x + 270, 246, 200, 36),
                      std::string("radio baud ") + GCS_BAUD[c.gBaud], ID_G_BAUD, c.gBaud != 0});
        bs.push_back({cv::Rect(x + 480, 246, 150, 36), c.gTlog ? "log gcs.tlog" : "no log",
                      ID_G_TLOG, c.gTlog});
    } else {
        const bool have = c.gFile < int(g_tlogs.size());
        bs.push_back({cv::Rect(x, 246, 520, 36),
                      have ? "file: " + name(g_tlogs[size_t(c.gFile)]) : std::string("no .tlog found"),
                      ID_G_FILE, have});
        bs.push_back({cv::Rect(x + 530, 246, 200, 36),
                      std::string(c.gSpeed == 3 ? "speed: flat out" : "speed x") +
                          (c.gSpeed == 3 ? "" : GCS_SPEED[c.gSpeed]),
                      ID_G_SPEED, c.gSpeed != 0});
    }
    bs.push_back({cv::Rect(x, 296, 150, 36), std::string("our sysid ") + GCS_SYSID[c.gSysid], ID_G_SYSID,
                  c.gSysid != 0});
    bs.push_back({cv::Rect(x + 160, 296, 210, 36),
                  c.gHeadless ? std::string("no window, ") + GCS_HEADLESS[c.gHeadless] + " s" : "open the window",
                  ID_G_HEADLESS, c.gHeadless != 0});
    static const char* const GCS_PIC[4] = {"no picture", "gcs.png", "gcs.mp4", "png + mp4"};
    bs.push_back({cv::Rect(x + 380, 296, 140, 36), GCS_PIC[c.gShot], ID_G_SHOT, c.gShot != 0});
    const bool haveMap = c.gMapDir >= 0 && c.gMapDir < int(g_mapDirs.size());
    bs.push_back({cv::Rect(x, 346, 170, 36), std::string("map: ") + GCS_MAPMODE[c.gMapMode], ID_G_MAPMODE,
                  c.gMapMode != 0});
    bs.push_back({cv::Rect(x + 180, 346, 380, 36),
                  haveMap ? "folder: " + name(g_mapDirs[size_t(c.gMapDir)]) : std::string("no map folder"),
                  ID_G_MAPDIR, haveMap});
    bs.push_back({cv::Rect(x + 570, 346, 210, 36), std::string("no-GNSS drift ") + GCS_DRIFT[c.gDrift] + " %",
                  ID_G_DRIFT, c.gDrift != 1});
    // The map's objects (GPS tab: DETECT / OBJECTS), and which detector DETECT uses.
    bs.push_back({cv::Rect(x + 530, 296, 110, 36), c.gObjects ? "objects on" : "objects off", ID_G_OBJECTS,
                  c.gObjects});
    bs.push_back({cv::Rect(x + 650, 296, 130, 36), c.gDetector ? "aerial model" : "classic rules", ID_G_DETECTOR,
                  c.gDetector != 0});

    if (c.gSrc == 0) {
        bs.push_back({cv::Rect(x, 396, 230, 36), c.gCommands ? "COMMANDS ON" : "read-only",
                      ID_G_COMMANDS, c.gCommands});
        bs.push_back({cv::Rect(x + 240, 396, 230, 36), GCS_SCRIPT_LABEL[c.gScript], ID_G_SCRIPT, c.gScript != 0});
        // Parameters (GCS_PLAN M3): load, then save, then the check.
        const bool haveP = c.gPLoad >= 0 && c.gPLoad < int(g_parms.size());
        bs.push_back({cv::Rect(x + 480, 396, 220, 36), c.gCheck ? "check GNSS-denied" : "no setup check",
                      ID_G_CHECK, c.gCheck});
        bs.push_back({cv::Rect(x, 446, 520, 36),
                      haveP ? "load " + name(g_parms[size_t(c.gPLoad)]) : std::string("load no .parm"),
                      ID_G_PLOAD, haveP});
        bs.push_back({cv::Rect(x + 530, 446, 220, 36), c.gPSave ? "save params.parm" : "no params file",
                      ID_G_PSAVE, c.gPSave});
    }
    const bool pLoad = c.gSrc == 0 && c.gPLoad >= 0;
    const int ny = c.gSrc == 0 ? 504 : 412;
    txt(im, c.gSrc == 0 ? "Commands are off unless chosen: ARM, TAKEOFF, GUIDED and FORCE DISARM then take two"
                        : "Connect on tcp:5762 so kestrel sitl keeps 5760: both can run against one SITL.",
        x, ny, 0.42, c.gSrc == 0 && c.gCommands ? cv::Scalar(60, 170, 235) : DIM);
    txt(im, c.gSrc == 0 ? (pLoad ? "clicks within 3 s. LOADING A .parm SETS PARAMETERS: it implies commands, never"
                                 : "clicks within 3 s; BRAKE, LOITER, ALT HOLD, RTL, LAND one. A script implies commands.")
                        : "sysid 255 is ArduPilot's GCS id: a companion on it too masks its GCS failsafe.",
        x, ny + 18, 0.42, pLoad ? cv::Scalar(60, 170, 235) : DIM);
    if (c.gSrc == 0)
        txt(im, pLoad ? "copies calibration or sensor ids, and counts a value only when the autopilot echoes it."
                      : "The check reads the companion's rules (ap_param_rules.hpp); PARAMS tab: type to filter.",
            x, ny + 36, 0.42, pLoad ? cv::Scalar(60, 170, 235) : DIM);
    const int my = c.gSrc == 0 ? ny + 62 : ny + 44;
    const bool mapNeedsDir = c.gMapMode == 1 || c.gMapMode == 2;
    txt(im, haveMap || !mapNeedsDir ? "Window: map tabs, + - zoom; GPS: drag to move, SATELLITE/STREETS, DETECT, OBJECTS."
                                    : "gps / 3d need a map folder: 'fetch a map' first.",
        x, my, 0.42, haveMap || !mapNeedsDir ? DIM : cv::Scalar(90, 150, 230));
    txt(im, "Without GNSS the aircraft's map position carries a circle: the drift ASSUMED above.",
        x, my + 18, 0.42, DIM);
}

// ------------------------------------------------------------------- GCS tab
// THE GROUND STATION LIVES HERE, not in a window of its own. With a live link
// or a replay (and "open the window"), opening the GCS tab starts it -- the
// same kgcs::Station `kestrel gcs` runs, with the arguments the panel builds,
// shown in the header as the line you could type -- and the tab IS the
// station. SETUP shows the settings; CONNECT applies them. It keeps running
// while another tab is open, so the link is never dropped by looking away.
std::unique_ptr<Tab> g_tab;
std::string g_tabLine, g_tabErr;
// A SITL flight started in a window of its own (Actions::launch): this one
// stays, so the GCS tab can watch it.
std::string g_launched;

bool gcsTabbed(const Cfg& c) { return c.mode == GCS && (c.gSrc == 0 || c.gSrc == 1) && c.gHeadless == 0; }
bool stationView(const Cfg& c) { return gcsTabbed(c) && !c.gSetup && g_tab != nullptr; }

// The header, the sidebar's mode buttons and the action button, around a
// station frame of any size: the canvas grows to hold it.
cv::Mat composeStation(const Cfg& c, const cv::Mat& station, const std::string& line, const std::string& status,
                       std::vector<Btn>& bs) {
    const int CW = SIDEBAR_W + station.cols, CH = std::max(H, HEADER_H + station.rows);
    cv::Mat im(CH, CW, CV_8UC3, BG);
    cv::rectangle(im, {0, 0, CW, HEADER_H}, HEADER, cv::FILLED);
    cv::line(im, {0, HEADER_H}, {CW, HEADER_H}, EDGE, 1);
    roundRect(im, {26, 22, 34, 34}, 8, ACCENT);
    {
        const std::vector<cv::Point> k{{35, 30}, {35, 48}, {40, 43}, {50, 48}, {44, 39}, {50, 30}};
        cv::polylines(im, k, false, INK, 2, cv::LINE_AA);
    }
    txt(im, "kestrel", 72, 46, 0.95, INK, 2);
    txt(im, "the ground station, in this window", 74, 70, 0.44, DIM);
    // The line this tab is running -- you can type it instead.
    {
        const int x0 = 420, maxW = CW - x0 - 24;
        txt(im, "$", x0, 44, 0.5, GO, 2);
        txt(im, fit(line, maxW - 20, 0.44), x0 + 18, 44, 0.44, INK);
        txt(im, status, x0 + 18, 68, 0.42, DIM);
    }
    cv::rectangle(im, {0, HEADER_H + 1, SIDEBAR_W, CH - HEADER_H - 1}, SIDEBAR, cv::FILLED);
    cv::line(im, {SIDEBAR_W, HEADER_H + 1}, {SIDEBAR_W, CH}, EDGE, 1);
    bs.clear();
    for (int i = 0; i < NMODES; ++i) {
        Btn nb{cv::Rect(14, NAV_Y0 + i * NAV_PITCH, SIDEBAR_W - 28, 40), MODE_NAME[i], ID_MODE + i, c.mode == i};
        nb.kind = 1;
        bs.push_back(nb);
    }
    const int runY = NAV_Y0 + NMODES * NAV_PITCH + 14;
    Btn setup{cv::Rect(14, runY, SIDEBAR_W - 28, 54), "SETUP", ID_RUN};
    bs.push_back(setup);
    txt(im, "the station's settings;", 20, runY + 76, 0.4, DIM);
    txt(im, "CONNECT there applies them", 20, runY + 94, 0.4, DIM);
    txt(im, "q / esc  quit", 20, CH - 22, 0.42, DIM);
    station.copyTo(im(cv::Rect(SIDEBAR_W, HEADER_H, station.cols, station.rows)));
    for (const Btn& b : bs) drawBtn(im, b);
    return im;
}

// ------------------------------------------------------------------- compose
// ONE FUNCTION DRAWS THE WHOLE WINDOW and hands back the buttons it drew, so
// hit-testing cannot disagree with what is on screen. It also means the layout
// can be rendered with no display at all -- see shot() -- which is the only way
// this window is checkable over ssh or in CI. gui_preview does the same thing
// for the sim's flight layout, and for the same reason.
cv::Mat compose(const Cfg& c, const std::vector<TrackInput>& inputs,
                const std::vector<std::string>& recs, std::vector<Btn>& bs) {
    cv::Mat im(H, W, CV_8UC3, BG);
    // HEADER: the app's name, what it is, and which mode is open.
    cv::rectangle(im, {0, 0, W, HEADER_H}, HEADER, cv::FILLED);
    cv::line(im, {0, HEADER_H}, {W, HEADER_H}, EDGE, 1);
    roundRect(im, {26, 22, 34, 34}, 8, ACCENT);                  // the mark
    {
        const std::vector<cv::Point> k{{35, 30}, {35, 48}, {40, 43}, {50, 48}, {44, 39}, {50, 30}};
        cv::polylines(im, k, false, INK, 2, cv::LINE_AA);
    }
    txt(im, "kestrel", 72, 46, 0.95, INK, 2);
    txt(im, "object lock, planner baselines, the live voxel sim, RL training",
        74, 70, 0.44, DIM);
    {
        std::string m = MODE_NAME[c.mode];
        for (char& ch : m) ch = char(std::toupper((unsigned char)ch));
        int base = 0;
        const cv::Size ts = cv::getTextSize(m, cv::FONT_HERSHEY_SIMPLEX, 0.46, 1, &base);
        const cv::Rect pill(W - 28 - ts.width - 28, 30, ts.width + 28, 26);
        roundRect(im, pill, 13, SURFACE);
        txt(im, m, pill.x + 14, pill.y + 18, 0.46, INK, 1);
    }

    // SIDEBAR: navigation, then the action.
    cv::rectangle(im, {0, HEADER_H + 1, SIDEBAR_W, H - HEADER_H - 1}, SIDEBAR, cv::FILLED);
    cv::line(im, {SIDEBAR_W, HEADER_H + 1}, {SIDEBAR_W, H}, EDGE, 1);

    bs.clear();
    for (int i = 0; i < NMODES; ++i) {
        // Derived, not constants: runY below is computed from the same
        // numbers, which is what keeps a new mode from landing on RUN (it
        // once did, and `gui --check` caught it).
        Btn nb{cv::Rect(14, NAV_Y0 + i * NAV_PITCH, SIDEBAR_W - 28, 40), MODE_NAME[i],
               ID_MODE + i, c.mode == i};
        nb.kind = 1;
        bs.push_back(nb);
    }

    switch (c.mode) {
        case TRACK: panelTrack(im, bs, c, inputs); break;
        case BENCH: panelBench(im, bs, c); break;
        case SIM:   panelSim(im, bs, c, recs); break;
        case DEMO:  panelDemo(im, bs, c, recs); break;
        case WATCH: panelWatch(im, bs, c); break;
        case EVAL:  panelEval(im, bs, c); break;
        case REPORT: panelReport(im, bs, c); break;
        case MISSION: panelMission(im, bs, c); break;
        case SITL:  panelSitl(im, bs, c); break;
        case DOCK:  panelDock(im, bs, c); break;
        case GEOLOC: panelGeoloc(im, bs, c); break;
        case GCS:   panelGcs(im, bs, c); break;
        case VIO:   panelVio(im, bs, c); break;
        default:    panelTrain(im, bs, c); break;
    }

    const std::string why = blocker(c, inputs, recs);
    // Below the LAST mode button, computed rather than a constant: adding the
    // fifth mode put a button straight through RUN, and `gui --check` caught it
    // on the first run. Derive it and it cannot happen again.
    const int runY = NAV_Y0 + NMODES * NAV_PITCH + 14;
    // On the GCS tab with a link or a replay the action is CONNECT: the
    // station opens HERE, as the tab, not in a window of its own.
    Btn runBtn{cv::Rect(14, runY, SIDEBAR_W - 28, 54), gcsTabbed(c) ? "CONNECT" : "RUN", ID_RUN};
    runBtn.go = why.empty();
    bs.push_back(runBtn);
    if (!why.empty()) txt(im, why, 14, runY + 74, 0.4, cv::Scalar(90, 150, 230));
    else if (gcsTabbed(c) && !g_tabErr.empty()) {
        txt(im, "could not connect:", 14, runY + 74, 0.4, cv::Scalar(90, 150, 230));
        txt(im, fit(g_tabErr, SIDEBAR_W - 28, 0.4), 14, runY + 92, 0.4, cv::Scalar(90, 150, 230));
    } else if (gcsTabbed(c) && g_tab) {
        txt(im, "the station is running:", 14, runY + 74, 0.4, DIM);
        txt(im, "CONNECT applies these", 14, runY + 92, 0.4, DIM);
    } else if (c.mode == SITL && !g_launched.empty()) {
        txt(im, fit(g_launched, SIDEBAR_W - 28, 0.4), 14, runY + 74, 0.4, cv::Scalar(120, 200, 120));
        txt(im, "now open Gcs to watch it", 14, runY + 92, 0.4, DIM);
    }
    txt(im, "q / esc  quit", 20, H - 22, 0.42, DIM);

    // The command strip, a console line. Not decoration: it is what RUN
    // executes, and you can type it instead. Two lines, growing UP by a third
    // only when the command needs it (the gcs panel with a .parm, the save,
    // the check and a script does) -- the panels end above that.
    std::vector<std::string> tok{"kestrel", MODE_NAME[c.mode]};
    for (const std::string& a : buildArgs(c, inputs, recs)) tok.push_back(a);
    if (c.mode == TRACK && c.designate) tok.push_back("(+ --box from your click)");
    int dropped = 0;
    const std::vector<std::string> lines =
        wrapCmd(tok, W - 336, 0.44, STRIP_LINES, &dropped);
    const int extra = std::max(0, int(lines.size()) - 2) * 18;
    roundRect(im, {266, H - 98 - extra, W - 294, 48 + extra}, 8, CONSOLE);
    {
        // The strip's own lines live INSIDE the strip by construction, so they
        // must not be measured against it -- the same reason drawBtn keeps a
        // button's label out of the text boxes.
        std::vector<cv::Rect>* keep = g_textBoxes;
        g_textBoxes = nullptr;
        struct Restore { std::vector<cv::Rect>*& g; std::vector<cv::Rect>* v;
                         ~Restore() { g = v; } } restore{g_textBoxes, keep};
        txt(im, "$", 278, H - 68 - extra, 0.5, GO, 2);
        for (size_t i = 0; i < lines.size(); ++i)
            txt(im, lines[i], 296, H - 78 - extra + int(i) * 18, 0.44, INK);
    }
    txt(im, "the command RUN executes -- you can type it instead",
        268, H - 30, 0.4, DIM);

    for (const Btn& b : bs) drawBtn(im, b);
    return im;
}

// ------------------------------------------------------------ click handling
void apply(int id, Cfg& c, const std::vector<TrackInput>& inputs,
           const std::vector<std::string>& recs) {
    if (id >= ID_MODE && id < ID_MODE + NMODES) { c.mode = id - ID_MODE; return; }
    if (id >= ID_M_ACT && id < ID_M_ACT + NMISSION_ACTION) { c.mAction = id - ID_M_ACT; return; }
    if (id >= ID_V_ACT && id < ID_V_ACT + 2) { c.vAction = id - ID_V_ACT; return; }
    if (id == ID_V_WORLD)  { c.vWorld = 1 - c.vWorld; if (c.vWorld && c.vPlace < 0 && !g_mapDirs.empty()) c.vPlace = 0; return; }
    if (id == ID_V_PLACE)  { c.vPlace = c.vPlace + 1 >= int(g_mapDirs.size()) ? (g_mapDirs.empty() ? -1 : 0) : c.vPlace + 1; return; }
    if (id == ID_V_SEED_M) { c.vSeed = std::max(1, c.vSeed - 1); return; }
    if (id == ID_V_SEED_P) { c.vSeed = std::min(999, c.vSeed + 1); return; }
    if (id == ID_V_ALT)    { c.vAlt = (c.vAlt + 1) % 4; return; }
    if (id == ID_V_SPEED)  { c.vSpeed = (c.vSpeed + 1) % 3; return; }
    if (id == ID_V_REAL)   { c.vReal = !c.vReal; return; }
    if (id == ID_V_WIND)   { c.vWind = (c.vWind + 1) % 3; return; }
    if (id == ID_V_STEREO) { c.vStereo = !c.vStereo; return; }
    if (id == ID_V_FRAMES) { c.vFrames = (c.vFrames + 1) % 3; return; }
    if (id == ID_V_BASE)   { c.vBase = !c.vBase; return; }
    if (id == ID_V_SET)    { c.vSet = c.vSet + 1 >= int(g_vioSets.size()) ? (g_vioSets.empty() ? -1 : 0) : c.vSet + 1; return; }
    if (id == ID_V_ALIGN)  { c.vAlign = (c.vAlign + 1) % 3; return; }
    if (id == ID_V_PLOT)   { c.vPlot = !c.vPlot; return; }
    if (id == ID_V_SNOW)   { c.vSnow = !c.vSnow; return; }
    if (id == ID_M_PLACE)  { c.mPlace = c.mPlace + 1 >= int(g_mapDirs.size()) ? -1 : c.mPlace + 1; return; }
    if (id == ID_G_OSMONLY) { c.gOsmOnly = c.gOsmOnly + 1 >= int(g_mapDirs.size()) ? -1 : c.gOsmOnly + 1; return; }
    if (id == ID_M_RUNS_M) { c.mRuns = std::max(1, c.mRuns - 1); return; }
    if (id == ID_M_RUNS_P) { c.mRuns = std::min(50, c.mRuns + 1); return; }
    if (id == ID_M_SEED_M) { c.mSeed = std::max(1, c.mSeed - 1); return; }
    if (id == ID_M_SEED_P) { c.mSeed = std::min(999, c.mSeed + 1); return; }
    if (id == ID_M_TARGET) { c.mTarget = (c.mTarget + 1) % 5; return; }
    if (id == ID_M_VIDEO)  { c.mVideo = !c.mVideo; return; }
    if (id == ID_M_SHOW)   { c.mShow = !c.mShow; return; }
    if (id == ID_M_ALT)    { c.mAlt = (c.mAlt + 1) % 4; return; }
    if (id == ID_M_DIST)   { c.mDist = (c.mDist + 1) % 3; return; }
    if (id == ID_M_WIND)   { c.mWind = (c.mWind + 1) % 4; return; }
    if (id == ID_M_DROP)   { c.mDrop = (c.mDrop + 1) % 3; return; }
    if (id == ID_M_LAT)    { c.mLat = (c.mLat + 1) % 3; return; }
    if (id >= ID_M_FILE && id < ID_M_FILE + 8) { c.mFile = id - ID_M_FILE; return; }
    if (id == ID_M_WORLD)  { c.mWorld = (c.mWorld + 1) % NMISSION_WORLD; return; }
    if (id == ID_M_LOWRES) { c.mLowres = !c.mLowres; return; }
    if (id == ID_M_SHOT)   { c.mShot = !c.mShot; return; }
    if (id == ID_S_CONN)   { c.sConn = (c.sConn + 1) % NSITL_CONN; return; }
    if (id == ID_S_WORLD)  { c.sWorld = (c.sWorld + 1) % NMISSION_WORLD; return; }
    if (id == ID_S_SEED_M) { c.sSeed = std::max(1, c.sSeed - 1); return; }
    if (id == ID_S_SEED_P) { c.sSeed = std::min(999, c.sSeed + 1); return; }
    if (id == ID_S_SECS)   { c.sSecs = (c.sSecs + 1) % 4; return; }
    if (id == ID_S_ALT)    { c.sAlt = (c.sAlt + 1) % 3; return; }
    if (id == ID_S_SPEED)  { c.sSpeed = (c.sSpeed + 1) % 3; return; }
    if (id == ID_S_SCRIPT) {                 // AUTONOMY, then each mission in turn
        c.sScript = c.sScript + 1 >= int(g_missions.size()) ? -1 : c.sScript + 1;
        return;
    }
    if (id == ID_S_LOWRES) { c.sLowres = !c.sLowres; return; }
    if (id == ID_S_KEEP)   { c.sKeep = !c.sKeep; return; }
    if (id == ID_S_CSV)    { c.sCsv = !c.sCsv; return; }
    if (id == ID_S_SHOT)   { c.sShot = !c.sShot; return; }
    if (id == ID_S_VIO)    { c.sEst = (c.sEst + 1) % 5; return; }
    if (id == ID_S_RT)     { c.sRealtime = !c.sRealtime; return; }
    if (id == ID_S_OA)     { c.sOa = !c.sOa; return; }
    if (id == ID_S_PRX)    { c.sPrxHold = !c.sPrxHold; return; }
    if (id == ID_S_FAULT)  { c.sFault = (c.sFault + 1) % NSITL_FAULT; return; }
    if (id == ID_S_FLIMIT) { c.sFaultLimit = (c.sFaultLimit + 1) % 3; return; }
    if (id == ID_S_FWHEN)  { c.sFaultWhen = (c.sFaultWhen + 1) % 3; return; }
    if (id == ID_S_DOCK)   { c.sDock = (c.sDock + 1) % 4; return; }
    if (id == ID_S_VIDEO)  {
        c.sVideo = (c.sVideo + 1) % 4;
        if (c.sVideo == 2 && c.sSortie) c.sVideo = 3;          // a sortie films one look
        return;
    }
    if (id == ID_S_GCSMAP) { c.sGcsMap = !c.sGcsMap; return; }
    if (id == ID_S_SORTIE) { c.sSortie = (c.sSortie + 1) % 4; return; }
    if (id == ID_S_HSEARCH) { c.sNoSearch = !c.sNoSearch; return; }
    if (id == ID_S_TRIP)   { c.sTrip = (c.sTrip + 1) % 3; return; }
    if (id == ID_S_VIODEPTH) { c.sVioFused = !c.sVioFused; return; }
    if (id == ID_S_VIOHDG) { c.sVioOwnHdg = !c.sVioOwnHdg; return; }
    if (id == ID_S_VIOSCALE) { c.sVioNoScale = !c.sVioNoScale; return; }
    if (id == ID_S_SENSORS) { bool& b = c.tourVio() ? c.sTourReal : c.sIdeal; b = !b; return; }
    if (id == ID_S_TFAULT)  { c.sTFault = (c.sTFault + 1) % 4; return; }
    if (id == ID_S_PIPROG)  { c.sPiProg = !c.sPiProg; return; }
    if (id == ID_S_LEAN)    { c.sLean = !c.sLean; return; }
    if (id == ID_S_AHEAD)   { c.sNoAhead = !c.sNoAhead; return; }
    if (id == ID_S_BATT)    { c.sBatt = (c.sBatt + 1) % 4; return; }
    if (id == ID_S_WIND)    { c.sWind = (c.sWind + 1) % 3; return; }
    if (id == ID_S_AP)     { c.sAp = !c.sAp; return; }
    if (id == ID_S_PLACE)  { c.sHome = c.sHome + 1 >= int(g_mapDirs.size()) ? -1 : c.sHome + 1; return; }
    if (id == ID_S_HOME)   { c.sHome = c.sHome + 1 >= int(g_mapDirs.size()) ? -1 : c.sHome + 1; return; }
    if (id == ID_S_GPS)    { c.sGps = (c.sGps + 1) % 4; return; }
    if (id == ID_K_CONN)   { c.dConn = (c.dConn + 1) % NSITL_CONN; return; }
    if (id == ID_K_SEED_M) { c.dSeed = std::max(1, c.dSeed - 1); return; }
    if (id == ID_K_SEED_P) { c.dSeed += 1; return; }
    if (id == ID_K_OUT)    { c.dOut = (c.dOut + 1) % 3; return; }
    if (id == ID_K_ALT)    { c.dAlt = (c.dAlt + 1) % 3; return; }
    if (id == ID_K_APPROACH) { c.dApproach = (c.dApproach + 1) % 3; return; }
    if (id == ID_K_GPS)    { c.dGps = (c.dGps + 1) % 3; return; }
    if (id == ID_K_WIND)   { c.dWind = (c.dWind + 1) % 3; return; }
    if (id == ID_K_CAMERA) { c.dCamera = !c.dCamera; return; }
    if (id == ID_K_SUN)    { c.dSun = (c.dSun + 1) % 3; return; }
    if (id == ID_K_BOXYAW) { c.dBoxYaw = (c.dBoxYaw + 1) % 3; return; }
    if (id == ID_K_RADIUS) { c.dRadius = (c.dRadius + 1) % 3; return; }
    if (id == ID_K_FPS)    { c.dFps = (c.dFps + 1) % 3; return; }
    if (id == ID_K_TIMEOUT) { c.dTimeout = (c.dTimeout + 1) % 2; return; }
    if (id == ID_K_CSV)    { c.dCsv = !c.dCsv; return; }
    if (id == ID_K_SHOT)   { c.dShot = !c.dShot; return; }
    if (id == ID_L_SEED_M) { c.loSeed = std::max(1, c.loSeed - 1); return; }
    if (id == ID_L_SEED_P) { c.loSeed += 1; return; }
    if (id == ID_L_SEEDS)  { c.loSeeds = (c.loSeeds + 1) % 2; return; }
    if (id == ID_L_MEMORY) { c.loMemory = (c.loMemory + 1) % 3; return; }
    if (id == ID_L_TEACH)  { c.loTeach = (c.loTeach + 1) % 3; return; }
    if (id == ID_L_SEASON) { c.loSeason = (c.loSeason + 1) % NGEO_SEASON; return; }
    if (id == ID_L_SATSEASON) { c.loSatSeason = (c.loSatSeason + 1) % NGEO_SEASON; return; }
    if (id == ID_L_YEARS)  { c.loYears = (c.loYears + 1) % 3; return; }
    if (id == ID_L_SUN)    { c.loSun = (c.loSun + 1) % 3; return; }
    if (id == ID_L_ALT)    { c.loAlt = (c.loAlt + 1) % 4; return; }
    if (id == ID_L_CSV)    { c.loCsv = !c.loCsv; return; }
    if (id == ID_L_SHOT)   { c.loShot = !c.loShot; return; }
    if (id == ID_L_TSEASON) { c.loTeachSeason = (c.loTeachSeason + 1) % (NGEO_SEASON + 1); return; }
    if (id == ID_L_SIZE)   { c.loSize = (c.loSize + 1) % 3; return; }
    if (id == ID_L_OUT)    { c.loOut = (c.loOut + 1) % 3; return; }
    if (id == ID_L_EVERY)  { c.loEvery = (c.loEvery + 1) % 3; return; }
    if (id == ID_L_QUIET)  { c.loQuiet = !c.loQuiet; return; }
    if (id == ID_L_MAP)    { c.loMap = c.loMap + 1 >= int(g_mapDirs.size()) ? -1 : c.loMap + 1; return; }
    if (id == ID_L_MAPLAYER) { c.loMapLayer = (c.loMapLayer + 1) % 2; return; }
    if (id == ID_L_CAMLAYER) { c.loCamLayer = (c.loCamLayer + 1) % 2; return; }
    if (id >= ID_G_SRC && id < ID_G_SRC + 4) { c.gSrc = id - ID_G_SRC; return; }
    if (id == ID_G_OBJECTS) { c.gObjects = !c.gObjects; return; }
    if (id == ID_G_DETECTOR) { c.gDetector = (c.gDetector + 1) % (int(g_aerial.size()) + 1); return; }
    if (id == ID_G_OBJACT)  { c.gObjAct = (c.gObjAct + 1) % 4; return; }
    if (id == ID_G_SQUARES) { c.gSquares = (c.gSquares + 1) % 3; return; }
    if (id == ID_G_TOL)     { c.gTol = (c.gTol + 1) % 3; return; }
    if (id == ID_G_DEFAULTS) { c.gScoreDefaults = !c.gScoreDefaults; return; }
    if (id == ID_G_SYNTHW)  { c.gSynthWorld = (c.gSynthWorld + 1) % NSYNTH_WORLD; return; }
    if (id == ID_G_SYNTHSEED) { c.gSynthSeed = (c.gSynthSeed + 1) % 4; return; }
    if (id == ID_G_DETSHOT) { c.gDetShot = !c.gDetShot; return; }
    if (id == ID_G_CONN)   { c.gConn = (c.gConn + 1) % NGCS_CONN; return; }
    if (id == ID_G_BAUD)   { c.gBaud = (c.gBaud + 1) % 3; return; }
    if (id == ID_G_SYSID)  { c.gSysid = (c.gSysid + 1) % 3; return; }
    if (id == ID_G_TLOG)   { c.gTlog = !c.gTlog; return; }
    if (id == ID_G_FILE)   { c.gFile = g_tlogs.empty() ? 0 : (c.gFile + 1) % int(g_tlogs.size()); return; }
    if (id == ID_G_MAPMODE) { c.gMapMode = (c.gMapMode + 1) % 4; return; }
    if (id == ID_G_PSAVE)  { c.gPSave = !c.gPSave; return; }
    if (id == ID_G_CHECK)  { c.gCheck = !c.gCheck; return; }
    if (id == ID_G_PLOAD)  { c.gPLoad = c.gPLoad + 1 >= int(g_parms.size()) ? -1 : c.gPLoad + 1; return; }
    if (id == ID_G_MAPDIR) {                 // none, then each folder in turn
        c.gMapDir = c.gMapDir + 1 >= int(g_mapDirs.size()) ? -1 : c.gMapDir + 1;
        return;
    }
    if (id == ID_G_DRIFT)  { c.gDrift = (c.gDrift + 1) % 3; return; }
    if (id == ID_G_COMMANDS) { c.gCommands = !c.gCommands; return; }
    if (id == ID_G_SCRIPT) { c.gScript = (c.gScript + 1) % 3; return; }
    if (id == ID_G_AT)     { c.gAt = c.gAt + 1 > int(g_tlogs.size()) ? 0 : c.gAt + 1; return; }
    if (id == ID_G_RADIUS) { c.gRadius = (c.gRadius + 1) % 3; return; }
    if (id == ID_G_HIRES)  { c.gHires = (c.gHires + 1) % 2; return; }
    if (id == ID_G_HIRESZ) { c.gHiresZoom = (c.gHiresZoom + 1) % 3; return; }
    if (id == ID_G_CHANGES) { c.gChanges = (c.gChanges + 1) % 3; return; }
    if (id == ID_G_ORTHO)  { c.gOrtho = c.gOrtho + 1 >= int(g_tifs.size()) ? -1 : c.gOrtho + 1; return; }
    if (id == ID_G_DSM)    { c.gDsm = c.gDsm + 1 >= int(g_tifs.size()) ? -1 : c.gDsm + 1; return; }
    if (id == ID_G_SPEED)  { c.gSpeed = (c.gSpeed + 1) % 4; return; }
    if (id == ID_G_HEADLESS) { c.gHeadless = (c.gHeadless + 1) % 3; return; }
    if (id == ID_G_SHOT)   { c.gShot = (c.gShot + 1) % 4; return; }
    if (id >= ID_D_MODEL && id < ID_D_MODEL + 30) {
        c.dModel = id - ID_D_MODEL - 1;      // the first entry is "none"
        return;
    }
    if (id >= ID_TRACK_INPUT && id < ID_TRACK_INPUT + 30) {
        c.input = id - ID_TRACK_INPUT; return;
    }
    if (id >= ID_SIM_SRC && id < ID_SIM_SRC + 3) { c.simSource = id - ID_SIM_SRC; return; }
    if (id == ID_SIM_NEAR) { c.simNear = !c.simNear; return; }
    if (id == ID_SIM_TILT) { c.simTilt = (c.simTilt + 1) % NSIM_TILT; return; }
    if (id >= ID_SIM_POSE && id < ID_SIM_POSE + 3) { c.simPose = id - ID_SIM_POSE; return; }
    if (id >= ID_D_POSE && id < ID_D_POSE + 3) { c.dPose = id - ID_D_POSE; return; }
    if (id >= ID_SIM_REPLAY && id < ID_SIM_REPLAY + 20) {
        c.replay = id - ID_SIM_REPLAY; return;
    }
    // The three world rows, as ranges rather than eighteen hand-typed cases.
    if (id >= ID_BW && id < ID_BW + NWORLDS) { c.bw[id - ID_BW] ^= 1; return; }
    if (id >= ID_BENCH_POL && id < ID_BENCH_POL + NPOLICY) {
        c.bp[id - ID_BENCH_POL] ^= 1; return;
    }
    if (id >= ID_WW && id < ID_WW + NWORLDS) { c.ww[id - ID_WW] ^= 1; return; }
    if (id >= ID_EW && id < ID_EW + NWORLDS) { c.ew[id - ID_EW] ^= 1; return; }
    if (id >= ID_RW && id < ID_RW + NWORLDS) { c.rw[id - ID_RW] ^= 1; return; }
    switch (id) {
        case ID_TRACK_SIZE_M: c.boxSize = std::max(16, c.boxSize - 16); break;
        case ID_TRACK_SIZE_P: c.boxSize = std::min(256, c.boxSize + 16); break;
        case ID_TRACK_DESIG:  c.designate = !c.designate; break;
        case ID_TRACK_LIM_M:  c.frameLimit = std::max(0, c.frameLimit - 50); break;
        case ID_TRACK_LIM_P:  c.frameLimit = std::min(5000, c.frameLimit + 50); break;
        case ID_TRACK_CSV:    c.csv = !c.csv; break;

        case ID_BENCH_S0M:    c.seed0 = std::max(1, c.seed0 - 1);
                              c.seed1 = std::max(c.seed0, c.seed1); break;
        case ID_BENCH_S0P:    c.seed0 = std::min(999, c.seed0 + 1);
                              c.seed1 = std::max(c.seed0, c.seed1); break;
        case ID_BENCH_S1M:    c.seed1 = std::max(c.seed0, c.seed1 - 1); break;
        case ID_BENCH_S1P:    c.seed1 = std::min(999, c.seed1 + 1); break;
        case ID_BENCH_STM:    c.steps = std::max(100, c.steps - 100); break;
        case ID_BENCH_STP:    c.steps = std::min(5000, c.steps + 100); break;
        case ID_BENCH_STEREO: c.benchStereo = !c.benchStereo; break;
        case ID_BENCH_ORACLE: c.benchOracle = !c.benchOracle; break;
        case ID_BENCH_EGOK: c.benchEgoKnown = !c.benchEgoKnown; break;
        case ID_BENCH_BRAKE: c.benchBrake = !c.benchBrake; break;
        case ID_BENCH_BACKUP: c.benchBackup = (c.benchBackup + 1) % 5; break;

        case ID_TRAIN_WM:     c.workers = std::max(1, c.workers - 1); break;
        case ID_TRAIN_WP:     c.workers = std::min(32, c.workers + 1); break;
        case ID_TRAIN_SM:     c.stepsIdx = std::max(0, c.stepsIdx - 1); break;
        case ID_TRAIN_SP:     c.stepsIdx = std::min(NTRAIN_STEPS - 1, c.stepsIdx + 1); break;
        case ID_TRAIN_STEREO: c.trainStereo = !c.trainStereo; break;
        case ID_TRAIN_CUDA:   c.cuda = !c.cuda; break;
        case ID_TRAIN_RESUME: c.resume = !c.resume; break;
        case ID_TRAIN_NOVETO: c.noVeto = !c.noVeto; break;
        case ID_TRAIN_EPM:    c.epLen = std::max(500, c.epLen - 500); break;
        case ID_TRAIN_EPP:    c.epLen = std::min(10000, c.epLen + 500); break;
        case ID_TRAIN_VARY:   c.varyGoal = !c.varyGoal; break;
        case ID_TRAIN_SVM:    c.saveIdx = std::max(0, c.saveIdx - 1); break;
        case ID_TRAIN_SVP:    c.saveIdx = std::min(NSAVE_EVERY - 1, c.saveIdx + 1); break;
        case ID_TRAIN_EXM:    c.exploreIdx = std::max(0, c.exploreIdx - 1); break;
        case ID_TRAIN_EXP:    c.exploreIdx = std::min(NEXPLORE - 1, c.exploreIdx + 1); break;
        case ID_TRAIN_ANM:    c.annealIdx = std::max(0, c.annealIdx - 1); break;
        case ID_TRAIN_ANP:    c.annealIdx = std::min(NANNEAL - 1, c.annealIdx + 1); break;
        case ID_TRAIN_KLM:    c.klIdx = std::max(0, c.klIdx - 1); break;
        case ID_TRAIN_KLP:    c.klIdx = std::min(NTARGET_KL - 1, c.klIdx + 1); break;
        case ID_R_S0M: c.rSeed0 = std::max(1, c.rSeed0 - 1);
                       c.rSeed1 = std::max(c.rSeed1, c.rSeed0); break;
        case ID_R_S0P: c.rSeed0 += 1; c.rSeed1 = std::max(c.rSeed1, c.rSeed0); break;
        case ID_R_S1M: c.rSeed1 = std::max(c.rSeed0, c.rSeed1 - 1); break;
        case ID_R_S1P: c.rSeed1 += 1; break;
        case ID_R_STM: c.rSteps = std::max(100, c.rSteps - 250); break;
        case ID_R_STP: c.rSteps = std::min(10000, c.rSteps + 250); break;
        case ID_R_RPM: c.rRepeats = std::max(1, c.rRepeats - 1); break;
        case ID_R_RPP: c.rRepeats = std::min(20, c.rRepeats + 1); break;
        case ID_R_DET: c.rDet = !c.rDet; break;
        case ID_R_PROGRESS: c.rProgress = !c.rProgress; break;
        case ID_R_BASE: c.rBaselines = !c.rBaselines; break;
        case ID_R_NOHOME: c.rNoHome = !c.rNoHome; break;
        case ID_D_SOURCE:     c.dSource = 0; break;
        case ID_D_SOURCE + 1: c.dSource = 1; break;
        case ID_D_SOURCE + 2: c.dSource = 2; break;
        case ID_D_WORLD:  c.dWorld = (c.dWorld + 1) % NDEMO_WORLD; break;
        case ID_D_PANEM:  c.dPane = std::max(0, c.dPane - 1); break;
        case ID_D_PANEP:  c.dPane = std::min(NDEMO_PANE - 1, c.dPane + 1); break;
        case ID_D_PEOPLE:  c.dPeople = (c.dPeople + 1) % 5; break;
        case ID_D_MIRROR:  c.dNoMirror = !c.dNoMirror; break;
        case ID_D_EMITTER: c.dNoEmitter = !c.dNoEmitter; break;
        case ID_D_CUDA:    c.dCuda = (c.dCuda + 1) % 3; break;
        case ID_BENCH_CFM: c.coreIdx = std::max(0, c.coreIdx - 1); break;
        case ID_BENCH_CFP: c.coreIdx = std::min(NCORE_FRAC - 1, c.coreIdx + 1); break;
        case ID_R_RANDOM: c.rRandom = !c.rRandom; break;
        case ID_R_STEREO: c.rStereo = !c.rStereo; break;
        case ID_R_NOVETO: c.rNoVeto = !c.rNoVeto; break;
        case ID_R_VARY: c.rVary = !c.rVary; break;
        case ID_TRAIN_RAWCLR: c.rawClear = !c.rawClear; break;
        case ID_TRAIN_VHM: c.valueHIdx = std::max(0, c.valueHIdx - 1); break;
        case ID_TRAIN_VHP: c.valueHIdx = std::min(NVALUE_H - 1, c.valueHIdx + 1); break;
        case ID_TRAIN_CHM: c.creditHIdx = std::max(0, c.creditHIdx - 1); break;
        case ID_TRAIN_CHP: c.creditHIdx = std::min(NCREDIT_H - 1, c.creditHIdx + 1); break;
        case ID_TRAIN_SEEDM: c.trainSeed = std::max(0, c.trainSeed - 1); break;
        case ID_TRAIN_SEEDP: c.trainSeed = std::min(999, c.trainSeed + 1); break;
        case ID_TRAIN_OBJ: c.objMode = (c.objMode + 1) % 4; break;
        case ID_TRAIN_NORMR: c.normReward = !c.normReward; break;
        case ID_TRAIN_CLIPVF: c.clipVf = !c.clipVf; break;

        case ID_W_PANES_M: c.panes = std::max(1, c.panes - 1); break;
        case ID_W_PANES_P: c.panes = std::min(9, c.panes + 1); break;
        case ID_W_PX_M:    c.paneIdx = std::max(0, c.paneIdx - 1); break;
        case ID_W_PX_P:    c.paneIdx = std::min(NPANE_PX - 1, c.paneIdx + 1); break;
        case ID_W_LAYOUT:  c.layout = (c.layout + 1) % NLAYOUT; break;
        case ID_W_DET:     c.wDet = !c.wDet; break;

        case ID_E_S0M:    c.eSeed0 = std::max(1, c.eSeed0 - 1);
                          c.eSeed1 = std::max(c.eSeed0, c.eSeed1); break;
        case ID_E_S0P:    c.eSeed0 = std::min(999, c.eSeed0 + 1);
                          c.eSeed1 = std::max(c.eSeed0, c.eSeed1); break;
        case ID_E_S1M:    c.eSeed1 = std::max(c.eSeed0, c.eSeed1 - 1); break;
        case ID_E_S1P:    c.eSeed1 = std::min(999, c.eSeed1 + 1); break;
        case ID_E_STM:    c.eSteps = std::max(100, c.eSteps - 100); break;
        case ID_E_STP:    c.eSteps = std::min(5000, c.eSteps + 100); break;
        case ID_E_RANDOM: c.eRandom = !c.eRandom; break;
        case ID_E_STEREO: c.eStereo = !c.eStereo; break;
        case ID_E_BASE:   c.eBaselines = !c.eBaselines; break;
        case ID_E_REWARD: c.eReward = !c.eReward; break;
        case ID_E_PROGRESS: c.eProgress = !c.eProgress; break;
        case ID_E_NOVETO:   c.eNoVeto = !c.eNoVeto; break;
        case ID_E_VARY:     c.eVary = !c.eVary; break;
        default: break;
    }
    (void)inputs; (void)recs;
}

// ------------------------------------------------------------ designate flow
// Shows the first frame and waits for a click. Returns false if the user closed
// the window or the frame could not be read -- the caller then falls back to
// the frame centre, which is what `track` does with no --box anyway.
bool clickTarget(const std::string& firstFile, float& bx, float& by) {
    cv::Mat f = cv::imread(firstFile, cv::IMREAD_COLOR);
    if (f.empty()) return false;
    cv::Mat shown;
    const double sc = std::min(1.0, std::min(1200.0 / f.cols, 700.0 / f.rows));
    cv::resize(f, shown, {}, sc, sc, cv::INTER_AREA);
    g_mouse.clicked = false;
    for (;;) {
        cv::Mat im = shown.clone();
        cv::rectangle(im, {0, 0, im.cols, 34}, {24, 24, 28}, cv::FILLED);
        txt(im, "click the target   (esc = use the frame centre)", 12, 24, 0.55, INK);
        cv::imshow(WIN, im);
        const int k = cv::waitKey(20);
        if (k == 27 || k == 'q') return false;
        if (g_mouse.clicked) {
            g_mouse.clicked = false;
            if (g_mouse.y < 34) continue;
            bx = float(g_mouse.x / sc);
            by = float(g_mouse.y / sc);
            return true;
        }
    }
}

// IS THERE A SCREEN TO DRAW ON. This has to be answered BEFORE calling into
// highgui, not after: with no display OpenCV's Qt backend calls abort(), which
// no try/catch can intercept -- `kestrel` over ssh died with SIGABRT instead of
// falling back to the text menu it promises. Checking the environment first is
// the only thing that works.
//
// It does not cover a DISPLAY that is SET but unreachable (a stale forwarded
// one); that still aborts. Detecting it would mean opening the connection
// ourselves, and the common case by far is ssh without -X, where DISPLAY is
// simply absent.
bool haveDisplay() {
#if defined(_WIN32) || defined(__APPLE__)
    return true;                      // always a window server
#else
    const char* d = std::getenv("DISPLAY");
    const char* w = std::getenv("WAYLAND_DISPLAY");
    return (d && *d) || (w && *w);
#endif
}

}  // namespace

// ---------------------------------------------------------------------- run
int run(const Actions& act, const std::string& exeDir) {
    if (!haveDisplay()) {
        std::fprintf(stderr,
            "[kestrel] no display (DISPLAY and WAYLAND_DISPLAY are both unset),\n"
            "          so there is no window to open. Falling back to the text menu.\n");
        return -1;
    }
    Cfg c;
    std::vector<TrackInput> inputs = findTrackInputs(exeDir);
    std::vector<std::string> recs = findRecordings(exeDir);
    if (!inputs.empty()) c.input = 0;
    if (!recs.empty())   c.replay = 0;
    refreshPy(exeDir);
    refreshModels(exeDir);
    refreshMissions(exeDir);
    refreshTlogs(exeDir);
    refreshMaps(exeDir);
    // A MAP FOLDER THAT IS HERE IS PICKED: the button read "no map folder"
    // beside a folder fetched a minute before, and that reads as "none
    // found", not as "click to choose".
    if (!g_mapDirs.empty()) { c.gMapDir = 0; c.gMapMode = 1; }   // ... and the GPS map it is for

    cv::namedWindow(WIN, cv::WINDOW_AUTOSIZE);
    cv::setMouseCallback(WIN, onMouse);

    // THE GCS TAB: started with the panel's own arguments -- the line it
    // shows -- by opening the tab or by CONNECT.
    auto connectTab = [&]() {
        const std::vector<std::string> args = buildArgs(c, inputs, recs);
        std::string why, line = "kestrel gcs";
        for (const std::string& a : args) line += " " + a;
        if (!act.gcsTab) { g_tabErr = "this build has no ground station tab"; return; }
        g_tab.reset();                                   // the old link closes first
        std::unique_ptr<Tab> t = act.gcsTab(args, why);
        if (!t) { g_tabErr = why.empty() ? std::string("it would not start") : why; c.gSetup = true; return; }
        std::printf("[kestrel] GCS tab: %s\n", line.c_str());
        g_tab = std::move(t);
        g_tabLine = line;
        g_tabErr.clear();
        c.gSetup = false;
        // START SITL FLIGHT, on the station: the Sitl panel's flight, ArduPilot
        // started by it, in its own console -- and, if that panel has no home
        // of its own, taking off at the middle of the map the station shows.
        if (act.launch)
            g_tab->setStartSitl([&]() -> std::string {
                Cfg t = c;
                t.mode = SITL;
                t.sAp = true;
                if (t.sHome < 0 && c.gMapDir >= 0 && c.gMapDir < int(g_mapDirs.size())) t.sHome = c.gMapDir;
                std::vector<std::string> a{"sitl"};
                const std::vector<std::string> rest = buildArgs(t, inputs, recs);
                a.insert(a.end(), rest.begin(), rest.end());
                std::string l;
                if (!act.launch(a, l)) return "could not start it";
                g_launched = "flying in its own window";
                return "the Sitl panel's flight, in its own window; ArduPilot starting";
            });
    };

    for (;;) {
        std::vector<Btn> bs;
        const std::string why = blocker(c, inputs, recs);
        const bool sv = stationView(c);
        cv::Mat im;
        if (sv) {
            im = composeStation(c, g_tab->frame(), g_tabLine, g_tab->status(), bs);
        } else {
            // Off its tab the station keeps running: its link, a --do
            // script, a DETECT scan finishing and saving.
            if (g_tab) g_tab->frame();
            im = compose(c, inputs, recs, bs);
        }
        cv::imshow(WIN, im);

        const int k = cv::waitKeyEx(20);
        // The station's own events, in its own pixels; a click elsewhere (the
        // sidebar) is the window's.
        bool windowClick = false;
        const cv::Rect stRect(SIDEBAR_W, HEADER_H, sv ? im.cols - SIDEBAR_W : 0, sv ? im.rows - HEADER_H : 0);
        for (const MouseEv& e : g_mouse.events) {
            if (sv && (stRect.contains({e.x, e.y}) || e.ev != cv::EVENT_LBUTTONDOWN))
                g_tab->mouse(e.ev, e.x - SIDEBAR_W, e.y - HEADER_H, e.flags);
            else if (e.ev == cv::EVENT_LBUTTONDOWN) { windowClick = true; g_mouse.x = e.x; g_mouse.y = e.y; }
        }
        g_mouse.events.clear();
        if (sv) {
            if (!g_tab->key(k)) break;                   // q / Esc, outside the station's PARAMS tab
        } else if ((k & 0xFF) == 'q' || (k & 0xFF) == 27) {
            break;
        }
        if (!g_mouse.clicked) continue;
        g_mouse.clicked = false;
        if (!windowClick) continue;

        int hit = -1;
        for (const Btn& b : bs)
            if (b.r.contains({g_mouse.x, g_mouse.y})) { hit = b.id; break; }
        if (hit < 0) continue;
        // Two buttons act rather than set: install, and the interpreter
        // listing. Both go through the same hand-the-screen-over path as RUN so
        // their output lands in the console in the same place.
        const bool isInstall = (hit == ID_TRAIN_INSTALL);
        const bool isPythons = (hit == ID_TRAIN_PYTHONS);
        const bool isShot    = (hit == ID_D_SHOT);
        const bool isExport  = (hit == ID_D_EXPORT);
        const bool isGetAp   = (hit == ID_S_GETAP);
        if (hit != ID_RUN && !isInstall && !isPythons && !isShot && !isExport && !isGetAp) {
            const int before = c.mode;
            apply(hit, c, inputs, recs);
            // OPENING THE GCS TAB OPENS THE STATION, with what the panel says.
            if (c.mode == GCS && before != GCS && gcsTabbed(c) && !g_tab && g_tabErr.empty() &&
                blocker(c, inputs, recs).empty())
                connectTab();
            continue;
        }
        if (hit == ID_RUN && !why.empty()) continue;
        if (hit == ID_RUN && gcsTabbed(c)) {
            if (sv) c.gSetup = true;                     // SETUP
            else connectTab();                           // CONNECT
            continue;
        }

        // Install is dispatched through train, so there is exactly one place
        // that decides which interpreter is meant.
        std::vector<std::string> args =
            isGetAp   ? std::vector<std::string>{"--get-ardupilot"}
          : isExport  ? std::vector<std::string>{"--script", "export_onnx.py"}
          : isInstall ? std::vector<std::string>{"--install"}
          : isPythons ? std::vector<std::string>{}
                      : buildArgs(c, inputs, recs);
        // The shot writes PREFIX_*.png beside the exe and returns immediately,
        // so it keeps the rest of the panel's settings rather than being a
        // second, differently-configured demo.
        if (isShot) args.insert(args.begin(), {"--shot", "demo"});

        // Designating happens IN this window, before it is torn down, because
        // it needs the first frame on screen and a click on it.
        if (!isInstall && !isPythons && !isShot && c.mode == TRACK && c.designate && c.input >= 0) {
            float bx = 0, by = 0;
            if (clickTarget(inputs[c.input].args.front(), bx, by)) {
                std::vector<std::string> box{"--box", std::to_string(int(bx)),
                                             std::to_string(int(by)),
                                             std::to_string(c.boxSize)};
                args.insert(args.begin(), box.begin(), box.end());
            }
        } else if (!isInstall && !isPythons && !isShot && c.mode == TRACK) {
            args.insert(args.begin(), {"--box", "-1", "-1", std::to_string(c.boxSize)});
        }

        // A SITL FLIGHT RUNS IN A WINDOW OF ITS OWN and this one stays: the
        // window used to close for the whole flight (handing the screen over,
        // below), so the GCS tab -- the thing that watches a SITL flight --
        // could not be opened until it had landed.
        if (hit == ID_RUN && c.mode == SITL && act.launch && !isGetAp) {
            std::vector<std::string> full{"sitl"};
            full.insert(full.end(), args.begin(), args.end());
            std::string line;
            g_launched = act.launch(full, line) ? "flying in its own window" : "could not start it";
            continue;
        }

        // HAND THE SCREEN OVER. track and sim open windows of their own, and
        // bench and train print for minutes to hours; leaving a dead launcher
        // behind either fights for the window or looks hung. It comes back
        // when the command returns.
        cv::destroyWindow(WIN);
        cv::waitKey(1);
        std::printf("\n[kestrel] %s",
                    isPythons ? "python" : isInstall ? "train" : MODE_NAME[c.mode]);
        for (const std::string& a : args) std::printf(" %s", a.c_str());
        std::printf("\n");
        std::fflush(stdout);

        int rc = 0;
        if (isPythons)      rc = act.pythons();
        else if (isInstall) rc = act.train(args);
        else if (isShot)    rc = act.demo(args);
        else if (isExport)  rc = act.train(args);
        else switch (c.mode) {
            case TRACK: rc = act.track(args); break;
            case BENCH: rc = act.bench(args); break;
            case SIM:   rc = act.sim(args);   break;
            case DEMO:  rc = act.demo(args);  break;
            case WATCH: rc = act.watch(args); break;
            case EVAL:  rc = act.eval(args);  break;
            // REPORT WAS NOT HERE, so it fell into `default` and RUN on the
            // report panel launched TRAINING with report's arguments. The
            // action was bound in kestrel.cpp and never called. `default` is
            // why it was silent -- a mode that forgets to list itself gets
            // whatever the last line does, so every mode is now named and
            // default only catches TRAIN.
            case REPORT: rc = act.report(args); break;
            case MISSION: rc = act.mission ? act.mission(args) : 2; break;
            case SITL:  rc = act.sitl ? act.sitl(args) : 2; break;
            case DOCK:  rc = act.dock ? act.dock(args) : 2; break;
            case GEOLOC: rc = act.geoloc ? act.geoloc(args) : 2; break;
            case GCS:   rc = act.gcs ? act.gcs(args) : 2; break;
            case VIO:   rc = act.vio ? act.vio(args) : 2; break;
            default:    rc = act.train(args); break;
        }
        // The listing is read in the terminal, so hold the window closed until
        // it has been: reopening instantly would put it back over the output.
        // A mission check or compile is read in the terminal too.
        if (isPythons || isGetAp || (c.mode == MISSION && !missionOpensPage(c.mAction) && hit == ID_RUN)) {
            std::printf("\n[kestrel] press Enter to return to the window ");
            std::fflush(stdout);
            int ch; while ((ch = std::getchar()) != '\n' && ch != EOF) {}
        }
        if (rc != 0) std::printf("[kestrel] %s exited %d\n", MODE_NAME[c.mode], rc);
        std::fflush(stdout);

        // Inputs may have appeared while we were away -- a run of `sim` writes
        // recordings, and `track` may have been pointed at a folder someone
        // filled in the meantime.
        inputs = findTrackInputs(exeDir);
        recs = findRecordings(exeDir);
        refreshPy(exeDir);
        refreshModels(exeDir);
        refreshMissions(exeDir);
        refreshTlogs(exeDir);
    refreshMaps(exeDir);
        if (c.gFile >= int(g_tlogs.size())) c.gFile = 0;
        if (c.gAt > int(g_tlogs.size())) c.gAt = 0;
        if (c.gMapDir >= int(g_mapDirs.size())) c.gMapDir = -1;
        if (c.gOrtho >= int(g_tifs.size())) c.gOrtho = -1;
        if (c.gDsm >= int(g_tifs.size())) c.gDsm = -1;
        if (c.gPLoad >= int(g_parms.size())) c.gPLoad = -1;
        if (c.mFile >= int(g_missions.size())) c.mFile = 0;
        if (c.sScript >= int(g_missions.size())) c.sScript = -1;
        if (c.dModel >= int(g_models.size())) c.dModel = -1;
        if (c.input >= int(inputs.size())) c.input = inputs.empty() ? -1 : 0;
        if (c.replay >= int(recs.size()))  c.replay = recs.empty() ? -1 : 0;

        cv::namedWindow(WIN, cv::WINDOW_AUTOSIZE);
        cv::setMouseCallback(WIN, onMouse);
    }
    g_tab.reset();                                       // the station's link and .tlog close
    cv::destroyWindow(WIN);
    return 0;
}

int check() {
    // Synthetic inputs, so the result does not depend on what happens to be
    // lying in the working directory when it runs.
    const std::vector<TrackInput> inputs{
        {"frames/   240 frames", {"frames/a.png", "frames/b.png"}},
        {"a_rather_long_recording_name.mp4", {"a_rather_long_recording_name.mp4"}},
    };
    const std::vector<std::string> recs{"one.kdr", "two.kdr"};

    int bad = 0;
    for (int m = 0; m < NMODES; ++m)
        // FOUR variants, not three. The fourth turns every world off, which is
        // the only state that makes blocker() return a string -- so until it
        // existed the "pick at least one world" line was never laid out by the
        // check at all, and could overflow its column unnoticed.
        // EIGHT passes; every mode but the ground station repeats its four
        // (variant = pass % 4), whose arrays are indexed by them. The station
        // uses passes 4-7 for its "map objects" source: detect, synth, score
        // (with every option set) and tune.
        for (int pass = 0; pass < 8; ++pass) {
            const int variant = pass % 4;
            // Panels change shape with their own settings -- sim grows a file
            // list, track swaps its hints -- so each is laid out in more than
            // one state rather than only its default.
            Cfg c;
            c.mode = m;
            c.input = 0; c.replay = 0;
            // Variant 3 is the REFUSED state: nothing picked anywhere, so every
            // panel's blocker string is actually drawn and measured. The track
            // one is 436 px at its 0.40 scale and starts at x=28, so it reaches
            // well into the panel column -- exactly the kind of overrun the
            // check exists for, and it could not see it while every variant was
            // a runnable state.
            if (variant == 3) { c.input = -1; c.replay = -1; }
            c.simSource = variant;
            c.simNear = (variant == 2);      // lay out both toggle captions
            c.simTilt = variant % NSIM_TILT; // and the tilt captions
            c.designate = c.csv = (variant != 1);
            // Vary the world rows too, and include an ALL-OFF state -- without
            // one, blocker() returned "" in every checked variant and the
            // "pick at least one world" line was never laid out at all.
            for (int w = 0; w < NWORLDS; ++w) {
                c.bw[w] = c.ww[w] = c.ew[w] = (variant != 1) || (w == 0);
                if (variant == 3) c.bw[w] = c.ww[w] = c.ew[w] = false;
            }
            c.benchStereo = c.trainStereo = c.cuda = (variant == 1);
            c.benchOracle = (variant == 2);
            c.benchEgoKnown = (variant == 3);
            c.benchBrake = (variant == 2);
            c.benchBackup = variant == 2 ? 4 : variant == 1 ? 2 : 0;   // the longest labels and lines
            c.frameLimit = variant * 50;
            c.stepsIdx = variant;

            // A SYNTHETIC PYTHON STATE, and a different one per variant. The
            // check ran with g_py unprobed, so panelTrain always drew its short
            // "not checked yet" branch and the long interpreter paths -- the
            // ones that actually overflowed -- were never laid out at all. A
            // check that only ever sees the empty state is not checking the
            // panel, it is checking a placeholder.
            const PyState saved = g_py;
            const std::vector<std::string> savedMissions = g_missions;
            const std::vector<std::string> savedTlogs = g_tlogs;
            g_tlogs = variant == 3 ? std::vector<std::string>{}
                                   : std::vector<std::string>{"gcs.tlog",
                                                              "a_rather_long_flight_log_name_2026-12-01.tlog"};
            // gcs: the live link in variant 0 (every button clicked there),
            // a replay in 1 and 2, and in 3 a replay whose file has gone --
            // the refused state.
            const std::vector<std::string> savedMapDirs = g_mapDirs, savedTifs = g_tifs, savedParms = g_parms,
                                           savedAerial = g_aerial;
            g_aerial = {"models/a_rather_long_aerial_model_name_v8.onnx"};
            g_parms = variant == 3 ? std::vector<std::string>{}
                                   : std::vector<std::string>{"params.parm", "a_rather_long_vehicle_backup_2026.parm"};
            g_mapDirs = variant == 3 ? std::vector<std::string>{}
                                     : std::vector<std::string>{"map_cmac", "map_a_rather_long_flight_log_name"};
            g_tifs = variant == 3 ? std::vector<std::string>{}
                                  : std::vector<std::string>{"odm_orthophoto.tif",
                                                             "a_rather_long_odm_digital_surface_model.tif"};
            // vio: export of region (0), of a place with the long folder name and
            // every option on (2), and eval (1); variant 3 eval with no dataset,
            // the refused state. sitl/mission fly a place in variant 2.
            const std::vector<std::string> savedVioSets = g_vioSets;
            g_vioSets = variant == 3 ? std::vector<std::string>{}
                                     : std::vector<std::string>{"vio_region_1", "vio_map_a_rather_long_flight_log"};
            c.vAction = (variant == 1 || variant == 3) ? 1 : 0;
            c.vWorld = variant == 2 ? 1 : 0;
            c.vPlace = variant == 2 ? 1 : -1;
            c.vSet = variant == 1 ? 1 : -1;
            c.vAlt = c.vSpeed = c.vWind = c.vFrames = c.vAlign = variant == 2 || variant == 1 ? 1 : 0;
            c.vReal = c.vStereo = c.vSnow = variant == 2;
            c.vBase = variant != 2;
            if (variant == 2) { c.sWorld = 5; c.sHome = 1; c.mWorld = 5; c.mPlace = 1; }
            // The revisit sortie, with every one of its own options set: its
            // trip, VIO depth and heading, sensors and wind buttons appear only
            // with it, and no variant chose it before.
            if (variant == 2) {
                c.sSortie = 2; c.sTrip = 1; c.sVioFused = true; c.sVioOwnHdg = true; c.sVioNoScale = true; c.sWind = 1; c.sIdeal = true;
            }
            // The station's trip without GPS, broken on the way and on a small pack.
            if (variant == 1) { c.sSortie = 3; c.sEst = 4; c.sDock = 0; c.sFault = 0; c.sTFault = 2; c.sBatt = 2; }
            c.gOsmOnly = variant == 2 ? 1 : -1;
            // gcs: the live link in variant 0 (every button clicked there),
            // a replay in 1, the map fetch in 2 (around a .tlog's home, with
            // your own files), and in 3 a replay whose file has gone -- the
            // refused state.
            c.gSrc = pass >= 4 ? 3 : variant == 0 ? 0 : variant == 1 ? 1 : variant == 2 ? 2 : 1;
            // Passes 4 and 5: the "map objects" source -- a scan with a model,
            // and a synthetic map with the longer world name.
            c.gObjAct = pass == 5 ? 1 : pass == 6 ? 2 : pass == 7 ? 3 : 0;
            c.gSquares = pass == 6 ? 2 : 0;
            c.gTol = pass == 6 ? 2 : 0;
            c.gScoreDefaults = pass == 6;
            c.gSynthWorld = pass == 5 ? 1 : 0;
            c.gObjects = variant == 1;
            c.gDetector = pass == 4 || variant == 1 ? 1 : 0;
            c.gFile = variant == 3 ? 0 : 1;
            c.gConn = variant % NGCS_CONN;
            c.gSpeed = variant;
            c.gHeadless = variant % 3;
            c.gSysid = variant % 3;
            c.gMapMode = variant % 4;
            c.gMapDir = variant == 3 ? -1 : variant % 2;
            // Variant 2 lays out the fetch panel with the LONG names (the
            // .tlog to fetch around, the surface model). Clicks are only
            // walked in variant 0, the live panel, so the fetch buttons are
            // checked for layout and labels here, not for their clicks.
            c.gAt = variant == 2 ? 2 : 0;
            c.gOrtho = -1;
            c.gDsm = variant == 2 ? 1 : -1;
            c.gChanges = variant == 1 ? 2 : 0;
            // Only variant 0 is the live panel, so the commands row is laid out
            // ON here; its default label, "read-only", is the short one (and
            // the default state is what `gui --shot` renders).
            c.sOa = variant == 1;                       // its long label and note
            c.sPrxHold = variant == 1;
            c.sFault = variant == 1 ? 5 : variant == 2 ? 2 : 0;   // companion-crash: the longest label
            c.sFaultLimit = variant == 2 ? 2 : 1;
            c.gCommands = variant == 0;
            // The live panel with the LONG .parm name, the save and the check
            // on: the longest strip and the loading notes.
            c.gPLoad = variant == 0 ? 1 : -1;
            c.gPSave = c.gCheck = variant == 0;
            c.gScript = variant == 0 ? 2 : 0;          // the longest script, laid out in the strip
            g_missions = variant == 3 ? std::vector<std::string>{}
                                      : std::vector<std::string>{"missions/door.kms",
                                                                 "missions/over_person.kms",
                                                                 "a_rather_long_mission_name_here.kms"};
            // Every action's panel in turn; the richest (sim: files and its
            // options) in variant 0, where every button is clicked, and
            // compile with NO missions in variant 3, the refused state.
            {
                // 0 is not laid out here: its panel is two short lines.
                const int act[4] = {5, 2, 4, 1};
                c.mAction = act[variant];
            }
            kpy::Py fake;
            fake.exe = "C:\\Users\\Somebody\\AppData\\Local\\Programs\\"
                       "Python\\Python311\\python.exe";
            fake.major = 3; fake.minor = 11; fake.runs = true;
            fake.origin = "PATH, py -3.11";
            fake.voxelenv = (variant != 2);
            fake.rl = (variant == 0);
            g_py.probed = true;
            g_py.pys = {fake};
            g_py.abi = "3.11";

            std::vector<Btn> bs;
            std::vector<cv::Rect> texts;
            g_textBoxes = &texts;
            const cv::Mat im = compose(c, inputs, recs, bs);
            g_textBoxes = nullptr;
            const std::string tag =
                std::string(MODE_NAME[m]) + "/" + std::to_string(pass);

            // Text running underneath a button. This is the case the check was
            // blind to: it compared buttons against buttons, so a paragraph
            // drawn straight through "Install the RL stack" passed clean.
            for (const cv::Rect& t : texts)
                for (const Btn& b : bs)
                    if ((t & b.r).area() > 0) {
                        std::printf("%s: text overlaps button '%s'\n",
                                    tag.c_str(), b.label.c_str());
                        ++bad;
                    }
            // THE STRIP SHOWS THE WHOLE COMMAND. "you can type it instead" is
            // only true if nothing was dropped; TRACK is exempt because its
            // input is an arbitrary file name of any length.
            if (m != TRACK) {
                std::vector<std::string> tok{"kestrel", MODE_NAME[m]};
                for (const std::string& g : buildArgs(c, inputs, recs))
                    tok.push_back(g);
                int dropped = 0;
                wrapCmd(tok, W - 336, 0.44, STRIP_LINES, &dropped);
                if (dropped) {
                    std::printf("%s: command strip drops %d argument(s)\n",
                                tag.c_str(), dropped);
                    ++bad;
                }
            }
            // EVERY BUTTON DOES SOMETHING. Click each one (the actions -- RUN,
            // install, the interpreter list, shot, export -- are dispatched
            // before apply() and are skipped) and require that the command it
            // builds, the mode, or the panel itself changes. This is what would
            // have caught the demo's pose buttons, whose ids fell inside the
            // model list's range and whose clicks went there.
            if (variant == 0) {
                const std::vector<std::string> argv0 = buildArgs(c, inputs, recs);
                for (const Btn& b : bs) {
                    if (b.id == ID_RUN || b.id == ID_TRAIN_INSTALL || b.id == ID_TRAIN_PYTHONS ||
                        b.id == ID_D_SHOT || b.id == ID_D_EXPORT || b.id == ID_S_GETAP)
                        continue;
                    // THE CLICK MUST LAND ON THIS BUTTON: its own highlight or
                    // label changes, or the command does. A change somewhere
                    // else on the panel is not enough -- that is exactly what a
                    // click delivered to the wrong handler looks like (the pose
                    // buttons' clicks un-lit the policy list instead).
                    auto effect = [&](const Cfg& from, const std::vector<Btn>& fromBs,
                                      const cv::Mat& fromIm) {
                        Cfg d = from;
                        apply(b.id, d, inputs, recs);
                        if (d.mode != from.mode ||
                            buildArgs(d, inputs, recs) != buildArgs(from, inputs, recs))
                            return true;
                        std::vector<Btn> after;
                        const cv::Mat im2 = compose(d, inputs, recs, after);
                        const Btn* was = nullptr;
                        for (const Btn& q : fromBs) if (q.id == b.id) was = &q;
                        for (const Btn& q : after)
                            if (q.id == b.id && was && (q.on != was->on || q.label != was->label))
                                return true;
                        // A stepper's value is text drawn beside it: look
                        // there, and only there.
                        if (!was || im2.size() != fromIm.size()) return false;
                        cv::Rect near(was->r.x - 180, was->r.y - 30, was->r.width + 360,
                                      was->r.height + 60);
                        near &= cv::Rect(0, 0, fromIm.cols, fromIm.rows);
                        return cv::norm(fromIm(near), im2(near), cv::NORM_INF) > 0;
                    };
                    bool changed = effect(c, bs, im);
                    // A stepper already at its end, or a choice already made,
                    // legitimately changes nothing: move a neighbour first and
                    // click it again from there.
                    if (!changed) {
                        Cfg e = c;
                        for (const Btn& q : bs)
                            if (q.id != b.id && std::abs(q.id - b.id) <= 3) apply(q.id, e, inputs, recs);
                        std::vector<Btn> eBs;
                        const cv::Mat eIm = compose(e, inputs, recs, eBs);
                        changed = effect(e, eBs, eIm);
                    }
                    // A lit choice with nothing beside it to choose instead
                    // (the policy list with no .onnx found) is correct to
                    // change nothing.
                    bool alone = true;
                    for (const Btn& q : bs)
                        if (q.id != b.id && std::abs(q.id - b.id) <= 3) alone = false;
                    if (!changed && !(b.on && alone)) {
                        std::printf("%s: clicking '%s' (id %d) changes nothing\n", tag.c_str(),
                                    b.label.c_str(), b.id);
                        ++bad;
                    }
                }
            }
            // GREEN == THE FLAG IS EMITTED, for every plain flag toggle on
            // this panel. This is the rule that would have caught rawClear.
            {
                const std::vector<std::string> argv = buildArgs(c, inputs, recs);
                for (int f = 0; f < NFLAG_BTNS; ++f) {
                    if (FLAG_BTNS[f].mode != m) continue;
                    const auto has = [&](const char* q) { return std::find(argv.begin(), argv.end(), std::string(q)) != argv.end(); };
                    // (The position button has no one name: any of its four.)
                    const bool emitted = FLAG_BTNS[f].id == ID_S_VIO ? has("--vio") || has("--slam") || has("--slam-inertial") || has("--belly-vio")
                                                                     : has(FLAG_BTNS[f].flag);
                    for (const Btn& b : bs) {
                        if (b.id != FLAG_BTNS[f].id) continue;
                        if (b.on != emitted) {
                            std::printf("%s: '%s' is %s but %s is %s the command\n",
                                        tag.c_str(), b.label.c_str(),
                                        b.on ? "GREEN" : "grey", FLAG_BTNS[f].flag,
                                        emitted ? "in" : "NOT in");
                            ++bad;
                        }
                    }
                }
            }
            // TEXT THAT LEAVES THE WINDOW. Buttons were checked against the
            // canvas from the start and text was not, and the difference
            // showed the moment a panel got a fourth column: three note lines
            // written at x+570 simply ran off the right-hand edge, and the
            // check passed them clean because they overlapped nothing.
            // Nothing is drawn there to overlap -- that is the whole problem.
            for (const cv::Rect& t : texts)
                if ((t & cv::Rect(0, 0, im.cols, im.rows)) != t) {
                    std::printf("%s: text runs off the canvas at (%d,%d %dx%d)\n",
                                tag.c_str(), t.x, t.y, t.width, t.height);
                    ++bad;
                }
            // TEXT ON TOP OF TEXT. The same fourth column put two stepper hints
            // into each other -- "how much random stuff it tries" ran straight
            // through "both come down over this" -- and neither is a button, so
            // the button test above could not see it either. Two labels in one
            // place are less readable than one.
            for (size_t i = 0; i < texts.size(); ++i)
                for (size_t j = i + 1; j < texts.size(); ++j)
                    if ((texts[i] & texts[j]).area() > 0) {
                        std::printf("%s: text overlaps text at (%d,%d) / (%d,%d)\n",
                                    tag.c_str(), texts[i].x, texts[i].y,
                                    texts[j].x, texts[j].y);
                        ++bad;
                    }
            // The command strip is drawn last and over everything, so a panel
            // note that reaches it is clipped in half rather than overlapping
            // visibly. It is a fixed rectangle; check against it too.
            const cv::Rect strip(266, H - 96 - 18 * (STRIP_LINES - 2), W - 294, 44 + 18 * (STRIP_LINES - 2));
            for (const cv::Rect& t : texts)
                if ((t & strip).area() > 0 && t.y < H - 80) {
                    std::printf("%s: text runs under the command strip\n",
                                tag.c_str());
                    ++bad;
                }
            g_py = saved;
            g_missions = savedMissions;
            g_tlogs = savedTlogs;
            g_mapDirs = savedMapDirs;
            g_vioSets = savedVioSets;
            g_aerial = savedAerial;
            g_parms = savedParms;
            g_tifs = savedTifs;

            for (size_t i = 0; i < bs.size(); ++i) {
                const Btn& a = bs[i];
                if ((a.r & cv::Rect(0, 0, im.cols, im.rows)) != a.r) {
                    std::printf("%s: button '%s' is off the canvas\n",
                                tag.c_str(), a.label.c_str());
                    ++bad;
                }
                // ANY truncation at all. The old rule only fired below five
                // drawn characters, so "... (see what training does)" -- 27
                // characters that had lost the only word naming the state --
                // passed clean. A button label that does not fit its button is
                // a layout error whatever survives of it, and unlike a file
                // path there is no long tail here that was never meant to fit.
                const std::string drawn = fit(a.label, a.r.width - 16,
                                              a.go ? 0.62 : 0.52, false);
                if (!a.label.empty() && drawn != a.label) {
                    std::printf("%s: label '%s' does not fit its %d px button "
                                "(drawn as '%s')\n",
                                tag.c_str(), a.label.c_str(), a.r.width,
                                drawn.c_str());
                    ++bad;
                }
                for (size_t j = i + 1; j < bs.size(); ++j) {
                    if (bs[j].id == a.id) {
                        std::printf("%s: id %d used by '%s' and '%s'\n",
                                    tag.c_str(), a.id, a.label.c_str(),
                                    bs[j].label.c_str());
                        ++bad;
                    }
                    if ((a.r & bs[j].r).area() > 0) {
                        std::printf("%s: '%s' overlaps '%s'\n", tag.c_str(),
                                    a.label.c_str(), bs[j].label.c_str());
                        ++bad;
                    }
                }
            }
        }
    // THE GCS TAB: the header and sidebar around a station frame -- on the
    // canvas, nothing overlapping, no text under a button.
    {
        Cfg c;
        c.mode = GCS;
        std::vector<Btn> bs;
        std::vector<cv::Rect> texts;
        g_textBoxes = &texts;
        const cv::Mat im = composeStation(c, cv::Mat(760, 1280, CV_8UC3, cv::Scalar(0, 0, 0)),
                                          "kestrel gcs --connect tcp:127.0.0.1:5762 --tlog gcs.tlog --map gps "
                                          "--tiles map_a_rather_long_flight_log_name --objects",
                                          "on tcp:127.0.0.1:5762, no autopilot heard yet", bs);
        g_textBoxes = nullptr;
        const cv::Rect canvas(0, 0, im.cols, im.rows);
        for (size_t i = 0; i < bs.size(); ++i) {
            if ((bs[i].r & canvas) != bs[i].r) { std::printf("gcs tab: '%s' is off the canvas\n", bs[i].label.c_str()); ++bad; }
            for (size_t j = i + 1; j < bs.size(); ++j)
                if ((bs[i].r & bs[j].r).area() > 0) {
                    std::printf("gcs tab: '%s' overlaps '%s'\n", bs[i].label.c_str(), bs[j].label.c_str());
                    ++bad;
                }
            for (const cv::Rect& t : texts)
                if ((t & bs[i].r).area() > 0) {
                    std::printf("gcs tab: text overlaps button '%s'\n", bs[i].label.c_str());
                    ++bad;
                }
        }
    }
    std::printf("[gui check] %d layout violation(s)\n", bad);
    return bad;
}

int shot(const std::string& exeDir, const std::string& prefix, const Actions* act) {
    const std::vector<TrackInput> inputs = findTrackInputs(exeDir);
    const std::vector<std::string> recs = findRecordings(exeDir);
    refreshPy(exeDir);
    // THE SHOT MUST SEE WHAT THE WINDOW SEES. g_models is file-scope state that
    // run() refreshes; without this line --shot rendered the demo panel with an
    // empty policy list however many .onnx files were sitting there, so the one
    // artefact that gets reviewed over ssh showed a control that looks broken.
    refreshModels(exeDir);
    refreshMissions(exeDir);
    refreshTlogs(exeDir);
    refreshMaps(exeDir);
    int n = 0;
    for (int m = 0; m < NMODES; ++m) {
        Cfg c;
        c.mode = m;
        if (!inputs.empty()) c.input = 0;
        if (!recs.empty())   c.replay = 0;
        if (m == SIM && !recs.empty()) c.simSource = 2;   // show the replay list
        if (m == DEMO && !g_models.empty()) c.dModel = 0; // and the policy list
        if (m == MISSION) c.mAction = 5;                  // the richest mission panel: scenarios
        std::vector<Btn> bs;
        const cv::Mat im = compose(c, inputs, recs, bs);
        const std::string f = prefix + "_" + MODE_NAME[m] + ".png";
        if (cv::imwrite(f, im)) { std::printf("%s\n", f.c_str()); ++n; }
    }
    // THE GCS TAB as the window shows it: an idle station (nothing connected)
    // in its place. The settings panel above is what SETUP shows.
    if (act && act->gcsTab) {
        std::string why;
        std::unique_ptr<Tab> t = act->gcsTab({}, why);
        if (t) {
            Cfg c;
            c.mode = GCS;
            std::vector<Btn> bs;
            const cv::Mat im = composeStation(c, t->frame(), "kestrel gcs --connect tcp:127.0.0.1:5762 --tlog gcs.tlog",
                                              t->status(), bs);
            const std::string f = prefix + "_gcs_tab.png";
            if (cv::imwrite(f, im)) { std::printf("%s\n", f.c_str()); ++n; }
        }
    }
    return n;
}

}  // namespace kgui
#endif  // SIM_HAVE_HIGHGUI
