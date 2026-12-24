// `kestrel gcs` -- a MAVLink ground station for ArduPilot
// (onboard/docs/GCS_PLAN.md): M1 the station, M2 its commands.
//
// The link, the vehicle state, the commands and the .tlog are
// kestrel_gcs_core.*, with no OpenCV; this file draws them. ONE FUNCTION
// DRAWS THE WHOLE STATION (render), from a snapshot, so the live window,
// --shot and --headless show the same thing, and the picture can be made
// with no display at all -- the only way it gets looked at over ssh or in CI.
//
// THE LOOK IS AN INSTRUMENT'S, ON PURPOSE. A ground station is read at a
// glance by someone whose eyes belong on the aircraft, so it borrows the
// conventions cockpit displays settled on, and keeps them strictly:
//
//   - type is B612 (kestrel_ui.hpp), drawn for cockpit screens;
//   - COLOUR MEANS ONE THING EACH: green engaged/normal, cyan selected or
//     informational, amber caution, red warning, MAGENTA a target this
//     station commanded, white a measurement, grey a label. Nothing is
//     coloured for decoration;
//   - a value that stopped arriving gets a red FAILURE FLAG (ATT, SPD, ALT)
//     or goes grey with its age -- never shown as current;
//   - alerts are one ranked list (warnings, then cautions, then advisories),
//     not a status scattered over panels;
//   - commands that cannot be taken back (arm, take off, GUIDED, force
//     disarm) take two clicks within 3 s; the ones that make the aircraft
//     safer (BRAKE, LOITER, ALT HOLD, RTL, LAND) take one.
#include "kestrel_gcs.hpp"
#include "kestrel_gcs_core.hpp"
#include "kestrel_map.hpp"
#include "kestrel_ui.hpp"
#include "map_detect.hpp"
#include "map_known.hpp"
#include "dock_video.hpp"   // kvid::Video
#include "map_synth.hpp"
#include "voxel_world.hpp"
#include "ap_param_rules.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <csignal>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#ifdef SIM_HAVE_HIGHGUI
#include <opencv2/highgui.hpp>
#endif

namespace kgcs {
namespace {

using kui::SANS;
using kui::SANS_BOLD;
using kui::MONO;
using kui::MONO_BOLD;

const int W = 1280, H = 760;
constexpr double kPi = 3.14159265358979323846;

// ------------------------------------------------------------------ palette
// BGR. See the header: each colour has exactly one meaning.
const cv::Scalar BG      {14, 12, 10};
const cv::Scalar BAR     {19, 17, 15};
const cv::Scalar PANEL   {21, 19, 17};
const cv::Scalar WELL    {12, 11, 10};      // behind readouts
const cv::Scalar RULE    {50, 46, 42};
const cv::Scalar INK     {238, 234, 230};   // a measurement
const cv::Scalar DIM     {150, 143, 136};   // a label
const cv::Scalar FAINT   {98, 92, 87};      // stale, disabled
const cv::Scalar GREEN   {120, 214, 70};    // engaged / normal
const cv::Scalar CYAN    {226, 200, 90};    // selected / advisory
const cv::Scalar AMBER   {40, 172, 246};    // caution
const cv::Scalar RED     {72, 72, 236};     // warning
const cv::Scalar MAGENTA {220, 96, 220};    // commanded by this station
const cv::Scalar SYMBOL  {36, 198, 250};    // the aircraft symbol
const cv::Scalar SKY     {150, 98, 44};
const cv::Scalar GROUND  {46, 72, 104};
const cv::Scalar DARK    {18, 14, 12};      // text on a filled box

void T(cv::Mat& im, const std::string& s, int x, int y, int px, const cv::Scalar& c, kui::Face f = SANS,
       kui::Align a = kui::LEFT) {
    kui::text(im, s, x, y, px, c, f, a);
}
int TW(const std::string& s, int px, kui::Face f = SANS) { return kui::width(s, px, f); }
std::string fmt(const char* f, double a) { char b[64]; std::snprintf(b, sizeof b, f, a); return b; }

std::string age(double t, double now) {
    if (t < 0) return "never";
    const double a = now - t;
    if (a < 1.0) return "now";
    if (a < 120) return fmt("%.0f s", a);
    return fmt("%.0f min", a / 60);
}
bool fresh(double t, double now, double maxAge) { return t >= 0 && now - t <= maxAge; }
double wrap360(double d) { d = std::fmod(d, 360.0); return d < 0 ? d + 360.0 : d; }

void panel(cv::Mat& im, const cv::Rect& r, const std::string& title) {
    cv::rectangle(im, r, PANEL, cv::FILLED);
    cv::rectangle(im, r, RULE, 1);
    if (title.empty()) return;
    T(im, title, r.x + 10, r.y + 17, 11, DIM, SANS_BOLD);
    cv::line(im, {r.x + 1, r.y + 25}, {r.x + r.width - 2, r.y + 25}, RULE, 1);
}

// An annunciator: a word in a box. Filled for an active warning or caution;
// outlined for a state. Returns its width.
int annun(cv::Mat& im, int x, int y, int h, const std::string& s, const cv::Scalar& c, bool filled, int px = 13,
          kui::Face f = SANS_BOLD) {
    const int w = TW(s, px, f) + 16;
    if (filled) cv::rectangle(im, {x, y, w, h}, c, cv::FILLED);
    else cv::rectangle(im, {x, y, w, h}, c, 1);
    T(im, s, x + 8, y + h / 2 + kui::capHeight(px, f) / 2, px, filled ? DARK : c, f);
    return w;
}

// A failure flag over an instrument whose data stopped: red, boxed.
void flag(cv::Mat& im, int cx, int cy, const std::string& s) {
    const int w = TW(s, 18, MONO_BOLD) + 14;
    cv::rectangle(im, {cx - w / 2, cy - 14, w, 28}, WELL, cv::FILLED);
    cv::rectangle(im, {cx - w / 2, cy - 14, w, 28}, RED, 2);
    T(im, s, cx, cy + 7, 18, RED, MONO_BOLD, kui::CENTER);
}

// ---------------------------------------------------------------- UI state
enum HotId {
    H_NONE = 0, H_ARM, H_DISARM, H_TAKEOFF, H_TALT_M, H_TALT_P, H_GUIDED, H_LOITER, H_ALTHOLD, H_BRAKE, H_RTL,
    H_LAND, H_FORCE, H_TAB_LOCAL, H_TAB_GPS, H_TAB_3D, H_ZOOM_IN, H_ZOOM_OUT, H_TURN_L, H_TURN_R,
    H_TAB_PARAMS, H_P_CHECK, H_P_REFETCH, H_P_EDIT, H_P_SET, H_P_CANCEL,
    H_DETECT, H_OBJECTS, H_SCAN, H_BOX_CANCEL, H_STYLE, H_CENTRE, H_MAPPED, H_START_SITL,
    H_PLAN, H_WP_ALT_M, H_WP_ALT_P, H_WP_SPD_M, H_WP_SPD_P, H_WP_UNDO, H_WP_CLEAR, H_UPLOAD, H_MSTART, H_PHOTOS, H_WP_END,
    H_P_ROW0 = 1000                  // + the visible row
};
struct Hot { cv::Rect r; int id; };

struct Ui {
    kmap::MapStore store;
    int mapMode = 0;                 // 0 local, 1 gps, 2 3d, 3 parameters
    double zoomBias = 0, azimuth = 210, driftPct = 3;
    float takeoffAlt = 5;
    int confirmId = H_NONE;
    double confirmUntil = 0;
    cv::Point mouse{-1, -1};
    bool commands = false, replay = false, replayDone = false;
    std::string source;
    uint8_t ourSysid = 255;
    std::deque<CommandResult> results;
    bool haveOwn = false;
    uint32_t ownMode = 0;
    double ownT = -1;
    std::string script;              // "SCRIPT 3/9  arm" while --do runs
    std::vector<Hot> hots;           // filled by render
    // The PARAMS tab. Keys type into the filter (or the value being edited);
    // a value is SENT only by two clicks on SET, never by a key.
    GcsLink::ParamState par;         // refreshed while the tab is open
    std::string filter, sel, edit, editErr;
    bool editing = false, checkView = false;
    int scroll = 0, rowsVisible = 1;
    std::vector<std::string> rowNames;   // the visible rows, top to bottom
    // OBJECTS FROM THE SATELLITE VIEW (map_detect.hpp), on the GPS tab.
    // DETECT freezes the view (so a box stays where it was drawn; right-drag
    // pans it), a left-drag draws the box, SCAN runs the job on its own
    // thread; OBJECTS draws what DIR/objects/objects.geojson holds.
    bool objectsOn = false, detectOn = false;
    // THE GPS MAP IS DRAGGED like any map: a left-drag (or right-drag) moves
    // it, and from then on it stays where it was put -- it no longer follows
    // the aircraft -- until CENTRE (or 'c'). STREETS draws the folder's street
    // map instead of imagery ('s').
    bool freeView = false, panning = false, streets = false;
    // MAPPED: the folder's known roads and buildings (OpenStreetMap, or a
    // synthetic world's truth), map_known.hpp -- 'k' or its button.
    kknown::Known known;
    bool haveKnown = false, mappedOn = false;
    // START SITL FLIGHT (Station::setStartSitl): drawn while nothing is heard.
    bool canStartSitl = false, startSitlClicked = false;
    std::string startMsg;
    double startMsgUntil = 0;
    double freeLat = 0, freeLon = 0;
    kmap::View frozenView, lastView;
    double frozenBias = 0;
    cv::Rect mapArea;                // the map's pixels on screen
    bool dragging = false, haveBox = false;
    cv::Point dragA, dragB;          // map-area pixels
    double boxLatA = 0, boxLonA = 0, boxLatB = 0, boxLonB = 0;
    kdet::Plan plan;
    std::string detector = "classic", labels, detectMsg;
    double detectMsgUntil = 0;
    std::shared_ptr<kdet::ScanJob> job;
    kdet::ObjectStore objects;
    // PLAN: A MISSION drawn on the GPS map -- a click puts a waypoint, a drag
    // still pans -- at one height and speed, then UPLOAD (the MAVLink mission
    // protocol: TAKEOFF, the waypoints, RETURN TO LAUNCH) and START, two clicks:
    // GUIDED, arm, MISSION_START -- ArduPilot then flies it in AUTO.
    bool planOn = false;
    struct Wp { double lat = 0, lon = 0; };
    std::vector<Wp> wps;
    float wpAlt = 20.f, wpSpeed = 6.f;
    // How it ends: RETURN TO LAUNCH, or LAND AT HOME -- back over home at 8 m,
    // then NAV_LAND, which ArduPilot flies on its precision landing when it has
    // one (a dock's marker cannot be read from mission height).
    bool endLand = false;
    bool planPending = false;            // a left press on the map, not yet a drag
    cv::Point planDown;
    MissionUpload mission;               // the link's upload, refreshed each frame
    std::vector<mav::MissionItemInt> missionItems;
    StartSequence start;                 // START confirmed: GUIDED, arm, MISSION_START (the core's)
    std::string planMsg;                 // what became of the last UPLOAD click, when it was not sent
    // THE PLAN AS IT WAS UPLOADED. START flies what the autopilot HOLDS, so an
    // edit after UPLOAD leaves the map showing one mission and START flying
    // another: planEdited() turns START off until it is uploaded again. With
    // no waypoints of its own the map draws the uploaded mission itself.
    struct Uploaded { std::vector<Wp> wps; float alt = 0, speed = 0; bool endLand = false; } uploaded;
    bool planEdited() const {
        if (mission.state != MissionUpload::ACCEPTED && mission.state != MissionUpload::SENDING) return false;
        if (wpAlt != uploaded.alt || wpSpeed != uploaded.speed || endLand != uploaded.endLand) return true;
        if (wps.empty()) return false;
        if (wps.size() != uploaded.wps.size()) return true;
        for (size_t i = 0; i < wps.size(); ++i)
            if (wps[i].lat != uploaded.wps[i].lat || wps[i].lon != uploaded.wps[i].lon) return true;
        return false;
    }
    // PHOTOS: the companion's CAMERA_IMAGE_CAPTURED, on the map and as
    // thumbnails (the file, when this station can read it).
    bool photosOn = true;
    std::map<int, cv::Mat> thumbs;
    std::map<int, bool> thumbTried;
};

double wallS() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

const char* MAP_MODE[] = {"local", "gps", "3d", "params"};
constexpr int N_MAP_MODES = 4;

bool ownChange(const ModeChange& m, const Ui& ui) {
    return ui.haveOwn && ui.ownMode == m.to && std::fabs(m.t - ui.ownT) < 3.0;
}

// The altitude this station last told the aircraft to climb to, while it
// matters: accepted, recent, and the aircraft still armed. NaN otherwise.
double takeoffTarget(const Vehicle& v, const Ui& ui, double now) {
    if (!v.armed) return std::numeric_limits<double>::quiet_NaN();
    for (auto r = ui.results.rbegin(); r != ui.results.rend(); ++r) {
        if (r->command != mav::CMD_NAV_TAKEOFF || r->state != CommandResult::ACCEPTED) continue;
        if (now - r->tDone > 120) break;
        float a = 0;
        if (std::sscanf(r->label.c_str(), "takeoff %f", &a) == 1) return a;
    }
    return std::numeric_limits<double>::quiet_NaN();
}

// --------------------------------------------------------------------- PFD
void drawAdi(cv::Mat& A, const Vehicle& v, double now) {
    const float Wd = float(A.cols), Hd = float(A.rows);
    const cv::Point2f c(Wd / 2, Hd / 2);
    const bool have = v.attT >= 0;
    const bool stale = !fresh(v.attT, now, 1.0);
    const float roll = have ? v.att.roll : 0.f, pitch = have ? v.att.pitch : 0.f;
    const float k = Hd / 48.f;                                   // px per degree
    const float pd = pitch * 180.f / float(kPi);
    const cv::Point2f d(std::cos(roll), -std::sin(roll));        // along the horizon
    const cv::Point2f n(std::sin(roll), std::cos(roll));         // toward the ground
    const cv::Point2f hc = c + n * (pd * k);
    A.setTo(SKY);
    const float L = 4000.f;
    const std::vector<cv::Point> g{hc + d * L, hc + d * L + n * L, hc - d * L + n * L, hc - d * L};
    cv::fillConvexPoly(A, g, GROUND, cv::LINE_AA);
    cv::line(A, hc - d * L, hc + d * L, INK, 2, cv::LINE_AA);
    const float rr = std::min(Wd, Hd) * 0.42f;
    for (int p = -40; p <= 40; p += 5) {
        if (!p) continue;
        const cv::Point2f q = c + n * ((pd - float(p)) * k);
        if (std::hypot(q.x - c.x, q.y - c.y) > rr - 18.f) continue;
        const float half = p % 10 == 0 ? 36.f : 14.f;
        cv::line(A, q - d * half, q + d * half, INK, 1, cv::LINE_AA);
        if (p % 10 == 0)
            for (int s : {-1, 1}) {
                const cv::Point2f lp = q + d * (float(s) * (half + 13.f));
                T(A, std::to_string(std::abs(p)), int(lp.x), int(lp.y) + 4, 11, INK, MONO, kui::CENTER);
            }
    }
    // Roll scale, fixed; the pointer turns with the sky.
    cv::ellipse(A, c, cv::Size(int(rr), int(rr)), -90, -60, 60, INK, 1, cv::LINE_AA);
    for (int a : {-60, -45, -30, -20, -10, 10, 20, 30, 45, 60}) {
        const float ar = float(a) * float(kPi) / 180.f;
        const cv::Point2f u(std::sin(ar), -std::cos(ar));
        cv::line(A, c + u * rr, c + u * (rr + (a % 30 == 0 ? 12.f : 7.f)), INK, 2, cv::LINE_AA);
    }
    {
        const cv::Point2f top = c + cv::Point2f(0, -rr);
        const std::vector<cv::Point> z{top, top + cv::Point2f(-7, -11), top + cv::Point2f(7, -11)};
        cv::polylines(A, z, true, INK, 1, cv::LINE_AA);
        const cv::Point2f up(-std::sin(roll), -std::cos(roll)), side(std::cos(roll), -std::sin(roll));
        const cv::Point2f tip = c + up * (rr - 2.f);
        const std::vector<cv::Point> tri{tip, tip - up * 11.f + side * 7.f, tip - up * 11.f - side * 7.f};
        cv::fillConvexPoly(A, tri, INK, cv::LINE_AA);
    }
    // The aircraft: fixed, outlined so it reads on sky and ground alike.
    auto bar = [&](int x0, int x1) {
        cv::rectangle(A, {x0 - 1, int(c.y) - 4, x1 - x0 + 2, 8}, DARK, cv::FILLED);
        cv::rectangle(A, {x0, int(c.y) - 3, x1 - x0, 6}, SYMBOL, cv::FILLED);
    };
    bar(int(c.x) - 84, int(c.x) - 30);
    bar(int(c.x) + 30, int(c.x) + 84);
    cv::rectangle(A, {int(c.x) - 34, int(c.y) - 3, 6, 16}, SYMBOL, cv::FILLED);
    cv::rectangle(A, {int(c.x) + 28, int(c.y) - 3, 6, 16}, SYMBOL, cv::FILLED);
    cv::rectangle(A, {int(c.x) - 4, int(c.y) - 4, 8, 8}, DARK, cv::FILLED);
    cv::rectangle(A, {int(c.x) - 3, int(c.y) - 3, 6, 6}, SYMBOL, cv::FILLED);
    if (stale) {
        cv::Mat shade(A.size(), A.type(), cv::Scalar(26, 24, 22));
        cv::addWeighted(A, 0.3, shade, 0.7, 0, A);
        flag(A, int(c.x), int(c.y) - 40, "ATT");
        if (have) T(A, age(v.attT, now) + " old", int(c.x), int(c.y) - 10, 12, DIM, SANS, kui::CENTER);
    }
}

// A vertical tape: value at the centre, scale scrolling past. `left`: the
// scale's ticks hang from the left edge (altitude) or the right (speed).
void drawTape(cv::Mat& S, double value, bool have, bool stale, double ppu, int labelEvery, bool ticksLeft,
              const std::string& title, const std::string& unit, const std::string& failText, double target,
              int decimals) {
    S.setTo(cv::Scalar(24, 21, 19));
    const int w = S.cols, h = S.rows, cy = h / 2;
    if (!have || stale) {
        flag(S, w / 2, cy, failText);
    } else {
        const int lo = int(std::floor(value - cy / ppu)) - 1, hi = int(std::ceil(value + cy / ppu)) + 1;
        for (int u = lo; u <= hi; ++u) {
            if (u < 0 && labelEvery < 5) continue;                 // no negative speed
            const int y = int(std::lround(cy - (u - value) * ppu));
            const bool major = u % labelEvery == 0;
            const int len = major ? 10 : 5;
            if (ticksLeft) cv::line(S, {0, y}, {len, y}, major ? INK : DIM, 1);
            else cv::line(S, {w - 1 - len, y}, {w - 1, y}, major ? INK : DIM, 1);
            if (major && std::abs(y - cy) > 18)
                T(S, std::to_string(u), ticksLeft ? 14 : w - 14, y + 5, 12, INK, MONO,
                  ticksLeft ? kui::LEFT : kui::RIGHT);
        }
        if (!std::isnan(target)) {
            // A target this station commanded: a magenta bug, pinned to the
            // tape's end when off scale.
            int y = int(std::lround(cy - (target - value) * ppu));
            y = std::max(30, std::min(h - 30, y));
            const int x0 = ticksLeft ? 0 : w - 1, s = ticksLeft ? 1 : -1;
            const std::vector<cv::Point> bug{{x0, y - 8}, {x0 + s * 9, y - 8}, {x0 + s * 9, y - 3}, {x0 + s * 4, y},
                                             {x0 + s * 9, y + 3}, {x0 + s * 9, y + 8}, {x0, y + 8}};
            cv::fillPoly(S, std::vector<std::vector<cv::Point>>{bug}, MAGENTA, cv::LINE_AA);
        }
        // The readout window.
        const cv::Rect box(3, cy - 16, w - 6, 32);
        cv::rectangle(S, box, WELL, cv::FILLED);
        cv::rectangle(S, box, INK, 1);
        T(S, fmt(decimals ? "%.1f" : "%.0f", value), w / 2, cy + 8, 18, INK, MONO_BOLD, kui::CENTER);
    }
    // Title band and unit band.
    cv::rectangle(S, {0, 0, w, 22}, BAR, cv::FILLED);
    T(S, title, w / 2, 15, 11, DIM, SANS_BOLD, kui::CENTER);
    if (!std::isnan(target)) {
        cv::rectangle(S, {0, 22, w, 18}, BAR, cv::FILLED);
        T(S, fmt("%.1f", target), w / 2, 36, 12, MAGENTA, MONO_BOLD, kui::CENTER);
    }
    cv::rectangle(S, {0, h - 20, w, 20}, BAR, cv::FILLED);
    T(S, unit, w / 2, h - 6, 11, DIM, SANS, kui::CENTER);
}

void drawPfd(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now, double target) {
    cv::Mat roi = im(R);
    roi.setTo(PANEL);
    const int spdW = 62, altW = 66, vsiW = 22, hdgH = 40;
    const int aw = R.width - spdW - altW - vsiW, ah = R.height - hdgH;
    cv::Mat adi = roi(cv::Rect(spdW, 0, aw, ah));
    drawAdi(adi, v, now);

    // Each value judged by the age of the message IT came from.
    double gs = 0, gsT = -1;
    const bool haveGs = groundSpeed(v, gs, &gsT);
    cv::Mat spd = roi(cv::Rect(0, 0, spdW, ah));
    drawTape(spd, gs, haveGs, !fresh(gsT, now, 2.0), 22.0, 2, false, "GS", "m/s", "SPD",
             std::numeric_limits<double>::quiet_NaN(), 1);

    double alt = 0, altT = -1;
    const bool haveAlt = relAltitude(v, alt, &altT);
    cv::Mat al = roi(cv::Rect(spdW + aw, 0, altW, ah));
    drawTape(al, alt, haveAlt, !fresh(altT, now, 2.0), 10.0, 5, true, "ALT", "m rel", "ALT", target, 1);

    // Vertical speed: a bar from the centre, +-5 m/s full scale.
    cv::Mat vs = roi(cv::Rect(spdW + aw + altW, 0, vsiW, ah));
    vs.setTo(cv::Scalar(24, 21, 19));
    double climb = 0, climbT = -1;
    const bool climbOk = climbRate(v, climb, &climbT) && fresh(climbT, now, 2.0);
    {
        const int cy = ah / 2, span = ah / 2 - 34;
        for (double m : {-5.0, -2.0, -1.0, 0.0, 1.0, 2.0, 5.0}) {
            const int y = int(cy - m / 5.0 * span);
            cv::line(vs, {0, y}, {m == 0 ? 10 : 5, y}, DIM, 1);
        }
        if (climbOk) {
            const int y = int(cy - std::max(-5.0, std::min(5.0, climb)) / 5.0 * span);
            cv::rectangle(vs, cv::Rect(cv::Point(7, std::min(cy, y)), cv::Point(vsiW - 5, std::max(cy, y) + 1)), INK,
                          cv::FILLED);
        }
        cv::rectangle(vs, {0, 0, vsiW, 22}, BAR, cv::FILLED);
        T(vs, "VS", vsiW / 2, 15, 11, DIM, SANS_BOLD, kui::CENTER);
        cv::rectangle(vs, {0, ah - 20, vsiW, 20}, BAR, cv::FILLED);
        if (climbOk)
            T(vs, std::fabs(climb) < 0.5 ? std::string("0") : fmt("%+.0f", climb), vsiW / 2, ah - 6, 11, INK, MONO,
              kui::CENTER);
    }

    // Heading.
    cv::Mat hd = roi(cv::Rect(0, ah, R.width, hdgH));
    hd.setTo(cv::Scalar(24, 21, 19));
    cv::line(hd, {0, 0}, {R.width, 0}, RULE, 1);
    const bool haveHdg = v.attT >= 0;
    const double hdg = haveHdg ? wrap360(v.att.yaw * 180.0 / kPi) : 0.0;
    if (haveHdg && fresh(v.attT, now, 1.0)) {
        const double ppd = 4.0, half = R.width / 2.0 / ppd;
        for (int dg = int(std::floor(hdg - half)) - 5; dg <= int(std::ceil(hdg + half)) + 5; ++dg) {
            if (dg % 5) continue;
            const int x = int(R.width / 2.0 + (dg - hdg) * ppd);
            const int w360 = int(wrap360(dg));
            cv::line(hd, {x, 1}, {x, w360 % 10 == 0 ? 10 : 6}, w360 % 10 == 0 ? INK : DIM, 1);
            if (w360 % 30 == 0 && x > 16 && x < R.width - 16) {   // never a label cut by the edge
                const char* card = w360 == 0 ? "N" : w360 == 90 ? "E" : w360 == 180 ? "S" : w360 == 270 ? "W" : nullptr;
                T(hd, card ? card : std::to_string(w360 / 10), x, 29, card ? 15 : 12, card ? INK : DIM,
                  card ? SANS_BOLD : MONO, kui::CENTER);
            }
        }
        const cv::Rect box(R.width / 2 - 30, 4, 60, 32);
        cv::rectangle(hd, box, WELL, cv::FILLED);
        cv::rectangle(hd, box, INK, 1);
        T(hd, fmt("%03.0f", hdg) + "°", R.width / 2, 27, 18, INK, MONO_BOLD, kui::CENTER);
    } else {
        flag(hd, R.width / 2, hdgH / 2, "HDG");
    }
    cv::rectangle(im, R, RULE, 1);
}

// ---------------------------------------------------------------- top bar
void drawTop(cv::Mat& im, const Vehicle& v, const LinkStats& ls, double now, Ui& ui) {
    cv::rectangle(im, {0, 0, W, 44}, BAR, cv::FILLED);
    cv::line(im, {0, 44}, {W, 44}, RULE, 1);
    int x = 12;
    if (ui.replay) x += annun(im, x, 10, 24, ui.replayDone ? "REPLAY END" : "REPLAY", CYAN, false);
    else if (v.linkUp(now)) x += annun(im, x, 10, 24, "LINK", GREEN, false);
    else if (v.locked()) x += annun(im, x, 10, 24, "LINK LOST " + age(v.hbT, now), RED, true);
    else x += annun(im, x, 10, 24, "WAITING", AMBER, false);
    x += 14;
    std::string veh = !v.locked() ? "no autopilot heard"
                    : v.autopilot == mav::MAV_AUTOPILOT_ARDUPILOTMEGA
                          ? std::string(isCopterType(v.mavType) ? "ArduCopter " : "ArduPilot ") + v.firmware
                          : "autopilot";
    T(im, veh, x, 21, 15, v.locked() ? INK : DIM, SANS_BOLD);
    T(im, kui::fit((v.locked() ? "sys " + std::to_string(v.sysid) + "   " : std::string()) + ui.source, 300, 11, MONO),
      x, 37, 11, DIM, MONO);
    // NOTHING HEARD, AND THIS STATION CAN START SITL: the button, where the
    // flight mode goes once there is one.
    if (ui.canStartSitl && !v.locked() && !ui.replay) {
        const cv::Rect r(470, 7, 190, 30);
        const bool hover = r.contains(ui.mouse);
        cv::rectangle(im, r, hover ? cv::Scalar(52, 46, 38) : cv::Scalar(34, 31, 28), cv::FILLED);
        cv::rectangle(im, r, GREEN, 1);
        T(im, "START SITL FLIGHT", r.x + r.width / 2, r.y + 20, 13, GREEN, SANS_BOLD, kui::CENTER);
        ui.hots.push_back({r, H_START_SITL});
    }

    // Mode, armed, and who set the mode: the flight-mode annunciator.
    if (v.locked()) {
        const std::string mode = modeName(v.mavType, v.mode);
        const bool live = v.linkUp(now) || ui.replay;
        int mx = 470;
        const int mw = TW(mode, 22, MONO_BOLD) + 20;
        cv::rectangle(im, {mx, 6, mw, 32}, live ? GREEN : FAINT, 1);
        T(im, mode, mx + 10, 31, 22, live ? GREEN : FAINT, MONO_BOLD);
        mx += mw + 10;
        // With the link gone these are what it WAS: said so, and not lit.
        if (live) mx += annun(im, mx, 10, 24, v.armed ? "ARMED" : "DISARMED", v.armed ? RED : DIM, v.armed) + 12;
        else mx += annun(im, mx, 10, 24, v.armed ? "WAS ARMED" : "WAS DISARMED", FAINT, false) + 12;
        std::string who;
        cv::Scalar wc = DIM;
        if (!v.modeChanges.empty()) {
            const ModeChange& m = v.modeChanges.back();
            if (ownChange(m, ui)) { who = "set by this station, " + age(m.t, now) + " ago"; wc = MAGENTA; }
            else who = (ui.commands ? "set elsewhere (RC, failsafe), " : "changed ") + age(m.t, now) + " ago";
        }
        static const char* kLand[] = {"", "ON GROUND", "IN AIR", "TAKING OFF", "LANDING"};
        if (v.extT >= 0 && v.ext.landedState >= 1 && v.ext.landedState <= 4)
            T(im, (live && (ui.replay || fresh(v.extT, now, 5.0)) ? "" : "WAS ") + std::string(kLand[v.ext.landedState]),
              mx, 21, 12, live ? INK : FAINT, SANS_BOLD);
        T(im, who, mx, 37, 11, wc);
    }
    // Right: commands on or off, and the link's numbers.
    int rx = W - 12;
    const std::string cs = ui.replay ? "REPLAY: NO COMMANDS" : ui.commands ? "COMMANDS ON" : "READ-ONLY";
    const int cw = TW(cs, 12, SANS_BOLD) + 16;
    rx -= cw;
    annun(im, rx, 10, 24, cs, ui.commands ? AMBER : DIM, false, 12);
    rx -= 12;
    char b[120];
    std::snprintf(b, sizeof b, "LOSS %.1f%%   %.1f kB/s   HB %s", 100.0 * v.lossFraction(), ls.rxBytesPerS / 1000.0,
                  v.hbT >= 0 ? age(v.hbT, now).c_str() : "--");
    T(im, b, rx, 27, 12, DIM, MONO, kui::RIGHT);
}

// ---------------------------------------------------------------- alerts
// 0 warning, 1 caution, 2 advisory. A short headline in capitals, and the
// detail under it: the line that tells the operator what to do about it.
struct Alert { int level; std::string text; std::string detail; };

std::vector<Alert> alertsOf(const Vehicle& v, double now, const Ui& ui, double uncertainty, bool gnss) {
    std::vector<Alert> a;
    if (ui.replay) a.push_back({2, "REPLAY", "what was recorded, not now"});
    if (!ui.startMsg.empty() && wallS() < ui.startMsgUntil) a.push_back({2, "SITL", ui.startMsg});
    if (!v.locked()) { a.push_back({1, "NO AUTOPILOT", "nothing heard on " + ui.source}); return a; }
    if (!ui.replay && !v.linkUp(now)) a.push_back({0, "LINK LOST", "no heartbeat for " + age(v.hbT, now)});
    if (v.rebootT >= 0 && now - v.rebootT < 60)
        a.push_back({0, "AUTOPILOT REBOOTED", age(v.rebootT, now) + " ago: upload the mission again; origin and home may differ"});
    if (v.systemStatus == 5) a.push_back({0, "AUTOPILOT CRITICAL", "MAV_STATE_CRITICAL: a failsafe may be active"});
    if (v.systemStatus >= 6) a.push_back({0, "AUTOPILOT EMERGENCY", "MAV_STATE_EMERGENCY"});
    if (v.ekfT >= 0) {
        const uint16_t f = v.ekf.flags;
        const bool pos = f & (mav::EKF_POS_HORIZ_ABS | mav::EKF_POS_HORIZ_REL);
        if (!(f & mav::EKF_ATTITUDE)) a.push_back({0, "EKF: NO ATTITUDE", "the estimator has failed"});
        if (!pos) a.push_back({v.armed ? 0 : 1, "EKF: NO POSITION", "GUIDED, LOITER and RTL will refuse"});
        if (f & mav::EKF_GPS_GLITCH) a.push_back({1, "EKF: GPS GLITCH", "GNSS rejected by the EKF"});
        const float worst = std::max({v.ekf.velVar, v.ekf.posHorizVar, v.ekf.posVertVar, v.ekf.compassVar});
        if (worst > 0.8f) a.push_back({1, "EKF VARIANCE HIGH", fmt("worst %.2f (ArduPilot's red line is 0.8)", worst)});
    }
    if (v.sysT >= 0 && v.sys.remainingPct >= 0) {
        if (v.sys.remainingPct < 10)
            a.push_back({0, "BATTERY " + std::to_string(v.sys.remainingPct) + " %", "land now"});
        else if (v.sys.remainingPct < 25)
            a.push_back({1, "BATTERY LOW " + std::to_string(v.sys.remainingPct) + " %", "plan to land"});
    }
    if (v.compHbT >= 0 && v.compSys == ui.ourSysid && fresh(v.compHbT, now, 5.0))
        a.push_back({1, "GCS FAILSAFE MASKED", "companion heartbeats on sysid " + std::to_string(ui.ourSysid) +
                                                   " (GCS_PLAN section 2)"});
    if (v.vibT >= 0 && fresh(v.vibT, now, 5.0) && std::max({v.vib.x, v.vib.y, v.vib.z}) > 30.f)
        a.push_back({1, "VIBRATION HIGH", fmt("%.0f m/s² (above 30 degrades the EKF)",
                                              std::max({v.vib.x, v.vib.y, v.vib.z}))});
    if (v.lossFraction() > 0.05) a.push_back({1, fmt("LINK LOSS %.0f %%", 100 * v.lossFraction()), "packets missing"});
    if (!v.armed) {
        std::vector<std::string> seen;
        for (auto it = v.texts.rbegin(); it != v.texts.rend(); ++it) {
            if (now - it->t > 60) break;
            if (it->text.rfind("PreArm:", 0) != 0) continue;
            if (std::find(seen.begin(), seen.end(), it->text) != seen.end()) continue;
            seen.push_back(it->text);
            a.push_back({1, "PRE-ARM", it->text.substr(it->text.size() > 8 ? 8 : 7)});
        }
    }
    if (!gnss) a.push_back({2, "NO GNSS", "position is the EKF origin plus local"});
    if (!gnss && uncertainty > 20)
        a.push_back({1, fmt("POSITION ±%.0f m", uncertainty), "assumed drift without GNSS"});
    if (!v.modeChanges.empty() && ui.commands && ui.haveOwn) {
        const ModeChange& m = v.modeChanges.back();
        if (!ownChange(m, ui) && now - m.t < 20)
            a.push_back({2, "MODE " + modeName(v.mavType, m.to), "not from this station: RC switch or failsafe"});
    }
    std::stable_sort(a.begin(), a.end(), [](const Alert& x, const Alert& y) { return x.level < y.level; });
    return a;
}

void drawAlerts(cv::Mat& im, const cv::Rect& R, const std::vector<Alert>& a) {
    panel(im, R, "ALERTS");
    int y = R.y + 32;
    const int rowH = 36;
    if (a.empty()) { T(im, "none", R.x + 12, y + 15, 13, DIM); return; }
    for (size_t i = 0; i < a.size(); ++i) {
        if (y + rowH > R.y + R.height - 4 && i + 1 < a.size()) {
            T(im, "+" + std::to_string(a.size() - i) + " more", R.x + 12, y + 14, 12, DIM, SANS_BOLD);
            break;
        }
        const cv::Scalar c = a[i].level == 0 ? RED : a[i].level == 1 ? AMBER : CYAN;
        const int tx = R.x + 18;
        if (a[i].level == 0) {
            cv::rectangle(im, {R.x + 6, y, R.width - 12, rowH - 4}, c, cv::FILLED);
            T(im, kui::fit(a[i].text, R.width - 30, 13, SANS_BOLD), tx, y + 14, 13, DARK, SANS_BOLD);
            T(im, kui::fit(a[i].detail, R.width - 30, 11), tx, y + 28, 11, DARK);
        } else {
            cv::rectangle(im, {R.x + 6, y, 4, rowH - 4}, c, cv::FILLED);
            T(im, kui::fit(a[i].text, R.width - 30, 13, SANS_BOLD), tx, y + 14, 13, c, SANS_BOLD);
            T(im, kui::fit(a[i].detail, R.width - 30, 11), tx, y + 28, 11, DIM);
        }
        y += rowH;
    }
}

// ---------------------------------------------------------------- systems
// A small bar for an EKF variance: ArduPilot's own thresholds, 0.5 and 0.8.
void varBar(cv::Mat& im, int x, int y, const char* label, float val, bool stale) {
    T(im, label, x, y + 9, 11, DIM, SANS_BOLD);
    const int bx = x + 12, bw = 38;
    cv::rectangle(im, {bx, y, bw, 10}, WELL, cv::FILLED);
    cv::rectangle(im, {bx, y, bw, 10}, RULE, 1);
    const float f = std::max(0.f, std::min(1.f, val));
    const cv::Scalar c = stale ? FAINT : val > 0.8f ? RED : val > 0.5f ? AMBER : GREEN;
    if (f > 0) cv::rectangle(im, {bx + 1, y + 1, std::max(1, int((bw - 2) * f)), 8}, c, cv::FILLED);
    for (float t : {0.5f, 0.8f}) cv::line(im, {bx + int(bw * t), y}, {bx + int(bw * t), y + 9}, DIM, 1);
}

void drawSystems(cv::Mat& im, const cv::Rect& R, const Vehicle& v, const LinkStats& ls, double now, bool gnssOk,
                 double unc) {
    panel(im, R, "SYSTEMS");
    int y = R.y + 46;
    const int lx = R.x + 12, vx = R.x + R.width - 12;
    auto row = [&](const char* label, const std::string& val, const cv::Scalar& c) {
        T(im, label, lx, y, 11, DIM, SANS_BOLD);
        T(im, kui::fit(val, R.width - 80, 13, MONO), vx, y, 13, c, MONO, kui::RIGHT);
        y += 22;
    };
    // EKF: the four variances as bars, then what it is using.
    T(im, "EKF", lx, y, 11, DIM, SANS_BOLD);
    if (v.ekfT < 0) {
        T(im, "no report", vx, y, 13, FAINT, MONO, kui::RIGHT);
        y += 22;
    } else {
        const bool st = !fresh(v.ekfT, now, 3.0);
        const float vv[4] = {v.ekf.velVar, v.ekf.posHorizVar, v.ekf.posVertVar, v.ekf.compassVar};
        const char* lab[4] = {"V", "P", "H", "M"};
        for (int i = 0; i < 4; ++i) varBar(im, R.x + 52 + i * 58, y - 10, lab[i], vv[i], st);
        y += 20;
        const uint16_t f = v.ekf.flags;
        const std::string use = (f & mav::EKF_POS_HORIZ_ABS) ? "absolute position"
                              : (f & mav::EKF_POS_HORIZ_REL) ? "relative position only"
                              : (f & mav::EKF_CONST_POS_MODE) ? "constant-position mode" : "NO horizontal position";
        const bool good = f & mav::EKF_POS_HORIZ_ABS;
        T(im, use + (st ? "  (" + age(v.ekfT, now) + ")" : ""), R.x + 52, y, 12,
          st ? FAINT : good ? GREEN : AMBER);
        y += 22;
    }
    if (v.gpsT < 0) row("GNSS", "none heard", DIM);
    else {
        static const char* kFix[] = {"no GPS", "no fix", "2D", "3D", "DGPS", "RTK float", "RTK fixed", "static", "PPP"};
        std::string s = kFix[std::min<int>(v.gps.fixType, 8)];
        if (v.gps.sats != 0xFF) s += "  " + std::to_string(v.gps.sats) + " sat";
        if (gnssOk) s += fmt("  ±%.1f m", unc);
        row("GNSS", s, !fresh(v.gpsT, now, 3.0) ? FAINT : gnssOk ? INK : AMBER);
    }
    if (v.sysT < 0) row("BATT", "no report", FAINT);
    else {
        std::string s = (v.sys.voltageMv && v.sys.voltageMv != 0xFFFF) ? fmt("%.2f V", v.sys.voltageMv / 1000.0) : "-- V";
        if (v.sys.current10mA >= 0) s += fmt("  %.1f A", v.sys.current10mA / 100.0);
        if (v.sys.remainingPct >= 0) s += "  " + std::to_string(v.sys.remainingPct) + " %";
        row("BATT", s, !fresh(v.sysT, now, 3.0) ? FAINT : v.sys.remainingPct >= 0 && v.sys.remainingPct < 25 ? AMBER : INK);
    }
    if (v.vibT >= 0) {
        const float m = std::max({v.vib.x, v.vib.y, v.vib.z});
        char b[64];
        std::snprintf(b, sizeof b, "%.0f %.0f %.0f  clip %u", v.vib.x, v.vib.y, v.vib.z,
                      v.vib.clip[0] + v.vib.clip[1] + v.vib.clip[2]);
        row("VIBE", b, !fresh(v.vibT, now, 3.0) ? FAINT : m > 60 ? RED : m > 30 ? AMBER : INK);
    }
    {
        char b[64];
        std::snprintf(b, sizeof b, "%.1f kB/s  %.1f %% lost", ls.rxBytesPerS / 1000.0, 100.0 * v.lossFraction());
        row("LINK", b, v.lossFraction() > 0.05 ? AMBER : INK);
    }
    if (v.radioT >= 0) {
        char b[64];
        std::snprintf(b, sizeof b, "rssi %u/%u  noise %u/%u", v.radio.rssi, v.radio.remRssi, v.radio.noise,
                      v.radio.remNoise);
        row("RADIO", b, fresh(v.radioT, now, 5.0) ? INK : FAINT);
    }
    if (v.rcT >= 0 && y < R.y + R.height - 8)
        row("RC", std::to_string(v.rc.count) + " ch" + (v.rc.rssi != 255 ? "  rssi " + std::to_string(v.rc.rssi) : ""),
            fresh(v.rcT, now, 3.0) ? INK : FAINT);
}

// ---------------------------------------------------------- command bar
struct CmdDef { int id; const char* label; const char* mode; bool confirm; bool danger; int w; };
const CmdDef CMDS[] = {
    {H_ARM, "ARM", nullptr, true, false, 70},          {H_DISARM, "DISARM", nullptr, true, false, 86},
    {H_TAKEOFF, "TAKEOFF", nullptr, true, false, 118}, {H_GUIDED, "GUIDED", "GUIDED", true, false, 84},
    {H_LOITER, "LOITER", "LOITER", false, false, 80},  {H_ALTHOLD, "ALT HOLD", "ALT_HOLD", false, false, 92},
    {H_BRAKE, "BRAKE", "BRAKE", false, false, 74},     {H_RTL, "RTL", "RTL", false, false, 62},
    {H_LAND, "LAND", "LAND", false, false, 68},        {H_FORCE, "FORCE DISARM", nullptr, true, true, 136},
};

void button(cv::Mat& im, const cv::Rect& r, const std::string& label, int id, bool enabled, bool active, bool danger,
            Ui& ui, double now) {
    const bool hover = enabled && r.contains(ui.mouse);
    const bool confirming = enabled && ui.confirmId == id && now < ui.confirmUntil;
    if (confirming) {
        cv::rectangle(im, r, danger ? RED : AMBER, cv::FILLED);
        const std::string s = "CONFIRM " + label;
        T(im, kui::fit(s, r.width - 8, 12, SANS_BOLD), r.x + r.width / 2, r.y + r.height / 2 + 5, 12, DARK, SANS_BOLD,
          kui::CENTER);
        const double left = std::max(0.0, (ui.confirmUntil - now) / 3.0);
        cv::rectangle(im, {r.x, r.y + r.height - 3, int(r.width * left), 3}, DARK, cv::FILLED);
    } else {
        cv::rectangle(im, r, hover ? cv::Scalar(36, 32, 29) : cv::Scalar(27, 24, 22), cv::FILLED);
        // The aircraft's mode stays lit even when the bar is dead: it is
        // information, not an invitation.
        const cv::Scalar edge = active ? (enabled ? GREEN : cv::Scalar(70, 120, 50))
                              : !enabled ? cv::Scalar(36, 33, 30) : danger ? RED : hover ? DIM : RULE;
        cv::rectangle(im, r, edge, active ? 2 : 1);
        const cv::Scalar tc = active ? (enabled ? GREEN : cv::Scalar(90, 160, 60)) : !enabled ? FAINT : danger ? RED : INK;
        T(im, label, r.x + r.width / 2, r.y + r.height / 2 + 5, 13, tc, SANS_BOLD, kui::CENTER);
    }
    if (enabled) ui.hots.push_back({r, id});
}

void drawCommands(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now, Ui& ui) {
    cv::rectangle(im, R, PANEL, cv::FILLED);
    cv::rectangle(im, R, RULE, 1);
    T(im, "COMMAND", R.x + 12, R.y + 31, 11, DIM, SANS_BOLD);
    const bool en = ui.commands && !ui.replay && v.locked() && v.linkUp(now);
    int x = R.x + 92;
    const int y = R.y + 9, h = R.height - 18;
    const uint32_t cur = v.mode;
    int gapL = x, gapR = R.x + R.width - 12;
    for (const CmdDef& c : CMDS) {
        if (c.id == H_FORCE) {
            gapL = x;
            x = gapR = R.x + R.width - 12 - c.w;
        }
        uint32_t m = 0;
        const bool active = c.mode && v.locked() && modeNumber(v.mavType, c.mode, m) && m == cur;
        std::string label = c.label;
        if (c.id == H_TAKEOFF) label = "TAKEOFF " + fmt("%.0f", ui.takeoffAlt) + " m";
        button(im, {x, y, c.w, h}, label, c.id, en, active, c.danger, ui, now);
        x += c.w + 6;
        if (c.id == H_TAKEOFF) {
            // the altitude: - / +
            button(im, {x, y, 22, h / 2 - 1}, "+", H_TALT_P, en, false, false, ui, now);
            button(im, {x, y + h / 2 + 1, 22, h / 2 - 1}, "-", H_TALT_M, en, false, false, ui, now);
            x += 22 + 18;
        }
        if (c.id == H_GUIDED) x += 12;            // the safe ones, grouped
    }
    // Why the bar is dead, or what a click does next: in the gap before
    // FORCE DISARM, on two lines when one does not fit.
    std::string note, note2;
    cv::Scalar nc = DIM;
    if (ui.replay) note = "replay: nothing is sent";
    else if (!ui.commands) { note = "read-only: start with"; note2 = "--allow-commands"; }
    else if (!v.locked() || !v.linkUp(now)) note = "no link";
    else if (ui.confirmId != H_NONE && now < ui.confirmUntil) { note = "click again"; note2 = "to confirm"; nc = AMBER; }
    const int cx = (gapL + gapR) / 2, gw = gapR - gapL - 16;
    if (!note.empty() && note2.empty()) T(im, kui::fit(note, gw, 12), cx, R.y + 31, 12, nc, SANS, kui::CENTER);
    if (!note2.empty()) {
        T(im, kui::fit(note, gw, 12), cx, R.y + 24, 12, nc, SANS, kui::CENTER);
        T(im, kui::fit(note2, gw, 12), cx, R.y + 40, 12, nc, SANS, kui::CENTER);
    }
}

void drawCommandLog(cv::Mat& im, const cv::Rect& R, double now, const Ui& ui) {
    panel(im, R, "COMMAND LOG");
    int y = R.y + 44;
    if (!ui.script.empty()) {
        T(im, kui::fit(ui.script, R.width - 24, 12, SANS_BOLD), R.x + 12, y, 12, CYAN, SANS_BOLD);
        y += 22;
    }
    if (ui.results.empty()) {
        T(im, ui.replay ? "replay: nothing is sent" : ui.commands ? "none sent yet" : "read-only", R.x + 12, y, 13, DIM);
        return;
    }
    for (auto r = ui.results.rbegin(); r != ui.results.rend() && y < R.y + R.height - 10; ++r) {
        cv::Scalar c = INK;
        switch (r->state) {
        case CommandResult::ACCEPTED: case CommandResult::SENT_NO_ACK: c = GREEN; break;
        case CommandResult::SENDING: case CommandResult::IN_PROGRESS: c = CYAN; break;
        case CommandResult::NO_REPLY: case CommandResult::TEMP_REJECTED: case CommandResult::SUPERSEDED: c = AMBER; break;
        case CommandResult::NOT_SENT: c = DIM; break;
        default: c = RED;
        }
        T(im, fmt("%5.0f", r->t0), R.x + 12, y, 11, FAINT, MONO);
        T(im, kui::fit(r->label, 140, 13, SANS_BOLD), R.x + 54, y, 13, INK, SANS_BOLD);
        std::string st = stateName(r->state);
        if (r->state == CommandResult::SENDING) st += " " + std::to_string(r->tries) + "/3";
        T(im, st, R.x + R.width - 12, y, 12, c, SANS_BOLD, kui::RIGHT);
        y += 17;
        if (!r->why.empty() && y < R.y + R.height - 8) {
            T(im, kui::fit(r->why, R.width - 66, 12), R.x + 54, y, 12, r->ok() ? DIM : c);
            y += 17;
        }
        y += 4;
    }
    (void)now;
}

// --------------------------------------------------------------- messages
void drawMessages(cv::Mat& im, const cv::Rect& R, const Vehicle& v) {
    panel(im, R, "MESSAGES");
    const int lineH = 19, top = R.y + 30;
    const int rows = (R.height - 36) / lineH;
    const int n = int(v.texts.size());
    if (!n) { T(im, "none yet", R.x + 12, top + 16, 13, DIM); return; }
    for (int i = 0; i < rows && i < n; ++i) {
        const Text& t = v.texts[size_t(n - 1 - i)];
        const int y = top + (rows - 1 - i) * lineH + 15;
        const cv::Scalar c = t.severity <= 3 ? RED : t.severity == 4 ? AMBER : t.severity == 7 ? FAINT : INK;
        char ts[16];
        std::snprintf(ts, sizeof ts, "%02d:%02d", int(t.t / 60), int(t.t) % 60);
        T(im, ts, R.x + 12, y, 11, FAINT, MONO);
        const bool fromVehicle = v.locked() && t.sysid == v.sysid && t.compid == v.compid;
        int x = R.x + 58;
        if (!fromVehicle) {
            const std::string src = std::to_string(t.sysid) + "/" + std::to_string(t.compid);
            T(im, src, x, y, 11, CYAN, MONO);
            x += TW(src, 11, MONO) + 8;
        }
        T(im, kui::fit(t.text, R.x + R.width - 12 - x, 13), x, y, 13, c);
    }
}

// -------------------------------------------------------------- companion
void drawCompanion(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now, uint8_t gcsSysid) {
    panel(im, R, "COMPANION");
    int y = R.y + 46;
    if (v.compHbT >= 0) {
        const bool ok = fresh(v.compHbT, now, 3.0);
        T(im, "HEARTBEAT", R.x + 12, y, 11, DIM, SANS_BOLD);
        T(im, std::to_string(v.compSys) + "/" + std::to_string(v.compComp) + "  " + age(v.compHbT, now),
          R.x + R.width - 12, y, 13, ok ? GREEN : RED, MONO, kui::RIGHT);
        y += 22;
        if (v.compSys == gcsSysid) {
            T(im, "on the GCS sysid: ArduPilot's GCS", R.x + 12, y, 12, AMBER);
            T(im, "failsafe cannot fire (GCS_PLAN section 2)", R.x + 12, y + 16, 12, AMBER);
            y += 38;
        }
    }
    if (v.kLineT >= 0) {
        T(im, kui::fit(v.kLine, R.width - 24, 18, MONO_BOLD), R.x + 12, y + 4, 18, INK, MONO_BOLD);
        y += 22;
        T(im, "K line, " + age(v.kLineT, now), R.x + 12, y, 11, DIM);
        y += 22;
    }
    for (const auto& kv : v.named) {
        if (y > R.y + R.height - 10) break;
        const NamedEntry& e = kv.second;
        T(im, kv.first, R.x + 12, y, 12, DIM, MONO);
        T(im, fmt(std::fabs(e.value) >= 1000 || e.value == std::floor(e.value) ? "%.0f" : "%.3f", e.value),
          R.x + R.width - 70, y, 13, fresh(e.t, now, 5.0) ? INK : FAINT, MONO, kui::RIGHT);
        T(im, age(e.t, now), R.x + R.width - 12, y, 11, FAINT, MONO, kui::RIGHT);
        y += 19;
    }
    if (v.compHbT < 0 && v.kLineT < 0 && v.named.empty()) {
        T(im, "nothing heard from a companion", R.x + 12, y, 13, DIM);
        T(im, "ArduPilot forwards its STATUSTEXT and", R.x + 12, y + 22, 11, FAINT);
        T(im, "NAMED_VALUE to this port (measured, M0)", R.x + 12, y + 38, 11, FAINT);
    }
}

// --------------------------------------------------------------------- map
// The aircraft in map coordinates. Where it is: GNSS's own fix when there
// is one; else the EKF origin plus its local position, which is what a
// GNSS-denied aircraft has. And HOW FAR OFF that may be, said with where the
// number comes from -- a satellite photo under a drifting estimate makes the
// estimate look exact, so the circle is the honest part of the picture.
kmap::Overlay overlayOf(const Vehicle& v, double now, double driftPct) {
    kmap::Overlay o;
    const bool gnss = fresh(v.gpsT, now, 3.0) && v.gps.fixType >= 3;
    const bool haveOrigin = v.originT >= 0 && (v.origin.latE7 || v.origin.lonE7);
    const double olat = v.origin.latE7 * 1e-7, olon = v.origin.lonE7 * 1e-7, oalt = v.origin.altMm * 1e-3;
    const double mlon = 111320.0 * std::cos(olat * kPi / 180.0);
    auto fromLocal = [&](double n, double e, double d) {
        return cv::Point3d(olat + n / 111320.0, olon + e / std::max(1.0, mlon), oalt - d);
    };
    if (gnss && v.globalT >= 0) {
        o.haveVehicle = true;
        o.lat = v.global.latE7 * 1e-7; o.lon = v.global.lonE7 * 1e-7; o.altMsl = v.global.altMm * 1e-3;
        o.vehicleFresh = fresh(v.globalT, now, 2.0);
    } else if (haveOrigin && v.localT >= 0) {
        const cv::Point3d p = fromLocal(v.local.x, v.local.y, v.local.z);
        o.haveVehicle = true;
        o.lat = p.x; o.lon = p.y; o.altMsl = p.z;
        o.vehicleFresh = fresh(v.localT, now, 2.0);
    }
    o.yawRad = v.att.yaw;
    double flown = 0;
    if (haveOrigin) {
        for (size_t i = 0; i < v.track.size(); ++i) {
            o.track.push_back(fromLocal(v.track[i].n, v.track[i].e, v.track[i].d));
            if (i) flown += std::hypot(v.track[i].n - v.track[i - 1].n, v.track[i].e - v.track[i - 1].e);
        }
    }
    if (v.homeT >= 0 && (v.home.latE7 || v.home.lonE7)) {
        o.haveHome = true;
        o.homeLat = v.home.latE7 * 1e-7; o.homeLon = v.home.lonE7 * 1e-7;
    }
    char b[160];
    if (gnss) {
        if (v.gps.hAccMm > 0) {
            o.uncertaintyM = v.gps.hAccMm / 1000.0;
            std::snprintf(b, sizeof b, "GNSS: ±%.1f m (the receiver's own estimate)", o.uncertaintyM);
        } else {
            o.uncertaintyM = (v.gps.eph != 0xFFFF ? v.gps.eph / 100.0 : 2.0) * 2.5;
            std::snprintf(b, sizeof b, "GNSS: ±%.1f m (HDOP × 2.5 m, assumed)", o.uncertaintyM);
        }
    } else {
        o.uncertaintyM = 2.0 + driftPct / 100.0 * flown;
        std::snprintf(b, sizeof b, "NO GNSS: ±%.0f m, assumed %.0f%% drift of %.0f m flown", o.uncertaintyM, driftPct,
                      flown);
    }
    o.uncertaintyWhy = b;
    return o;
}

// The view: on the aircraft if it is placed, else on the fetched area;
// zoomed to fit the track (at least 400 m across), then the operator's bias.
kmap::View viewOf(const kmap::Overlay& o, const Ui& ui, int w, int h) {
    kmap::View v;
    double la0, lo0, la1, lo1;
    if (o.haveVehicle) {
        v.lat = o.lat; v.lon = o.lon;
        la0 = la1 = o.lat; lo0 = lo1 = o.lon;
        for (const cv::Point3d& p : o.track) {
            la0 = std::min(la0, p.x); la1 = std::max(la1, p.x);
            lo0 = std::min(lo0, p.y); lo1 = std::max(lo1, p.y);
        }
        // At least 200 m either side -- or, over a map folder smaller than
        // that (a simulated town, --synth-map: ~100 m across), 0.6 of its own
        // radius, so the street the aircraft is in fills the panel.
        double minHalf = 200.0;
        if (ui.store.isOpen() && ui.store.radiusKm() > 0.0)
            minHalf = std::min(200.0, std::max(25.0, 600.0 * ui.store.radiusKm()));
        const double dla = std::max({la1 - v.lat, v.lat - la0, minHalf / 111320.0}) * 1.2;
        const double dlo = std::max({lo1 - v.lon, v.lon - lo0, minHalf / (111320.0 * std::cos(v.lat * kPi / 180))}) * 1.2;
        la0 = v.lat - dla; la1 = v.lat + dla; lo0 = v.lon - dlo; lo1 = v.lon + dlo;
    } else if (ui.store.isOpen()) {
        v.lat = ui.store.areaLat(); v.lon = ui.store.areaLon();
        const double r = std::max(0.3, ui.store.radiusKm()) * 1000.0;
        la0 = v.lat - r / 111320.0; la1 = v.lat + r / 111320.0;
        const double dlo = r / (111320.0 * std::cos(v.lat * kPi / 180));
        lo0 = v.lon - dlo; lo1 = v.lon + dlo;
    } else {
        v.zoom = 2;
        return v;
    }
    v.zoom = std::max(2.0, std::min(21.0, kmap::fitZoom(la0, lo0, la1, lo1, w, h) + ui.zoomBias));
    return v;
}

double niceStep(double span) {
    const double raw = span / 6.0;
    const double p = std::pow(10.0, std::floor(std::log10(std::max(raw, 1e-6))));
    for (double m : {1.0, 2.0, 5.0, 10.0}) if (raw <= m * p) return m * p;
    return 10 * p;
}

// The local frame: metres from the EKF origin, north up. The track, not a
// map of obstacles.
void drawLocal(cv::Mat& a, const Vehicle& v, double now, double zoomBias, std::vector<std::string>& legend) {
    a.setTo(cv::Scalar(17, 15, 14));
    if (v.localT < 0) {
        T(a, "no local position yet", a.cols / 2, a.rows / 2 - 8, 15, DIM, SANS, kui::CENTER);
        T(a, v.originT < 0 ? "the EKF has no origin (GPS fix, or SET_GPS_GLOBAL_ORIGIN)"
                           : "waiting for LOCAL_POSITION_NED", a.cols / 2, a.rows / 2 + 16, 12, FAINT, SANS, kui::CENTER);
        return;
    }
    double minN = 0, maxN = 0, minE = 0, maxE = 0;
    auto grow = [&](double nn, double ee) {
        minN = std::min(minN, nn); maxN = std::max(maxN, nn); minE = std::min(minE, ee); maxE = std::max(maxE, ee);
    };
    for (const TrackPoint& p : v.track) grow(p.n, p.e);
    grow(v.local.x, v.local.y);
    if (v.homeT >= 0) grow(v.home.x, v.home.y);
    const double cn = (minN + maxN) / 2, ce = (minE + maxE) / 2;
    const double span = std::max({maxN - minN, maxE - minE, 20.0}) * 1.25 / std::pow(2.0, zoomBias);
    const double s = std::min(a.cols, a.rows) / span;
    auto P = [&](double nn, double ee) {
        return cv::Point2f(float(a.cols / 2.0 + (ee - ce) * s), float(a.rows / 2.0 - (nn - cn) * s));
    };
    const double step = niceStep(span);
    const double e0 = std::floor((ce - a.cols / 2.0 / s) / step) * step;
    const double n0 = std::floor((cn - a.rows / 2.0 / s) / step) * step;
    for (double ee = e0; ee <= ce + a.cols / 2.0 / s; ee += step) {
        const int x = int(P(0, ee).x);
        cv::line(a, {x, 0}, {x, a.rows}, std::fabs(ee) < 1e-9 ? RULE : cv::Scalar(30, 28, 26), 1);
    }
    for (double nn = n0; nn <= cn + a.rows / 2.0 / s; nn += step) {
        const int y = int(P(nn, 0).y);
        cv::line(a, {0, y}, {a.cols, y}, std::fabs(nn) < 1e-9 ? RULE : cv::Scalar(30, 28, 26), 1);
    }
    const cv::Point2f o = P(0, 0);
    cv::drawMarker(a, o, DIM, cv::MARKER_CROSS, 14, 1, cv::LINE_AA);
    T(a, "origin", int(o.x) + 8, int(o.y) - 6, 11, DIM);
    if (v.homeT >= 0) {
        const cv::Point2f h = P(v.home.x, v.home.y);
        cv::circle(a, h, 9, GREEN, 1, cv::LINE_AA);
        T(a, "H", int(h.x), int(h.y) + 5, 12, GREEN, SANS_BOLD, kui::CENTER);
    }
    if (v.track.size() > 1) {
        std::vector<cv::Point> pts;
        for (const TrackPoint& p : v.track) pts.push_back(P(p.n, p.e));
        cv::polylines(a, pts, false, CYAN, 2, cv::LINE_AA);
    }
    const bool live = fresh(v.localT, now, 2.0);
    const double yaw = v.attT >= 0 ? v.att.yaw : 0.0;
    const cv::Point2f vp = P(v.local.x, v.local.y);
    const cv::Point2f f(float(std::sin(yaw)), float(-std::cos(yaw))), r(float(std::cos(yaw)), float(std::sin(yaw)));
    const std::vector<cv::Point> tri{vp + f * 14.f, vp - f * 9.f + r * 9.f, vp - f * 4.f, vp - f * 9.f - r * 9.f};
    cv::fillPoly(a, std::vector<std::vector<cv::Point>>{tri}, live ? SYMBOL : FAINT, cv::LINE_AA);
    cv::polylines(a, tri, true, DARK, 1, cv::LINE_AA);
    const int bar = int(step * s);
    cv::line(a, {12, a.rows - 14}, {12 + bar, a.rows - 14}, INK, 2);
    T(a, fmt(step >= 1 ? "%.0f m" : "%.1f m", step), 18 + bar, a.rows - 9, 12, INK);
    char b[96];
    std::snprintf(b, sizeof b, "N %.1f  E %.1f  D %.1f m", v.local.x, v.local.y, v.local.z);
    legend.push_back(std::string(b) + (live ? "" : "   (" + age(v.localT, now) + " old)"));
    legend.push_back("local metres from the EKF origin: the track, not obstacles");
}

// ------------------------------------------------------------------ PARAMS
const char* paramTypeName(uint8_t t) {
    switch (t) {
    case mav::PARAM_UINT8: return "UINT8";
    case mav::PARAM_INT8: return "INT8";
    case mav::PARAM_UINT16: return "UINT16";
    case mav::PARAM_INT16: return "INT16";
    case mav::PARAM_UINT32: return "UINT32";
    case mav::PARAM_INT32: return "INT32";
    case mav::PARAM_REAL32: return "FLOAT";
    default: return "?";
    }
}

std::vector<const Param*> filteredParams(const Ui& ui) {
    std::vector<const Param*> out;
    for (const auto& kv : ui.par.params)
        if (ui.filter.empty() || kv.first.find(ui.filter) != std::string::npos) out.push_back(&kv.second);
    return out;
}

const ParamSet* lastSet(const Ui& ui, const std::string& name) {
    for (auto r = ui.par.sets.rbegin(); r != ui.par.sets.rend(); ++r)
        if (r->name == name) return &*r;
    return nullptr;
}

// What a set came to, in the colours of the station: magenta while this
// station's value is on its way, green once the echo matches.
void setWords(const ParamSet& r, uint8_t type, std::string& s, cv::Scalar& c) {
    const std::string w = paramText(r.want, type);
    switch (r.state) {
    case ParamSet::SENDING: s = "SENDING " + w; c = MAGENTA; break;
    case ParamSet::VERIFIED: s = "SET " + w + ", echoed"; c = GREEN; break;
    case ParamSet::MISMATCH: s = "NOT TAKEN: kept " + paramText(r.got, type); c = RED; break;
    case ParamSet::NO_REPLY: s = "NO REPLY to " + w; c = AMBER; break;
    case ParamSet::NOT_SENT: s = "NOT SENT"; c = DIM; break;
    }
}

// Words onto lines no wider than maxW.
std::vector<std::string> wrap(const std::string& text, int maxW, int px, kui::Face f) {
    std::vector<std::string> out;
    std::string cur;
    std::istringstream in(text);
    for (std::string w; in >> w;) {
        const std::string t = cur.empty() ? w : cur + " " + w;
        if (!cur.empty() && TW(t, px, f) > maxW) { out.push_back(cur); cur = w; }
        else cur = t;
    }
    if (!cur.empty()) out.push_back(cur);
    return out;
}

void drawParams(cv::Mat& im, const cv::Rect& A, const Vehicle& v, double now, Ui& ui, int& bx) {
    const GcsLink::ParamState& ps = ui.par;
    auto button = [&](const std::string& s, int id, bool on, const cv::Scalar& c, int y, int h, bool enabled = true) {
        const int w = TW(s, 11, SANS_BOLD) + 18;
        bx -= w;
        const cv::Rect r(bx, y, w, h);
        const bool hover = enabled && r.contains(ui.mouse);
        cv::rectangle(im, r, on ? cv::Scalar(40, 36, 30) : hover ? cv::Scalar(34, 31, 28) : PANEL, cv::FILLED);
        cv::rectangle(im, r, enabled ? (on ? c : RULE) : cv::Scalar(36, 34, 31), 1);
        T(im, s, r.x + w / 2, r.y + h / 2 + 4, 11, !enabled ? FAINT : on ? c : DIM, SANS_BOLD, kui::CENTER);
        if (enabled) ui.hots.push_back({r, id});
        bx -= 4;
    };

    // The state of the list: on the title row in CHECK, beside the filter
    // in the table.
    std::string state;
    cv::Scalar stateC = INK;
    {
        std::string s;
        cv::Scalar c = INK;
        if (ui.replay) { s = "a replay holds no parameter list"; c = FAINT; }
        else if (!v.locked()) { s = "fetched at link-up: no autopilot yet"; c = FAINT; }
        else if (ps.complete && v.systemStatus == mav::MAV_STATE_BOOT) {
            s = fmt("%.0f, but the autopilot is BOOTING: its own values may still change", ps.count);
            c = AMBER;
        } else if (ps.complete) s = fmt("%.0f of ", ps.count) + fmt("%.0f, confirmed in ", ps.count) + fmt("%.1f s", ps.seconds);
        else if (ps.started && !ps.fetching && ps.givenUp > 0) {
            s = fmt("INCOMPLETE: %.0f of ", ps.givenUp) + fmt("%.0f never arrived", ps.count);
            c = RED;
        } else if (ps.fetching) { s = fmt("FETCHING %.0f", ps.have) + fmt(" of %.0f", ps.count); c = AMBER; }
        else { s = "not fetched"; c = FAINT; }
        button("CHECK", H_P_CHECK, ui.checkView, CYAN, A.y - 22, 18);
        if (!ui.replay) button("REFETCH", H_P_REFETCH, false, CYAN, A.y - 22, 18, !ps.fetching && v.locked());
        state = s;
        stateC = c;
    }
    // Progress while fetching: under the title, the full width.
    if (ps.fetching && ps.count > 0) {
        cv::rectangle(im, {A.x + 1, A.y, A.width - 2, 3}, cv::Scalar(30, 28, 25), cv::FILLED);
        cv::rectangle(im, {A.x + 1, A.y, std::max(1, (A.width - 2) * ps.have / ps.count), 3}, AMBER, cv::FILLED);
    }

    const int x = A.x + 10, right = A.x + A.width - 10;
    if (ui.checkView) {
        // The Pi's connect-time report, with this station's role: the same
        // table and the same words (onboard/include/ap_param_rules.hpp).
        int y = A.y + 22;
        if (!ps.complete) {
            T(im, kui::fit(state, A.width - 20, 11), x, y - 4, 11, stateC);
            y += 16;
            T(im, "The check reads the whole list.", x, y, 13, DIM);
            T(im, fmt("Have %.0f", ps.have) + fmt(" of %.0f.", ps.count), x, y + 20, 13, DIM, MONO);
            return;
        }
        const std::string rep = gnssDeniedCheck(ps.params, ui.ourSysid, v.originT >= 0);
        const int n = aprules::problems(rep);
        annun(im, x, y - 14, 20, n ? fmt("%.0f PROBLEM", n) + (n == 1 ? "" : "S") : "NO PROBLEMS", n ? RED : GREEN,
              n > 0, 12);
        T(im, "GNSS-denied setup, from the vehicle's parameters", x + 140, y, 11, DIM);
        y += 22;
        std::istringstream in(rep);
        for (std::string l; std::getline(in, l) && y < A.y + A.height - 30;) {
            const bool bad = l.compare(0, 2, "!!") == 0;
            const std::string body = l.size() > 3 ? l.substr(bad ? 3 : 2) : l;
            if (bad) cv::rectangle(im, {x, y - 10, 4, 12}, RED, cv::FILLED);
            for (const std::string& w : wrap(body, A.width - 34, 12, SANS)) {
                if (y >= A.y + A.height - 30) break;
                T(im, w, x + 12, y, 12, bad ? RED : INK);
                y += 16;
            }
            y += 4;
        }
        T(im, "the same rules, in the same words, as the companion's connect-time report",
          x, A.y + A.height - 12, 11, DIM);
        return;
    }

    // Filter.
    const int fy = A.y + 8;
    const cv::Rect fbox(x, fy, 250, 22);
    cv::rectangle(im, fbox, WELL, cv::FILLED);
    cv::rectangle(im, fbox, ui.editing ? RULE : CYAN, 1);
    T(im, "FILTER", x + 8, fy + 15, 10, DIM, SANS_BOLD);
    const std::string ft = ui.filter + (ui.editing || (int(now * 2) & 1) ? "" : "_");
    T(im, ui.filter.empty() && ui.editing ? "" : ft, x + 58, fy + 16, 13, INK, MONO);
    const std::vector<const Param*> rows = filteredParams(ui);
    const int sx = fbox.x + fbox.width + 12, sw = A.x + A.width - 10 - sx;
    T(im, kui::fit(state, sw, 11), sx, fy + 9, 11, stateC);
    T(im, ui.filter.empty() ? std::string("all shown") : fmt("%.0f shown", double(rows.size())), sx, fy + 23, 11, DIM);

    // The table.
    const int cName = x, cVal = x + 150, cType = x + 248, cSet = x + 304;
    const int hy = fy + 42;
    T(im, "NAME", cName, hy, 10, DIM, SANS_BOLD);
    T(im, "VALUE", cVal, hy, 10, DIM, SANS_BOLD);
    T(im, "TYPE", cType, hy, 10, DIM, SANS_BOLD);
    T(im, "LAST SET HERE", cSet, hy, 10, DIM, SANS_BOLD);
    const int rowH = 19, y0 = hy + 6, bottom = A.y + A.height - 62;
    ui.rowsVisible = std::max(1, (bottom - y0) / rowH);
    ui.scroll = std::max(0, std::min(ui.scroll, int(rows.size()) - ui.rowsVisible));
    ui.rowNames.clear();
    for (int i = 0; i < ui.rowsVisible && ui.scroll + i < int(rows.size()); ++i) {
        const Param& p = *rows[size_t(ui.scroll + i)];
        const cv::Rect r(A.x + 2, y0 + i * rowH, A.width - 12, rowH);
        const bool selected = p.name == ui.sel;
        if (selected) cv::rectangle(im, r, cv::Scalar(40, 36, 30), cv::FILLED);
        else if (r.contains(ui.mouse)) cv::rectangle(im, r, cv::Scalar(30, 28, 25), cv::FILLED);
        const int ty = r.y + 14;
        T(im, p.name, cName, ty, 12, selected ? CYAN : INK, MONO);
        T(im, kui::fit(paramText(p.value, p.type), cType - cVal - 8, 12, MONO), cVal, ty, 12, INK, MONO);
        T(im, paramTypeName(p.type), cType, ty, 10, DIM);
        if (const ParamSet* s = lastSet(ui, p.name)) {
            std::string w;
            cv::Scalar c;
            setWords(*s, p.type, w, c);
            T(im, kui::fit(w, right - cSet, 11), cSet, ty, 11, c);
        }
        ui.hots.push_back({r, H_P_ROW0 + i});
        ui.rowNames.push_back(p.name);
    }
    if (int(rows.size()) > ui.rowsVisible) {                       // where in the list
        const int th = bottom - y0, bh = std::max(12, th * ui.rowsVisible / int(rows.size()));
        const int by = y0 + (th - bh) * ui.scroll / std::max(1, int(rows.size()) - ui.rowsVisible);
        cv::rectangle(im, {A.x + A.width - 7, y0, 3, th}, cv::Scalar(30, 28, 25), cv::FILLED);
        cv::rectangle(im, {A.x + A.width - 7, by, 3, bh}, DIM, cv::FILLED);
    }
    if (rows.empty() && !ps.params.empty())
        T(im, "nothing matches " + ui.filter, x, y0 + 16, 12, DIM);

    // The selected parameter, and the only way a value leaves this station.
    const int ey = A.y + A.height - 54;
    cv::line(im, {A.x + 1, ey}, {A.x + A.width - 2, ey}, RULE, 1);
    const auto sit = ps.params.find(ui.sel);
    if (sit == ps.params.end()) {
        T(im, "type to filter   up / down or click to select   Enter to edit   Esc to clear", x, ey + 22, 11, DIM);
        T(im, "keys only edit: a value is sent by two clicks on SET", x, ey + 40, 11, FAINT);
        return;
    }
    const Param& p = sit->second;
    bx = right;
    const int by = ey + 8;
    if (ui.editing) {
        const bool armed = ui.confirmId == H_P_SET && now < ui.confirmUntil;
        button("CANCEL", H_P_CANCEL, false, CYAN, by, 22);
        button(armed ? "CLICK AGAIN TO SET" : "SET", H_P_SET, armed, MAGENTA, by, 22);
        T(im, p.name, x, by + 16, 13, CYAN, MONO_BOLD);
        const int ex = x + TW(p.name, 13, MONO_BOLD) + 12;
        const cv::Rect eb(ex, by, std::max(60, bx - ex - 8), 22);
        cv::rectangle(im, eb, WELL, cv::FILLED);
        cv::rectangle(im, eb, MAGENTA, 1);
        T(im, ui.edit + ((int(now * 2) & 1) ? "" : "_"), eb.x + 8, by + 16, 13, MAGENTA, MONO);
    } else {
        const bool can = ui.commands && !ui.replay;
        button("EDIT", H_P_EDIT, false, CYAN, by, 22, can);
        T(im, p.name + "  " + paramText(p.value, p.type), x, by + 16, 13, CYAN, MONO_BOLD);
        T(im, paramTypeName(p.type), x + TW(p.name + "  " + paramText(p.value, p.type), 13, MONO_BOLD) + 10,
          by + 16, 10, DIM);
    }
    std::string w;
    cv::Scalar c = DIM;
    if (!ui.editErr.empty()) { w = ui.editErr; c = RED; }
    else if (const ParamSet* s = lastSet(ui, p.name)) {
        setWords(*s, p.type, w, c);
        if (!s->why.empty()) w += ": " + s->why;
    } else if (!ui.commands) w = ui.replay ? "a replay: nothing can be set" : "read-only: start with --allow-commands";
    else if (ui.editing) w = "two clicks on SET within 3 s; counted only when the autopilot echoes it back";
    if (!w.empty()) T(im, kui::fit(w, A.width - 20, 11), x, ey + 46, 11, c);
}

// A button drawn ON the map, for the detection steps.
void mapButton(cv::Mat& im, const cv::Rect& r, const std::string& label, int id, const cv::Scalar& c, Ui& ui) {
    const bool hover = r.contains(ui.mouse);
    cv::rectangle(im, r, hover ? cv::Scalar(52, 46, 38) : cv::Scalar(34, 31, 28), cv::FILLED);
    cv::rectangle(im, r, c, 1);
    T(im, label, r.x + r.width / 2, r.y + r.height / 2 + 5, 12, c, SANS_BOLD, kui::CENTER);
    ui.hots.push_back({r, id});
}

// DETECT on the GPS map: a box being drawn, a box planned (SCAN / CANCEL),
// or a scan under way (squares flashing as they are read; STOP).
void drawDetect(cv::Mat& im, const cv::Rect& area, const kmap::View& view, Ui& ui, std::vector<std::string>& legend) {
    cv::Mat a = im(area);
    // A scan that has finished: reload what it saved, show it, and say so.
    if (ui.job && !ui.job->active()) {
        const kdet::ScanJob::Progress p = ui.job->progress();
        if (p.finished) {
            ui.job->wait();
            ui.objects.load(ui.store.dir());
            ui.objectsOn = true;
            ui.haveBox = false;
            std::map<std::string, int> n;
            for (const kdet::Object& o : p.found) ++n[o.cls];
            std::string what;
            for (const auto& kv : n) what += (what.empty() ? "" : ", ") + std::to_string(kv.second) + " " + kv.first;
            ui.detectMsg = p.saved ? "saved " + std::to_string(p.found.size()) + " objects (" + what + ")"
                                   : "DETECT: " + p.status;
            ui.detectMsgUntil = wallS() + 10.0;
            ui.job.reset();
        }
    }
    const int bx = area.x + area.width - 12, by = area.y + area.height - 40;
    if (ui.job) {
        kdet::drawScan(a, view, ui.job->progress(), wallS(), legend);
        mapButton(im, {bx - 80, by, 80, 28}, "STOP", H_BOX_CANCEL, cv::Scalar(60, 170, 235), ui);
        return;
    }
    if (ui.dragging) {
        cv::rectangle(a, cv::Rect(ui.dragA, ui.dragB), cv::Scalar(20, 20, 20), 4);
        cv::rectangle(a, cv::Rect(ui.dragA, ui.dragB), cv::Scalar(255, 255, 0), 2);
        legend.push_back("release to see the squares it is cut into");
        return;
    }
    if (ui.haveBox) {
        kdet::drawBox(a, view, ui.plan, ui.boxLatA, ui.boxLonA, ui.boxLatB, ui.boxLonB, legend);
        legend.push_back("detector: " + ui.detector);
        mapButton(im, {bx - 80, by, 80, 28}, "CANCEL", H_BOX_CANCEL, cv::Scalar(150, 150, 150), ui);
        if (ui.plan.ok)
            mapButton(im, {bx - 80 - 8 - 150, by, 150, 28}, "SCAN " + std::to_string(ui.plan.squares.size()) +
                          " squares", H_SCAN, cv::Scalar(255, 255, 0), ui);
        return;
    }
    if (ui.detectMsg.empty() || wallS() >= ui.detectMsgUntil)
        legend.push_back(ui.store.isOpen() ? "DETECT: drag a box over what to scan -- right-drag pans, wheel zooms"
                                           : "DETECT needs a map folder: --tiles DIR");
}


// THE MISSION on the GPS map: home -> the waypoints -> home (dashed: RETURN
// TO LAUNCH), each numbered; the item AUTO is flying, ringed. Then the
// photos the companion reported, and in PLAN the toolbar along the bottom.
void drawPlan(cv::Mat& im, const cv::Rect& area, const kmap::View& view, const Vehicle& v, double now, Ui& ui,
              const kmap::Overlay& o, std::vector<std::string>& legend) {
    cv::Mat a = im(area);
    const cv::Size sz = a.size();
    auto px = [&](double lat, double lon) { return cv::Point(kdet::toScreen(view, sz, lat, lon)); };
    const bool haveHome = o.haveHome;
    // The waypoints shown: the plan being drawn, else what was uploaded.
    std::vector<Ui::Wp> wps = ui.wps;
    if (wps.empty() && ui.mission.state == MissionUpload::ACCEPTED)
        for (const mav::MissionItemInt& it : ui.missionItems)
            if (it.command == mav::CMD_NAV_WAYPOINT && it.seq > 0) wps.push_back({it.x * 1e-7, it.y * 1e-7});
    // Which waypoint AUTO is on (MISSION_CURRENT's item, in this list).
    int curWp = -1;
    if (v.missionCurT >= 0 && v.mode == 3 && ui.mission.state == MissionUpload::ACCEPTED) {
        int k = 0;
        for (const mav::MissionItemInt& it : ui.missionItems) {
            if (it.seq == 0 || it.command != mav::CMD_NAV_WAYPOINT) continue;
            if (it.seq == v.missionCur.seq) curWp = k;
            ++k;
        }
    }
    if (!wps.empty()) {
        std::vector<cv::Point> pts;
        if (haveHome) pts.push_back(px(o.homeLat, o.homeLon));
        for (const Ui::Wp& w : wps) pts.push_back(px(w.lat, w.lon));
        cv::polylines(a, pts, false, cv::Scalar(20, 20, 20), 5, cv::LINE_AA);
        cv::polylines(a, pts, false, cv::Scalar(255, 200, 60), 2, cv::LINE_AA);
        if (haveHome) {                    // the way home: dashed
            const cv::Point p0 = pts.back(), p1 = pts.front();
            const double L = std::hypot(p1.x - p0.x, p1.y - p0.y);
            for (double d = 0; d < L; d += 14) {
                const double e = std::min(L, d + 7);
                cv::line(a, p0 + cv::Point(int((p1.x - p0.x) * d / L), int((p1.y - p0.y) * d / L)),
                         p0 + cv::Point(int((p1.x - p0.x) * e / L), int((p1.y - p0.y) * e / L)), cv::Scalar(255, 200, 60),
                         2, cv::LINE_AA);
            }
        }
        for (size_t i = 0; i < wps.size(); ++i) {
            const cv::Point c = px(wps[i].lat, wps[i].lon);
            const bool cur = int(i) == curWp;
            cv::circle(a, c, cur ? 13 : 10, cv::Scalar(20, 20, 20), cv::FILLED, cv::LINE_AA);
            cv::circle(a, c, cur ? 13 : 10, cur ? cv::Scalar(80, 255, 120) : cv::Scalar(255, 200, 60), 2, cv::LINE_AA);
            T(a, std::to_string(i + 1), c.x, c.y + 5, 12, INK, SANS_BOLD, kui::CENTER);
        }
    }
    // PHOTOS: a camera mark where each was taken of, numbered.
    if (ui.photosOn)
        for (const Vehicle::Photo& ph : v.photos) {
            const cv::Point c = px(ph.c.latE7 * 1e-7, ph.c.lonE7 * 1e-7);
            if (!cv::Rect(0, 0, sz.width, sz.height).contains(c)) continue;
            const cv::Rect r(c.x - 9, c.y - 7, 18, 14);
            cv::rectangle(a, r, cv::Scalar(20, 20, 20), cv::FILLED);
            cv::rectangle(a, r, cv::Scalar(255, 120, 255), 2);
            cv::circle(a, c, 3, cv::Scalar(255, 120, 255), cv::FILLED, cv::LINE_AA);
            T(a, std::to_string(ph.c.imageIndex), c.x + 12, c.y - 8, 11, cv::Scalar(255, 120, 255), SANS_BOLD);
        }
    // The newest photos, as thumbnails along the bottom (above the toolbar).
    if (ui.photosOn && !v.photos.empty()) {
        const int tw = 112, th = 63, n = std::min<int>(4, int(v.photos.size()));
        const int y0 = sz.height - th - (ui.planOn ? 90 : 12);
        for (int k = 0; k < n; ++k) {
            const Vehicle::Photo& ph = v.photos[v.photos.size() - size_t(n - k)];
            const int idx = ph.c.imageIndex;
            if (!ui.thumbTried[idx]) {
                ui.thumbTried[idx] = true;
                std::string f = ph.c.fileUrl;
                if (f.rfind("file://", 0) == 0) f = f.substr(7);
                const cv::Mat img = f.empty() ? cv::Mat() : cv::imread(f, cv::IMREAD_COLOR);
                if (!img.empty()) cv::resize(img, ui.thumbs[idx], {tw, th}, 0, 0, cv::INTER_AREA);
            }
            const cv::Rect r(10 + k * (tw + 6), y0, tw, th);
            if (ui.thumbs.count(idx)) ui.thumbs[idx].copyTo(a(r));
            else {
                a(r).setTo(cv::Scalar(30, 30, 30));
                T(a, "no file here", r.x + tw / 2, r.y + th / 2 + 4, 11, DIM, SANS, kui::CENTER);
            }
            cv::rectangle(a, r, cv::Scalar(255, 120, 255), 1);
            T(a, "#" + std::to_string(idx), r.x + 4, r.y + 13, 11, INK, SANS_BOLD);
        }
        legend.push_back(std::to_string(v.photos.size()) + " photo" + (v.photos.size() == 1 ? "" : "s") +
                         " from the companion (CAMERA_IMAGE_CAPTURED)");
    }
    // The upload and the start, in words.
    if (ui.mission.state != MissionUpload::IDLE) {
        std::string m = "mission " + std::string(missionStateName(ui.mission.state));
        if (ui.mission.state == MissionUpload::SENDING)
            m += ": item " + std::to_string(ui.mission.highest + 1) + " of " + std::to_string(ui.mission.count);
        else if (ui.mission.state == MissionUpload::ACCEPTED)
            m += " by the autopilot: " + std::to_string(ui.mission.count) + " items";
        else if (!ui.mission.why.empty()) m += ": " + ui.mission.why;
        legend.push_back(m);
    }
    if (ui.planEdited()) legend.push_back("NOT UPLOADED: the plan was changed. UPLOAD it before START");
    if (!ui.planMsg.empty()) legend.push_back(ui.planMsg);
    if (!ui.start.status().empty()) legend.push_back(ui.start.status());
    if (v.missionCurT >= 0 && v.mode == 3 && ui.mission.state == MissionUpload::ACCEPTED) {
        const int tot = int(ui.missionItems.size());
        legend.push_back("AUTO: flying item " + std::to_string(v.missionCur.seq) + " of " + std::to_string(tot - 1) +
                         (curWp >= 0 ? "  (waypoint " + std::to_string(curWp + 1) + ")" : ""));
    }
    if (!ui.planOn) return;
    // THE TOOLBAR, two rows on a band of their own (the map's scale is under
    // it): how high, how fast, how it ends; then the plan and the aircraft.
    const int y1 = area.y + area.height - 76, y2 = area.y + area.height - 40, h = 28;
    {
        cv::Mat band = im(cv::Rect(area.x, y1 - 6, area.width, area.y + area.height - (y1 - 6)));
        band.convertTo(band, -1, 0.35, 0);
    }
    int x = area.x + 10, y = y1;
    const bool en = ui.commands && !ui.replay && v.locked() && v.linkUp(now);
    auto btn = [&](const std::string& l, int id, int w, bool enabled, bool danger = false) {
        button(im, {x, y, w, h}, l, id, enabled, false, danger, ui, now);
        x += w + 4;
    };
    btn("-", H_WP_ALT_M, 22, true);
    T(im, fmt("%.0f m", ui.wpAlt), x + 26, y + 19, 12, INK, SANS_BOLD, kui::CENTER);
    x += 52;
    btn("+", H_WP_ALT_P, 22, true);
    x += 10;
    btn("-", H_WP_SPD_M, 22, true);
    T(im, fmt("%.0f m/s", ui.wpSpeed), x + 30, y + 19, 12, INK, SANS_BOLD, kui::CENTER);
    x += 60;
    btn("+", H_WP_SPD_P, 22, true);
    x += 10;
    btn(ui.endLand ? "END: LAND AT HOME" : "END: RETURN TO LAUNCH", H_WP_END, 190, true);
    x = area.x + 10; y = y2;
    btn("UNDO", H_WP_UNDO, 60, !ui.wps.empty());
    btn("CLEAR", H_WP_CLEAR, 64, !ui.wps.empty());
    btn("UPLOAD " + std::to_string(ui.wps.size()) + " WAYPOINTS", H_UPLOAD, 170, en && !ui.wps.empty() && !v.armed);
    if (ui.start.running()) btn("CANCEL START", H_MSTART, 110, true, true);      // one click
    else btn("START", H_MSTART, 90, en && ui.mission.state == MissionUpload::ACCEPTED && !v.armed && !ui.planEdited());
    if (ui.wps.empty() && ui.mission.state == MissionUpload::IDLE)
        legend.push_back("PLAN: click the map to put waypoints; drag pans; then UPLOAD and START");
}

void drawMapPanel(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now, Ui& ui) {
    panel(im, R, ui.mapMode == 3 ? "PARAMETERS" : "MAP");
    // Tabs and controls on the title row.
    const char* tabs[] = {"LOCAL", "GPS", "3D", "PARAMS"};
    int x = R.x + R.width - 10;
    auto small = [&](const std::string& s, int id, bool on, int w) {
        x -= w;
        const cv::Rect r(x, R.y + 4, w, 18);
        const bool hover = r.contains(ui.mouse);
        cv::rectangle(im, r, on ? cv::Scalar(40, 36, 30) : hover ? cv::Scalar(34, 31, 28) : PANEL, cv::FILLED);
        cv::rectangle(im, r, on ? CYAN : RULE, 1);
        T(im, s, r.x + w / 2, r.y + 13, 11, on ? CYAN : DIM, SANS_BOLD, kui::CENTER);
        ui.hots.push_back({r, id});
        x -= 4;
    };
    if (ui.mapMode == 2) {
        small(">", H_TURN_R, false, 20);
        small("<", H_TURN_L, false, 20);
        x -= 6;
    }
    if (ui.mapMode != 3) {
        small("+", H_ZOOM_IN, false, 20);
        small("-", H_ZOOM_OUT, false, 20);
        x -= 10;
    }
    if (ui.mapMode == 1) {
        small("OBJECTS", H_OBJECTS, ui.objectsOn, 62);
        small("DETECT", H_DETECT, ui.detectOn, 56);
        small("PLAN", H_PLAN, ui.planOn, 44);
        x -= 10;
    }
    for (int k = 3; k >= 0; --k)
        small(tabs[k], k == 3 ? H_TAB_PARAMS : H_TAB_LOCAL + k, ui.mapMode == k, k == 0 ? 52 : k == 3 ? 60 : 40);

    const cv::Rect area(R.x + 1, R.y + 26, R.width - 2, R.height - 27);
    if (ui.mapMode == 3) {
        int bx = x - 6;
        drawParams(im, area, v, now, ui, bx);
        return;
    }
    cv::Mat a = im(area);
    std::vector<std::string> legend;
    if (ui.mapMode == 0) {
        drawLocal(a, v, now, ui.zoomBias, legend);
    } else {
        const kmap::Overlay o = overlayOf(v, now, ui.driftPct);
        kmap::View view = viewOf(o, ui, a.cols, a.rows);
        if (ui.mapMode == 1 && ui.freeView && !ui.detectOn) {
            view.lat = ui.freeLat;
            view.lon = ui.freeLon;
            if (view.zoom <= 2.0) view.zoom = std::max(2.0, 15.0 + ui.zoomBias);   // nothing to fit yet
        }
        if (ui.mapMode == 1) view.streets = ui.streets;
        if (ui.mapMode == 1 && ui.detectOn) {
            view = ui.frozenView;
            view.zoom = std::max(2.0, std::min(21.0, ui.frozenView.zoom + ui.zoomBias - ui.frozenBias));
        }
        ui.lastView = view;
        ui.mapArea = area;
        if (ui.mapMode == 1) {
            kmap::drawGps(a, ui.store, view, o, legend);
            if (ui.mappedOn && ui.haveKnown) kknown::draw(a, view, ui.known, legend);
            if (ui.objectsOn) kdet::drawObjects(a, view, ui.objects, legend);
            if (ui.detectOn) drawDetect(im, area, view, ui, legend);
            else drawPlan(im, area, view, v, now, ui, o, legend);
            // Top right, under the title row: the map's style, and CENTRE
            // once it has been dragged off the aircraft.
            const int rx = area.x + area.width - 12;
            mapButton(im, {rx - 104, area.y + 8, 104, 26}, ui.streets ? "STREETS" : "SATELLITE", H_STYLE,
                      ui.streets ? cv::Scalar(120, 200, 255) : cv::Scalar(255, 255, 0), ui);
            int byy = area.y + 40;
            if (ui.haveKnown) {
                mapButton(im, {rx - 104, byy, 104, 26}, ui.mappedOn ? "MAPPED on" : "MAPPED off", H_MAPPED,
                          ui.mappedOn ? cv::Scalar(255, 120, 230) : cv::Scalar(150, 150, 150), ui);
                byy += 32;
            }
            if (ui.freeView && !ui.detectOn)
                mapButton(im, {rx - 104, byy, 104, 26}, "CENTRE", H_CENTRE, cv::Scalar(150, 230, 150), ui);
            if (ui.freeView && !ui.detectOn)
                legend.push_back(o.haveVehicle ? "moved by hand: CENTRE follows the aircraft again"
                                               : "moved by hand: CENTRE goes back to the map's middle");
            if (!ui.detectMsg.empty() && wallS() < ui.detectMsgUntil) legend.push_back(ui.detectMsg);
        } else {
            kmap::draw3d(a, ui.store, view, o, ui.azimuth, 35.0, 1.5, legend);
            static const char* kDir[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
            const int k = int(std::lround(wrap360(ui.azimuth) / 45.0)) % 8;
            legend.push_back(std::string("camera in the ") + kDir[k] + ", looking " + kDir[(k + 4) % 8] + ", 35° down");
        }
        if (!o.haveVehicle && v.locked())
            legend.push_back(v.originT < 0 ? "aircraft not placed: no EKF origin yet" : "aircraft not placed yet");
    }
    // The legend, on a dark band so it reads over any imagery.
    int y = 6;
    for (const std::string& l : legend) {
        const std::string s = kui::fit(l, a.cols - 20, 12);
        cv::Mat band = a(cv::Rect(4, y, std::min(a.cols - 8, TW(s, 12) + 12), 18));
        band.convertTo(band, -1, 0.3, 0);
        T(a, s, 10, y + 13, 12, INK);
        y += 20;
        if (y > a.rows - 40) break;
    }
}

}  // namespace

// The whole station, from a snapshot. Fills ui.hots with what can be clicked.
cv::Mat render(const Vehicle& v, const LinkStats& ls, double now, Ui& ui) {
    cv::Mat im(H, W, CV_8UC3, BG);
    ui.hots.clear();
    const kmap::Overlay ov = overlayOf(v, now, ui.driftPct);
    const bool gnss = fresh(v.gpsT, now, 3.0) && v.gps.fixType >= 3;
    drawTop(im, v, ls, now, ui);
    drawPfd(im, {12, 52, 420, 396}, v, now, takeoffTarget(v, ui, now));
    drawMapPanel(im, {444, 52, 520, 396}, v, now, ui);
    drawAlerts(im, {976, 52, 292, 180}, alertsOf(v, now, ui, ov.uncertaintyM, gnss));
    drawSystems(im, {976, 240, 292, 208}, v, ls, now, gnss, ov.uncertaintyM);
    drawCommands(im, {12, 456, 1256, 52}, v, now, ui);
    drawMessages(im, {12, 516, 620, 232}, v);
    drawCommandLog(im, {640, 516, 328, 232}, now, ui);
    drawCompanion(im, {976, 516, 292, 232}, v, now, ui.ourSysid);
    return im;
}

namespace {

// SIGINT / SIGTERM end a headless run the same way its time limit does --
// final state printed, --shot written, the .tlog closed -- so a CI script
// can stop the station when the flight it was watching is over.
std::atomic<bool> g_stop{false};
extern "C" void onStopSignal(int) { g_stop = true; }

std::string summary(const Vehicle& v, const LinkStats& ls, double now) {
    char b[400];
    const double r = v.att.roll * 180 / kPi, p = v.att.pitch * 180 / kPi, y = wrap360(v.att.yaw * 180 / kPi);
    double alt = 0;
    relAltitude(v, alt);
    std::snprintf(b, sizeof b,
                  "[gcs] %6.1f s  link %s  %s%s  %s %s  EKF 0x%04x  att %.1f %.1f %.1f  alt %.1f  NED %.1f %.1f %.1f  "
                  "GNSS fix %d  %.2f V  %ld frames  %.1f%% lost  %zu texts",
                  now, v.linkUp(now) ? "UP" : v.locked() ? "LOST" : "none",
                  v.locked() ? ("sysid " + std::to_string(v.sysid)).c_str() : "-",
                  v.firmware.empty() ? "" : (" fw " + v.firmware).c_str(),
                  v.locked() ? modeName(v.mavType, v.mode).c_str() : "-", v.armed ? "ARMED" : "disarmed",
                  unsigned(v.ekf.flags), r, p, y, alt, v.local.x, v.local.y, v.local.z, int(v.gps.fixType),
                  v.sys.voltageMv / 1000.0, ls.framesRx, 100.0 * v.lossFraction(), v.texts.size());
    return b;
}

bool numArg(const std::vector<std::string>& a, size_t& i, double& out) {
    if (i + 1 >= a.size()) return false;
    char* e = nullptr;
    out = std::strtod(a[i + 1].c_str(), &e);
    if (!e || *e) return false;
    ++i;
    return true;
}

// A click: a two-step command arms its confirmation; the second click within
// 3 s sends it. Everything else acts at once.
// Home, as the vehicle reported it.
bool haveHomeFor(GcsLink& g) {
    double t = 0;
    const Vehicle v = g.snapshot(t);
    return v.homeT >= 0 && (v.home.latE7 || v.home.lonE7);
}
void homeOf(GcsLink& g, double& lat, double& lon) {
    double t = 0;
    const Vehicle v = g.snapshot(t);
    lat = v.home.latE7 * 1e-7;
    lon = v.home.lonE7 * 1e-7;
}

void click(int id, Ui& ui, GcsLink& g, double now) {
    for (const CmdDef& c : CMDS) {
        if (c.id != id) continue;
        if (c.confirm && !(ui.confirmId == id && now < ui.confirmUntil)) {
            ui.confirmId = id;
            ui.confirmUntil = now + 3.0;
            return;
        }
        ui.confirmId = H_NONE;
        if (id == H_ARM) g.arm(true);
        else if (id == H_DISARM) g.arm(false);
        else if (id == H_FORCE) g.arm(false, true);
        else if (id == H_TAKEOFF) g.takeoff(ui.takeoffAlt);
        else if (c.mode) g.setMode(c.mode);
        return;
    }
    if (id == H_MSTART && ui.start.running()) {
        double t = 0;
        const Vehicle v = g.snapshot(t);
        ui.start.cancel(v, "cancelled here", [&](int c, const std::string& why) { g.withdraw(c, why); });
        ui.confirmId = H_NONE;
        return;
    }
    if (id == H_MSTART) {
        // Two clicks, as ARM is: this is the one that flies the aircraft.
        if (!(ui.confirmId == id && now < ui.confirmUntil)) {
            ui.confirmId = id;
            ui.confirmUntil = now + 3.0;
            return;
        }
        ui.confirmId = H_NONE;
        if (ui.planEdited() || ui.mission.state != MissionUpload::ACCEPTED) return;   // edited between the clicks
        double t = 0;
        const Vehicle v = g.snapshot(t);
        ui.start.begin(v, g.commandResults(), t);
        return;
    }
    if (id == H_P_SET) {
        if (!(ui.confirmId == id && now < ui.confirmUntil)) {
            ui.confirmId = id;
            ui.confirmUntil = now + 3.0;
            return;
        }
        ui.confirmId = H_NONE;
        char* e = nullptr;
        const double val = std::strtod(ui.edit.c_str(), &e);
        if (ui.edit.empty() || !e || *e || !std::isfinite(val)) { ui.editErr = "'" + ui.edit + "' is not a number"; return; }
        ui.editErr.clear();
        g.setParam(ui.sel, float(val));
        ui.editing = false;
        return;
    }
    ui.confirmId = H_NONE;
    // DETECT and OBJECTS are the map's tools: they send nothing to the aircraft.
    if (id == H_DETECT) {
        if (ui.detectOn) {
            if (ui.job) ui.job->cancel();          // leaving DETECT stops a scan; nothing is saved
            ui.detectOn = ui.dragging = ui.haveBox = false;
        } else if (!ui.store.isOpen()) {
            ui.detectMsg = "DETECT needs a map folder: --tiles DIR (or --synth-map DIR to make one)";
            ui.detectMsgUntil = wallS() + 8.0;
        } else {
            ui.detectOn = true;
            ui.planOn = false;
            ui.frozenView = ui.lastView;
            ui.frozenBias = ui.zoomBias;
        }
        return;
    }
    if (id == H_PLAN) {
        ui.planOn = !ui.planOn;
        if (ui.planOn && ui.detectOn) { if (ui.job) ui.job->cancel(); ui.detectOn = ui.dragging = ui.haveBox = false; }
        return;
    }
    if (id == H_UPLOAD) {
        ui.planMsg.clear();
        ui.start.clear();
        if (ui.endLand && !haveHomeFor(g)) {
            // It used to upload RETURN TO LAUNCH instead, under this same
            // button: no way over home at 8 m, no precision landing.
            ui.planMsg = "UPLOAD not sent: LAND AT HOME needs the aircraft's home, and it has not reported one yet";
            return;
        }
        // TAKEOFF to the height, the speed, every waypoint at it, home.
        std::vector<mav::MissionItemInt> items;
        mav::MissionItemInt home;              // item 0: ArduPilot puts its home here
        home.frame = mav::MAV_FRAME_GLOBAL; home.command = mav::CMD_NAV_WAYPOINT;
        items.push_back(home);
        mav::MissionItemInt to;
        to.command = mav::CMD_NAV_TAKEOFF; to.z = ui.wpAlt;
        items.push_back(to);
        mav::MissionItemInt sp;
        sp.command = mav::CMD_DO_CHANGE_SPEED; sp.frame = mav::MAV_FRAME_MISSION;
        sp.p1 = 1; sp.p2 = ui.wpSpeed; sp.p3 = -1;   // ground speed, m/s, throttle unchanged
        items.push_back(sp);
        for (const Ui::Wp& w : ui.wps) {
            mav::MissionItemInt it;
            it.command = mav::CMD_NAV_WAYPOINT;
            it.x = int32_t(std::lround(w.lat * 1e7)); it.y = int32_t(std::lround(w.lon * 1e7)); it.z = ui.wpAlt;
            items.push_back(it);
        }
        if (ui.endLand) {
            double hl = 0, ho = 0;
            homeOf(g, hl, ho);
            // FACING THE WAY IT STOOD: a dock's box squares only an aircraft
            // that comes down nose-on, and AUTO lands facing its last leg. The
            // heading now (it is on the pad: UPLOAD is refused while armed),
            // held from the leg home on -- CONDITION_YAW runs alongside the
            // next nav command, so it goes before the waypoint over home.
            double tt = 0;
            const Vehicle vv = g.snapshot(tt);
            mav::MissionItemInt yaw;
            yaw.command = mav::CMD_CONDITION_YAW; yaw.frame = mav::MAV_FRAME_MISSION;
            yaw.p1 = float(std::fmod(vv.att.yaw * 180.0 / kPi + 360.0, 360.0));
            yaw.p2 = 0; yaw.p3 = 0; yaw.p4 = 0;            // default rate, the shorter way, absolute
            items.push_back(yaw);
            mav::MissionItemInt over;
            over.command = mav::CMD_NAV_WAYPOINT;
            over.x = int32_t(std::lround(hl * 1e7)); over.y = int32_t(std::lround(ho * 1e7));
            // HOME AT THE MISSION'S HEIGHT, THEN DOWN. The 8 m point alone made the
            // last leg a slope from the last waypoint to it: planned at 25 m, it
            // went through the trees round the clearing 20-30 m out (kestrel sitl
            // --spots; the planned line, not drift).
            if (ui.wpAlt > 8.f) {
                over.z = ui.wpAlt;
                items.push_back(over);
            }
            over.z = std::min(8.f, ui.wpAlt);
            items.push_back(over);
            mav::MissionItemInt land = over;
            land.command = mav::CMD_NAV_LAND;
            land.z = 0;
            items.push_back(land);
        } else {
            mav::MissionItemInt rtl;
            rtl.command = mav::CMD_NAV_RETURN_TO_LAUNCH;
            items.push_back(rtl);
        }
        std::string why;
        if (!g.uploadMission(items, why)) { ui.planMsg = "UPLOAD not sent: " + why; return; }
        ui.missionItems = items;
        ui.uploaded = {ui.wps, ui.wpAlt, ui.wpSpeed, ui.endLand};
        ui.mission = g.missionStatus();
        return;
    }
    if (id == H_WP_ALT_P) { ui.wpAlt = std::min(120.f, ui.wpAlt + 5.f); return; }
    if (id == H_WP_ALT_M) { ui.wpAlt = std::max(5.f, ui.wpAlt - 5.f); return; }
    if (id == H_WP_SPD_P) { ui.wpSpeed = std::min(15.f, ui.wpSpeed + 1.f); return; }
    if (id == H_WP_SPD_M) { ui.wpSpeed = std::max(1.f, ui.wpSpeed - 1.f); return; }
    if (id == H_WP_UNDO) { if (!ui.wps.empty()) ui.wps.pop_back(); return; }
    if (id == H_WP_END) { ui.endLand = !ui.endLand; return; }
    if (id == H_WP_CLEAR) { ui.wps.clear(); return; }
    if (id == H_PHOTOS) { ui.photosOn = !ui.photosOn; return; }
    if (id == H_OBJECTS) {
        ui.objectsOn = !ui.objectsOn;
        if (ui.objectsOn && ui.store.isOpen()) ui.objects.load(ui.store.dir());
        return;
    }
    if (id == H_SCAN) {
        auto job = std::make_shared<kdet::ScanJob>();
        job->setPace(0.15);                        // each square visibly read
        std::string why;
        if (job->start(ui.store.dir(), ui.boxLatA, ui.boxLonA, ui.boxLatB, ui.boxLonB, ui.detector, ui.labels, -1,
                       why)) {
            ui.job = job;
        } else {
            ui.detectMsg = "DETECT could not start: " + why;
            ui.detectMsgUntil = wallS() + 10.0;
        }
        return;
    }
    if (id == H_BOX_CANCEL) {
        if (ui.job) ui.job->cancel();
        else ui.haveBox = false;
        return;
    }
    if (id >= H_P_ROW0) {
        const size_t i = size_t(id - H_P_ROW0);
        if (i < ui.rowNames.size() && ui.rowNames[i] != ui.sel) { ui.sel = ui.rowNames[i]; ui.editing = false; }
        ui.editErr.clear();
        return;
    }
    switch (id) {
    case H_TAB_PARAMS: ui.mapMode = 3; break;
    case H_P_CHECK: ui.checkView = !ui.checkView; break;
    case H_P_REFETCH: g.refetchParams(); break;
    case H_P_EDIT: {
        const auto it = ui.par.params.find(ui.sel);
        if (it != ui.par.params.end() && ui.commands) {
            ui.edit = paramText(it->second.value, it->second.type);
            ui.editing = true;
            ui.editErr.clear();
        }
        break;
    }
    case H_P_CANCEL: ui.editing = false; ui.editErr.clear(); break;
    case H_TALT_P: ui.takeoffAlt = std::min(50.f, ui.takeoffAlt + 1.f); break;
    case H_TALT_M: ui.takeoffAlt = std::max(1.f, ui.takeoffAlt - 1.f); break;
    case H_TAB_LOCAL: case H_TAB_GPS: case H_TAB_3D: ui.mapMode = id - H_TAB_LOCAL; break;
    case H_ZOOM_IN: ui.zoomBias += 0.5; break;
    case H_ZOOM_OUT: ui.zoomBias -= 0.5; break;
    case H_STYLE: ui.streets = !ui.streets; break;
    case H_CENTRE: ui.freeView = false; break;
    case H_MAPPED: ui.mappedOn = !ui.mappedOn; break;
    case H_START_SITL: ui.startSitlClicked = true; break;
    case H_TURN_L: ui.azimuth -= 15; break;
    case H_TURN_R: ui.azimuth += 15; break;
    default: break;
    }
}

// The PARAMS tab's keys: they type and move, and send nothing. Codes are
// waitKeyEx's: GTK passes X keysyms with the modifier state in the high
// bits, Win32 virtual-key codes shifted 16, Cocoa its function-key range.
enum Key { K_NONE, K_UP, K_DOWN, K_PGUP, K_PGDN, K_ENTER, K_ESC, K_BACK, K_TAB, K_CHAR };
Key keyOf(int k, char& ch) {
    ch = 0;
    if (k < 0) return K_NONE;
    switch (k) {                                   // whole codes first: Win32
    case 0x260000: return K_UP;
    case 0x280000: return K_DOWN;
    case 0x210000: return K_PGUP;
    case 0x220000: return K_PGDN;
    default: break;
    }
    const int c = k & 0xFFFF;
    switch (c) {
    case 0xFF52: case 0xF700: return K_UP;
    case 0xFF54: case 0xF701: return K_DOWN;
    case 0xFF55: case 0xF72C: return K_PGUP;
    case 0xFF56: case 0xF72D: return K_PGDN;
    case 13: case 10: case 0xFF0D: case 0xFF8D: return K_ENTER;
    case 27: case 0xFF1B: return K_ESC;
    case 8: case 127: case 0xFF08: return K_BACK;
    case 9: case 0xFF09: return K_TAB;
    default: break;
    }
    if (c >= 32 && c < 127) { ch = char(c); return K_CHAR; }
    return K_NONE;
}

void moveSelection(Ui& ui, int by) {
    const std::vector<const Param*> rows = filteredParams(ui);
    if (rows.empty()) return;
    int i = -1;
    for (size_t k = 0; k < rows.size(); ++k) if (rows[k]->name == ui.sel) i = int(k);
    i = i < 0 ? (by > 0 ? 0 : int(rows.size()) - 1) : std::max(0, std::min(int(rows.size()) - 1, i + by));
    ui.sel = rows[size_t(i)]->name;
    ui.editing = false;
    ui.editErr.clear();
    if (i < ui.scroll) ui.scroll = i;
    if (i >= ui.scroll + ui.rowsVisible) ui.scroll = i - ui.rowsVisible + 1;
}

// True when the key was the tab's.
bool paramsKey(Key k, char ch, Ui& ui) {
    switch (k) {
    case K_UP: moveSelection(ui, -1); return true;
    case K_DOWN: moveSelection(ui, 1); return true;
    case K_PGUP: moveSelection(ui, -ui.rowsVisible); return true;
    case K_PGDN: moveSelection(ui, ui.rowsVisible); return true;
    case K_ENTER: {
        const auto it = ui.par.params.find(ui.sel);
        if (!ui.editing && it != ui.par.params.end() && ui.commands && !ui.checkView) {
            ui.edit = paramText(it->second.value, it->second.type);
            ui.editing = true;
            ui.editErr.clear();
        }
        return true;                               // never a send
    }
    case K_ESC:
        if (ui.editing) { ui.editing = false; ui.editErr.clear(); }
        else if (ui.checkView) ui.checkView = false;
        else ui.filter.clear();
        return true;
    case K_BACK: {
        std::string& s = ui.editing ? ui.edit : ui.filter;
        if (!s.empty()) s.pop_back();
        return true;
    }
    case K_CHAR:
        if (ui.editing) {
            if ((std::isdigit((unsigned char)ch) || std::strchr(".-+eE", ch)) && ui.edit.size() < 24) ui.edit += ch;
            ui.editErr.clear();
        } else if ((std::isalnum((unsigned char)ch) || ch == '_') && ui.filter.size() < 16) {
            ui.filter += char(std::toupper((unsigned char)ch));
            ui.scroll = 0;
        }
        return true;
    default: return false;
    }
}

// THE MOUSE, in station pixels, with OpenCV's event codes (stable values,
// written out so this compiles without highgui: the tab in the kestrel window
// feeds it as well as the station's own window).
enum { EV_MOVE = 0, EV_LDOWN = 1, EV_RDOWN = 2, EV_LUP = 4, EV_RUP = 5, EV_WHEEL = 10, FLAG_LBUTTON = 1,
       FLAG_RBUTTON = 2 };
struct MouseState {
    cv::Point pos{-1, -1};
    std::vector<cv::Point> clicks, releases;
    int wheel = 0;
    bool left = false, right = false;
    cv::Point rightLast, pan{0, 0};   // right-drag: the map pans
    cv::Point leftLast, lpan{0, 0};   // left-drag: the map pans (outside DETECT)
};
void mouseEvent(MouseState& m, int ev, int x, int y, int flags) {
    if (ev == EV_WHEEL) { m.wheel += (int(flags) >> 16) > 0 ? -3 : 3; return; }   // getMouseWheelDelta
    m.pos = {x, y};
    if (ev == EV_LDOWN) { m.clicks.push_back({x, y}); m.left = true; m.leftLast = {x, y}; }
    if (ev == EV_LUP) { m.releases.push_back({x, y}); m.left = false; }
    if (ev == EV_RDOWN) { m.right = true; m.rightLast = {x, y}; }
    if (ev == EV_RUP) m.right = false;
    if (ev == EV_MOVE && m.right && (flags & FLAG_RBUTTON)) {
        m.pan += cv::Point(x, y) - m.rightLast;
        m.rightLast = {x, y};
    }
    if (ev == EV_MOVE && m.left && (flags & FLAG_LBUTTON)) {
        m.lpan += cv::Point(x, y) - m.leftLast;
        m.leftLast = {x, y};
    }
}

// THE GPS MAP'S MOUSE outside DETECT: a drag that starts on the map (not on
// a button) moves it, left button or right. The first drag lets go of the
// aircraft: the view stays where it was put until CENTRE.
void panMouse(MouseState& ms, Ui& ui) {
    if (ui.mapMode != 1 || ui.detectOn) {      // DETECT has its own (left draws the box)
        ui.panning = false;
        ms.lpan = {0, 0};
        return;
    }
    for (const cv::Point& p : ms.clicks) {
        bool onHot = false;
        for (const Hot& h : ui.hots) onHot = onHot || h.r.contains(p);
        if (!onHot && ui.mapArea.contains(p)) ui.panning = true;
    }
    cv::Point d = ms.pan;
    if (ui.panning) d += ms.lpan;
    ms.pan = ms.lpan = {0, 0};
    if (!ms.left) ui.panning = false;
    if (d == cv::Point(0, 0) || ui.lastView.zoom <= 2.0) return;
    if (!ui.freeView) {
        ui.freeView = true;
        ui.freeLat = ui.lastView.lat;
        ui.freeLon = ui.lastView.lon;
    }
    const cv::Point2d c = kmap::lonLatToWorld(ui.freeLat, ui.freeLon, ui.lastView.zoom);
    kmap::worldToLatLon({c.x - d.x, c.y - d.y}, ui.lastView.zoom, ui.freeLat, ui.freeLon);
}

// PLAN's mouse: a left press and release in the same place (a click, not a
// drag) on the map puts a waypoint there. Drags still pan (panMouse).
void planMouse(MouseState& ms, Ui& ui) {
    if (!ui.planOn || ui.mapMode != 1 || ui.detectOn) { ui.planPending = false; return; }
    for (const cv::Point& p : ms.clicks) {
        bool onHot = false;
        for (const Hot& h : ui.hots) onHot = onHot || h.r.contains(p);
        if (!onHot && ui.mapArea.contains(p)) { ui.planPending = true; ui.planDown = p; }
    }
    if (ui.planPending && !ms.releases.empty()) {
        const cv::Point up = ms.releases.back();
        ui.planPending = false;
        if (std::abs(up.x - ui.planDown.x) <= 4 && std::abs(up.y - ui.planDown.y) <= 4 && ui.lastView.zoom > 2.0) {
            Ui::Wp w;
            kdet::toEarth(ui.lastView, ui.mapArea.size(), cv::Point2f(up - ui.mapArea.tl()), w.lat, w.lon);
            ui.wps.push_back(w);
        }
    }
}

// DETECT's mouse: a left-drag on the map draws the box; release plans it.
void detectMouse(MouseState& ms, Ui& ui) {
    const cv::Rect& A = ui.mapArea;
    auto inArea = [&](cv::Point p) {
        return cv::Point(std::max(0, std::min(A.width - 1, p.x - A.x)), std::max(0, std::min(A.height - 1, p.y - A.y)));
    };
    if (ui.detectOn && !ui.job && ms.pan != cv::Point(0, 0)) {
        const cv::Point2d c = kmap::lonLatToWorld(ui.frozenView.lat, ui.frozenView.lon, ui.lastView.zoom);
        kmap::worldToLatLon({c.x - ms.pan.x, c.y - ms.pan.y}, ui.lastView.zoom, ui.frozenView.lat, ui.frozenView.lon);
    }
    ms.pan = {0, 0};
    if (!ui.detectOn || ui.mapMode != 1 || ui.job) { ui.dragging = false; return; }
    for (const cv::Point& p : ms.clicks) {
        bool onHot = false;
        for (const Hot& h : ui.hots) onHot = onHot || h.r.contains(p);
        if (!onHot && A.contains(p)) {
            ui.dragging = true;
            ui.haveBox = false;
            ui.dragA = ui.dragB = inArea(p);
        }
    }
    if (ui.dragging) ui.dragB = inArea(ms.pos);
    if (ui.dragging && (!ms.releases.empty() || !ms.left)) {
        ui.dragging = false;
        if (!ms.releases.empty()) ui.dragB = inArea(ms.releases.back());
        if (std::abs(ui.dragB.x - ui.dragA.x) >= 6 && std::abs(ui.dragB.y - ui.dragA.y) >= 6) {
            kdet::toEarth(ui.lastView, A.size(), ui.dragA, ui.boxLatA, ui.boxLonA);
            kdet::toEarth(ui.lastView, A.size(), ui.dragB, ui.boxLatB, ui.boxLonB);
            ui.plan = kdet::planScan(ui.store, ui.boxLatA, ui.boxLonA, ui.boxLatB, ui.boxLonB);
            ui.haveBox = true;
        }
    }
}

}  // namespace

const char* usageText() {
    return "usage: kestrel gcs [--connect SPEC] [--baud N] [--sysid N] [--tlog FILE]\n"
           "                   [--replay FILE] [--speed X] [--headless SECONDS] [--shot FILE] [--video FILE]\n"
           "                   [--map local|gps|3d] [--tiles DIR] [--drift-pct N]\n"
           "                   [--allow-commands] [--do \"STEPS\"] [--operator \"STEPS\"]\n"
           "                   [--params-save FILE] [--params-load FILE] [--check-gnss-denied]\n"
           "                   [--objects] [--detector classic|FILE.onnx] [--labels FILE]\n"
           "  A MAVLink ground station for ArduPilot (onboard/docs/GCS_PLAN.md): a primary\n"
           "  flight display, a local / GPS / 3D map, ranked alerts, systems, messages,\n"
           "  the companion's K line, and commands with their results in words.\n"
           "  --connect   tcp:HOST:PORT (default tcp:127.0.0.1:5762, SITL's SERIAL1, so\n"
           "              `kestrel sitl` keeps 5760), udpout:HOST:PORT, udp:PORT, or a\n"
           "              serial port (a SiK radio: /dev/ttyUSB0 or COM3 --baud 57600)\n"
           "  --sysid     this station's system id (default 255 = ArduPilot's GCS id)\n"
           "  --tlog      log every frame, both ways, as a standard .tlog; a log already\n"
           "              there is kept, renamed with its date\n"
           "  --replay    play a .tlog instead of a link, at --speed x real time\n"
           "              (0 = as fast as it reads)\n"
           "  --headless  no window: run SECONDS (0: until Ctrl-C / SIGTERM, or until a\n"
           "              --do script ends; a replay: to its end), print the state every\n"
           "              5 s; exit 3 if no autopilot was ever heard\n"
           "  --shot      write the station to this PNG at the end (no display needed)\n"
           "  --video     record the station as it is drawn, 5 frames a second (.mp4 needs\n"
           "              ffmpeg, else .avi); headless too\n"
           "  --map       local | gps | 3d | params: the map panel (window: its tabs; + -,\n"
           "              < > turn 3D; Tab cycles them). GPS: drag to move (CENTRE / c\n"
           "              follows the aircraft again), SATELLITE / STREETS (s) the style\n"
           "  --tiles DIR a map folder made by --fetch-map; gps/3d draw from it\n"
           "  --drift-pct N  without GNSS, how far the position is assumed to have\n"
           "              drifted, as a percentage of distance flown (default 3)\n"
           "  --allow-commands  enable the command bar. OFF by default: a station that\n"
           "              can arm an aircraft is a different tool from one that watches.\n"
           "              ARM, DISARM, TAKEOFF, GUIDED and FORCE DISARM take two clicks\n"
           "              within 3 s; BRAKE, LOITER, ALT HOLD, RTL and LAND take one.\n"
           "  --do STEPS  run a command script (implies --allow-commands); exit 4 on the\n"
           "              first step that fails, naming it and the autopilot's reason:\n"
           "                wait-link [S]; wait-ready [S]; mode NAME; arm; disarm;\n"
           "                force-disarm; takeoff ALT; wait alt>N|alt<N|armed|disarmed|\n"
           "                landed|airborne|mode=NAME [S]; sleep S; origin LAT LON ALT;\n"
           "                params [S]; param NAME VALUE\n"
           "              e.g. \"wait-link; wait-ready; mode GUIDED; arm; takeoff 5;\n"
           "                    wait alt>4; mode LAND; wait disarmed\"\n"
           "  A MISSION (the GPS tab, with --allow-commands): PLAN, click the map to put\n"
           "  waypoints (a drag still pans), set the height and speed, UPLOAD -- the MAVLink\n"
           "  mission protocol: TAKEOFF, the speed, the waypoints, then RETURN TO LAUNCH or\n"
           "  (END: LAND) facing the way it stood, back over home at 8 m, and LAND on its\n"
           "  precision landing -- and\n"
           "  START (two clicks): GUIDED, arm, MISSION_START; ArduPilot flies it in AUTO.\n"
           "  The companion's photos (CAMERA_IMAGE_CAPTURED) are drawn where they were\n"
           "  taken of, with thumbnails when the file can be read from here.\n"
           "  --operator STEPS  a scripted operator at the window (implies\n"
           "              --allow-commands): the cursor moves and clicks what a person\n"
           "              would, through the same code. Steps, `;`-separated:\n"
           "                click GPS|PLAN|UPLOAD|START|ALT+|ALT-|SPD+|SPD-|UNDO|CLEAR|\n"
           "                ZOOM+|ZOOM-|CENTRE|STREETS|MAPPED|RTL|LAND|END; wp E N (a click on\n"
           "                the map E, N metres from home); alt M; speed V; pause FRAMES;\n"
           "                wait-link|wait-home (home set, by GNSS, where the aircraft\n"
           "                is)|wait-mission|wait-armed|wait-auto|\n"
           "                wait-disarmed [S]. Exit 6 on a step that cannot be done\n"
           "              e.g. \"wait-home; click GPS; click PLAN; wp 60 40; wp 60 -40;\n"
           "                    alt 20; click UPLOAD; wait-mission; click START; click START\"\n"
           "  PARAMETERS. The whole list is fetched at every link-up, missing indices\n"
           "  asked for again; there is no cache. A set counts only when the autopilot\n"
           "  echoes it back with the value asked for. Window: the PARAMS tab (type to\n"
           "  filter, Enter to edit, two clicks on SET to send; CHECK shows the rules).\n"
           "  --params-save FILE  write the vehicle's parameters, Mission Planner format\n"
           "  --params-load FILE  set what FILE changes (Mission Planner, MAVProxy or QGC\n"
           "              files); never calibration, sensor ids or the autopilot's own\n"
           "              counters. Implies --allow-commands; exit 4 if any value is not\n"
           "              taken. Runs before --params-save, so a save shows the result.\n"
           "  --check-gnss-denied  check the vehicle's setup for flying on kestrel's VIO\n"
           "              with the companion's own rules and words\n"
           "              (onboard/include/ap_param_rules.hpp); exit 5 on a problem\n"
           "  With --headless 0 these run, then --do, and the station exits.\n"
           "  OBJECTS FROM THE SATELLITE VIEW (the GPS tab, with --tiles): DETECT, then\n"
           "  drag a box; it is cut into squares of the sharpest imagery there, each read\n"
           "  by the detector as you watch, and what is found -- buildings, cars, roads,\n"
           "  trees, water -- is saved to DIR/objects/objects.geojson. OBJECTS draws it.\n"
           "  Squares with no imagery are saved as NOT LOOKED AT, never as empty.\n"
           "  --objects   start with the OBJECTS layer on\n"
           "  --detector  classic (built in: colour, texture and shape rules; scored in\n"
           "              nav-sim/docs/map_detect.md) or an aerial ONNX model in the\n"
           "              Ultralytics layouts (YOLOv8/11 boxes, or oriented boxes)\n"
           "  --labels    its class names, one per line (default: FILE.txt beside it)\n"
           "\n"
           "kestrel gcs --fetch-map DIR (--at LAT LON | --at-tlog FILE) [--radius KM]\n"
           "            [--hires esri|none|URL] [--hires-zoom Z] [--changes auto|off|sentinel:DAYS]\n"
           "            [--ortho FILE.tif] [--dsm FILE.tif] [--osm-only]\n"
           "  Fetch a map folder for an area, before the flight (python/fetch_map.py):\n"
           "  the newest clear Sentinel-2 pass (10 m, free), sharp but older imagery\n"
           "  (Esri, or any {z}/{x}/{y} URL), elevation for the 3D view (AWS Terrain\n"
           "  Tiles), your own OpenDroneMap orthophoto / surface model, and outlines of\n"
           "  POSSIBLE CHANGE where the fresh pass and the older picture disagree.\n"
           "  OpenStreetMap's roads, buildings (storeys, heights) and land use (forest,\n"
           "  water, fields, gardens) come too: the MAPPED layer, and what `kestrel sitl\n"
           "  --place DIR` builds a world from. --osm-only fetches only those, into a\n"
           "  folder fetched before (its own area unless --at is given).\n"
           "\n"
           "kestrel gcs --detect-map DIR --box LAT0,LON0,LAT1,LON1|all [--detector X]\n"
           "            [--labels FILE] [--shot FILE]\n"
           "  The DETECT scan without the window: the box (or the whole fetched area),\n"
           "  saved to DIR/objects/objects.geojson; --shot draws the result. Exit 0 done,\n"
           "  2 usage, 3 it could not start.\n"
           "\n"
           "kestrel gcs --synth-map DIR [--world town|woodland|region] [--seed N] [--place spawn|centre] [--dock]\n"
           "  A SYNTHETIC map folder: a simulated world rendered from straight above into\n"
           "  the tiles a fetch writes, placed at ArduPilot SITL's home -- to try the GPS\n"
           "  map, DETECT and OBJECTS with no internet. Not a place on earth. --place spawn\n"
           "  (default) puts where kestrel sitl takes off at SITL's home, so the map under\n"
           "  the aircraft is the street it flies in (seed default 101, as kestrel sitl);\n"
           "  --dock draws the dock as kestrel sitl --dock carves it. kestrel sitl\n"
           "  --gcs-map DIR writes the same folder for its own flight. Its true roofs and\n"
           "  carriageway are written as the folder's MAPPED layer (DIR/known/known.txt).\n"
           "\n"
           "kestrel gcs --score-map DIR [--squares N] [--tolerance M] [--defaults]\n"
           "  The classic detector on the folder's imagery, scored against what is MAPPED\n"
           "  there (the fetch's OpenStreetMap roads and buildings, or a synthetic\n"
           "  world's truth): buildings one to one, roads by area, within M metres\n"
           "  (default 3). Uses DIR/classic.txt if the folder has one (--defaults: not).\n"
           "\n"
           "kestrel gcs --tune-map DIR [--squares N] [--tolerance M]\n"
           "  TUNES the classic rules to this folder's imagery against the same map: a\n"
           "  search over their cut-offs on half the squares, reported on the other half,\n"
           "  and written to DIR/classic.txt only if better there. DETECT in the folder\n"
           "  then uses it. Nothing leaves the machine.\n";
}

namespace {
// --fetch-map: the area and the options, handed to fetch_map.py.
int runFetch(const std::vector<std::string>& args, const Host& host) {
    std::string out, atTlog;
    std::vector<std::string> py;
    bool haveAt = false, osmOnly = false;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto val = [&](std::string& dst) { if (i + 1 >= args.size()) return false; dst = args[++i]; return true; };
        std::string v1;
        if (a == "--fetch-map" && val(out)) continue;
        if (a == "--at" && i + 2 < args.size()) {
            py.push_back("--at"); py.push_back(args[i + 1]); py.push_back(args[i + 2]);
            i += 2; haveAt = true; continue;
        }
        if (a == "--at-tlog" && val(atTlog)) continue;
        if (a == "--radius" && val(v1)) { py.push_back("--radius-km"); py.push_back(v1); continue; }
        if (a == "--osm-only") { py.push_back("--osm-only"); osmOnly = true; continue; }
        if ((a == "--hires" || a == "--hires-zoom" || a == "--changes" || a == "--ortho" || a == "--dsm") &&
            val(v1)) { py.push_back(a); py.push_back(v1); continue; }
        std::fprintf(stderr, "kestrel gcs --fetch-map: bad argument '%s'\n%s", a.c_str(), usageText());
        return 2;
    }
    if (!atTlog.empty()) {
        double lat, lon;
        std::string what;
        if (!tlogPosition(atTlog, lat, lon, what)) {
            std::fprintf(stderr, "kestrel gcs: %s has no home, origin or position to fetch a map around\n",
                         atTlog.c_str());
            return 3;
        }
        char b[2][32];
        std::snprintf(b[0], 32, "%.7f", lat);
        std::snprintf(b[1], 32, "%.7f", lon);
        std::printf("[gcs] %s's %s: %s %s\n", atTlog.c_str(), what.c_str(), b[0], b[1]);
        py.push_back("--at"); py.push_back(b[0]); py.push_back(b[1]);
        haveAt = true;
    }
    // --osm-only into a folder fetched before: its own area, unless told another.
    if (osmOnly && !haveAt && !out.empty()) {
        kmap::MapStore m;
        std::string why;
        if (m.open(out, why)) {
            char b[3][32];
            std::snprintf(b[0], 32, "%.7f", m.areaLat());
            std::snprintf(b[1], 32, "%.7f", m.areaLon());
            std::snprintf(b[2], 32, "%.3f", m.radiusKm());
            py.push_back("--at"); py.push_back(b[0]); py.push_back(b[1]);
            if (std::find(py.begin(), py.end(), "--radius-km") == py.end()) { py.push_back("--radius-km"); py.push_back(b[2]); }
            haveAt = true;
        }
    }
    if (out.empty() || !haveAt) {
        std::fprintf(stderr, "kestrel gcs --fetch-map DIR needs --at LAT LON or --at-tlog FILE\n");
        return 2;
    }
    if (!host.python) {
        std::fprintf(stderr, "kestrel gcs: this build cannot run python tools\n");
        return 3;
    }
    py.insert(py.begin(), {"--out", out});
    std::fflush(stdout);
    return host.python("fetch_map.py", py);
}
}  // namespace

namespace {

// The default labels file for a model: FILE.txt beside FILE.onnx.
std::string labelsFor(const std::string& detector, const std::string& labels) {
    if (!labels.empty() || detector.empty() || detector == "classic") return labels;
    const std::string t = detector.substr(0, detector.find_last_of('.')) + ".txt";
    return std::ifstream(t).good() ? t : "";
}

// --detect-map: one scan, headless.
int runDetectMap(const std::vector<std::string>& args) {
    std::string dir, box, detector = "classic", labels, shot;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        const bool more = i + 1 < args.size();
        if (a == "--detect-map" && more) dir = args[++i];
        else if (a == "--box" && more) box = args[++i];
        else if (a == "--detector" && more) detector = args[++i];
        else if (a == "--labels" && more) labels = args[++i];
        else if (a == "--shot" && more) shot = args[++i];
        else { std::fprintf(stderr, "kestrel gcs --detect-map: bad argument '%s'\n%s", a.c_str(), usageText()); return 2; }
    }
    if (dir.empty() || box.empty()) {
        std::fprintf(stderr, "kestrel gcs --detect-map DIR needs --box LAT0,LON0,LAT1,LON1 or --box all\n");
        return 2;
    }
    kmap::MapStore m;
    std::string why;
    if (!m.open(dir, why)) { std::fprintf(stderr, "kestrel gcs: %s\n", why.c_str()); return 3; }
    double la0, lo0, la1, lo1;
    if (box == "all") {
        const double r = std::max(0.05, m.radiusKm()) * 1000.0;
        la0 = m.areaLat() - r / 111320.0; la1 = m.areaLat() + r / 111320.0;
        const double d = r / (111320.0 * std::cos(m.areaLat() * kPi / 180.0));
        lo0 = m.areaLon() - d; lo1 = m.areaLon() + d;
    } else if (std::sscanf(box.c_str(), "%lf,%lf,%lf,%lf", &la0, &lo0, &la1, &lo1) != 4) {
        std::fprintf(stderr, "kestrel gcs: --box is LAT0,LON0,LAT1,LON1 (or all), got '%s'\n", box.c_str());
        return 2;
    }
    kdet::ScanJob job;
    if (!job.start(dir, la0, lo0, la1, lo1, detector, labelsFor(detector, labels), -1, why)) {
        std::fprintf(stderr, "kestrel gcs --detect-map: %s\n", why.c_str());
        return 3;
    }
    kdet::ScanJob::Progress p = job.progress();
    std::printf("[detect] %s: %zu squares of %s at z%d (%.2f m/px), detector %s\n", dir.c_str(),
                p.plan.squares.size(), m.layers()[size_t(p.plan.layer)].name.c_str(), p.plan.zoom, p.plan.mpp,
                detector.c_str());
    if (!p.plan.why.empty()) std::printf("[detect] %s\n", p.plan.why.c_str());
    int lastDone = -1;
    while (job.active()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        p = job.progress();
        if (p.done != lastDone && (p.done % 10 == 0 || p.done == int(p.plan.squares.size()))) {
            std::printf("[detect] %d of %zu squares, %zu found\n", p.done, p.plan.squares.size(), p.found.size());
            std::fflush(stdout);
            lastDone = p.done;
        }
    }
    job.wait();
    p = job.progress();
    std::map<std::string, int> n;
    int holes = 0;
    for (const kdet::Object& o : p.found) ++n[o.cls];
    for (kdet::ScanJob::Square sq : p.state) holes += sq == kdet::ScanJob::NO_IMAGERY;
    std::printf("[detect] %s in %.1f s:", p.status.c_str(), p.seconds);
    for (const auto& kv : n) std::printf(" %d %s", kv.second, kv.first.c_str());
    std::printf("%s\n", n.empty() ? " nothing found" : "");
    if (holes) std::printf("[detect] %d squares had no imagery: NOT LOOKED AT (saved as such)\n", holes);
    if (p.saved) std::printf("[detect] saved %s\n", p.savedTo.c_str());
    if (!shot.empty()) {
        cv::Mat im(720, 960, CV_8UC3, cv::Scalar(17, 15, 14));
        kmap::View v;
        v.lat = 0.5 * (la0 + la1); v.lon = 0.5 * (lo0 + lo1);
        v.zoom = std::min(21.0, kmap::fitZoom(std::min(la0, la1), std::min(lo0, lo1), std::max(la0, la1),
                                              std::max(lo0, lo1), im.cols, im.rows) - 0.1);
        std::vector<std::string> legend;
        kmap::drawGps(im, m, v, kmap::Overlay(), legend);
        kdet::ObjectStore st;
        st.load(dir);
        kdet::drawObjects(im, v, st, legend);
        int y = 8;
        for (const std::string& l : legend) {
            cv::Mat band = im(cv::Rect(4, y, std::min(im.cols - 8, TW(l, 13) + 14), 20));
            band.convertTo(band, -1, 0.3, 0);
            T(im, l, 11, y + 15, 13, INK);
            y += 22;
        }
        if (cv::imwrite(shot, im)) std::printf("[detect] wrote %s\n", shot.c_str());
    }
    return p.saved || p.cancelled ? 0 : 3;
}

// --score-map / --tune-map: the classic rules against what is mapped.
void logLine(const std::string& s) { std::printf("[tune] %s\n", s.c_str()); std::fflush(stdout); }

int runScoreTune(const std::vector<std::string>& args, bool tuneIt) {
    std::string dir;
    int maxSquares = 120;
    double tolM = 3.0;
    bool fresh = false;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        const bool more = i + 1 < args.size();
        double x = 0;
        if ((a == "--score-map" || a == "--tune-map") && more) dir = args[++i];
        else if (a == "--squares" && more && (x = std::atof(args[i + 1].c_str())) >= 4) { maxSquares = int(x); ++i; }
        else if (a == "--tolerance" && more && (x = std::atof(args[i + 1].c_str())) > 0) { tolM = x; ++i; }
        else if (a == "--defaults") fresh = true;
        else {
            std::fprintf(stderr, "kestrel gcs %s: bad argument '%s'\n%s", tuneIt ? "--tune-map" : "--score-map",
                         a.c_str(), usageText());
            return 2;
        }
    }
    if (dir.empty()) { std::fprintf(stderr, "kestrel gcs: --score-map / --tune-map need a map folder\n"); return 2; }
    kknown::Known k;
    std::string why, note;
    if (!kknown::load(dir, k, why)) { std::fprintf(stderr, "kestrel gcs: %s\n", why.c_str()); return 3; }
    std::printf("[score] %s: mapped %zu buildings, %zu roads (%s, %s)\n", dir.c_str(), k.buildings.size(),
                k.roads.size() + k.roadAreas.size(), k.source.c_str(), k.date.c_str());
    std::vector<kknown::Square> sq;
    if (!kknown::readSquares(dir, k, maxSquares, sq, why, &note)) {
        std::fprintf(stderr, "kestrel gcs: %s\n", why.c_str());
        return 3;
    }
    std::printf("[score] %s; tolerance %.1f m\n", note.c_str(), tolM);
    const std::string file = dir + "/classic.txt";
    kdet::ClassicParams cur;
    const bool haveFile = !fresh && cur.load(file);
    const kdet::ClassicParams defaults;
    if (!tuneIt) {
        const kknown::Score s = kknown::scoreClassic(sq, haveFile ? cur : defaults, -1, tolM);
        std::printf("[score] classic (%s): %s\n", haveFile ? ("tuned: " + cur.summary()).c_str() : "the defaults",
                    s.line().c_str());
        std::printf("[score] where the map is incomplete a right detection counts as a wrong one: precision is a "
                    "lower bound\n");
        return 0;
    }
    // THE TUNE: on one half of the squares (a checkerboard), reported on the
    // other half, kept only if it is better THERE.
    int n0 = 0, n1 = 0;
    for (const auto& q : sq) (q.parity ? n1 : n0)++;
    if (n0 < 2 || n1 < 2) { std::fprintf(stderr, "kestrel gcs: too few squares to tune and hold some out\n"); return 3; }
    std::printf("[tune] tuning on %d squares, holding %d out\n", n0, n1);
    const kknown::Score before = kknown::scoreClassic(sq, defaults, 1, tolM);
    const kdet::ClassicParams t = kknown::tune(sq, defaults, logLine);
    const kknown::Score after = kknown::scoreClassic(sq, t, 1, tolM);
    std::printf("[tune] HELD OUT, defaults: %s\n", before.line().c_str());
    std::printf("[tune] HELD OUT, tuned:    %s\n", after.line().c_str());
    const double gain = (after.bF() + after.rF()) - (before.bF() + before.rF());
    if (gain <= 0.005) {
        std::printf("[tune] no better on the held-out half: nothing written%s\n",
                    haveFile ? " (the folder's classic.txt is left as it was)" : "");
        return 0;
    }
    char c[400];
    std::snprintf(c, sizeof c,
                  "kestrel gcs --tune-map, against %s (%s)\nheld out, defaults: %s\nheld out, tuned:    %s",
                  k.source.c_str(), k.date.c_str(), before.line().c_str(), after.line().c_str());
    if (!t.save(file, c)) { std::fprintf(stderr, "kestrel gcs: cannot write %s\n", file.c_str()); return 3; }
    std::printf("[tune] wrote %s (%s): DETECT in this folder uses it from now on\n", file.c_str(), t.summary().c_str());
    return 0;
}

// --synth-map: a rendered world as a map folder.
int runSynthMap(const std::vector<std::string>& args) {
    std::string dir, world = "town", place = "spawn";
    unsigned seed = 101;
    bool dock = false;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        const bool more = i + 1 < args.size();
        if (a == "--synth-map" && more) dir = args[++i];
        else if (a == "--world" && more) world = args[++i];
        else if (a == "--seed" && more) seed = unsigned(std::atoi(args[++i].c_str()));
        else if (a == "--place" && more) place = args[++i];
        else if (a == "--dock") dock = true;
        else { std::fprintf(stderr, "kestrel gcs --synth-map: bad argument '%s'\n%s", a.c_str(), usageText()); return 2; }
    }
    if (dir.empty() || (place != "spawn" && place != "centre")) {
        std::fprintf(stderr, "kestrel gcs --synth-map DIR [--world town|woodland|region] [--seed N] [--place spawn|centre] [--dock]\n");
        return 2;
    }
    std::string why;
    kmapsynth::Placed at;
    bool ok;
    if (place == "spawn") {
        ok = kmapsynth::writeFlightMap(world, seed, dock, dir, at, why);
    } else {
        sim::VoxelWorld w;
        double sx, sy, gz;
        if (!kmapsynth::buildWorld(world, seed, w, &sx, &sy, &gz)) {
            std::fprintf(stderr, "kestrel gcs --synth-map: no world called '%s'\n", world.c_str());
            return 2;
        }
        if (dock) sim::carveDock(w, float(sx), float(sy), float(gz));
        at.cxM = w.ox() + 0.5 * w.nx() * w.cell();
        at.cyM = w.oy() + 0.5 * w.ny() * w.cell();
        const std::string label = "gen" + std::string(world == "town" ? "Town" : "Woodland") + " seed " + std::to_string(seed);
        ok = kmapsynth::writeMap(w, at, dir, 15, 20, label, why);
    }
    if (!ok) {
        std::fprintf(stderr, "kestrel gcs --synth-map: %s\n", why.c_str());
        return 3;
    }
    std::printf("[gcs] wrote %s: %s %s seed %u%s, rendered from above at z15-20, its %s at %.7f %.7f (SITL's home)\n"
                "[gcs] try it: kestrel gcs --tiles %s --map gps   (then DETECT and drag a box)\n",
                dir.c_str(), world.c_str(), "world", seed, dock ? " with the dock" : "",
                place == "spawn" ? "spawn (where kestrel sitl takes off)" : "centre", at.lat, at.lon, dir.c_str());
    return 0;
}

}  // namespace

// ------------------------------------------------------------- the station
struct Station::Impl {
    std::function<std::string()> startSitl;    // START SITL FLIGHT (setStartSitl)
    GcsLink::Options o;
    std::string script, tiles, shot, videoPath;
    double headless = -1;
    // --video FILE: the station as it is drawn, 5 frames a second.
    kvid::Video video;
    double lastFrameT = -1e9;
    void record(double t) {
        if (videoPath.empty() || last.empty() || t - lastFrameT < 0.2) return;
        if (!video.isOpen() && !video.open(videoPath, 5.0, last.size())) {
            std::fprintf(stderr, "kestrel gcs: cannot write %s\n", videoPath.c_str());
            videoPath.clear();
            return;
        }
        lastFrameT = t;
        video.add(last);
    }
    ParamJobs jobs;
    DoRunner runner;
    // --operator "STEPS": A SCRIPTED OPERATOR at the window. Every step is
    // mouse events on the station's own pixels -- the cursor glides to the
    // button (or the map point) and clicks -- through exactly the code a
    // person's clicks go through. For a film, and for a check of the UI.
    struct OpStep { std::string verb; std::vector<std::string> a; std::string text; };
    std::vector<OpStep> op;
    size_t opI = 0;
    int opPhase = 0, opFrame = 0, opWait = 0;
    cv::Point opFrom{640, 380}, opTo;
    double opT0 = -1;
    int opStepAt = -1;              // the alt / speed step being clicked, and which way
    bool opStepUp = false;
    std::string opFail, opNow;
    bool opDone = false;
    bool parseOperator(const std::string& text, std::string& err) {
        std::stringstream ss(text);
        std::string part;
        while (std::getline(ss, part, ';')) {
            std::stringstream ps(part);
            OpStep st;
            ps >> st.verb;
            if (st.verb.empty()) continue;
            std::string w;
            while (ps >> w) st.a.push_back(w);
            st.text = part;
            while (!st.text.empty() && st.text.front() == ' ') st.text.erase(st.text.begin());
            static const char* known[] = {"wait-link", "wait-home", "wait-mission", "wait-armed", "wait-auto",
                                          "wait-disarmed", "pause", "click", "wp", "alt", "speed"};
            bool ok = false;
            for (const char* k : known) ok = ok || st.verb == k;
            if (!ok) { err = "unknown step '" + st.verb + "'"; return false; }
            if ((st.verb == "wp" && st.a.size() != 2) || ((st.verb == "click" || st.verb == "alt" ||
                                                             st.verb == "speed" || st.verb == "pause") && st.a.empty())) {
                err = "'" + st.text + "' is missing its argument";
                return false;
            }
            op.push_back(st);
        }
        return true;
    }
    static int hotByName(const std::string& n) {
        static const std::pair<const char*, int> k[] = {
            {"GPS", H_TAB_GPS}, {"LOCAL", H_TAB_LOCAL}, {"PLAN", H_PLAN}, {"UPLOAD", H_UPLOAD}, {"START", H_MSTART},
            {"ALT+", H_WP_ALT_P}, {"ALT-", H_WP_ALT_M}, {"SPD+", H_WP_SPD_P}, {"SPD-", H_WP_SPD_M},
            {"UNDO", H_WP_UNDO}, {"CLEAR", H_WP_CLEAR}, {"ZOOM+", H_ZOOM_IN}, {"ZOOM-", H_ZOOM_OUT},
            {"CENTRE", H_CENTRE}, {"STREETS", H_STYLE}, {"MAPPED", H_MAPPED}, {"RTL", H_RTL}, {"LAND", H_LAND},
            {"END", H_WP_END}};
        for (const auto& e : k) if (n == e.first) return e.second;
        return H_NONE;
    }
    // One frame of the operator: at most one mouse event.
    void stepOperator(const Vehicle& v) {
        if (op.empty() || opDone) return;
        if (opI >= op.size()) { opDone = true; opNow = "done"; std::printf("[gcs] operator: done\n"); return; }
        const OpStep& st = op[opI];
        if (opT0 < 0) {
            opT0 = now;
            opPhase = 0; opFrame = 0;
            std::printf("[gcs] operator: %s\n", st.text.c_str());
            std::fflush(stdout);
        }
        opNow = st.text;
        const double limit = (st.verb.rfind("wait-", 0) == 0 && !st.a.empty()) ? std::atof(st.a[0].c_str()) : 900.0;
        auto next = [&] { ++opI; opT0 = -1; };
        auto fail = [&](const std::string& why) {
            opFail = "'" + st.text + "': " + why;
            opDone = true;
            std::printf("[gcs] operator FAILED %s\n", opFail.c_str());
        };
        if (st.verb.rfind("wait-", 0) == 0) {
            bool okNow = false;
            if (st.verb == "wait-link") okNow = v.locked() && v.linkUp(now);
            else if (st.verb == "wait-home") {
                // HOME WHERE THE AIRCRAFT IS: ArduPilot reports a home before its
                // GNSS fix (the last one it had) and moves it at the fix -- a
                // waypoint measured from the first lands somewhere else.
                const bool fix = v.gpsT >= 0 && v.gps.fixType >= 3 && v.globalT >= 0;
                const double hl = v.home.latE7 * 1e-7, ho = v.home.lonE7 * 1e-7;
                const double dn = (v.global.latE7 * 1e-7 - hl) * 111320.0,
                             de = (v.global.lonE7 * 1e-7 - ho) * 111320.0 * std::cos(hl * kPi / 180.0);
                // WITHOUT A GPS the position is the VIO's: the EKF says it has an
                // absolute one (and is not holding a constant for want of it).
                const bool ekfPos = v.gps.fixType <= 1 && v.ekfT >= 0 && now - v.ekfT < 3.0 && v.globalT >= 0 &&
                                    (v.ekf.flags & 16) && !(v.ekf.flags & 128);
                okNow = v.homeT >= 0 && (v.home.latE7 || v.home.lonE7) && (fix || ekfPos) && std::hypot(dn, de) < 5.0;
            }
            else if (st.verb == "wait-armed") okNow = v.armed;
            else if (st.verb == "wait-auto") okNow = v.mode == 3 && v.armed;
            else if (st.verb == "wait-disarmed") okNow = !v.armed && v.hbCount > 0;
            else if (st.verb == "wait-mission") {
                if (ui.mission.state == MissionUpload::ACCEPTED) okNow = true;
                else if (ui.mission.done()) { fail(std::string("the upload ended ") + missionStateName(ui.mission.state)); return; }
            }
            if (okNow) next();
            else if (now - opT0 > limit)
                fail("not after " + std::to_string(int(limit)) + " s (the aircraft: " + modeName(v.mavType, v.mode) +
                     (v.armed ? ", armed)" : ", disarmed)"));
            return;
        }
        if (st.verb == "pause") {
            if (++opFrame >= std::atoi(st.a[0].c_str())) next();
            return;
        }
        // alt / speed: click + or - until the value is right.
        std::string name;
        if (st.verb == "alt" || st.verb == "speed") {
            const float want = float(std::atof(st.a[0].c_str()));
            const float have = st.verb == "alt" ? ui.wpAlt : ui.wpSpeed;
            if (opPhase == 0 && std::fabs(want - have) < 0.5f) { next(); return; }
            name = st.verb == "alt" ? (want > have ? "ALT+" : "ALT-") : (want > have ? "SPD+" : "SPD-");
            // The buttons step (5 m, 1 m/s): a value between two steps is clicked past
            // for ever, up and down. The second turn says so.
            if (opPhase == 0) {
                if (opStepAt != int(opI)) { opStepAt = int(opI); opStepUp = want > have; }
                else if ((want > have) != opStepUp) {
                    fail(st.verb + " " + st.a[0] + ": the buttons step over it (now " + std::to_string(int(have)) + ")");
                    return;
                }
            }
        } else if (st.verb == "click") name = st.a[0];
        // Where to click: found once, before the cursor moves. (A button can go
        // dark the moment it is clicked -- START does -- and the step must
        // still finish.)
        if (opPhase == 0) {
            cv::Point target(-1, -1);
            if (st.verb == "wp") {
                if (!(v.homeT >= 0) || ui.lastView.zoom <= 2.0) { if (now - opT0 > 60) fail("no home to measure from"); return; }
                const double hl = v.home.latE7 * 1e-7, ho = v.home.lonE7 * 1e-7;
                const double e = std::atof(st.a[0].c_str()), n = std::atof(st.a[1].c_str());
                const double lat = hl + n / 111320.0, lon = ho + e / (111320.0 * std::cos(hl * kPi / 180.0));
                const cv::Point2f p = kdet::toScreen(ui.lastView, ui.mapArea.size(), lat, lon);
                target = cv::Point(p) + ui.mapArea.tl();
                if (!ui.mapArea.contains(target)) { fail("that point is off the map: zoom out first"); return; }
            } else {
                const int id = hotByName(name);
                if (id == H_NONE) { fail("no button '" + name + "'"); return; }
                for (const Hot& h : ui.hots) if (h.id == id) target = (h.r.tl() + h.r.br()) / 2;
                if (target.x < 0) {                    // not there (yet): a button lights when it can be used
                    if (now - opT0 > limit) fail(name + " was never there to click");
                    return;
                }
            }
            opTo = target;
            opFrom = ms.pos.x >= 0 ? ms.pos : opFrom;
            opPhase = 1; opFrame = 0;
        }
        // Glide (8 frames), press, release, settle.
        if (opPhase == 1) {
            ++opFrame;
            const double k = std::min(1.0, opFrame / 8.0), e = k * k * (3 - 2 * k);
            const cv::Point p(int(opFrom.x + (opTo.x - opFrom.x) * e), int(opFrom.y + (opTo.y - opFrom.y) * e));
            mouseEvent(ms, EV_MOVE, p.x, p.y, 0);
            if (opFrame >= 8) { opPhase = 2; opFrame = 0; }
            return;
        }
        if (opPhase == 2) { mouseEvent(ms, EV_LDOWN, opTo.x, opTo.y, FLAG_LBUTTON); opPhase = 3; return; }
        if (opPhase == 3) { mouseEvent(ms, EV_LUP, opTo.x, opTo.y, 0); opPhase = 4; opFrame = 0; return; }
        if (opPhase == 4 && ++opFrame >= 3) {
            if (st.verb == "alt" || st.verb == "speed") { opPhase = 0; opT0 = now; return; }   // again, till right
            next();
        }
    }
    // The cursor, drawn on the picture (the operator's, or a person's in a film).
    void drawCursor(cv::Mat& im) const {
        if (op.empty() || ms.pos.x < 0) return;
        const cv::Point p = ms.pos;
        std::vector<cv::Point> arrow = {p, p + cv::Point(0, 20), p + cv::Point(5, 15), p + cv::Point(9, 23),
                                        p + cv::Point(12, 21), p + cv::Point(8, 13), p + cv::Point(14, 13)};
        if (opPhase == 3 || opPhase == 4)
            cv::circle(im, p, 14, cv::Scalar(0, 220, 255), 2, cv::LINE_AA);
        cv::fillPoly(im, std::vector<std::vector<cv::Point>>{arrow}, cv::Scalar(255, 255, 255), cv::LINE_AA);
        cv::polylines(im, arrow, true, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
        if (!opNow.empty()) {
            const std::string t = opFail.empty() ? "OPERATOR  " + opNow : "OPERATOR FAILED  " + opFail;
            const int w = TW(t, 13) + 16;
            cv::Mat band = im(cv::Rect(W - w - 12, H - 30, w, 22));
            band.convertTo(band, -1, 0.25, 0);
            T(im, t, W - w - 4, H - 14, 13, opFail.empty() ? cv::Scalar(0, 220, 255) : RED, SANS_BOLD);
        }
    }
    // START, once confirmed (StartSequence, in the core): this only sends.
    void stepStart(const Vehicle& v) {
        ui.start.tick(v, ui.results, now, [&](StartSequence::Step st) {
            if (st == StartSequence::GUIDED) return g.setMode("GUIDED");
            if (st == StartSequence::ARM) return g.arm(true);
            return g.command(mav::CMD_MISSION_START, {0, 0, 0, 0, 0, 0, 0}, "mission start");
        }, [&](int c, const std::string& why) { g.withdraw(c, why); });
    }
    Ui ui;
    GcsLink g;
    MouseState ms;
    cv::Mat last;
    double now = 0;
    bool everLocked = false, replay = false, started = false, vclock = false;

    // The arguments. 0, or 2 (a bad line) / 3 (a map folder that will not
    // open) with `why` -- the same words and codes `kestrel gcs` gives.
    int configure(const std::vector<std::string>& args, std::string& why) {
        bool connectGiven = false;
        int mapMode = -1;
        for (size_t i = 0; i < args.size(); ++i) {
            const std::string& a = args[i];
            double x = 0;
            if (a == "--connect" && i + 1 < args.size()) { o.connect = args[++i]; connectGiven = true; }
            else if (a == "--baud" && numArg(args, i, x)) o.baud = int(x);
            else if (a == "--sysid" && numArg(args, i, x) && x >= 1 && x <= 255) o.sysid = uint8_t(x);
            else if (a == "--tlog" && i + 1 < args.size()) o.tlog = args[++i];
            else if (a == "--replay" && i + 1 < args.size()) o.replay = args[++i];
            else if (a == "--speed" && numArg(args, i, x) && x >= 0) o.speed = x;
            else if (a == "--headless" && numArg(args, i, x) && x >= 0) headless = x;
            else if (a == "--shot" && i + 1 < args.size()) shot = args[++i];
            else if (a == "--video" && i + 1 < args.size()) videoPath = args[++i];
            else if (a == "--tiles" && i + 1 < args.size()) tiles = args[++i];
            else if (a == "--drift-pct" && numArg(args, i, x) && x >= 0) ui.driftPct = x;
            else if (a == "--allow-commands") o.allowCommands = true;
            else if (a == "--do" && i + 1 < args.size()) script = args[++i];
            else if (a == "--operator" && i + 1 < args.size()) {
                std::string err;
                if (!parseOperator(args[++i], err)) { why = "--operator: " + err; return 2; }
                o.allowCommands = true;           // a scripted operator at the controls is the decision
            }
            else if (a == "--params-save" && i + 1 < args.size()) jobs.save = args[++i];
            else if (a == "--params-load" && i + 1 < args.size()) jobs.load = args[++i];
            else if (a == "--check-gnss-denied") jobs.check = true;
            else if (a == "--objects") ui.objectsOn = true;
            else if (a == "--detector" && i + 1 < args.size()) ui.detector = args[++i];
            else if (a == "--labels" && i + 1 < args.size()) ui.labels = args[++i];
            else if (a == "--map" && i + 1 < args.size()) {
                const std::string m = args[++i];
                for (int k = 0; k < N_MAP_MODES; ++k) if (m == MAP_MODE[k]) mapMode = k;
                if (mapMode < 0) { why = "--map is local, gps, 3d or params"; return 2; }
            }
            else { why = "bad argument '" + a + "'"; return 2; }
        }
        if (!o.replay.empty() && (connectGiven || !o.tlog.empty() || !script.empty() || o.allowCommands || jobs.any() ||
                                  !op.empty())) {
            why = "--replay reads a log instead of a link; it takes no --connect, writes no --tlog, sends no "
                  "commands, and holds no parameter list";
            return 2;
        }
        {
            std::string err;
            if (!jobs.prepare(err)) { why = "--params-load: " + err; return 2; }
            if (!jobs.load.empty()) o.allowCommands = true;      // naming the file is the decision
        }
        if (!script.empty()) {
            std::string err;
            if (!runner.parse(script, err)) { why = "--do: " + err; return 2; }
            o.allowCommands = true;               // the script is the explicit decision
        }
        if (!tiles.empty()) {
            if (!ui.store.open(tiles, why)) return 3;
            {
                std::string kw;
                ui.haveKnown = kknown::load(tiles, ui.known, kw) && !ui.known.empty();
                if (ui.haveKnown)
                    std::printf("[gcs] mapped: %zu buildings, %zu roads (%s) -- MAPPED on the GPS map\n",
                                ui.known.buildings.size(), ui.known.roads.size() + ui.known.roadAreas.size(),
                                ui.known.source.c_str());
            }
            std::printf("[gcs] map %s: %zu layers, %zu change outlines\n", tiles.c_str(), ui.store.layers().size(),
                        ui.store.changes().size());
            for (const kmap::Layer& L : ui.store.layers())
                std::printf("[gcs]   %-10s %-9s %s  %s\n", L.name.c_str(), L.kind.c_str(), L.date.c_str(),
                            L.source.c_str());
            for (const std::string& n : ui.store.notes()) std::printf("[gcs]   note: %s\n", n.c_str());
            ui.objects.load(tiles);
            if (!ui.objects.objects().empty())
                std::printf("[gcs]   %zu detected objects saved here (OBJECTS draws them)\n",
                            ui.objects.objects().size());
        }
        ui.labels = labelsFor(ui.detector, ui.labels);
        ui.mapMode = mapMode >= 0 ? mapMode : jobs.check ? 3 : (tiles.empty() ? 0 : 1);
        ui.checkView = jobs.check;
        replay = !o.replay.empty();
        return 0;
    }

    bool begin(std::string& why) {
        g.setVehicleClock(vclock);
        if (!g.start(o, why)) return false;
        std::printf("[gcs] %s %s as sysid %u/%u%s%s\n", replay ? "replaying" : "listening on",
                    replay ? o.replay.c_str() : o.connect.c_str(), unsigned(o.sysid), unsigned(o.compid),
                    o.tlog.empty() ? "" : (", logging " + o.tlog).c_str(),
                    g.commandsAllowed() ? ", COMMANDS ON" : ", read-only");
        ui.commands = g.commandsAllowed();
        ui.replay = replay;
        ui.ourSysid = o.sysid;
        ui.source = replay ? o.replay : o.connect;
        started = true;
        return true;
    }

    void refresh() {
        ui.results = g.commandResults();
        ui.mission = g.missionStatus();
        ui.haveOwn = g.lastOwnMode(ui.ownMode, ui.ownT);
        ui.replayDone = g.replayDone();
        if (ui.mapMode == 3) ui.par = g.paramState();
        if (jobs.any() && (!jobs.finished() || jobs.exitCode() != 0)) ui.script = jobs.status();
        else if (!script.empty()) {
            if (!runner.finished())
                ui.script = "SCRIPT " + std::to_string(runner.stepIndex() + 1) + "/" +
                            std::to_string(runner.stepCount()) + "  " + runner.stepText(runner.stepIndex());
            else ui.script = runner.ok() ? "SCRIPT DONE" : "SCRIPT FAILED: " + runner.failure();
        }
    }

    Vehicle draw() {
        if (!started) {
            last = render(Vehicle(), LinkStats(), 0, ui);
            return Vehicle();
        }
        const Vehicle v = g.snapshot(now);
        everLocked = everLocked || v.locked();
        refresh();
        last = render(v, g.stats(), now, ui);
        drawCursor(last);
        return v;
    }

    // The parameter jobs first, then the script.
    void stepScript() {
        if (!started) return;
        if (jobs.any() && !jobs.finished()) {
            double t = now;
            const Vehicle v = g.snapshot(t);
            jobs.tick(g, v, now);
            for (const std::string& l : jobs.drainLog()) std::printf("%s\n", l.c_str());
            std::fflush(stdout);
            return;
        }
        if (script.empty() || runner.finished()) return;
        runner.tick(g, now);
        for (const std::string& l : runner.drainLog()) std::printf("%s\n", l.c_str());
        std::fflush(stdout);
    }

    // One interactive frame: draw, then what the mouse did on THAT picture.
    void tick() {
        ui.mouse = ms.pos;
        ui.canStartSitl = bool(startSitl);
        if (ui.startSitlClicked) {
            ui.startSitlClicked = false;
            if (startSitl) { ui.startMsg = startSitl(); ui.startMsgUntil = wallS() + 30.0; }
        }
        const Vehicle v = draw();
        stepScript();
        if (started) { stepStart(v); stepOperator(v); }
        for (const cv::Point& p : ms.clicks)
            for (const Hot& h : ui.hots)
                if (h.r.contains(p)) { click(h.id, ui, g, now); break; }
        panMouse(ms, ui);
        planMouse(ms, ui);
        detectMouse(ms, ui);
        ms.clicks.clear();
        ms.releases.clear();
        if (ms.wheel && ui.mapMode == 3) ui.scroll += ms.wheel;
        if (ms.wheel && ui.mapMode == 1 && ui.mapArea.contains(ms.pos)) ui.zoomBias -= 0.5 * (ms.wheel / 3);
        ms.wheel = 0;
    }

    // Keys only for the view: no command is ever one keypress away.
    bool key(int k) {
        if (k < 0) return true;
        char ch = 0;
        const Key key = keyOf(k, ch);
        if (key == K_TAB) { ui.mapMode = (ui.mapMode + 1) % N_MAP_MODES; return true; }
        if (ui.mapMode == 3) { paramsKey(key, ch, ui); return true; }   // the PARAMS tab types: 'q' is a letter there
        if (key == K_ESC || (key == K_CHAR && ch == 'q')) return false;
        if (key == K_CHAR && ch == 'm') ui.mapMode = (ui.mapMode + 1) % N_MAP_MODES;
        if (key == K_CHAR && (ch == '+' || ch == '=')) ui.zoomBias += 0.5;
        if (key == K_CHAR && (ch == '-' || ch == '_')) ui.zoomBias -= 0.5;
        if (key == K_CHAR && ch == 's' && ui.mapMode == 1) ui.streets = !ui.streets;
        if (key == K_CHAR && ch == 'c') ui.freeView = false;
        if (key == K_CHAR && ch == 'k') ui.mappedOn = !ui.mappedOn;
        if (key == K_CHAR && ch == ',') ui.azimuth -= 15;
        if (key == K_CHAR && ch == '.') ui.azimuth += 15;
        return true;
    }

    void finish() {
        if (!started) return;
        if (ui.job) { ui.job->cancel(); ui.job->wait(); ui.job.reset(); }
        g.stop();
        started = false;
        if (video.isOpen()) {
            const long n = video.frames();
            std::printf("[gcs] video: %s (%ld frames)\n", video.finish().c_str(), n);
        }
        if (!shot.empty() && !last.empty()) {
            if (cv::imwrite(shot, last)) std::printf("[gcs] wrote %s\n", shot.c_str());
            else std::fprintf(stderr, "kestrel gcs: could not write %s\n", shot.c_str());
        }
    }
};

Station::Station() : d_(new Impl) {}
Station::~Station() { stop(); }

bool Station::start(const std::vector<std::string>& args, std::string& why) {
    stop();
    const bool vc = d_ && d_->vclock;
    d_.reset(new Impl);
    d_->vclock = vc;
    for (const std::string& a : args)
        if (a == "--fetch-map" || a == "--detect-map" || a == "--synth-map" || a == "--score-map" ||
            a == "--tune-map" || a == "--headless") {
            why = a + " is a run of its own, not the station";
            return false;
        }
    if (d_->configure(args, why) != 0) return false;
    return d_->begin(why);
}

void Station::stop() { if (d_) d_->finish(); }
void Station::setVehicleClock(bool on) { if (d_) d_->vclock = on; }
bool Station::started() const { return d_ && d_->started; }

const cv::Mat& Station::frame() {
    d_->tick();
    // The window's tab records as the station's own window does (--video).
    if (!d_->videoPath.empty()) {
        using clk = std::chrono::steady_clock;
        static const clk::time_point t0 = clk::now();
        d_->record(std::chrono::duration<double>(clk::now() - t0).count());
    }
    return d_->last;
}

void Station::mouse(int event, int x, int y, int flags) { mouseEvent(d_->ms, event, x, y, flags); }
void Station::setStartSitl(std::function<std::string()> start) { d_->startSitl = std::move(start); }
bool Station::key(int code) { return d_->key(code); }
cv::Size Station::size() { return {W, H}; }
std::string Station::operatorStep() const {
    if (!d_ || d_->op.empty()) return "";
    return d_->opI < d_->op.size() ? d_->op[d_->opI].text : "done";
}
bool Station::operatorDone() const { return d_ && !d_->op.empty() && d_->opDone; }
std::string Station::operatorFailure() const { return d_ ? d_->opFail : ""; }

std::string Station::status() const {
    if (!d_->started) return "not connected";
    double t = 0;
    const Vehicle v = d_->g.snapshot(t);
    return (d_->replay ? "replaying " + d_->o.replay : "on " + d_->o.connect) +
           (v.locked() ? std::string(", autopilot heard") : std::string(", no autopilot heard yet"));
}

#ifdef SIM_HAVE_HIGHGUI
namespace {
void onStationMouse(int ev, int x, int y, int flags, void* u) {
    mouseEvent(static_cast<Station::Impl*>(u)->ms, ev, x, y, flags);
}
}  // namespace
#endif

int run(const std::vector<std::string>& args, const Host& host) {
    for (const std::string& a : args)
        if (a == "--fetch-map") return runFetch(args, host);
    for (const std::string& a : args)
        if (a == "--detect-map") return runDetectMap(args);
    for (const std::string& a : args)
        if (a == "--synth-map") return runSynthMap(args);
    for (const std::string& a : args)
        if (a == "--score-map") return runScoreTune(args, false);
    for (const std::string& a : args)
        if (a == "--tune-map") return runScoreTune(args, true);
    for (const std::string& a : args)
        if (a == "--help" || a == "-h") { std::printf("%s", usageText()); return 0; }
    Station station;
    Station::Impl& st = *station.d_;
    {
        std::string why;
        const int rc = st.configure(args, why);
        if (rc == 2) { std::fprintf(stderr, "kestrel gcs: %s\n%s", why.c_str(), usageText()); return 2; }
        if (rc != 0) { std::fprintf(stderr, "kestrel gcs: %s\n", why.c_str()); return rc; }
    }
#ifndef SIM_HAVE_HIGHGUI
    if (st.headless < 0) {
        std::printf("[gcs] this build has no window: running headless (--headless 0)\n");
        st.headless = 0;
    }
#endif
    {
        std::string why;
        if (!st.begin(why)) { std::fprintf(stderr, "kestrel gcs: %s\n", why.c_str()); return 3; }
    }
    // START SITL FLIGHT in this window: a SITL flight of the town, ArduPilot
    // started by it, taking off at this map folder's middle if there is one --
    // so it is drawn on the map shown here.
    if (host.launch) {
        const std::string tiles = st.tiles, conn = st.o.connect;
        Host h = host;
        station.setStartSitl([h, tiles, conn]() -> std::string {
            std::vector<std::string> a{"sitl", "--ardupilot", "auto", "--world", "town", "--seed", "101",
                                       "--seconds", "600"};
            if (!tiles.empty()) { a.push_back("--home-map"); a.push_back(tiles); }
            std::string line;
            if (!h.launch(a, line)) return "could not start: " + line;
            return conn == "tcp:127.0.0.1:5762" ? "started in its own window; this station connects on 5762"
                                               : "started; SITL's GCS port is tcp:127.0.0.1:5762, this is " + conn;
        });
    }
    GcsLink& g = st.g;
    Ui& ui = st.ui;
    double& now = st.now;

    if (st.headless >= 0) {
        // SAY IT AT ONCE. Into a pipe Windows holds stdout back until exit, so a
        // run that dies says nothing: kestrel_gcs_map_gps once failed in CI with
        // not one line of output to tell where (685d118, one Windows run; clean
        // here under the address and thread checkers, 84 runs).
        std::fflush(stdout);
        std::setvbuf(stdout, nullptr, _IONBF, 0);
        g_stop = false;
        std::signal(SIGINT, onStopSignal);
        std::signal(SIGTERM, onStopSignal);
        const auto t0 = std::chrono::steady_clock::now();
        double lastPrint = -10;
        for (;;) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            Vehicle v;
            if (!st.op.empty()) {
                // A scripted operator works the window itself: every frame is drawn.
                st.tick();
                v = g.snapshot(now);
                st.everLocked = st.everLocked || v.locked();
                st.record(el);
            } else {
                v = g.snapshot(now);
                st.everLocked = st.everLocked || v.locked();
                st.stepScript();
                if (!st.videoPath.empty() && el - st.lastFrameT >= 0.2) { st.draw(); st.record(el); }
            }
            if (el - lastPrint >= 5.0) { std::printf("%s\n", summary(v, g.stats(), now).c_str()); lastPrint = el; }
            if (g_stop) break;
            if (st.headless == 0 && !st.op.empty() && st.opDone) break;
            if (st.headless == 0 && (st.jobs.any() || !st.script.empty()) && (!st.jobs.any() || st.jobs.finished()) &&
                (st.script.empty() || st.runner.finished()))
                break;
            if (st.replay ? g.replayDone() || (st.headless > 0 && now >= st.headless)
                          : (st.headless > 0 && el >= st.headless))
                break;
        }
        const Vehicle v = st.draw();
        std::printf("%s\n", summary(v, g.stats(), now).c_str());
        const kmap::Overlay ov = overlayOf(v, now, ui.driftPct);
        if (ov.haveVehicle)
            std::printf("[gcs] aircraft at %.6f %.6f, %.1f m MSL (%s)\n", ov.lat, ov.lon, ov.altMsl,
                        ov.uncertaintyWhy.c_str());
        else
            std::printf("[gcs] aircraft not placed on a map (no GNSS fix and no EKF origin)\n");
        for (const ModeChange& m : v.modeChanges)
            std::printf("[gcs] mode %s -> %s at %.1f s%s\n", modeName(v.mavType, m.from).c_str(),
                        modeName(v.mavType, m.to).c_str(), m.t, ownChange(m, ui) ? " (this station)" : "");
    } else {
#ifdef SIM_HAVE_HIGHGUI
        const char* WIN = "kestrel gcs";
        cv::namedWindow(WIN, cv::WINDOW_AUTOSIZE);
        cv::setMouseCallback(WIN, onStationMouse, &st);
        const auto tw0 = std::chrono::steady_clock::now();
        for (;;) {
            st.tick();
            st.record(std::chrono::duration<double>(std::chrono::steady_clock::now() - tw0).count());
            cv::imshow(WIN, st.last);
            if (!st.key(cv::waitKeyEx(40))) break;
            if (cv::getWindowProperty(WIN, cv::WND_PROP_VISIBLE) < 1) break;
        }
        cv::destroyWindow(WIN);
#endif
    }
    const bool everLocked = st.everLocked;
    const std::string opFail = st.opFail;
    st.finish();
    if (!opFail.empty()) {
        std::fprintf(stderr, "kestrel gcs: --operator stopped at %s\n", opFail.c_str());
        return 6;
    }
    if (!everLocked) {
        std::fprintf(stderr, "kestrel gcs: no autopilot heard on %s\n", st.replay ? st.o.replay.c_str() : st.o.connect.c_str());
        return 3;
    }
    ParamJobs& jobs = st.jobs;
    if (jobs.any() && !jobs.finished()) {
        std::fprintf(stderr, "kestrel gcs: the parameter jobs did not finish (%s)\n", jobs.status().c_str());
        return 4;
    }
    if (jobs.exitCode() == 4) {
        std::fprintf(stderr, "kestrel gcs: %s\n", jobs.failure().c_str());
        return 4;
    }
    if (!st.script.empty() && !st.runner.ok()) {
        std::fprintf(stderr, "kestrel gcs --do: %s\n",
                     st.runner.finished() ? st.runner.failure().c_str() : "the script did not finish");
        return 4;
    }
    if (jobs.exitCode() == 5) {
        std::fprintf(stderr, "kestrel gcs --check-gnss-denied: %d problem(s) in the vehicle's setup\n",
                     aprules::problems(jobs.report()));
        return 5;
    }
    return 0;
}

}  // namespace kgcs
