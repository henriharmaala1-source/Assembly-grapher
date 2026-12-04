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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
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
    H_LAND, H_FORCE, H_TAB_LOCAL, H_TAB_GPS, H_TAB_3D, H_ZOOM_IN, H_ZOOM_OUT, H_TURN_L, H_TURN_R
};
struct Hot { cv::Rect r; int id; };

struct Ui {
    kmap::MapStore store;
    int mapMode = 0;                 // 0 local, 1 gps, 2 3d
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
};

const char* MAP_MODE[] = {"local", "gps", "3d"};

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

    const bool vfrOk = fresh(v.vfrT, now, 2.0), gpOk = fresh(v.globalT, now, 2.0), locOk = fresh(v.localT, now, 2.0);
    double gs = 0;
    bool haveGs = false;
    if (v.vfrT >= 0) { gs = v.vfr.groundspeed; haveGs = true; }
    else if (v.globalT >= 0) { gs = std::hypot(v.global.vxCm, v.global.vyCm) / 100.0; haveGs = true; }
    cv::Mat spd = roi(cv::Rect(0, 0, spdW, ah));
    drawTape(spd, gs, haveGs, !(vfrOk || gpOk), 22.0, 2, false, "GS", "m/s", "SPD",
             std::numeric_limits<double>::quiet_NaN(), 1);

    double alt = 0;
    const bool haveAlt = relAltitude(v, alt);
    cv::Mat al = roi(cv::Rect(spdW + aw, 0, altW, ah));
    drawTape(al, alt, haveAlt, !(gpOk || locOk), 10.0, 5, true, "ALT", "m rel", "ALT", target, 1);

    // Vertical speed: a bar from the centre, +-5 m/s full scale.
    cv::Mat vs = roi(cv::Rect(spdW + aw + altW, 0, vsiW, ah));
    vs.setTo(cv::Scalar(24, 21, 19));
    double climb = 0;
    bool haveClimb = false;
    if (v.vfrT >= 0) { climb = v.vfr.climb; haveClimb = true; }
    else if (v.localT >= 0) { climb = -v.local.vz; haveClimb = true; }
    {
        const int cy = ah / 2, span = ah / 2 - 34;
        for (double m : {-5.0, -2.0, -1.0, 0.0, 1.0, 2.0, 5.0}) {
            const int y = int(cy - m / 5.0 * span);
            cv::line(vs, {0, y}, {m == 0 ? 10 : 5, y}, DIM, 1);
        }
        if (haveClimb && (vfrOk || locOk)) {
            const int y = int(cy - std::max(-5.0, std::min(5.0, climb)) / 5.0 * span);
            cv::rectangle(vs, cv::Rect(cv::Point(7, std::min(cy, y)), cv::Point(vsiW - 5, std::max(cy, y) + 1)), INK,
                          cv::FILLED);
        }
        cv::rectangle(vs, {0, 0, vsiW, 22}, BAR, cv::FILLED);
        T(vs, "VS", vsiW / 2, 15, 11, DIM, SANS_BOLD, kui::CENTER);
        cv::rectangle(vs, {0, ah - 20, vsiW, 20}, BAR, cv::FILLED);
        if (haveClimb && (vfrOk || locOk))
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
void drawTop(cv::Mat& im, const Vehicle& v, const LinkStats& ls, double now, const Ui& ui) {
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

    // Mode, armed, and who set the mode: the flight-mode annunciator.
    if (v.locked()) {
        const std::string mode = modeName(v.mavType, v.mode);
        const bool live = v.linkUp(now) || ui.replay;
        int mx = 470;
        const int mw = TW(mode, 22, MONO_BOLD) + 20;
        cv::rectangle(im, {mx, 6, mw, 32}, live ? GREEN : FAINT, 1);
        T(im, mode, mx + 10, 31, 22, live ? GREEN : FAINT, MONO_BOLD);
        mx += mw + 10;
        mx += annun(im, mx, 10, 24, v.armed ? "ARMED" : "DISARMED", v.armed ? RED : DIM, v.armed) + 12;
        std::string who;
        cv::Scalar wc = DIM;
        if (!v.modeChanges.empty()) {
            const ModeChange& m = v.modeChanges.back();
            if (ownChange(m, ui)) { who = "set by this station, " + age(m.t, now) + " ago"; wc = MAGENTA; }
            else who = (ui.commands ? "set elsewhere (RC, failsafe), " : "changed ") + age(m.t, now) + " ago";
        }
        static const char* kLand[] = {"", "ON GROUND", "IN AIR", "TAKING OFF", "LANDING"};
        if (v.extT >= 0 && v.ext.landedState >= 1 && v.ext.landedState <= 4)
            T(im, kLand[v.ext.landedState], mx, 21, 12, INK, SANS_BOLD);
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
    if (!v.locked()) { a.push_back({1, "NO AUTOPILOT", "nothing heard on " + ui.source}); return a; }
    if (!ui.replay && !v.linkUp(now)) a.push_back({0, "LINK LOST", "no heartbeat for " + age(v.hbT, now)});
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
    for (const CmdDef& c : CMDS) {
        if (c.id == H_FORCE) x = R.x + R.width - 12 - c.w;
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
    // Why the bar is dead, or what a click does next.
    const int nx = R.x + R.width - 12 - 136 - 12;
    std::string note;
    cv::Scalar nc = DIM;
    if (ui.replay) note = "replay: nothing is sent";
    else if (!ui.commands) note = "read-only: start with --allow-commands";
    else if (!v.locked() || !v.linkUp(now)) note = "no link";
    else if (ui.confirmId != H_NONE && now < ui.confirmUntil) { note = "click again to confirm"; nc = AMBER; }
    if (!note.empty()) T(im, note, nx, R.y + 31, 12, nc, SANS, kui::RIGHT);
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
        const double dla = std::max({la1 - v.lat, v.lat - la0, 200.0 / 111320.0}) * 1.2;
        const double dlo = std::max({lo1 - v.lon, v.lon - lo0, 200.0 / (111320.0 * std::cos(v.lat * kPi / 180))}) * 1.2;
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

void drawMapPanel(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now, Ui& ui) {
    panel(im, R, "MAP");
    // Tabs and controls on the title row.
    const char* tabs[] = {"LOCAL", "GPS", "3D"};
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
    small("+", H_ZOOM_IN, false, 20);
    small("-", H_ZOOM_OUT, false, 20);
    x -= 10;
    for (int k = 2; k >= 0; --k) small(tabs[k], H_TAB_LOCAL + k, ui.mapMode == k, k == 0 ? 52 : 40);

    const cv::Rect area(R.x + 1, R.y + 26, R.width - 2, R.height - 27);
    cv::Mat a = im(area);
    std::vector<std::string> legend;
    if (ui.mapMode == 0) {
        drawLocal(a, v, now, ui.zoomBias, legend);
    } else {
        const kmap::Overlay o = overlayOf(v, now, ui.driftPct);
        const kmap::View view = viewOf(o, ui, a.cols, a.rows);
        if (ui.mapMode == 1) kmap::drawGps(a, ui.store, view, o, legend);
        else {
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
    ui.confirmId = H_NONE;
    switch (id) {
    case H_TALT_P: ui.takeoffAlt = std::min(50.f, ui.takeoffAlt + 1.f); break;
    case H_TALT_M: ui.takeoffAlt = std::max(1.f, ui.takeoffAlt - 1.f); break;
    case H_TAB_LOCAL: case H_TAB_GPS: case H_TAB_3D: ui.mapMode = id - H_TAB_LOCAL; break;
    case H_ZOOM_IN: ui.zoomBias += 0.5; break;
    case H_ZOOM_OUT: ui.zoomBias -= 0.5; break;
    case H_TURN_L: ui.azimuth -= 15; break;
    case H_TURN_R: ui.azimuth += 15; break;
    default: break;
    }
}

#ifdef SIM_HAVE_HIGHGUI
struct MouseState { cv::Point pos{-1, -1}; std::vector<cv::Point> clicks; };
void onMouse(int ev, int x, int y, int, void* u) {
    auto* m = static_cast<MouseState*>(u);
    m->pos = {x, y};
    if (ev == cv::EVENT_LBUTTONDOWN) m->clicks.push_back({x, y});
}
#endif

}  // namespace

const char* usageText() {
    return "usage: kestrel gcs [--connect SPEC] [--baud N] [--sysid N] [--tlog FILE]\n"
           "                   [--replay FILE] [--speed X] [--headless SECONDS] [--shot FILE]\n"
           "                   [--map local|gps|3d] [--tiles DIR] [--drift-pct N]\n"
           "                   [--allow-commands] [--do \"STEPS\"]\n"
           "  A MAVLink ground station for ArduPilot (onboard/docs/GCS_PLAN.md): a primary\n"
           "  flight display, a local / GPS / 3D map, ranked alerts, systems, messages,\n"
           "  the companion's K line, and commands with their results in words.\n"
           "  --connect   tcp:HOST:PORT (default tcp:127.0.0.1:5762, SITL's SERIAL1, so\n"
           "              `kestrel sitl` keeps 5760), udpout:HOST:PORT, udp:PORT, or a\n"
           "              serial port (a SiK radio: /dev/ttyUSB0 --baud 57600)\n"
           "  --sysid     this station's system id (default 255 = ArduPilot's GCS id)\n"
           "  --tlog      log every frame, both ways, as a standard .tlog\n"
           "  --replay    play a .tlog instead of a link, at --speed x real time\n"
           "              (0 = as fast as it reads)\n"
           "  --headless  no window: run SECONDS (0: until Ctrl-C / SIGTERM, or until a\n"
           "              --do script ends; a replay: to its end), print the state every\n"
           "              5 s; exit 3 if no autopilot was ever heard\n"
           "  --shot      write the station to this PNG at the end (no display needed)\n"
           "  --map       local | gps | 3d: the map panel (window: tabs, + -, < > turn 3D)\n"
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
           "                landed|airborne|mode=NAME [S]; sleep S; origin LAT LON ALT\n"
           "              e.g. \"wait-link; wait-ready; mode GUIDED; arm; takeoff 5;\n"
           "                    wait alt>4; mode LAND; wait disarmed\"\n"
           "\n"
           "kestrel gcs --fetch-map DIR (--at LAT LON | --at-tlog FILE) [--radius KM]\n"
           "            [--hires esri|none|URL] [--hires-zoom Z] [--changes auto|off|sentinel:DAYS]\n"
           "            [--ortho FILE.tif] [--dsm FILE.tif]\n"
           "  Fetch a map folder for an area, before the flight (python/fetch_map.py):\n"
           "  the newest clear Sentinel-2 pass (10 m, free), sharp but older imagery\n"
           "  (Esri, or any {z}/{x}/{y} URL), elevation for the 3D view (AWS Terrain\n"
           "  Tiles), your own OpenDroneMap orthophoto / surface model, and outlines of\n"
           "  POSSIBLE CHANGE where the fresh pass and the older picture disagree.\n";
}

namespace {
// --fetch-map: the area and the options, handed to fetch_map.py.
int runFetch(const std::vector<std::string>& args, const Host& host) {
    std::string out, atTlog;
    std::vector<std::string> py;
    bool haveAt = false;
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

int run(const std::vector<std::string>& args, const Host& host) {
    for (const std::string& a : args)
        if (a == "--fetch-map") return runFetch(args, host);
    GcsLink::Options o;
    double headless = -1;
    std::string shot, tiles, script;
    bool connectGiven = false;
    Ui ui;
    int mapMode = -1;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        double x = 0;
        if (a == "--help" || a == "-h") { std::printf("%s", usageText()); return 0; }
        else if (a == "--connect" && i + 1 < args.size()) { o.connect = args[++i]; connectGiven = true; }
        else if (a == "--baud" && numArg(args, i, x)) o.baud = int(x);
        else if (a == "--sysid" && numArg(args, i, x) && x >= 1 && x <= 255) o.sysid = uint8_t(x);
        else if (a == "--tlog" && i + 1 < args.size()) o.tlog = args[++i];
        else if (a == "--replay" && i + 1 < args.size()) o.replay = args[++i];
        else if (a == "--speed" && numArg(args, i, x) && x >= 0) o.speed = x;
        else if (a == "--headless" && numArg(args, i, x) && x >= 0) headless = x;
        else if (a == "--shot" && i + 1 < args.size()) shot = args[++i];
        else if (a == "--tiles" && i + 1 < args.size()) tiles = args[++i];
        else if (a == "--drift-pct" && numArg(args, i, x) && x >= 0) ui.driftPct = x;
        else if (a == "--allow-commands") o.allowCommands = true;
        else if (a == "--do" && i + 1 < args.size()) script = args[++i];
        else if (a == "--map" && i + 1 < args.size()) {
            const std::string m = args[++i];
            for (int k = 0; k < 3; ++k) if (m == MAP_MODE[k]) mapMode = k;
            if (mapMode < 0) { std::fprintf(stderr, "kestrel gcs: --map is local, gps or 3d\n"); return 2; }
        }
        else { std::fprintf(stderr, "kestrel gcs: bad argument '%s'\n%s", a.c_str(), usageText()); return 2; }
    }
    if (!o.replay.empty() && (connectGiven || !o.tlog.empty() || !script.empty() || o.allowCommands)) {
        std::fprintf(stderr, "kestrel gcs: --replay reads a log instead of a link; it takes no --connect, "
                             "writes no --tlog, and sends no commands\n");
        return 2;
    }
    DoRunner runner;
    if (!script.empty()) {
        std::string err;
        if (!runner.parse(script, err)) { std::fprintf(stderr, "kestrel gcs --do: %s\n", err.c_str()); return 2; }
        o.allowCommands = true;               // the script is the explicit decision
    }
    if (!tiles.empty()) {
        std::string why;
        if (!ui.store.open(tiles, why)) { std::fprintf(stderr, "kestrel gcs: %s\n", why.c_str()); return 3; }
        std::printf("[gcs] map %s: %zu layers, %zu change outlines\n", tiles.c_str(), ui.store.layers().size(),
                    ui.store.changes().size());
        for (const kmap::Layer& L : ui.store.layers())
            std::printf("[gcs]   %-10s %-9s %s  %s\n", L.name.c_str(), L.kind.c_str(), L.date.c_str(),
                        L.source.c_str());
        for (const std::string& n : ui.store.notes()) std::printf("[gcs]   note: %s\n", n.c_str());
    }
    ui.mapMode = mapMode >= 0 ? mapMode : (tiles.empty() ? 0 : 1);
    const bool replay = !o.replay.empty();
#ifndef SIM_HAVE_HIGHGUI
    if (headless < 0) {
        std::printf("[gcs] this build has no window: running headless (--headless 0)\n");
        headless = 0;
    }
#endif

    GcsLink g;
    std::string why;
    if (!g.start(o, why)) { std::fprintf(stderr, "kestrel gcs: %s\n", why.c_str()); return 3; }
    std::printf("[gcs] %s %s as sysid %u/%u%s%s\n", replay ? "replaying" : "listening on",
                replay ? o.replay.c_str() : o.connect.c_str(), unsigned(o.sysid), unsigned(o.compid),
                o.tlog.empty() ? "" : (", logging " + o.tlog).c_str(),
                g.commandsAllowed() ? ", COMMANDS ON" : ", read-only");
    ui.commands = g.commandsAllowed();
    ui.replay = replay;
    ui.ourSysid = o.sysid;
    ui.source = replay ? o.replay : o.connect;

    bool everLocked = false;
    cv::Mat last;
    auto refresh = [&](double now) {
        ui.results = g.commandResults();
        ui.haveOwn = g.lastOwnMode(ui.ownMode, ui.ownT);
        ui.replayDone = g.replayDone();
        if (!script.empty()) {
            if (!runner.finished())
                ui.script = "SCRIPT " + std::to_string(runner.stepIndex() + 1) + "/" +
                            std::to_string(runner.stepCount()) + "  " + runner.stepText(runner.stepIndex());
            else ui.script = runner.ok() ? "SCRIPT DONE" : "SCRIPT FAILED: " + runner.failure();
        }
        (void)now;
    };
    auto frame = [&](double& now) {
        const Vehicle v = g.snapshot(now);
        everLocked = everLocked || v.locked();
        refresh(now);
        last = render(v, g.stats(), now, ui);
        return v;
    };
    auto stepScript = [&](double now) {
        if (script.empty() || runner.finished()) return;
        runner.tick(g, now);
        for (const std::string& l : runner.drainLog()) std::printf("%s\n", l.c_str());
        std::fflush(stdout);
    };

    if (headless >= 0) {
        g_stop = false;
        std::signal(SIGINT, onStopSignal);
        std::signal(SIGTERM, onStopSignal);
        const auto t0 = std::chrono::steady_clock::now();
        double lastPrint = -10, now = 0;
        for (;;) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            const Vehicle v = g.snapshot(now);
            everLocked = everLocked || v.locked();
            stepScript(now);
            if (el - lastPrint >= 5.0) { std::printf("%s\n", summary(v, g.stats(), now).c_str()); lastPrint = el; }
            if (g_stop) break;
            if (!script.empty() && runner.finished() && headless == 0) break;
            if (replay ? g.replayDone() || (headless > 0 && now >= headless) : (headless > 0 && el >= headless))
                break;
        }
        const Vehicle v = frame(now);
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
        MouseState ms;
        cv::setMouseCallback(WIN, onMouse, &ms);
        double now = 0;
        for (;;) {
            ui.mouse = ms.pos;
            frame(now);
            stepScript(now);
            for (const cv::Point& p : ms.clicks)
                for (const Hot& h : ui.hots)
                    if (h.r.contains(p)) { click(h.id, ui, g, now); break; }
            ms.clicks.clear();
            cv::imshow(WIN, last);
            const int k = cv::waitKey(40);
            // Keys only for the view: no command is ever one keypress away.
            if (k == 'q' || k == 27) break;
            if (k == 'm') ui.mapMode = (ui.mapMode + 1) % 3;
            if (k == '+' || k == '=') ui.zoomBias += 0.5;
            if (k == '-' || k == '_') ui.zoomBias -= 0.5;
            if (k == ',') ui.azimuth -= 15;
            if (k == '.') ui.azimuth += 15;
            if (cv::getWindowProperty(WIN, cv::WND_PROP_VISIBLE) < 1) break;
        }
        cv::destroyWindow(WIN);
#endif
    }
    g.stop();
    if (!shot.empty() && !last.empty()) {
        if (cv::imwrite(shot, last)) std::printf("[gcs] wrote %s\n", shot.c_str());
        else std::fprintf(stderr, "kestrel gcs: could not write %s\n", shot.c_str());
    }
    if (!everLocked) {
        std::fprintf(stderr, "kestrel gcs: no autopilot heard on %s\n", replay ? o.replay.c_str() : o.connect.c_str());
        return 3;
    }
    if (!script.empty() && !runner.ok()) {
        std::fprintf(stderr, "kestrel gcs --do: %s\n",
                     runner.finished() ? runner.failure().c_str() : "the script did not finish");
        return 4;
    }
    return 0;
}

}  // namespace kgcs
