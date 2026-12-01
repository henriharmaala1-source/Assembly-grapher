// `kestrel gcs` -- a MAVLink ground station for ArduPilot, M1 of
// onboard/docs/GCS_PLAN.md: the read-only station.
//
//   kestrel gcs [--connect SPEC] [--baud N] [--sysid N] [--tlog FILE]
//               [--replay FILE] [--speed X] [--headless SECONDS] [--shot FILE]
//
// The link, the vehicle state and the .tlog are kestrel_gcs_core.*, with no
// OpenCV; this file draws them. ONE FUNCTION DRAWS THE WHOLE STATION (render),
// from a snapshot, so the live window, --shot and --headless show the same
// thing, and the picture can be made with no display at all -- which is the
// only way it gets looked at over ssh or in CI.
//
// THE RULES THE PICTURE KEEPS:
//   - a value the vehicle stopped sending is greyed with its age, never shown
//     as current;
//   - the map is the local frame (metres from the EKF origin), because this
//     aircraft flies without GNSS and a tile map with no fix is an empty map.
//     It shows the TRACK, not obstacles: nothing on it claims space is free.
#include "kestrel_gcs.hpp"
#include "kestrel_gcs_core.hpp"
#include "kestrel_map.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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

const int W = 1280, H = 760;

// The kestrel window's palette (BGR): greys, one accent, and colour only
// where it means something.
const cv::Scalar BG      {34, 30, 27};
const cv::Scalar HEADER  {44, 39, 35};
const cv::Scalar SURFACE {46, 41, 37};
const cv::Scalar EDGE    {84, 77, 70};
const cv::Scalar INK     {242, 240, 238};
const cv::Scalar DIM     {160, 152, 146};
const cv::Scalar FAINT   {110, 104, 98};
const cv::Scalar LABEL   {196, 170, 132};
const cv::Scalar ACCENT  {214, 146, 60};
const cv::Scalar GOOD    {110, 190, 90};
const cv::Scalar WARN    {60, 170, 235};
const cv::Scalar BAD     {80, 90, 230};
const cv::Scalar SKY     {170, 118, 58};
const cv::Scalar GROUND  {40, 78, 112};
const cv::Scalar YELLOW  {40, 210, 245};

constexpr double kPi = 3.14159265358979323846;

void txt(cv::Mat& im, const std::string& s, int x, int y, double sc, const cv::Scalar& c, int th = 1) {
    cv::putText(im, s, {x, y}, cv::FONT_HERSHEY_SIMPLEX, sc, c, th, cv::LINE_AA);
}
int textW(const std::string& s, double sc, int th = 1) {
    int base = 0;
    return cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, sc, th, &base).width;
}
// Cut to fit `maxW` pixels, marking the cut.
std::string fit(std::string s, int maxW, double sc, int th = 1) {
    if (textW(s, sc, th) <= maxW) return s;
    while (!s.empty() && textW(s + "..", sc, th) > maxW) s.pop_back();
    return s + "..";
}
void txtR(cv::Mat& im, const std::string& s, int xRight, int y, double sc, const cv::Scalar& c, int th = 1) {
    txt(im, s, xRight - textW(s, sc, th), y, sc, c, th);
}
void txtC(cv::Mat& im, const std::string& s, int xc, int y, double sc, const cv::Scalar& c, int th = 1) {
    txt(im, s, xc - textW(s, sc, th) / 2, y, sc, c, th);
}
std::string fmt(const char* f, double a) { char b[64]; std::snprintf(b, sizeof b, f, a); return b; }
std::string fmt2(const char* f, double a, double b2) { char b[96]; std::snprintf(b, sizeof b, f, a, b2); return b; }

void roundRect(cv::Mat& im, const cv::Rect& r, int rad, const cv::Scalar& c) {
    rad = std::min({rad, r.width / 2, r.height / 2});
    cv::rectangle(im, {r.x + rad, r.y, r.width - 2 * rad, r.height}, c, cv::FILLED);
    cv::rectangle(im, {r.x, r.y + rad, r.width, r.height - 2 * rad}, c, cv::FILLED);
    for (const cv::Point& p : {cv::Point(r.x + rad, r.y + rad), cv::Point(r.x + r.width - rad - 1, r.y + rad),
                               cv::Point(r.x + rad, r.y + r.height - rad - 1),
                               cv::Point(r.x + r.width - rad - 1, r.y + r.height - rad - 1)})
        cv::circle(im, p, rad, c, cv::FILLED, cv::LINE_AA);
}
void pill(cv::Mat& im, int x, int y, const std::string& s, const cv::Scalar& bg, const cv::Scalar& fg,
          double sc = 0.5, int th = 1) {
    const int w = textW(s, sc, th) + 22;
    roundRect(im, {x, y, w, 26}, 13, bg);
    txt(im, s, x + 11, y + 18, sc, fg, th);
}
void panel(cv::Mat& im, const cv::Rect& r, const std::string& title) {
    roundRect(im, r, 8, SURFACE);
    txt(im, title, r.x + 12, r.y + 20, 0.42, LABEL, 1);
}

std::string age(double t, double now) {
    if (t < 0) return "never";
    const double a = now - t;
    if (a < 1.0) return "now";
    if (a < 120) return fmt("%.0f s ago", a);
    return fmt("%.0f min ago", a / 60);
}
bool fresh(double t, double now, double maxAge) { return t >= 0 && now - t <= maxAge; }

double wrap360(double d) { d = std::fmod(d, 360.0); return d < 0 ? d + 360.0 : d; }

// ------------------------------------------------------------------- HUD
void drawHud(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now) {
    cv::Mat roi = im(R);
    const int tapeH = 34;
    cv::Mat hz = roi(cv::Rect(0, 0, R.width, R.height - tapeH));
    const float Wd = float(hz.cols), Hd = float(hz.rows);
    const cv::Point2f c(Wd / 2, Hd / 2);
    const bool have = v.attT >= 0;
    const bool stale = !fresh(v.attT, now, 1.0);
    const float roll = have ? v.att.roll : 0.f, pitch = have ? v.att.pitch : 0.f;
    const float k = Hd / 50.f;                       // pixels per degree: +-25 deg visible
    const float pd = pitch * 180.f / float(kPi);
    const cv::Point2f d(std::cos(roll), -std::sin(roll));   // along the horizon
    const cv::Point2f n(std::sin(roll), std::cos(roll));    // toward the ground
    const cv::Point2f hc = c + n * (pd * k);
    hz.setTo(SKY);
    const float L = 3000.f;
    const std::vector<cv::Point> g{hc + d * L, hc + d * L + n * L, hc - d * L + n * L, hc - d * L};
    cv::fillConvexPoly(hz, g, GROUND, cv::LINE_AA);
    cv::line(hz, hc - d * L, hc + d * L, INK, 2, cv::LINE_AA);
    // Pitch ladder.
    const float rr = Hd * 0.42f;
    for (int p = -40; p <= 40; p += 5) {
        if (p == 0) continue;
        const cv::Point2f q = c + n * ((pd - float(p)) * k);
        // Inside the roll scale only: beyond it the labels run into its ticks.
        if (std::hypot(q.x - c.x, q.y - c.y) > rr - 22.f) continue;
        const float half = p % 10 == 0 ? 42.f : 18.f;
        cv::line(hz, q - d * half, q + d * half, INK, 1, cv::LINE_AA);
        if (p % 10 == 0) {
            const cv::Point2f lp = q + d * (half + 16.f);
            txtC(hz, std::to_string(std::abs(p)), int(lp.x), int(lp.y) + 4, 0.38, INK);
        }
    }
    // Roll scale (fixed) and the sky pointer (turns with the world).
    for (int a : {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60}) {
        const float ar = float(a) * float(kPi) / 180.f;
        const cv::Point2f u(std::sin(ar), -std::cos(ar));
        const float len = (a % 30 == 0) ? 12.f : 7.f;
        cv::line(hz, c + u * rr, c + u * (rr + len), INK, 2, cv::LINE_AA);
    }
    {
        const cv::Point2f up(-std::sin(roll), -std::cos(roll)), side(std::cos(roll), -std::sin(roll));
        const cv::Point2f tip = c + up * (rr - 2.f);
        const std::vector<cv::Point> tri{tip, tip - up * 12.f + side * 7.f, tip - up * 12.f - side * 7.f};
        cv::fillConvexPoly(hz, tri, YELLOW, cv::LINE_AA);
    }
    // The aircraft: fixed.
    cv::line(hz, {int(c.x) - 80, int(c.y)}, {int(c.x) - 26, int(c.y)}, YELLOW, 4, cv::LINE_AA);
    cv::line(hz, {int(c.x) - 26, int(c.y)}, {int(c.x) - 26, int(c.y) + 10}, YELLOW, 4, cv::LINE_AA);
    cv::line(hz, {int(c.x) + 26, int(c.y)}, {int(c.x) + 80, int(c.y)}, YELLOW, 4, cv::LINE_AA);
    cv::line(hz, {int(c.x) + 26, int(c.y)}, {int(c.x) + 26, int(c.y) + 10}, YELLOW, 4, cv::LINE_AA);
    cv::rectangle(hz, {int(c.x) - 3, int(c.y) - 3, 6, 6}, YELLOW, cv::FILLED);

    // Speed (left) and height (right).
    const bool vfrOk = fresh(v.vfrT, now, 2.0), gpOk = fresh(v.globalT, now, 2.0), locOk = fresh(v.localT, now, 2.0);
    double gs = 0; bool gsOk = false;
    if (vfrOk) { gs = v.vfr.groundspeed; gsOk = true; }
    else if (gpOk) { gs = std::hypot(v.global.vxCm, v.global.vyCm) / 100.0; gsOk = true; }
    double alt = 0; bool altOk = false; const char* altWhat = "ALT";
    if (gpOk) { alt = v.global.relAltMm / 1000.0; altOk = true; altWhat = "ALT rel"; }
    else if (locOk) { alt = -v.local.z; altOk = true; altWhat = "ALT -z"; }
    double climb = 0; bool climbOk = false;
    if (vfrOk) { climb = v.vfr.climb; climbOk = true; } else if (locOk) { climb = -v.local.vz; climbOk = true; }
    auto box = [&](int x, const char* label, const std::string& val, bool ok) {
        cv::rectangle(hz, {x, int(c.y) - 20, 86, 40}, cv::Scalar(20, 18, 16), cv::FILLED);
        cv::rectangle(hz, {x, int(c.y) - 20, 86, 40}, ok ? INK : FAINT, 1);
        txtC(hz, label, x + 43, int(c.y) - 26, 0.36, INK);
        txtC(hz, ok ? val : std::string("--"), x + 43, int(c.y) + 8, 0.62, ok ? INK : FAINT, 2);
    };
    box(8, "GS m/s", fmt("%.1f", gs), gsOk);
    box(int(Wd) - 94, altWhat, fmt("%.1f", alt), altOk);
    if (climbOk) txtC(hz, fmt("%+.1f m/s", climb), int(Wd) - 51, int(c.y) + 38, 0.4, INK);

    // The heading tape.
    cv::Mat tape = roi(cv::Rect(0, R.height - tapeH, R.width, tapeH));
    tape.setTo(cv::Scalar(24, 21, 19));
    const double hd = have ? wrap360(v.att.yaw * 180.0 / kPi) : 0.0;
    const double ppd = 4.0;
    const double half = R.width / 2.0 / ppd;
    for (int dg = int(std::floor(hd - half)) - 5; dg <= int(std::ceil(hd + half)) + 5; ++dg) {
        if (dg % 5) continue;
        const int x = int(R.width / 2.0 + (dg - hd) * ppd);
        const int w360 = int(wrap360(dg));
        const bool major = w360 % 10 == 0;
        cv::line(tape, {x, 0}, {x, major ? 9 : 5}, DIM, 1);
        if (w360 % 30 == 0) {
            const char* card = w360 == 0 ? "N" : w360 == 90 ? "E" : w360 == 180 ? "S" : w360 == 270 ? "W" : nullptr;
            txtC(tape, card ? card : std::to_string(w360 / 10), x, 26, 0.45, card ? INK : DIM, card ? 2 : 1);
        }
    }
    const int cx = R.width / 2;
    cv::rectangle(tape, {cx - 26, 0, 52, tapeH}, cv::Scalar(20, 18, 16), cv::FILLED);
    cv::rectangle(tape, {cx - 26, 0, 52, tapeH}, YELLOW, 1);
    txtC(tape, have ? fmt("%03.0f", hd) : std::string("---"), cx, 23, 0.55, have ? INK : FAINT, 2);

    if (stale) {
        cv::Mat shade(roi.size(), roi.type(), cv::Scalar(30, 30, 30));
        cv::addWeighted(roi, 0.35, shade, 0.65, 0, roi);
        const std::string s = have ? "ATTITUDE " + age(v.attT, now) : "NO ATTITUDE";
        txtC(roi, s, R.width / 2, R.height / 2, 0.7, WARN, 2);
    }
    cv::rectangle(im, R, EDGE, 1);
}

// ------------------------------------------------------------------- map
double niceStep(double span) {
    const double raw = span / 6.0;
    const double p = std::pow(10.0, std::floor(std::log10(std::max(raw, 1e-6))));
    for (double m : {1.0, 2.0, 5.0, 10.0}) if (raw <= m * p) return m * p;
    return 10 * p;
}

void drawMap(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now) {
    panel(im, R, "LOCAL MAP  (metres from the EKF origin, north up)");
    const cv::Rect area(R.x + 10, R.y + 30, R.width - 20, R.height - 40);
    cv::Mat a = im(area);
    a.setTo(cv::Scalar(26, 23, 21));
    if (v.localT < 0) {
        txtC(a, "no local position yet", a.cols / 2, a.rows / 2 - 8, 0.55, DIM);
        txtC(a, v.originT < 0 ? "the EKF has no origin (GPS fix, or SET_GPS_GLOBAL_ORIGIN)"
                              : "waiting for LOCAL_POSITION_NED", a.cols / 2, a.rows / 2 + 16, 0.4, FAINT);
        return;
    }
    // Extent: the track, the vehicle, the origin, home.
    double minN = 0, maxN = 0, minE = 0, maxE = 0;
    auto grow = [&](double nn, double ee) {
        minN = std::min(minN, nn); maxN = std::max(maxN, nn); minE = std::min(minE, ee); maxE = std::max(maxE, ee);
    };
    for (const TrackPoint& p : v.track) grow(p.n, p.e);
    grow(v.local.x, v.local.y);
    const bool haveHome = v.homeT >= 0;
    if (haveHome) grow(v.home.x, v.home.y);
    const double cn = (minN + maxN) / 2, ce = (minE + maxE) / 2;
    const double span = std::max({maxN - minN, maxE - minE, 20.0}) * 1.25;
    const double s = std::min(a.cols, a.rows) / span;       // px per metre
    auto P = [&](double nn, double ee) {
        return cv::Point2f(float(a.cols / 2.0 + (ee - ce) * s), float(a.rows / 2.0 - (nn - cn) * s));
    };
    // Grid.
    const double step = niceStep(span);
    const double e0 = std::floor((ce - a.cols / 2.0 / s) / step) * step;
    const double n0 = std::floor((cn - a.rows / 2.0 / s) / step) * step;
    for (double ee = e0; ee <= ce + a.cols / 2.0 / s; ee += step) {
        const int x = int(P(0, ee).x);
        cv::line(a, {x, 0}, {x, a.rows}, std::fabs(ee) < 1e-9 ? EDGE : cv::Scalar(40, 36, 33), 1);
    }
    for (double nn = n0; nn <= cn + a.rows / 2.0 / s; nn += step) {
        const int y = int(P(nn, 0).y);
        cv::line(a, {0, y}, {a.cols, y}, std::fabs(nn) < 1e-9 ? EDGE : cv::Scalar(40, 36, 33), 1);
    }
    // Origin and home.
    const cv::Point2f o = P(0, 0);
    cv::drawMarker(a, o, DIM, cv::MARKER_CROSS, 14, 1, cv::LINE_AA);
    txt(a, "origin", int(o.x) + 8, int(o.y) - 6, 0.36, DIM);
    if (haveHome) {
        const cv::Point2f h = P(v.home.x, v.home.y);
        cv::circle(a, h, 9, GOOD, 1, cv::LINE_AA);
        txtC(a, "H", int(h.x), int(h.y) + 5, 0.4, GOOD, 1);
    }
    // Track.
    if (v.track.size() > 1) {
        std::vector<cv::Point> pts;
        pts.reserve(v.track.size());
        for (const TrackPoint& p : v.track) pts.push_back(P(p.n, p.e));
        cv::polylines(a, pts, false, ACCENT, 2, cv::LINE_AA);
    }
    // The vehicle, pointing along its yaw.
    const bool live = fresh(v.localT, now, 2.0);
    const double yaw = v.attT >= 0 ? v.att.yaw : 0.0;
    const cv::Point2f vp = P(v.local.x, v.local.y);
    const cv::Point2f f(float(std::sin(yaw)), float(-std::cos(yaw))), r(float(std::cos(yaw)), float(std::sin(yaw)));
    const std::vector<cv::Point> tri{vp + f * 14.f, vp - f * 9.f + r * 9.f, vp - f * 4.f, vp - f * 9.f - r * 9.f};
    cv::fillPoly(a, std::vector<std::vector<cv::Point>>{tri}, live ? YELLOW : FAINT, cv::LINE_AA);
    // Scale bar and the readout.
    const int bar = int(step * s);
    cv::line(a, {12, a.rows - 14}, {12 + bar, a.rows - 14}, INK, 2);
    txt(a, fmt(step >= 1 ? "%.0f m" : "%.1f m", step), 16 + bar, a.rows - 10, 0.4, INK);
    const std::string pos = fmt2("N %.1f  E %.1f", v.local.x, v.local.y) + fmt("  D %.1f m", v.local.z);
    txtR(a, pos, a.cols - 10, 20, 0.42, live ? INK : FAINT);
    if (!live) txtR(a, "position " + age(v.localT, now), a.cols - 10, 40, 0.42, WARN);
    txtR(a, "track only: not a map of obstacles", a.cols - 10, a.rows - 10, 0.36, FAINT);
}

// ------------------------------------------------------------------ status
struct Line { std::string s; cv::Scalar c; };

std::vector<Line> ekfLines(const Vehicle& v, double now) {
    std::vector<Line> out;
    if (v.ekfT < 0) { out.push_back({"EKF  no EKF_STATUS_REPORT yet", FAINT}); return out; }
    const uint16_t f = v.ekf.flags;
    const bool st = !fresh(v.ekfT, now, 3.0);
    std::string words;
    cv::Scalar c = GOOD;
    auto worst = [&](const cv::Scalar& x) { if (x == BAD || (x == WARN && c != BAD)) c = x; };
    if (f & mav::EKF_UNINITIALIZED) { words += "not initialised; "; worst(BAD); }
    if (!(f & mav::EKF_ATTITUDE)) { words += "no attitude; "; worst(BAD); }
    if (f & mav::EKF_POS_HORIZ_ABS) words += "abs position; ";
    else if (f & mav::EKF_POS_HORIZ_REL) { words += "relative position only; "; worst(WARN); }
    else if (f & (mav::EKF_PRED_POS_HORIZ_REL | mav::EKF_PRED_POS_HORIZ_ABS)) { words += "position predicted, not yet used; "; worst(WARN); }
    else { words += "NO horizontal position; "; worst(BAD); }
    if (!(f & mav::EKF_VELOCITY_HORIZ)) { words += "no velocity; "; worst(BAD); }
    if (!(f & mav::EKF_POS_VERT_ABS)) { words += "no vertical position; "; worst(WARN); }
    if (f & mav::EKF_CONST_POS_MODE) { words += "constant-position mode (no aiding); "; worst(WARN); }
    if (f & mav::EKF_GPS_GLITCH) { words += "GPS glitch; "; worst(BAD); }
    if (words.size() > 2) words.resize(words.size() - 2);
    out.push_back({"EKF  " + words, st ? FAINT : c});
    // Variances as ArduPilot's own ground stations colour them.
    auto vc = [](float x) { return x > 0.8f ? BAD : x > 0.5f ? WARN : INK; };
    const float vv[4] = {v.ekf.velVar, v.ekf.posHorizVar, v.ekf.posVertVar, v.ekf.compassVar};
    const float worstV = *std::max_element(vv, vv + 4);
    char b[128];
    std::snprintf(b, sizeof b, "     variance  vel %.2f  pos %.2f  hgt %.2f  mag %.2f", vv[0], vv[1], vv[2], vv[3]);
    out.push_back({b, st ? FAINT : vc(worstV)});
    if (st) out.push_back({"     (EKF report " + age(v.ekfT, now) + ")", WARN});
    return out;
}

void drawStatus(cv::Mat& im, const cv::Rect& R, const Vehicle& v, const LinkStats& ls, double now) {
    panel(im, R, "STATUS");
    std::vector<Line> L = ekfLines(v, now);
    // GNSS: said as such when there is none -- this aircraft is built to fly without.
    if (v.gpsT < 0) L.push_back({"GNSS  none heard (no receiver, or not streamed)", FAINT});
    else {
        static const char* kFix[] = {"no GPS", "no fix", "2D fix", "3D fix", "DGPS", "RTK float", "RTK fixed", "static", "PPP"};
        const int fx = std::min<int>(v.gps.fixType, 8);
        std::string s = std::string("GNSS  ") + kFix[fx];
        if (v.gps.sats != 0xFF) s += ", " + std::to_string(v.gps.sats) + " sats";
        if (v.gps.eph != 0xFFFF) s += fmt(", hdop %.1f", v.gps.eph / 100.0);
        L.push_back({s, !fresh(v.gpsT, now, 3.0) ? FAINT : fx >= 3 ? INK : WARN});
    }
    // Battery: SYS_STATUS carries the pack, BATTERY_STATUS what was used.
    if (v.sysT < 0) L.push_back({"Battery  no SYS_STATUS yet", FAINT});
    else {
        std::string s = "Battery  ";
        s += (v.sys.voltageMv && v.sys.voltageMv != 0xFFFF) ? fmt("%.2f V", v.sys.voltageMv / 1000.0) : "-- V";
        if (v.sys.current10mA >= 0) s += fmt("  %.1f A", v.sys.current10mA / 100.0);
        if (v.sys.remainingPct >= 0) s += "  " + std::to_string(v.sys.remainingPct) + " %";
        if (v.battT >= 0 && v.batt.consumedMah >= 0) s += "  used " + std::to_string(v.batt.consumedMah) + " mAh";
        const bool low = v.sys.remainingPct >= 0 && v.sys.remainingPct < 20;
        L.push_back({s, !fresh(v.sysT, now, 3.0) ? FAINT : low ? BAD : INK});
    }
    if (v.vibT >= 0) {
        const float m = std::max({v.vib.x, v.vib.y, v.vib.z});
        char b[128];
        std::snprintf(b, sizeof b, "Vibration  x %.1f  y %.1f  z %.1f m/s^2   clipping %u/%u/%u", v.vib.x, v.vib.y,
                      v.vib.z, v.vib.clip[0], v.vib.clip[1], v.vib.clip[2]);
        L.push_back({b, !fresh(v.vibT, now, 3.0) ? FAINT : m > 60 ? BAD : m > 30 ? WARN : INK});
    }
    if (v.extT >= 0) {
        static const char* kLand[] = {"undefined", "on the ground", "in the air", "taking off", "landing"};
        L.push_back({std::string("Landed state  ") + kLand[std::min<int>(v.ext.landedState, 4)],
                     fresh(v.extT, now, 3.0) ? INK : FAINT});
    }
    if (v.rcT >= 0) {
        L.push_back({"RC  " + std::to_string(v.rc.count) + " channels" +
                         (v.rc.rssi != 255 ? ", rssi " + std::to_string(v.rc.rssi) : std::string()),
                     fresh(v.rcT, now, 3.0) ? INK : FAINT});
    }
    {
        char b[160];
        std::snprintf(b, sizeof b, "Link  %.1f kB/s in, %ld frames, %.1f%% lost, %ld CRC, %ld unknown, %ld signed",
                      ls.rxBytesPerS / 1000.0, ls.framesRx, 100.0 * v.lossFraction(), ls.crcErrors,
                      ls.unknownIds, ls.signedFrames);
        L.push_back({b, v.lossFraction() > 0.05 ? WARN : DIM});
    }
    if (v.radioT >= 0) {
        char b[128];
        std::snprintf(b, sizeof b, "Radio  rssi %u / remote %u, noise %u / %u, %u rx errors", v.radio.rssi,
                      v.radio.remRssi, v.radio.noise, v.radio.remNoise, v.radio.rxErrors);
        L.push_back({b, fresh(v.radioT, now, 5.0) ? INK : FAINT});
    }
    int y = R.y + 46;
    for (const Line& l : L) {
        if (y > R.y + R.height - 8) break;
        txt(im, fit(l.s, R.width - 24, 0.42), R.x + 12, y, 0.42, l.c);
        y += 22;
    }
}

// --------------------------------------------------------------- companion
void drawCompanion(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now, uint8_t gcsSysid) {
    panel(im, R, "COMPANION  (kestrel on the Pi)");
    int y = R.y + 46;
    if (v.compHbT >= 0) {
        const bool ok = fresh(v.compHbT, now, 3.0);
        txt(im, "heartbeat " + std::to_string(v.compSys) + "/" + std::to_string(v.compComp) + ", " + age(v.compHbT, now),
            R.x + 12, y, 0.42, ok ? GOOD : BAD);
        y += 22;
        // MEASURED (onboard/docs/gcs_m0_sitl.txt): ArduPilot times its GCS
        // failsafe on heartbeats from the GCS sysid, from ANY component. A
        // companion on that id keeps it from ever firing on a lost radio.
        if (v.compSys == gcsSysid) {
            txt(im, "!! on the GCS sysid " + std::to_string(gcsSysid) + ": ArduPilot's GCS", R.x + 12, y, 0.42, BAD);
            txt(im, "   failsafe cannot fire while it runs (GCS_PLAN 2)", R.x + 12, y + 18, 0.42, BAD);
            y += 44;
        }
    }
    if (v.kLineT >= 0) {
        txt(im, fit(v.kLine, R.width - 24, 0.7, 2), R.x + 12, y + 8, 0.7, INK, 2);
        y += 30;
        txt(im, "K line from " + std::to_string(v.kSys) + "/" + std::to_string(v.kComp) + ", " + age(v.kLineT, now),
            R.x + 12, y, 0.38, DIM);
        y += 24;
    }
    for (const auto& kv : v.named) {
        if (y > R.y + R.height - 10) break;
        const NamedEntry& e = kv.second;
        txt(im, kv.first, R.x + 12, y, 0.42, INK);
        txt(im, fmt(std::fabs(e.value) >= 1000 || e.value == std::floor(e.value) ? "%.0f" : "%.3f", e.value),
            R.x + 150, y, 0.42, fresh(e.t, now, 5.0) ? INK : FAINT);
        txtR(im, age(e.t, now), R.x + R.width - 12, y, 0.38, DIM);
        y += 20;
    }
    if (v.compHbT < 0 && v.kLineT < 0 && v.named.empty()) {
        txt(im, "nothing heard from a companion", R.x + 12, y, 0.45, DIM);
        txt(im, "ArduPilot forwards its STATUSTEXT and NAMED_VALUE", R.x + 12, y + 24, 0.38, FAINT);
        txt(im, "to this port (measured: gcs_m0_sitl.txt).", R.x + 12, y + 42, 0.38, FAINT);
    }
}

// ----------------------------------------------------------------- pre-arm
void drawPreArm(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now) {
    panel(im, R, "PRE-ARM");
    int y = R.y + 46;
    if (v.armed) { txt(im, "armed", R.x + 12, y, 0.5, GOOD, 1); return; }
    // ArduPilot repeats a failing check every 30 s while disarmed: the last
    // minute's distinct lines are the ones that still hold.
    std::vector<std::string> seen;
    for (auto it = v.texts.rbegin(); it != v.texts.rend(); ++it) {
        if (now - it->t > 60) break;
        if (it->text.rfind("PreArm:", 0) != 0) continue;
        if (std::find(seen.begin(), seen.end(), it->text) != seen.end()) continue;
        seen.push_back(it->text);
    }
    if (seen.empty()) {
        const bool long_enough = v.hbCount > 35;
        txt(im, long_enough ? "no pre-arm failure reported in the last minute"
                            : "listening (ArduPilot repeats failures every 30 s)",
            R.x + 12, y, 0.42, long_enough ? GOOD : DIM);
        return;
    }
    for (const std::string& s : seen) {
        if (y > R.y + R.height - 8) break;
        txt(im, fit(s.substr(8), R.width - 24, 0.42), R.x + 12, y, 0.42, BAD);
        y += 22;
    }
}

// ---------------------------------------------------------------- messages
void drawMessages(cv::Mat& im, const cv::Rect& R, const Vehicle& v) {
    panel(im, R, "MESSAGES");
    const int lineH = 20, top = R.y + 40;
    const int rows = (R.height - 48) / lineH;
    const int n = int(v.texts.size());
    for (int i = 0; i < rows && i < n; ++i) {
        const Text& t = v.texts[size_t(n - 1 - i)];
        const int y = top + (rows - 1 - i) * lineH + 12;
        const cv::Scalar c = t.severity <= 3 ? BAD : t.severity == 4 ? WARN : t.severity == 7 ? FAINT : INK;
        const int mm = int(t.t / 60), ss = int(t.t) % 60;
        char ts[16];
        std::snprintf(ts, sizeof ts, "%02d:%02d", mm, ss);
        txt(im, ts, R.x + 12, y, 0.4, FAINT);
        const bool fromVehicle = v.locked() && t.sysid == v.sysid && t.compid == v.compid;
        const std::string src = fromVehicle ? "" : "[" + std::to_string(t.sysid) + "/" + std::to_string(t.compid) + "] ";
        txt(im, fit(src + t.text, R.width - 90, 0.42), R.x + 70, y, 0.42, c);
    }
    if (!n) txt(im, "none yet", R.x + 12, top + 14, 0.42, FAINT);
}

// ---------------------------------------------------------------- top bar
void drawTop(cv::Mat& im, const Vehicle& v, const LinkStats& ls, const GcsLink::Options& o, double now,
             bool replay, bool replayDone) {
    cv::rectangle(im, {0, 0, W, 58}, HEADER, cv::FILLED);
    cv::line(im, {0, 58}, {W, 58}, EDGE, 1);
    int x = 16;
    std::string link;
    cv::Scalar lc;
    if (replay) { link = replayDone ? "REPLAY ENDED" : "REPLAY"; lc = ACCENT; }
    else if (v.linkUp(now)) { link = "LINK UP"; lc = GOOD; }
    else if (v.locked()) { link = "LINK LOST " + age(v.hbT, now); lc = BAD; }
    else { link = "WAITING"; lc = WARN; }
    pill(im, x, 16, link, lc, cv::Scalar(20, 18, 16), 0.5, 2);
    x += textW(link, 0.5, 2) + 34;
    std::string who = replay ? fit(o.replay, 260, 0.42) : o.connect;
    txt(im, who, x, 27, 0.42, DIM);
    std::string veh = v.locked() ? "sysid " + std::to_string(v.sysid) : "no autopilot heard";
    if (v.locked() && v.autopilot == mav::MAV_AUTOPILOT_ARDUPILOTMEGA)
        veh += std::string(isCopterType(v.mavType) ? "  ArduCopter " : "  ArduPilot ") + v.firmware;
    txt(im, veh, x, 47, 0.42, INK);
    // Mode, big, in the middle; armed beside it.
    if (v.locked()) {
        const std::string mode = modeName(v.mavType, v.mode);
        const int mw = textW(mode, 0.95, 2);
        const int mx = W / 2 - mw / 2 - 40;
        txt(im, mode, mx, 40, 0.95, v.linkUp(now) || replay ? INK : FAINT, 2);
        pill(im, mx + mw + 16, 17, v.armed ? "ARMED" : "DISARMED", v.armed ? BAD : SURFACE,
             v.armed ? cv::Scalar(255, 255, 255) : DIM, 0.45, v.armed ? 2 : 1);
        if (v.systemStatus >= 5)
            txt(im, v.systemStatus == 5 ? "CRITICAL" : "EMERGENCY", mx, 54, 0.4, BAD, 1);
    }
    // Right: the link's numbers.
    char b[160];
    std::snprintf(b, sizeof b, "%.1f%% lost   %.1f kB/s   hb %s", 100.0 * v.lossFraction(),
                  ls.rxBytesPerS / 1000.0, v.hbT >= 0 ? age(v.hbT, now).c_str() : "--");
    txtR(im, b, W - 16, 27, 0.42, DIM);
    if (!o.tlog.empty() && !replay) txtR(im, "logging " + o.tlog, W - 16, 47, 0.38, FAINT);
}

// ------------------------------------------------------------ GPS / 3D map
const char* MAP_MODE[] = {"local", "gps", "3d"};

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
            std::snprintf(b, sizeof b, "GNSS: +-%.1f m (the receiver's own estimate)", o.uncertaintyM);
        } else {
            o.uncertaintyM = (v.gps.eph != 0xFFFF ? v.gps.eph / 100.0 : 2.0) * 2.5;
            std::snprintf(b, sizeof b, "GNSS: +-%.1f m (HDOP x 2.5 m, assumed)", o.uncertaintyM);
        }
    } else {
        o.uncertaintyM = 2.0 + driftPct / 100.0 * flown;
        std::snprintf(b, sizeof b, "NO GNSS: +-%.0f m, assumed %.0f%% drift of %.0f m flown", o.uncertaintyM,
                      driftPct, flown);
    }
    o.uncertaintyWhy = b;
    return o;
}

struct MapUi {
    kmap::MapStore store;
    int mode = 0;                    // MAP_MODE
    double zoomBias = 0;             // +/- keys
    double azimuth = 210;            // 3D: where the camera stands, degrees from north
    double driftPct = 3;
};

// The view: on the aircraft if it is placed, else on the fetched area;
// zoomed to fit the track (at least 400 m across), then the operator's bias.
kmap::View viewOf(const kmap::Overlay& o, const MapUi& mu, int w, int h) {
    kmap::View v;
    double la0, lo0, la1, lo1;
    if (o.haveVehicle) {
        v.lat = o.lat; v.lon = o.lon;
        la0 = la1 = o.lat; lo0 = lo1 = o.lon;
        for (const cv::Point3d& p : o.track) {
            la0 = std::min(la0, p.x); la1 = std::max(la1, p.x);
            lo0 = std::min(lo0, p.y); lo1 = std::max(lo1, p.y);
        }
        // Symmetric about the aircraft, so it stays in the middle.
        const double dla = std::max({la1 - v.lat, v.lat - la0, 200.0 / 111320.0}) * 1.2;
        const double dlo = std::max({lo1 - v.lon, v.lon - lo0, 200.0 / (111320.0 * std::cos(v.lat * kPi / 180))}) * 1.2;
        la0 = v.lat - dla; la1 = v.lat + dla; lo0 = v.lon - dlo; lo1 = v.lon + dlo;
    } else if (mu.store.isOpen()) {
        v.lat = mu.store.areaLat(); v.lon = mu.store.areaLon();
        const double r = std::max(0.3, mu.store.radiusKm()) * 1000.0;
        la0 = v.lat - r / 111320.0; la1 = v.lat + r / 111320.0;
        const double dlo = r / (111320.0 * std::cos(v.lat * kPi / 180));
        lo0 = v.lon - dlo; lo1 = v.lon + dlo;
    } else {
        v.zoom = 2;
        return v;
    }
    v.zoom = std::max(2.0, std::min(21.0, kmap::fitZoom(la0, lo0, la1, lo1, w, h) + mu.zoomBias));
    return v;
}

void drawMapPanel(cv::Mat& im, const cv::Rect& R, const Vehicle& v, double now, const MapUi& mu) {
    if (mu.mode == 0) { drawMap(im, R, v, now); return; }
    panel(im, R, mu.mode == 1 ? "GPS MAP   [m] mode  [+ -] zoom"
                              : "3D   [m] mode  [+ -] zoom  [, .] turn");
    const cv::Rect area(R.x + 10, R.y + 30, R.width - 20, R.height - 40);
    cv::Mat a = im(area);
    const kmap::Overlay o = overlayOf(v, now, mu.driftPct);
    const kmap::View view = viewOf(o, mu, a.cols, a.rows);
    std::vector<std::string> legend;
    if (mu.mode == 1) kmap::drawGps(a, mu.store, view, o, legend);
    else {
        kmap::draw3d(a, mu.store, view, o, mu.azimuth, 35.0, 1.5, legend);
        static const char* kDir[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
        const int k = int(std::lround(wrap360(mu.azimuth) / 45.0)) % 8;
        legend.push_back(std::string("camera in the ") + kDir[k] + ", looking " + kDir[(k + 4) % 8] + ", 35 deg down");
    }
    if (!o.haveVehicle && v.locked())
        legend.push_back(v.originT < 0 ? "aircraft not placed: no EKF origin yet" : "aircraft not placed yet");
    // The legend, on a dark band so it reads over any imagery.
    int y = 8;
    for (const std::string& l : legend) {
        const std::string s = fit(l, a.cols - 16, 0.38);
        cv::Mat band = a(cv::Rect(4, y, std::min(a.cols - 8, textW(s, 0.38) + 10), 18));
        band.convertTo(band, -1, 0.35, 0);
        txt(a, s, 9, y + 13, 0.38, INK);
        y += 20;
        if (y > a.rows - 40) break;
    }
}

}  // namespace

// The whole station, from a snapshot.
cv::Mat render(const Vehicle& v, const LinkStats& ls, const GcsLink::Options& o, double now, bool replay,
               bool replayDone, const MapUi& mu) {
    cv::Mat im(H, W, CV_8UC3, BG);
    drawTop(im, v, ls, o, now, replay, replayDone);
    drawHud(im, {16, 72, 420, 330}, v, now);
    drawStatus(im, {16, 414, 420, 330}, v, ls, now);
    if (mu.mode == 0) {
        drawMapPanel(im, {452, 72, 404, 404}, v, now, mu);
        drawMessages(im, {452, 488, 812, 256}, v);
        drawCompanion(im, {872, 72, 392, 236}, v, now, o.sysid);
        drawPreArm(im, {872, 320, 392, 156}, v, now);
    } else {
        // A real map wants room: it takes the top-right block, and the
        // companion and pre-arm panels move under it beside the messages.
        drawMapPanel(im, {452, 72, 812, 404}, v, now, mu);
        drawMessages(im, {452, 488, 404, 256}, v);
        drawCompanion(im, {872, 488, 392, 146}, v, now, o.sysid);
        drawPreArm(im, {872, 646, 392, 98}, v, now);
    }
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
    std::snprintf(b, sizeof b,
                  "[gcs] %6.1f s  link %s  %s%s  %s %s  EKF 0x%04x  att %.1f %.1f %.1f  NED %.1f %.1f %.1f  "
                  "GNSS fix %d  %.2f V  %ld frames  %.1f%% lost  %zu texts",
                  now, v.linkUp(now) ? "UP" : v.locked() ? "LOST" : "none",
                  v.locked() ? ("sysid " + std::to_string(v.sysid)).c_str() : "-",
                  v.firmware.empty() ? "" : (" fw " + v.firmware).c_str(),
                  v.locked() ? modeName(v.mavType, v.mode).c_str() : "-", v.armed ? "ARMED" : "disarmed",
                  unsigned(v.ekf.flags), r, p, y, v.local.x, v.local.y, v.local.z, int(v.gps.fixType),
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

}  // namespace

const char* usageText() {
    return "usage: kestrel gcs [--connect SPEC] [--baud N] [--sysid N] [--tlog FILE]\n"
           "                   [--replay FILE] [--speed X] [--headless SECONDS] [--shot FILE]\n"
           "  A MAVLink ground station for ArduPilot (onboard/docs/GCS_PLAN.md, M1:\n"
           "  read-only): HUD, a local-frame map with the track, EKF/GNSS/battery/\n"
           "  vibration, pre-arm failures, messages, and the companion's K line and\n"
           "  named values. It heartbeats as a GCS and asks for its streams itself.\n"
           "  --connect   tcp:HOST:PORT (default tcp:127.0.0.1:5762, SITL's SERIAL1, so\n"
           "              `kestrel sitl` keeps 5760), udpout:HOST:PORT, udp:PORT, or a\n"
           "              serial port (a SiK radio: /dev/ttyUSB0 --baud 57600)\n"
           "  --sysid     this station's system id (default 255 = ArduPilot's GCS id)\n"
           "  --tlog      log every frame, both ways, as a standard .tlog\n"
           "  --replay    play a .tlog instead of a link, at --speed x real time\n"
           "              (0 = as fast as it reads)\n"
           "  --headless  no window: run SECONDS (0: until Ctrl-C / SIGTERM; a replay:\n"
           "              to its end), print the state every 5 s, exit 3 if no\n"
           "              autopilot was ever heard\n"
           "  --shot      write the station to this PNG at the end (no display needed)\n"
           "  --map       local | gps | 3d: the map panel (window: [m] cycles, [+ -] zoom,\n"
           "              [, .] turn the 3D view)\n"
           "  --tiles DIR a map folder made by --fetch-map; gps/3d draw from it\n"
           "  --drift-pct N  without GNSS, how far the position is assumed to have\n"
           "              drifted, as a percentage of distance flown (default 3)\n"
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
        std::string v1, v2;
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
    return host.python("fetch_map.py", py);
}
}  // namespace

int run(const std::vector<std::string>& args, const Host& host) {
    for (const std::string& a : args)
        if (a == "--fetch-map") return runFetch(args, host);
    GcsLink::Options o;
    double headless = -1;
    std::string shot;
    bool connectGiven = false;
    MapUi mu;
    std::string tiles;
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
        else if (a == "--drift-pct" && numArg(args, i, x) && x >= 0) mu.driftPct = x;
        else if (a == "--map" && i + 1 < args.size()) {
            const std::string m = args[++i];
            for (int k = 0; k < 3; ++k) if (m == MAP_MODE[k]) mapMode = k;
            if (mapMode < 0) { std::fprintf(stderr, "kestrel gcs: --map is local, gps or 3d\n"); return 2; }
        }
        else { std::fprintf(stderr, "kestrel gcs: bad argument '%s'\n%s", a.c_str(), usageText()); return 2; }
    }
    if (!tiles.empty()) {
        std::string why;
        if (!mu.store.open(tiles, why)) { std::fprintf(stderr, "kestrel gcs: %s\n", why.c_str()); return 3; }
        std::printf("[gcs] map %s: %zu layers, %zu change outlines\n", tiles.c_str(), mu.store.layers().size(),
                    mu.store.changes().size());
        for (const kmap::Layer& L : mu.store.layers())
            std::printf("[gcs]   %-10s %-9s %s  %s\n", L.name.c_str(), L.kind.c_str(), L.date.c_str(),
                        L.source.c_str());
        for (const std::string& n : mu.store.notes()) std::printf("[gcs]   note: %s\n", n.c_str());
    }
    // A map folder given and no mode asked for: show it.
    mu.mode = mapMode >= 0 ? mapMode : (tiles.empty() ? 0 : 1);
    if (!o.replay.empty() && (connectGiven || !o.tlog.empty())) {
        std::fprintf(stderr, "kestrel gcs: --replay reads a log instead of a link; it takes no "
                             "--connect and writes no --tlog\n");
        return 2;
    }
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
    std::printf("[gcs] %s %s as sysid %u/%u%s\n", replay ? "replaying" : "listening on",
                replay ? o.replay.c_str() : o.connect.c_str(), unsigned(o.sysid), unsigned(o.compid),
                o.tlog.empty() ? "" : (", logging " + o.tlog).c_str());

    bool everLocked = false;
    cv::Mat last;
    auto frame = [&](double& now) {
        const Vehicle v = g.snapshot(now);
        everLocked = everLocked || v.locked();
        last = render(v, g.stats(), o, now, replay, g.replayDone(), mu);
        return v;
    };

    if (headless >= 0) {
        g_stop = false;
        std::signal(SIGINT, onStopSignal);
        std::signal(SIGTERM, onStopSignal);
        const auto t0 = std::chrono::steady_clock::now();
        double lastPrint = -10, now = 0;
        for (;;) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            const Vehicle v = g.snapshot(now);
            everLocked = everLocked || v.locked();
            if (el - lastPrint >= 5.0) { std::printf("%s\n", summary(v, g.stats(), now).c_str()); lastPrint = el; }
            if (g_stop) break;
            if (replay ? g.replayDone() || (headless > 0 && now >= headless) : (headless > 0 && el >= headless))
                break;
        }
        const Vehicle v = frame(now);
        std::printf("%s\n", summary(v, g.stats(), now).c_str());
        {
            const kmap::Overlay ov = overlayOf(v, now, mu.driftPct);
            if (ov.haveVehicle)
                std::printf("[gcs] aircraft at %.6f %.6f, %.1f m MSL (%s)\n", ov.lat, ov.lon, ov.altMsl,
                            ov.uncertaintyWhy.c_str());
            else
                std::printf("[gcs] aircraft not placed on a map (no GNSS fix and no EKF origin)\n");
        }
        for (const ModeChange& m : v.modeChanges)
            std::printf("[gcs] mode %s -> %s at %.1f s\n", modeName(v.mavType, m.from).c_str(),
                        modeName(v.mavType, m.to).c_str(), m.t);
    } else {
#ifdef SIM_HAVE_HIGHGUI
        const char* WIN = "kestrel gcs";
        cv::namedWindow(WIN, cv::WINDOW_AUTOSIZE);
        double now = 0;
        for (;;) {
            frame(now);
            cv::imshow(WIN, last);
            const int k = cv::waitKey(50);
            if (k == 'q' || k == 27) break;
            if (k == 'm') mu.mode = (mu.mode + 1) % 3;
            if (k == '+' || k == '=') mu.zoomBias += 0.5;
            if (k == '-' || k == '_') mu.zoomBias -= 0.5;
            if (k == ',') mu.azimuth -= 15;
            if (k == '.') mu.azimuth += 15;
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
    return 0;
}

}  // namespace kgcs
