#include "config.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <locale>
#include <sstream>

namespace {
std::string trim(const std::string& s) {
    const char* ws = " \t\r\n";
    const auto a = s.find_first_not_of(ws);
    if (a == std::string::npos) return "";
    const auto b = s.find_last_not_of(ws);
    return s.substr(a, b - a + 1);
}
}  // namespace

bool Config::load(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        std::fprintf(stderr, "[config] %s not found — using defaults\n", path.c_str());
        return false;
    }
    std::string line;
    int lineNo = 0;
    while (std::getline(in, line)) {
        ++lineNo;
        // Strip inline comments (# or ;) and surrounding whitespace.
        const auto hash = line.find_first_of("#;");
        if (hash != std::string::npos) line = line.substr(0, hash);
        line = trim(line);
        if (line.empty()) continue;
        const auto eq = line.find('=');
        if (eq == std::string::npos) {
            std::fprintf(stderr, "[config] %s:%d skipped (no '='): %s\n",
                         path.c_str(), lineNo, line.c_str());
            continue;
        }
        const std::string key = trim(line.substr(0, eq));
        const std::string val = trim(line.substr(eq + 1));
        if (!key.empty()) raw_[key] = val;
    }
    std::printf("[config] loaded %zu keys from %s\n", raw_.size(), path.c_str());
    return true;
}

void Config::record_(const std::string& key, const std::string& val) {
    queried_.insert(key);
    resolved_.emplace_back(key, val);
}

void Config::bad_(const std::string& key, const std::string& val, const std::string& want) {
    ++errors_;
    std::fprintf(stderr, "[config] ERROR: %s = '%s': %s\n", key.c_str(), val.c_str(), want.c_str());
}

namespace {
// The whole value is one finite number, in a fixed notation ('.' decimal).
bool number(const std::string& s, double& v) {
    std::istringstream is(s);
    is.imbue(std::locale::classic());
    is >> v;
    return !is.fail() && is.eof() && std::isfinite(v);
}
std::string rangeText(double lo, double hi) {
    std::ostringstream o;
    o << "expected a number";
    if (std::isfinite(lo) && std::isfinite(hi)) o << " from " << lo << " to " << hi;
    else if (std::isfinite(lo)) o << " of at least " << lo;
    else if (std::isfinite(hi)) o << " of at most " << hi;
    return o.str();
}
}  // namespace

double Config::d(const std::string& key, double def, double lo, double hi) {
    auto it = raw_.find(key);
    double v = def;
    if (it != raw_.end()) {
        double x;
        if (number(it->second, x) && x >= lo && x <= hi) v = x;
        else bad_(key, it->second, rangeText(lo, hi));
    }
    std::ostringstream os; os.precision(10); os << v;
    record_(key, os.str());
    return v;
}

float Config::f(const std::string& key, float def, float lo, float hi) {
    auto it = raw_.find(key);
    float v = def;
    if (it != raw_.end()) {
        double x;
        if (number(it->second, x) && x >= lo && x <= hi) v = float(x);
        else bad_(key, it->second, rangeText(lo, hi));
    }
    std::ostringstream os; os << v;
    record_(key, os.str());
    return v;
}

int Config::i(const std::string& key, int def, int lo, int hi) {
    auto it = raw_.find(key);
    int v = def;
    if (it != raw_.end()) {
        double x;
        if (number(it->second, x) && x == std::floor(x) && x >= lo && x <= hi) v = int(x);
        else {
            std::string want = "expected a whole number";
            if (lo != std::numeric_limits<int>::min()) want += " from " + std::to_string(lo);
            if (hi != std::numeric_limits<int>::max()) want += " to " + std::to_string(hi);
            bad_(key, it->second, want);
        }
    }
    record_(key, std::to_string(v));
    return v;
}

bool Config::b(const std::string& key, bool def) {
    auto it = raw_.find(key);
    bool v = def;
    if (it != raw_.end()) {
        std::string s = it->second;
        for (char& c : s) c = char(std::tolower(static_cast<unsigned char>(c)));
        if (s == "1" || s == "true" || s == "yes" || s == "on") v = true;
        else if (s == "0" || s == "false" || s == "no" || s == "off") v = false;
        else bad_(key, it->second, "expected true or false");
    }
    record_(key, v ? "true" : "false");
    return v;
}

std::string Config::s(const std::string& key, const std::string& def) {
    auto it = raw_.find(key);
    const std::string v = (it != raw_.end()) ? it->second : def;
    record_(key, v);
    return v;
}

void Config::warnUnused() const {
    for (const auto& kv : raw_)
        if (!queried_.count(kv.first))
            std::fprintf(stderr, "[config] WARNING: unknown key '%s' (typo?)\n",
                         kv.first.c_str());
}

void Config::dump() const {
    std::printf("# effective configuration (defaults + overrides)\n");
    for (const auto& kv : resolved_)
        std::printf("%-28s = %s\n", kv.first.c_str(), kv.second.c_str());
}

Tunables load_tunables(Config& c) {
    Tunables t;

    // --- controller gains ---
    t.gains.kpYawNav    = c.f("controller.kp_yaw_nav",    t.gains.kpYawNav);
    t.gains.kpYawRoad   = c.f("controller.kp_yaw_road",   t.gains.kpYawRoad);
    t.gains.kHeadRoad   = c.f("controller.k_head_road",   t.gains.kHeadRoad);
    t.gains.cruise      = c.f("controller.cruise",        t.gains.cruise, 0.0f, 1.0f);
    t.gains.scanYaw     = c.f("controller.scan_yaw",      t.gains.scanYaw, -1.0f, 1.0f);
    t.gains.maxAuthority = c.f("controller.max_authority", t.gains.maxAuthority, 0.0f, 1.0f);

    // --- mission (move-stop-sense) ---
    t.mission.settleSec        = c.f("mission.settle_sec",         t.mission.settleSec, 0.0f, 60.0f);
    t.mission.settleSpeedMs    = c.f("mission.settle_speed_ms",    t.mission.settleSpeedMs, 0.01f, 10.0f);
    t.mission.stepM            = c.f("mission.step_m",             t.mission.stepM, 0.1f, 100.0f);
    t.mission.moveTimeoutSec   = c.f("mission.move_timeout_sec",   t.mission.moveTimeoutSec, 0.1f, 600.0f);
    t.mission.cruise           = c.f("mission.cruise",             t.mission.cruise, 0.0f, 1.0f);
    t.mission.kpYaw            = c.f("mission.kp_yaw",             t.mission.kpYaw, 0.0f, 20.0f);
    t.mission.maxYawStick      = c.f("mission.max_yaw_stick",      t.mission.maxYawStick, 0.01f, 1.0f);
    t.mission.hFovDeg          = c.f("mission.hfov_deg",           t.mission.hFovDeg, 1.0f, 180.0f);
    t.mission.corridorStaleSec = c.f("mission.corridor_stale_sec", t.mission.corridorStaleSec, 0.05f, 10.0f);
    t.mission.maxEphM          = c.f("mission.max_eph_m",          t.mission.maxEphM, 0.01f, 100.0f);
    t.mission.minOpenToMove    = c.f("mission.min_open_to_move",   t.mission.minOpenToMove, 0.0f, 1.0f);
    t.mission.minOpenToKeep    = c.f("mission.min_open_to_keep",   t.mission.minOpenToKeep, 0.0f, 1.0f);
    t.mission.scanYawRate      = c.f("mission.scan_yaw_rate",      t.mission.scanYawRate, 0.0f, 1.0f);
    t.mission.scanTimeoutSec   = c.f("mission.scan_timeout_sec",   t.mission.scanTimeoutSec, 0.1f, 600.0f);

    // P5b occupancy grid + planner
    t.mission.useMap           = c.b("nav.use_map",        t.mission.useMap);
    t.mission.planBerthM       = c.f("nav.plan_berth_m",   t.mission.planBerthM, 0.0f, 20.0f);
    t.mission.useVoxel         = c.b("nav.use_voxel",        t.mission.useVoxel);
    t.mission.voxStaleSec      = c.f("nav.vox_stale_sec",    t.mission.voxStaleSec, 0.05f, 10.0f);
    t.mission.voxMinFrames     = c.i("nav.vox_min_frames",   t.mission.voxMinFrames, 1, 1000);
    t.mission.voxStopMarginM   = c.f("nav.vox_stop_margin_m", t.mission.voxStopMarginM, 0.0f, 20.0f);
    t.mission.voxSlowM = c.f("nav.vox_slow_m", t.mission.voxSlowM, 0.0f, 5.0f);
    t.mission.voxMinLegM       = c.f("nav.vox_min_leg_m",    t.mission.voxMinLegM, 0.0f, 20.0f);
    t.mission.voxAlignDeg      = c.f("nav.vox_align_deg",    t.mission.voxAlignDeg, 0.5f, 90.0f);
    t.mission.voxSubpixelPx    = c.f("nav.vox_subpixel_px",  t.mission.voxSubpixelPx, 0.01f, 5.0f);
    t.mission.voxPersistMap    = c.b("nav.vox_persist_map",  t.mission.voxPersistMap);
    t.mission.voxIntegrateMoving = c.b("nav.vox_integrate_moving", t.mission.voxIntegrateMoving);
    t.mission.voxVio           = c.b("nav.vox_vio",          t.mission.voxVio);
    t.mission.voxVioToFc       = c.b("nav.vox_vio_to_fc",    t.mission.voxVioToFc);
    t.mission.prxGroundHold    = c.b("nav.prx_ground_hold",  t.mission.prxGroundHold);
    t.mission.prxHoldAltM      = c.f("nav.prx_hold_alt_m",   t.mission.prxHoldAltM, 0.0f, 20.0f);
    t.mission.voxSlam          = c.b("nav.vox_slam",         t.mission.voxSlam);
    t.mission.voxSlamSocket    = c.s("nav.vox_slam_socket",  t.mission.voxSlamSocket);
    t.mission.voxSlamInertial  = c.b("nav.vox_slam_inertial", t.mission.voxSlamInertial);
    t.mission.voxEmitter       = c.s("nav.vox_emitter",      t.mission.voxEmitter);
    t.mission.realsensePin     = c.s("nav.realsense_pin",    t.mission.realsensePin);
    t.mission.map.sizeM        = c.f("nav.grid_size_m",    t.mission.map.sizeM, 1.0f, 1000.0f);
    t.mission.map.cellM        = c.f("nav.grid_cell_m",    t.mission.map.cellM, 0.05f, 10.0f);

    // --- mode-manager safety layers ---
    t.mode.rtlBattPct       = c.f("safety.rtl_batt_pct",        t.mode.rtlBattPct, 0.0f, 0.9f);
    t.mode.rtlBattSec       = c.f("safety.rtl_batt_sec",        t.mode.rtlBattSec, 0.0f, 60.0f);
    t.mode.blockedOpen      = c.f("safety.blocked_open",        t.mode.blockedOpen, 0.0f, 1.0f);
    t.mode.corridorStaleSec = c.f("safety.corridor_stale_sec",  t.mode.corridorStaleSec, 0.05f, 10.0f);

    // --- failsafe RTH AUX (P2.1) ---
    t.rthAuxIdx = c.i("failsafe.rth_aux",    t.rthAuxIdx, -1, 17);
    t.rthAuxUs  = c.i("failsafe.rth_aux_us", t.rthAuxUs, 800, 2200);
    t.battCells = c.i("safety.batt_cells",   t.battCells, 0, 14);

    // --- flight-controller uplink and stick scale ---
    t.fcUplink      = c.s("fc.uplink",          t.fcUplink);
    t.stickMps      = c.f("fc.stick_mps",       t.stickMps, 0.1f, 30.0f);
    t.stickClimbMps = c.f("fc.stick_climb_mps", t.stickClimbMps, 0.05f, 15.0f);
    t.stickYawDps   = c.f("fc.stick_yaw_dps",   t.stickYawDps, 1.0f, 720.0f);
    t.originLat     = c.d("fc.origin_lat",      t.originLat, -90.0, 90.0);
    t.originLon     = c.d("fc.origin_lon",      t.originLon, -180.0, 180.0);
    t.originAltM    = c.f("fc.origin_alt_m",    t.originAltM, -500.0f, 9000.0f);

    // --- camera geometry (monocular tilt handling) ---
    t.cameraMountTiltDeg = c.f("camera.mount_tilt_deg",    t.cameraMountTiltDeg, -90.0f, 90.0f);
    t.scriptPath       = c.s("script.file",          t.scriptPath);
    t.scriptDetHfovDeg = c.f("script.det_hfov_deg",  t.scriptDetHfovDeg, 1.0f, 180.0f);
    t.scriptDetTiltDeg = c.f("script.det_tilt_deg",  t.cameraMountTiltDeg, -90.0f, 90.0f);
    t.scanCamUpMaxDeg    = c.f("nav.scan_cam_up_max_deg",  t.scanCamUpMaxDeg, 0.0f, 90.0f);
    t.scanCamDownMaxDeg  = c.f("nav.scan_cam_down_max_deg", t.scanCamDownMaxDeg, 0.0f, 90.0f);

    // --- RC command source (P2.2) ---
    t.rc.modeAux        = c.i("rc.mode_aux",         t.rc.modeAux, -1, 17);
    t.rc.modeHystUs     = c.i("rc.mode_hyst_us",     t.rc.modeHystUs, 0, 500);
    t.rc.modeDwellS     = c.f("rc.mode_dwell_s",     t.rc.modeDwellS, 0.0f, 10.0f);
    t.rc.goAux          = c.i("rc.go_aux",           t.rc.goAux, -1, 17);
    t.rc.goUs           = c.i("rc.go_us",            t.rc.goUs, 1000, 2000);
    t.rc.steerAux       = c.i("rc.steer_aux",        t.rc.steerAux, -1, 17);
    t.rc.steerRateDps   = c.f("rc.steer_rate_dps",   t.rc.steerRateDps, 0.0f, 720.0f);
    t.rc.steerDeadbandUs = c.i("rc.steer_deadband_us", t.rc.steerDeadbandUs, 0, 499);
    // mode_map: comma-separated mode names, low→high band order.
    const std::string map = c.s("rc.mode_map", "FLY,ASSIST,WAYPOINT,AUTONOMY,SHADOW,HOLD");
    { std::string cur; for (char ch : map) {
        if (ch == ',') { if (!cur.empty()) t.rc.modeMap.push_back(cur); cur.clear(); }
        else if (ch != ' ') cur += ch; }
      if (!cur.empty()) t.rc.modeMap.push_back(cur); }

    // --- real-time scheduling of the control threads (F9) ---
    t.rt.enable     = c.b("rt.enable",      t.rt.enable);
    t.rt.flyPrio    = c.i("rt.fly_prio",    t.rt.flyPrio, 0, 98);
    t.rt.fcLinkPrio = c.i("rt.fclink_prio", t.rt.fcLinkPrio, 0, 99);
    t.rt.controlCpu = c.i("rt.control_cpu", t.rt.controlCpu, -1, 255);

    return t;
}
