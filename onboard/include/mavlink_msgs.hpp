#pragma once
// ---------------------------------------------------------------------------
// Typed MAVLink messages: decoders and encoders shared by the companion
// (MavlinkBackend) and the ground station (nav-sim/kestrel_gcs.cpp).
//
// ONE PLACE PER OFFSET. The wire order of a v2 message is not its XML order
// (fields are sorted by descending size, extensions kept last), and every
// offset below came from pymavlink's own ordered field list. Before this file
// the backend read them inline; a ground station reading the same messages
// with its own copy of the offsets is two places for the same mistake to be
// made differently. Every decoder here is pinned by a golden frame in
// test/test_mavlink_msgs.cpp.
//
// Decoders return false for a message of another id, so a caller can write
// `if (mav::decode(m, att)) ...` inside a switch or outside one.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "mavlink_v2.hpp"

namespace mav {

enum : uint8_t {
    MAV_TYPE_GCS        = 6,
    MAV_AUTOPILOT_ARDUPILOTMEGA = 3,
    MAV_COMP_ID_AUTOPILOT1      = 1,
    MAV_COMP_ID_MISSIONPLANNER  = 190,
    MAV_COMP_ID_ONBOARD_COMPUTER = 191,
};
// HEARTBEAT.system_status. ArduPilot reports BOOT until its sensors are
// initialised -- and changes its own parameters until then.
// (MAV_STATE_ACTIVE is in mavlink_v2.hpp: the companion sends it.)
enum : uint8_t { MAV_STATE_UNINIT = 0, MAV_STATE_BOOT = 1, MAV_STATE_CALIBRATING = 2, MAV_STATE_STANDBY = 3,
                 MAV_STATE_CRITICAL = 5, MAV_STATE_EMERGENCY = 6 };

// A fixed-width char field as a string: stops at the first NUL, or at `n`
// bytes when the sender filled them all (no NUL then, by the spec).
inline std::string fixedStr(const Msg& m, int off, int n) {
    std::string s;
    for (int i = 0; i < n; ++i) {
        const char c = char(m.u8(off + i));
        if (!c) break;
        s += c;
    }
    return s;
}

struct Heartbeat {
    uint32_t customMode = 0;
    uint8_t  type = 0, autopilot = 0, baseMode = 0, systemStatus = 0;
    bool armed() const { return (baseMode & MODE_FLAG_SAFETY_ARMED) != 0; }
};
inline bool decode(const Msg& m, Heartbeat& o) {
    if (m.id != MSG_HEARTBEAT) return false;
    o.customMode = m.u32(0); o.type = m.u8(4); o.autopilot = m.u8(5);
    o.baseMode = m.u8(6); o.systemStatus = m.u8(7);
    return true;
}

struct SysStatus {
    uint32_t present = 0, enabled = 0, health = 0;
    uint16_t loadPermille = 0, voltageMv = 0;    // 0xFFFF / 0: not reported
    int16_t  current10mA = -1;                    // -1: not reported
    uint16_t dropRateComm = 0;                    // 0.01 %
    int8_t   remainingPct = -1;                   // -1: not reported
};
inline bool decode(const Msg& m, SysStatus& o) {
    if (m.id != MSG_SYS_STATUS) return false;
    o.present = m.u32(0); o.enabled = m.u32(4); o.health = m.u32(8);
    o.loadPermille = m.u16(12); o.voltageMv = m.u16(14); o.current10mA = m.i16(16);
    o.dropRateComm = m.u16(18); o.remainingPct = m.i8(30);
    return true;
}

struct GpsRawInt {
    int32_t latE7 = 0, lonE7 = 0, altMm = 0;
    uint16_t eph = 0xFFFF, vel = 0xFFFF, cog = 0xFFFF;
    uint8_t fixType = 0, sats = 0xFF;
    uint32_t hAccMm = 0;                          // extension; 0 = not reported
};
inline bool decode(const Msg& m, GpsRawInt& o) {
    if (m.id != MSG_GPS_RAW_INT) return false;
    o.latE7 = m.i32(8); o.lonE7 = m.i32(12); o.altMm = m.i32(16);
    o.eph = m.u16(20); o.vel = m.u16(24); o.cog = m.u16(26);
    o.fixType = m.u8(28); o.sats = m.u8(29);
    o.hAccMm = m.u32(34);                         // the receiver's own 1-sigma, mm
    return true;
}

struct Attitude {
    uint32_t timeBootMs = 0;
    float roll = 0, pitch = 0, yaw = 0;           // rad
    float rollRate = 0, pitchRate = 0, yawRate = 0;   // rad/s
};
inline bool decode(const Msg& m, Attitude& o) {
    if (m.id != MSG_ATTITUDE) return false;
    o.timeBootMs = m.u32(0);
    o.roll = m.f32(4); o.pitch = m.f32(8); o.yaw = m.f32(12);
    o.rollRate = m.f32(16); o.pitchRate = m.f32(20); o.yawRate = m.f32(24);
    return true;
}

// time_boot_ms, then x y z vx vy vz: all 4 bytes, so wire order is
// declaration order. NED: z is DOWN.
struct LocalPositionNed {
    uint32_t timeBootMs = 0;
    float x = 0, y = 0, z = 0, vx = 0, vy = 0, vz = 0;
};
inline bool decode(const Msg& m, LocalPositionNed& o) {
    if (m.id != MSG_LOCAL_POSITION_NED) return false;
    o.timeBootMs = m.u32(0);
    o.x = m.f32(4); o.y = m.f32(8); o.z = m.f32(12);
    o.vx = m.f32(16); o.vy = m.f32(20); o.vz = m.f32(24);
    return true;
}

struct GlobalPositionInt {
    uint32_t timeBootMs = 0;
    int32_t latE7 = 0, lonE7 = 0, altMm = 0, relAltMm = 0;
    int16_t vxCm = 0, vyCm = 0, vzCm = 0;
    uint16_t hdgCdeg = 0xFFFF;                    // 0xFFFF: unknown
};
inline bool decode(const Msg& m, GlobalPositionInt& o) {
    if (m.id != MSG_GLOBAL_POSITION_INT) return false;
    o.timeBootMs = m.u32(0);
    o.latE7 = m.i32(4); o.lonE7 = m.i32(8); o.altMm = m.i32(12); o.relAltMm = m.i32(16);
    o.vxCm = m.i16(20); o.vyCm = m.i16(22); o.vzCm = m.i16(24); o.hdgCdeg = m.u16(26);
    return true;
}

struct GpsGlobalOrigin { int32_t latE7 = 0, lonE7 = 0, altMm = 0; };
inline bool decode(const Msg& m, GpsGlobalOrigin& o) {
    if (m.id != MSG_GPS_GLOBAL_ORIGIN) return false;
    o.latE7 = m.i32(0); o.lonE7 = m.i32(4); o.altMm = m.i32(8);
    return true;
}

// chancount is a uint8 at offset 40, AFTER all eighteen channels -- not a
// uint16 at 38, which is chan18. Reading chan18 as the count was a real bug
// in this tree once.
struct RcChannels { uint16_t ch[18]{}; int count = 0; uint8_t rssi = 255; };
inline bool decode(const Msg& m, RcChannels& o) {
    if (m.id != MSG_RC_CHANNELS) return false;
    o.count = m.u8(40) < 18 ? m.u8(40) : 18;
    for (int i = 0; i < 18; ++i) o.ch[i] = m.u16(4 + 2 * i);
    o.rssi = m.u8(41);
    return true;
}

struct CommandAck { uint16_t command = 0; uint8_t result = 0, progress = 0; uint8_t targetSys = 0, targetComp = 0; };
inline bool decode(const Msg& m, CommandAck& o) {
    if (m.id != MSG_COMMAND_ACK) return false;
    o.command = m.u16(0); o.result = m.u8(2); o.progress = m.u8(3);
    o.targetSys = m.u8(8); o.targetComp = m.u8(9);
    return true;
}

// Floats first, flags last -- MAVLink v2 orders fields by descending size, so
// `flags` is the uint16 at offset 20, not at offset 0.
struct EkfStatusReport {
    float velVar = 0, posHorizVar = 0, posVertVar = 0, compassVar = 0, terrainVar = 0;
    uint16_t flags = 0;
};
inline bool decode(const Msg& m, EkfStatusReport& o) {
    if (m.id != MSG_EKF_STATUS_REPORT) return false;
    o.velVar = m.f32(0); o.posHorizVar = m.f32(4); o.posVertVar = m.f32(8);
    o.compassVar = m.f32(12); o.terrainVar = m.f32(16); o.flags = m.u16(20);
    return true;
}
// EKF_STATUS_FLAGS bits.
enum : uint16_t {
    EKF_ATTITUDE = 1, EKF_VELOCITY_HORIZ = 2, EKF_VELOCITY_VERT = 4,
    EKF_POS_HORIZ_REL = 8, EKF_POS_HORIZ_ABS = 16, EKF_POS_VERT_ABS = 32,
    EKF_POS_VERT_AGL = 64, EKF_CONST_POS_MODE = 128, EKF_PRED_POS_HORIZ_REL = 256,
    EKF_PRED_POS_HORIZ_ABS = 512, EKF_UNINITIALIZED = 1024, EKF_GPS_GLITCH = 32768,
};

// MAV_SEVERITY: 0 EMERGENCY .. 7 DEBUG.
struct StatusText { uint8_t severity = 6; std::string text; uint16_t id = 0; uint8_t chunkSeq = 0; };
inline bool decode(const Msg& m, StatusText& o) {
    if (m.id != MSG_STATUSTEXT) return false;
    o.severity = m.u8(0); o.text = fixedStr(m, 1, 50); o.id = m.u16(51); o.chunkSeq = m.u8(53);
    return true;
}

// MAV_PARAM_TYPE. ArduPilot sends every value as a float CAST from its type
// (not byte-wise), so `value` is the number; the type says how to print it.
enum : uint8_t { PARAM_UINT8 = 1, PARAM_INT8 = 2, PARAM_UINT16 = 3, PARAM_INT16 = 4,
                 PARAM_UINT32 = 5, PARAM_INT32 = 6, PARAM_REAL32 = 9 };

struct ParamValue { std::string id; float value = 0; uint16_t count = 0, index = 0; uint8_t type = 0; };
inline bool decode(const Msg& m, ParamValue& o) {
    if (m.id != MSG_PARAM_VALUE) return false;
    o.value = m.f32(0); o.count = m.u16(4); o.index = m.u16(6);
    o.id = fixedStr(m, 8, 16); o.type = m.u8(24);
    return true;
}

struct VfrHud { float airspeed = 0, groundspeed = 0, alt = 0, climb = 0; int16_t heading = 0; uint16_t throttle = 0; };
inline bool decode(const Msg& m, VfrHud& o) {
    if (m.id != MSG_VFR_HUD) return false;
    o.airspeed = m.f32(0); o.groundspeed = m.f32(4); o.alt = m.f32(8); o.climb = m.f32(12);
    o.heading = m.i16(16); o.throttle = m.u16(18);
    return true;
}

// voltages[10] in mV, UINT16_MAX for cells not present; the pack is their sum
// for cell-reporting packs, or voltages[0] alone (ArduPilot) otherwise.
struct BatteryStatus {
    int32_t consumedMah = -1; int16_t temperatureCdeg = INT16_MAX;
    uint16_t cellsMv[10]{}; int16_t current10mA = -1;
    uint8_t id = 0; int8_t remainingPct = -1; int32_t timeRemainingS = 0;
};
inline bool decode(const Msg& m, BatteryStatus& o) {
    if (m.id != MSG_BATTERY_STATUS) return false;
    o.consumedMah = m.i32(0); o.temperatureCdeg = m.i16(8);
    for (int i = 0; i < 10; ++i) o.cellsMv[i] = m.u16(10 + 2 * i);
    o.current10mA = m.i16(30); o.id = m.u8(32); o.remainingPct = m.i8(35);
    o.timeRemainingS = m.i32(36);
    return true;
}

struct HomePosition { int32_t latE7 = 0, lonE7 = 0, altMm = 0; float x = 0, y = 0, z = 0; };
inline bool decode(const Msg& m, HomePosition& o) {
    if (m.id != MSG_HOME_POSITION) return false;
    o.latE7 = m.i32(0); o.lonE7 = m.i32(4); o.altMm = m.i32(8);
    o.x = m.f32(12); o.y = m.f32(16); o.z = m.f32(20);
    return true;
}

// MAV_LANDED_STATE: 0 undefined, 1 on ground, 2 in air, 3 taking off, 4 landing.
struct ExtendedSysState { uint8_t vtolState = 0, landedState = 0; };
inline bool decode(const Msg& m, ExtendedSysState& o) {
    if (m.id != MSG_EXTENDED_SYS_STATE) return false;
    o.vtolState = m.u8(0); o.landedState = m.u8(1);
    return true;
}

// From a SiK radio (or ArduPilot's own, sysid 51 on SiK): link quality as the
// radios see it. rssi/noise are raw device units, 255 = unknown.
struct RadioStatus { uint16_t rxErrors = 0, fixed = 0; uint8_t rssi = 255, remRssi = 255, txBuf = 0, noise = 255, remNoise = 255; };
inline bool decode(const Msg& m, RadioStatus& o) {
    if (m.id != MSG_RADIO_STATUS) return false;
    o.rxErrors = m.u16(0); o.fixed = m.u16(2); o.rssi = m.u8(4); o.remRssi = m.u8(5);
    o.txBuf = m.u8(6); o.noise = m.u8(7); o.remNoise = m.u8(8);
    return true;
}

struct NamedValue { uint32_t timeBootMs = 0; std::string name; double value = 0; bool isInt = false; };
inline bool decode(const Msg& m, NamedValue& o) {
    if (m.id == MSG_NAMED_VALUE_FLOAT) { o.value = m.f32(4); o.isInt = false; }
    else if (m.id == MSG_NAMED_VALUE_INT) { o.value = m.i32(4); o.isInt = true; }
    else return false;
    o.timeBootMs = m.u32(0); o.name = fixedStr(m, 8, 10);
    return true;
}

struct AutopilotVersion {
    uint64_t capabilities = 0; uint32_t flightSw = 0, boardVersion = 0;
    uint8_t flightCustom[8]{};                    // the git hash, first 8 bytes
    // "4.7.2" from flight_sw_version (major.minor.patch.type), with the type
    // appended unless it is an official release: FIRMWARE_VERSION_TYPE is
    // DEV 0, ALPHA 64, BETA 128, RC 192, OFFICIAL 255.
    std::string versionString() const {
        const unsigned t = flightSw & 0xFF;
        const char* type = t == 255 ? "" : t >= 192 ? "-rc" : t >= 128 ? "-beta" : t >= 64 ? "-alpha" : "-dev";
        char b[48];
        std::snprintf(b, sizeof b, "%u.%u.%u%s", (flightSw >> 24) & 0xFF, (flightSw >> 16) & 0xFF,
                      (flightSw >> 8) & 0xFF, type);
        return b;
    }
};
inline bool decode(const Msg& m, AutopilotVersion& o) {
    if (m.id != MSG_AUTOPILOT_VERSION) return false;
    o.capabilities = m.u64(0); o.flightSw = m.u32(16); o.boardVersion = m.u32(28);
    for (int i = 0; i < 8; ++i) o.flightCustom[i] = m.u8(36 + i);
    return true;
}

struct Vibration { float x = 0, y = 0, z = 0; uint32_t clip[3]{}; };
inline bool decode(const Msg& m, Vibration& o) {
    if (m.id != MSG_VIBRATION) return false;
    o.x = m.f32(8); o.y = m.f32(12); o.z = m.f32(16);
    for (int i = 0; i < 3; ++i) o.clip[i] = m.u32(20 + 4 * i);
    return true;
}

// ---------------------------------------------------------- the mission protocol
// A ground station UPLOADS a mission: MISSION_COUNT n -> the autopilot asks
// for each item (MISSION_REQUEST_INT seq, or the older MISSION_REQUEST) ->
// MISSION_ITEM_INT -> ... -> MISSION_ACK. Item 0 is the home position
// (ArduPilot overwrites it); the rest are flown in order in AUTO.
enum : uint8_t { MAV_FRAME_GLOBAL = 0, MAV_FRAME_MISSION = 2, MAV_FRAME_GLOBAL_RELATIVE_ALT = 3,
                 MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6 };
enum : uint8_t { MAV_MISSION_ACCEPTED = 0, MAV_MISSION_ERROR = 1, MAV_MISSION_TYPE_MISSION = 0 };

// MISSION_REQUEST (40) and MISSION_REQUEST_INT (51): the same layout.
struct MissionRequest { uint16_t seq = 0; uint8_t targetSys = 0, targetComp = 0, missionType = 0; bool isInt = false; };
inline bool decode(const Msg& m, MissionRequest& o) {
    if (m.id != MSG_MISSION_REQUEST && m.id != MSG_MISSION_REQUEST_INT) return false;
    o.seq = m.u16(0); o.targetSys = m.u8(2); o.targetComp = m.u8(3); o.missionType = m.u8(4);
    o.isInt = m.id == MSG_MISSION_REQUEST_INT;
    return true;
}
struct MissionCount { uint16_t count = 0; uint8_t targetSys = 0, targetComp = 0, missionType = 0; };
inline bool decode(const Msg& m, MissionCount& o) {
    if (m.id != MSG_MISSION_COUNT) return false;
    o.count = m.u16(0); o.targetSys = m.u8(2); o.targetComp = m.u8(3); o.missionType = m.u8(4);
    return true;
}
struct MissionAck { uint8_t targetSys = 0, targetComp = 0, type = 0, missionType = 0; };
inline bool decode(const Msg& m, MissionAck& o) {
    if (m.id != MSG_MISSION_ACK) return false;
    o.targetSys = m.u8(0); o.targetComp = m.u8(1); o.type = m.u8(2); o.missionType = m.u8(3);
    return true;
}
// MISSION_CURRENT: the item AUTO is flying; MISSION_ITEM_REACHED: one done.
struct MissionCurrent { uint16_t seq = 0, total = 0; };
inline bool decode(const Msg& m, MissionCurrent& o) {
    if (m.id != MSG_MISSION_CURRENT) return false;
    o.seq = m.u16(0); o.total = m.u16(2);
    return true;
}
struct MissionItemReached { uint16_t seq = 0; };
inline bool decode(const Msg& m, MissionItemReached& o) {
    if (m.id != MSG_MISSION_ITEM_REACHED) return false;
    o.seq = m.u16(0);
    return true;
}
struct MissionItemInt {
    float p1 = 0, p2 = 0, p3 = 0, p4 = 0;
    int32_t x = 0, y = 0;          // lat, lon 1e-7 deg (global frames)
    float z = 0;                   // altitude, m (relative to home in the _RELATIVE_ALT frames)
    uint16_t seq = 0, command = 0;
    uint8_t targetSys = 0, targetComp = 0, frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, current = 0, autocontinue = 1,
            missionType = 0;
};
inline bool decode(const Msg& m, MissionItemInt& o) {
    if (m.id != MSG_MISSION_ITEM_INT) return false;
    o.p1 = m.f32(0); o.p2 = m.f32(4); o.p3 = m.f32(8); o.p4 = m.f32(12);
    o.x = m.i32(16); o.y = m.i32(20); o.z = m.f32(24);
    o.seq = m.u16(28); o.command = m.u16(30);
    o.targetSys = m.u8(32); o.targetComp = m.u8(33); o.frame = m.u8(34); o.current = m.u8(35);
    o.autocontinue = m.u8(36); o.missionType = m.u8(37);
    return true;
}

// CAMERA_IMAGE_CAPTURED: a photo was taken -- where (the aircraft's estimate
// of the photographed point, 1e-7 deg / mm), its number and where the file is.
struct CameraImageCaptured {
    uint64_t timeUtcUs = 0;
    uint32_t timeBootMs = 0;
    int32_t latE7 = 0, lonE7 = 0, altMm = 0, relAltMm = 0;
    float q[4] = {1, 0, 0, 0};
    int32_t imageIndex = 0;
    uint8_t cameraId = 0;
    int8_t captureResult = 1;
    std::string fileUrl;
};
inline bool decode(const Msg& m, CameraImageCaptured& o) {
    if (m.id != MSG_CAMERA_IMAGE_CAPTURED) return false;
    o.timeUtcUs = m.u64(0); o.timeBootMs = m.u32(8);
    o.latE7 = m.i32(12); o.lonE7 = m.i32(16); o.altMm = m.i32(20); o.relAltMm = m.i32(24);
    for (int i = 0; i < 4; ++i) o.q[i] = m.f32(28 + 4 * i);
    o.imageIndex = m.i32(44); o.cameraId = m.u8(48); o.captureResult = m.i8(49);
    o.fileUrl = fixedStr(m, 50, 205);
    return true;
}

// ----------------------------------------------------------------- encoders

inline Payload heartbeatPayload(uint8_t type, uint8_t autopilot, uint8_t baseMode,
                                uint32_t customMode, uint8_t systemStatus) {
    Payload p;
    p.u32(customMode); p.u8(type); p.u8(autopilot); p.u8(baseMode); p.u8(systemStatus);
    p.u8(3);                                      // mavlink_version
    return p;
}

// SET_GPS_GLOBAL_ORIGIN: lat/lon 1e-7 deg, altitude MSL in mm, target.
// The EKF's datum for flight without GNSS. ArduPilot does not ACK it; it
// answers with GPS_GLOBAL_ORIGIN once it has one.
inline Payload setGpsGlobalOriginPayload(uint8_t tgtSys, double latDeg, double lonDeg, double altMslM) {
    Payload p;
    p.i32(int32_t(std::lround(latDeg * 1e7)));
    p.i32(int32_t(std::lround(lonDeg * 1e7)));
    p.i32(int32_t(std::lround(altMslM * 1000.0)));
    p.u8(tgtSys);
    return p;
}

// A parameter name in its 16-byte field: NUL-padded, no NUL when 16 long.
inline void paramId(Payload& p, const std::string& name) {
    for (int i = 0; i < 16; ++i) p.u8(i < int(name.size()) ? uint8_t(name[size_t(i)]) : 0);
}
inline Payload paramRequestListPayload(uint8_t tgtSys, uint8_t tgtComp) {
    Payload p;
    p.u8(tgtSys); p.u8(tgtComp);
    return p;
}
// By name (index -1), or by index (name empty).
inline Payload paramRequestReadPayload(uint8_t tgtSys, uint8_t tgtComp, const std::string& name, int16_t index) {
    Payload p;
    p.i16(index); p.u8(tgtSys); p.u8(tgtComp);
    paramId(p, name);
    return p;
}
inline Payload paramSetPayload(uint8_t tgtSys, uint8_t tgtComp, const std::string& name, float value, uint8_t type) {
    Payload p;
    p.f32(value); p.u8(tgtSys); p.u8(tgtComp);
    paramId(p, name);
    p.u8(type);
    return p;
}

inline Payload commandLongPayload(uint8_t tgtSys, uint8_t tgtComp, uint16_t command,
                                  uint8_t confirmation, float p1 = 0, float p2 = 0, float p3 = 0,
                                  float p4 = 0, float p5 = 0, float p6 = 0, float p7 = 0) {
    Payload p;
    p.f32(p1); p.f32(p2); p.f32(p3); p.f32(p4); p.f32(p5); p.f32(p6); p.f32(p7);
    p.u16(command); p.u8(tgtSys); p.u8(tgtComp); p.u8(confirmation);
    return p;
}

// THE MISSION PROTOCOL, the ground station's half.
inline Payload missionCountPayload(uint8_t tgtSys, uint8_t tgtComp, uint16_t count) {
    Payload p;
    p.u16(count); p.u8(tgtSys); p.u8(tgtComp); p.u8(MAV_MISSION_TYPE_MISSION);
    return p;
}
inline Payload missionItemIntPayload(const MissionItemInt& o) {
    Payload p;
    p.f32(o.p1); p.f32(o.p2); p.f32(o.p3); p.f32(o.p4);
    p.i32(o.x); p.i32(o.y); p.f32(o.z);
    p.u16(o.seq); p.u16(o.command);
    p.u8(o.targetSys); p.u8(o.targetComp); p.u8(o.frame); p.u8(o.current); p.u8(o.autocontinue);
    p.u8(o.missionType);
    return p;
}
inline Payload missionRequestListPayload(uint8_t tgtSys, uint8_t tgtComp) {
    Payload p;
    p.u8(tgtSys); p.u8(tgtComp); p.u8(MAV_MISSION_TYPE_MISSION);
    return p;
}
inline Payload missionRequestIntPayload(uint8_t tgtSys, uint8_t tgtComp, uint16_t seq) {
    Payload p;
    p.u16(seq); p.u8(tgtSys); p.u8(tgtComp); p.u8(MAV_MISSION_TYPE_MISSION);
    return p;
}
inline Payload missionAckPayload(uint8_t tgtSys, uint8_t tgtComp, uint8_t type) {
    Payload p;
    p.u8(tgtSys); p.u8(tgtComp); p.u8(type); p.u8(MAV_MISSION_TYPE_MISSION);
    return p;
}
// The companion's photo report.
inline Payload cameraImageCapturedPayload(const CameraImageCaptured& o) {
    Payload p;
    p.u64(o.timeUtcUs); p.u32(o.timeBootMs);
    p.i32(o.latE7); p.i32(o.lonE7); p.i32(o.altMm); p.i32(o.relAltMm);
    for (int i = 0; i < 4; ++i) p.f32(o.q[i]);
    p.i32(o.imageIndex); p.u8(o.cameraId); p.i8(o.captureResult);
    for (int i = 0; i < 205; ++i) p.u8(i < int(o.fileUrl.size()) ? uint8_t(o.fileUrl[size_t(i)]) : 0);
    return p;
}

}  // namespace mav
