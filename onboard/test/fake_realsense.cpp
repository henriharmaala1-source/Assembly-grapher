// A STAND-IN librealsense2 for test_live_source: the entry points
// navcore/realsense_dyn.cpp loads, behaving as v2.55.1's pipeline does.
//
//   wait_for_frames   one frameset per video frame holding the LAST gyro and
//                     the LAST accelerometer sample (aggregator.cpp, _last_set)
//   with a callback   framesets of the video streams, and every motion sample
//                     on its own as it happens
//
// Simulated time runs as fast as it is asked for. FAKE_RS_OLD=1 hides the
// callback entry point, as an old SDK would.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

namespace {
struct Frame { int stream, index; double ts; int w, h; std::vector<uint8_t> px; float v[3]; std::vector<Frame*> set; };
constexpr int W = 32, H = 24;
constexpr double kRad = 3.14159265358979 / 180.0;

double gPitchAmp = 0, gTilt = 0, gYawRate = 0, gPeriodMs = 1000.0 / 15.0;
std::atomic<bool> gUnplugged{false}, gRun{false};
std::atomic<int> gStarts{0}, gLive{0}, gStrobe{0};
double gNow = 1000.0, gDepthTs = 0.0;
std::mutex gM;
std::thread gThr;
void (*gCb)(void*, void*) = nullptr;
void* gUser = nullptr;
Frame* gComposite = nullptr;

// Nose down gPitchAmp deg, held a second, and back, every 4 s: a braking stop.
double pitchAt(double ms) {
    const double t = std::fmod(std::max(0.0, (ms - 2000.0) / 1000.0), 4.0);
    double k = 0;
    if (ms >= 2000.0) k = t < 1 ? 0 : t < 1.3 ? (t - 1) / 0.3 : t < 2.3 ? 1 : t < 2.6 ? (2.6 - t) / 0.3 : 0;
    return gTilt - gPitchAmp * k;
}
double yawAt(double ms) { return gYawRate * std::max(0.0, (ms - 2000.0) / 1000.0); }

Frame* mk(int stream, int index, double ts, bool video) {
    ++gLive;
    Frame* f = new Frame{stream, index, ts, video ? W : 0, video ? H : 0, {}, {0, 0, 0}, {}};
    if (video && stream == 1) {
        f->px.resize(size_t(W) * H * 2);
        for (int i = 0; i < W * H; ++i) reinterpret_cast<uint16_t*>(f->px.data())[i] = 2000;
    } else if (video) f->px.assign(size_t(W) * H, 100);
    return f;
}
Frame* gyro(double ts) {
    Frame* f = mk(5, 0, ts, false);
    const double h = 1.0, p = pitchAt(ts) * kRad, w = (yawAt(ts + h) - yawAt(ts - h)) / (2 * h / 1000) * kRad;
    f->v[0] = float((pitchAt(ts + h) - pitchAt(ts - h)) / (2 * h / 1000) * kRad);
    f->v[1] = float(w * std::cos(p)); f->v[2] = float(-w * std::sin(p));      // the vertical, in tilted axes
    return f;
}
Frame* accel(double ts) {
    Frame* f = mk(6, 0, ts, false);
    const double p = pitchAt(ts) * kRad;
    f->v[1] = float(-9.81 * std::cos(p)); f->v[2] = float(9.81 * std::sin(p));   // specific force
    return f;
}
Frame* videoSet(double ts) {
    Frame* s = mk(1, 0, ts, true);
    s->px.clear();
    s->set = {mk(1, 0, ts, true), mk(3, 1, ts, true)};
    return s;
}
void drop(Frame* f) { for (Frame* k : f->set) drop(k); --gLive; delete f; }

void pump() {                              // the SDK's threads, in 1/20 of real time
    double nextG = gNow, nextA = gNow, nextV = gNow + gPeriodMs;
    while (gRun) {
        if (gUnplugged) { std::this_thread::sleep_for(std::chrono::milliseconds(2)); continue; }
        const double t = std::min(nextG, std::min(nextA, nextV));
        if (t == nextG) { gCb(gyro(t), gUser); nextG += 5; }
        else if (t == nextA) { gCb(accel(t), gUser); nextA += 16; }
        else {
            { std::lock_guard<std::mutex> lk(gM); gDepthTs = t - 30; }
            gCb(videoSet(t - 30), gUser);
            nextV += gPeriodMs;
            std::this_thread::sleep_for(std::chrono::microseconds(3000));
        }
        gNow = t;
    }
}
}  // namespace

extern "C" {
void fake_set(double pitchAmp, double tilt, double yawRate, double fps) {
    gPitchAmp = pitchAmp; gTilt = tilt; gYawRate = yawRate; gPeriodMs = 1000.0 / fps; gNow = 1000.0;
}
void fake_unplug(int on) { gUnplugged = on != 0; }
int fake_starts() { return gStarts; }
int fake_live() { return gLive; }
int fake_strobe() { return gStrobe; }
double fake_pitch(double ms) { return pitchAt(ms); }

int rs2_get_api_version(void**) { return 25501; }
const char* rs2_get_error_message(void*) { return "fake error"; }
void rs2_free_error(void*) {}
void* rs2_create_context(int, void**) { return (void*)1; }
void rs2_delete_context(void*) {}
void* rs2_create_pipeline(void*, void**) { return (void*)1; }
void rs2_delete_pipeline(void*) {}
void* rs2_create_config(void**) { return (void*)1; }
void rs2_delete_config(void*) {}
void rs2_config_enable_stream(void*, int, int, int, int, int, int, void**) {}
void* rs2_pipeline_start_with_config(void*, void*, void** err) {
    if (gUnplugged) { *err = (void*)1; return nullptr; }
    ++gStarts;
    return (void*)1;
}
#ifndef FAKE_RS_OLD
void* rs2_pipeline_start_with_config_and_callback(void*, void*, void (*cb)(void*, void*), void* user, void** err) {
    if (gUnplugged) { *err = (void*)1; return nullptr; }
    ++gStarts;
    gCb = cb; gUser = user;
    gRun = true;
    gThr = std::thread(pump);
    return (void*)1;
}
#endif
void rs2_pipeline_stop(void*, void**) { gRun = false; if (gThr.joinable()) gThr.join(); gStrobe = 0; }
void rs2_delete_pipeline_profile(void*) {}
void* rs2_pipeline_wait_for_frames(void*, unsigned, void** err) {
    if (gUnplugged) { *err = (void*)1; return nullptr; }
    gNow += gPeriodMs;
    gDepthTs = gNow - 30;
    Frame* s = videoSet(gNow - 30);
    s->set.push_back(gyro(std::floor(gNow / 5) * 5));
    s->set.push_back(accel(std::floor(gNow / 16) * 16));
    return s;
}
int rs2_embedded_frames_count(void* s, void**) { return int(((Frame*)s)->set.size()); }
void* rs2_extract_frame(void* s, int i, void**) { Frame* f = new Frame(*((Frame*)s)->set[size_t(i)]); ++gLive; return f; }
const void* rs2_get_frame_data(const void* f, void**) {
    const Frame* x = (const Frame*)f;
    return x->px.empty() ? (const void*)x->v : (const void*)x->px.data();
}
int rs2_get_frame_width(const void* f, void**) { return ((const Frame*)f)->w; }
int rs2_get_frame_height(const void* f, void**) { return ((const Frame*)f)->h; }
void rs2_release_frame(void* f) { drop((Frame*)f); }
const void* rs2_get_frame_stream_profile(const void* f, void**) {
    // Profiles belong to the pipeline and outlive the frame.
    static int prof[8][3];
    const Frame* x = (const Frame*)f;
    prof[x->stream][0] = x->stream; prof[x->stream][1] = x->index;
    return prof[x->stream];
}
void rs2_get_stream_profile_data(const void* p, int* st, int* fmt, int* idx, int* uid, int* rate, void**) {
    const int* x = (const int*)p;
    *st = x[0]; *idx = x[1]; *fmt = 0; *uid = x[0]; *rate = 0;
}
struct Intr { int w, h; float ppx, ppy, fx, fy; int model; float c[5]; };
void rs2_get_video_stream_intrinsics(const void*, Intr* i, void**) { *i = Intr{W, H, 15.5f, 11.5f, 17.f, 17.f, 0, {}}; }
double rs2_get_frame_timestamp(const void* f, void**) { return ((const Frame*)f)->ts; }
void* rs2_get_frame_sensor(const void*, void**) { return nullptr; }
void* rs2_pipeline_profile_get_device(void*, void**) { return (void*)1; }
void rs2_delete_device(void*) {}
const char* rs2_get_device_info(const void*, int, void**) { return "fake"; }
void* rs2_query_sensors(const void*, void**) { return (void*)1; }
int rs2_get_sensors_count(const void*, void**) { return 1; }
void* rs2_create_sensor(const void*, int, void**) { return (void*)1; }
void rs2_delete_sensor(void*) {}
void rs2_delete_sensor_list(void*) {}
float rs2_get_depth_scale(void*, void**) { return 0.001f; }
int rs2_supports_option(const void*, int, void**) { return 1; }
void rs2_set_option(const void*, int opt, float v, void**) { if (opt == 46) gStrobe = int(v); }
int rs2_is_sensor_extendable_to(const void*, int, void**) { return 1; }
}
