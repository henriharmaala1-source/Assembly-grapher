#include "realsense_dyn.hpp"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace rsdyn {
namespace {

// --- the C ABI we use -------------------------------------------------------
// Opaque pointers, exactly as librealsense treats them.
using rs2_error_pp = void**;

struct Fns {
    int         (*get_api_version)(rs2_error_pp);
    const char* (*get_error_message)(void*);
    void        (*free_error)(void*);

    void* (*create_context)(int, rs2_error_pp);
    void  (*delete_context)(void*);
    void* (*create_pipeline)(void*, rs2_error_pp);
    void  (*delete_pipeline)(void*);
    void* (*create_config)(rs2_error_pp);
    void  (*delete_config)(void*);
    void  (*config_enable_stream)(void*, int stream, int index, int width,
                                  int height, int format, int framerate,
                                  rs2_error_pp);
    void* (*pipeline_start_with_config)(void*, void*, rs2_error_pp);
    // OPTIONAL (older SDKs): frames through a callback, every motion sample
    // among them. The callback owns the frame it is given.
    void* (*pipeline_start_with_config_and_callback)(void*, void*, void (*)(void*, void*), void*, rs2_error_pp);
    void  (*pipeline_stop)(void*, rs2_error_pp);
    void  (*delete_pipeline_profile)(void*);

    void* (*pipeline_wait_for_frames)(void*, unsigned timeout_ms, rs2_error_pp);
    int   (*embedded_frames_count)(void*, rs2_error_pp);
    void* (*extract_frame)(void*, int index, rs2_error_pp);
    const void* (*get_frame_data)(const void*, rs2_error_pp);
    int   (*get_frame_width)(const void*, rs2_error_pp);
    int   (*get_frame_height)(const void*, rs2_error_pp);
    void  (*release_frame)(void*);
    const void* (*get_frame_stream_profile)(const void*, rs2_error_pp);
    void  (*get_video_stream_intrinsics)(const void*, Intrinsics*, rs2_error_pp);
    // rs2_get_stream_profile_data(mode, stream, format, index, unique_id,
    // framerate, error). SIX out-params, not five. The previous declaration
    // here was one short, which is a stack-corrupting call the moment anything
    // uses it -- it never had, so it sat as a landmine rather than a bug.
    void  (*get_stream_profile_data)(const void*, int*, int*, int*, int*, int*,
                                     rs2_error_pp);
    double (*get_frame_timestamp)(const void*, rs2_error_pp);
    void* (*get_frame_sensor)(const void*, rs2_error_pp);

    void* (*pipeline_profile_get_device)(void*, rs2_error_pp);
    void  (*delete_device)(void*);
    const char* (*get_device_info)(const void*, int, rs2_error_pp);
    void* (*query_sensors)(const void*, rs2_error_pp);
    int   (*get_sensors_count)(const void*, rs2_error_pp);
    void* (*create_sensor)(const void*, int, rs2_error_pp);
    void  (*delete_sensor)(void*);
    void  (*delete_sensor_list)(void*);
    float (*get_depth_scale)(void*, rs2_error_pp);
    int   (*supports_option)(const void*, int, rs2_error_pp);
    void  (*set_option)(const void*, int, float, rs2_error_pp);
    int   (*is_sensor_extendable_to)(const void*, int, rs2_error_pp);
    // OPTIONAL: resolved if present, and nothing fails without them. They
    // only answer "was the emitter on for this IR frame".
    int       (*supports_frame_metadata)(const void*, int, rs2_error_pp);
    void      (*get_extrinsics)(const void*, const void*, float*, rs2_error_pp);  // rs2_extrinsics: 9 + 3 floats
    long long (*get_frame_metadata)(const void*, int, rs2_error_pp);
};

Fns g;
void* g_handle = nullptr;
std::string g_path;
int  g_api = 0;

void* sym(const char* name) {
#ifdef _WIN32
    return (void*)GetProcAddress((HMODULE)g_handle, name);
#else
    return dlsym(g_handle, name);
#endif
}

void* openLib(const char* name) {
#ifdef _WIN32
    return (void*)LoadLibraryA(name);
#else
    return dlopen(name, RTLD_NOW | RTLD_LOCAL);
#endif
}

// Every place the library plausibly is.
//
// The fixed list below was not enough on a real machine: the SDK was installed
// and none of the four hard-coded paths existed, because the product folder is
// named by an installer whose vendor changed. So the fixed list is only the
// first pass -- after it, every directory under Program Files whose name
// mentions RealSense is enumerated and the usual subfolders tried inside it.
//
// std::filesystem rather than FindFirstFile, so the search can be exercised on
// a machine that is not Windows. A Windows-only code path that nothing else can
// run is how the last three of these bugs survived.
const char* kCandidates[] = {
#ifdef _WIN32
    "realsense2.dll",
    "C:/Program Files (x86)/Intel RealSense SDK 2.0/bin/x64/realsense2.dll",
    "C:/Program Files/Intel RealSense SDK 2.0/bin/x64/realsense2.dll",
    "C:/Program Files (x86)/RealSense SDK 2.0/bin/x64/realsense2.dll",
    "C:/Program Files/RealSense SDK 2.0/bin/x64/realsense2.dll",
#else
    "librealsense2.so",
    "librealsense2.so.2",
    "/usr/lib/x86_64-linux-gnu/librealsense2.so",
    "/usr/local/lib/librealsense2.so",
#endif
};

#ifdef _WIN32
const char* kLibName = "realsense2.dll";
#else
const char* kLibName = "librealsense2.so";
#endif

// Roots to hunt under, and the subfolders an install puts the library in.
std::vector<std::string> searchRoots() {
    std::vector<std::string> roots;
#ifdef _WIN32
    for (const char* env : {"ProgramW6432", "ProgramFiles", "ProgramFiles(x86)",
                            "LOCALAPPDATA"}) {
        const char* v = std::getenv(env);
        if (v && *v) roots.push_back(v);
    }
    roots.push_back("C:/Program Files");
    roots.push_back("C:/Program Files (x86)");
#else
    roots.push_back("/usr/lib");
    roots.push_back("/usr/local/lib");
    roots.push_back("/opt");
#endif
    if (const char* v = std::getenv("REALSENSE2_DIR")) if (*v) roots.push_back(v);
    return roots;
}

// Any directory whose name mentions realsense, one level under each root, plus
// the roots themselves. Returns full candidate paths to the library.
std::vector<std::string> globCandidates() {
    namespace fs = std::filesystem;
    std::vector<std::string> out;
    const char* subs[] = {"bin/x64", "bin", "lib/x64", "lib", ""};
    auto tryDir = [&](const fs::path& d) {
        for (const char* sub : subs) {
            fs::path p = *sub ? (d / sub / kLibName) : (d / kLibName);
            std::error_code ec;
            if (fs::exists(p, ec)) out.push_back(p.string());
        }
    };
    for (const std::string& root : searchRoots()) {
        std::error_code ec;
        fs::path r(root);
        if (!fs::exists(r, ec)) continue;
        tryDir(r);                                   // the root itself
        for (fs::directory_iterator it(r, fs::directory_options::skip_permission_denied, ec), end;
             it != end && !ec; it.increment(ec)) {
            std::error_code ec2;
            if (!it->is_directory(ec2)) continue;
            std::string name = it->path().filename().string();
            for (char& c : name) c = char(std::tolower((unsigned char)c));
            if (name.find("realsense") != std::string::npos) tryDir(it->path());
        }
    }
    return out;
}

// An error out-parameter that cleans itself up.
struct Err {
    void* e = nullptr;
    ~Err() { if (e && g.free_error) g.free_error(e); }
    rs2_error_pp operator&() { return &e; }
    bool bad() const { return e != nullptr; }
    std::string msg() const {
        return (e && g.get_error_message) ? g.get_error_message(e) : "unknown error";
    }
};

bool resolveAll(std::string* missing) {
    struct { void** slot; const char* name; } table[] = {
        {(void**)&g.get_api_version,   "rs2_get_api_version"},
        {(void**)&g.get_error_message, "rs2_get_error_message"},
        {(void**)&g.free_error,        "rs2_free_error"},
        {(void**)&g.create_context,    "rs2_create_context"},
        {(void**)&g.delete_context,    "rs2_delete_context"},
        {(void**)&g.create_pipeline,   "rs2_create_pipeline"},
        {(void**)&g.delete_pipeline,   "rs2_delete_pipeline"},
        {(void**)&g.create_config,     "rs2_create_config"},
        {(void**)&g.delete_config,     "rs2_delete_config"},
        {(void**)&g.config_enable_stream, "rs2_config_enable_stream"},
        {(void**)&g.pipeline_start_with_config, "rs2_pipeline_start_with_config"},
        {(void**)&g.pipeline_stop,     "rs2_pipeline_stop"},
        {(void**)&g.delete_pipeline_profile, "rs2_delete_pipeline_profile"},
        {(void**)&g.pipeline_wait_for_frames, "rs2_pipeline_wait_for_frames"},
        {(void**)&g.embedded_frames_count, "rs2_embedded_frames_count"},
        {(void**)&g.extract_frame,     "rs2_extract_frame"},
        {(void**)&g.get_frame_data,    "rs2_get_frame_data"},
        {(void**)&g.get_frame_width,   "rs2_get_frame_width"},
        {(void**)&g.get_frame_height,  "rs2_get_frame_height"},
        {(void**)&g.release_frame,     "rs2_release_frame"},
        {(void**)&g.get_frame_stream_profile, "rs2_get_frame_stream_profile"},
        {(void**)&g.get_video_stream_intrinsics, "rs2_get_video_stream_intrinsics"},
        {(void**)&g.get_stream_profile_data, "rs2_get_stream_profile_data"},
        {(void**)&g.get_frame_timestamp, "rs2_get_frame_timestamp"},
        {(void**)&g.get_frame_sensor,  "rs2_get_frame_sensor"},
        {(void**)&g.pipeline_profile_get_device, "rs2_pipeline_profile_get_device"},
        {(void**)&g.delete_device,     "rs2_delete_device"},
        {(void**)&g.get_device_info,   "rs2_get_device_info"},
        {(void**)&g.query_sensors,     "rs2_query_sensors"},
        {(void**)&g.get_sensors_count, "rs2_get_sensors_count"},
        {(void**)&g.create_sensor,     "rs2_create_sensor"},
        {(void**)&g.delete_sensor,     "rs2_delete_sensor"},
        {(void**)&g.delete_sensor_list,"rs2_delete_sensor_list"},
        {(void**)&g.get_depth_scale,   "rs2_get_depth_scale"},
        {(void**)&g.supports_option,   "rs2_supports_option"},
        {(void**)&g.set_option,        "rs2_set_option"},
        {(void**)&g.is_sensor_extendable_to, "rs2_is_sensor_extendable_to"},
    };
    std::string bad;
    for (const auto& t : table) {
        *t.slot = sym(t.name);
        if (!*t.slot) { if (!bad.empty()) bad += ", "; bad += t.name; }
    }
    g.pipeline_start_with_config_and_callback =
        reinterpret_cast<decltype(g.pipeline_start_with_config_and_callback)>(
            sym("rs2_pipeline_start_with_config_and_callback"));
    g.supports_frame_metadata = reinterpret_cast<decltype(g.supports_frame_metadata)>(
        sym("rs2_supports_frame_metadata"));
    g.get_frame_metadata = reinterpret_cast<decltype(g.get_frame_metadata)>(
        sym("rs2_get_frame_metadata"));
    g.get_extrinsics = reinterpret_cast<decltype(g.get_extrinsics)>(
        sym("rs2_get_extrinsics"));
    if (!bad.empty()) { if (missing) *missing = bad; return false; }
    return true;
}

}  // namespace

bool loaded() { return g_handle != nullptr; }
const std::string& libraryPath() { return g_path; }
int apiVersion() { return g_api; }
std::string versionString() {
    if (!g_handle) return "";
    return std::to_string(g_api / 10000) + "." + std::to_string((g_api / 100) % 100) + "." +
           std::to_string(g_api % 100);
}

bool load(std::string* err) {
    if (g_handle) return true;
    std::string tried;

    // Fixed list first (cheap, and the bare name lets the OS loader do its own
    // search), then anything the filesystem hunt turns up.
    std::vector<std::string> all;
    for (const char* c : kCandidates) all.push_back(c);
    for (const std::string& c : globCandidates()) all.push_back(c);

    for (const std::string& cand : all) {
        void* h = openLib(cand.c_str());
        if (!h) {
            if (!tried.empty()) tried += "\n";
            tried += "  " + cand;
            continue;
        }
        g_handle = h;
        std::string missing;
        if (!resolveAll(&missing)) {
            g_handle = nullptr;
            if (err)
                *err = std::string("loaded ") + cand +
                       " but it is missing symbols: " + missing +
                       "\n  (is it really librealsense?)";
            return false;
        }
        g_path = cand;
        // Ask the LIBRARY what version it is and hand that straight back to it.
        // Compiling a version number in is how a working install gets rejected
        // for being a different point release than the build machine had.
        Err e;
        g_api = g.get_api_version(&e);
        return true;
    }
    if (err)
        *err = "could not load librealsense. Tried:\n" + tried +
               "\n  If the SDK or the Viewer is installed, the library exists -- "
               "put its folder on PATH, or copy realsense2.dll beside the exe.";
    return false;
}

// ---------------------------------------------------------------------------
struct Pipeline::Inbox {
    std::mutex m;
    std::condition_variable cv;
    void* frameset = nullptr;            // owned; replaced when nobody took it
    std::vector<Motion> motion;
    ~Inbox() { if (frameset) g.release_frame(frameset); }
};

namespace {
int streamOf(void* f) {
    Err ep;
    const void* sp = g.get_frame_stream_profile(f, &ep);
    if (ep.bad() || !sp) return -1;
    int st = -1, fmt = 0, idx = 0, uid = 0, rate = 0;
    Err ed;
    g.get_stream_profile_data(sp, &st, &fmt, &idx, &uid, &rate, &ed);
    return ed.bad() ? -1 : st;
}
bool motionOf(void* f, int st, Pipeline::Motion& m) {
    Err em;
    const void* d = g.get_frame_data(f, &em);
    if (em.bad() || !d) return false;
    const float* v = static_cast<const float*>(d);
    Err et;
    const double ts = g.get_frame_timestamp(f, &et);
    m = {st == STREAM_GYRO, v[0], v[1], v[2], et.bad() ? 0.0 : ts};
    return true;
}
}  // namespace

// On the SDK's threads: a few copies under a lock, and nothing that waits.
void Pipeline::onFrame(void* frame, void* user) {
    Inbox& in = *static_cast<Inbox*>(user);
    const int st = streamOf(frame);
    if (st == STREAM_GYRO || st == STREAM_ACCEL) {
        Motion m;
        if (motionOf(frame, st, m)) {
            std::lock_guard<std::mutex> lk(in.m);
            if (in.motion.size() >= 4000) in.motion.erase(in.motion.begin(), in.motion.begin() + 2000);
            in.motion.push_back(m);
        }
        g.release_frame(frame);
        return;
    }
    void* old;
    {
        std::lock_guard<std::mutex> lk(in.m);
        old = in.frameset;               // only the newest is worth mapping
        in.frameset = frame;
    }
    in.cv.notify_one();
    if (old) g.release_frame(old);
}

bool Pipeline::start(int width, int height, int fps,
                     bool wantIR, bool wantIMU, bool wantIR2,
                     bool wantColor, int colorW, int colorH) {
    if (!load(&err_)) return false;
    stop();
    haveColorCal_ = false;

    Err e;
    ctx_ = g.create_context(g_api, &e);
    if (e.bad() || !ctx_) { err_ = "create_context: " + e.msg(); return false; }

    Err e2;
    pipe_ = g.create_pipeline(ctx_, &e2);
    if (e2.bad() || !pipe_) { err_ = "create_pipeline: " + e2.msg(); stop(); return false; }

    Err e3;
    void* cfg = g.create_config(&e3);
    if (e3.bad() || !cfg) { err_ = "create_config: " + e3.msg(); stop(); return false; }

    Err e4;
    g.config_enable_stream(cfg, STREAM_DEPTH, 0, width, height, FORMAT_Z16, fps, &e4);
    if (e4.bad()) { err_ = "enable_stream: " + e4.msg(); g.delete_config(cfg); stop(); return false; }

    // OPTIONAL STREAMS, EACH IN ITS OWN ATTEMPT. A D435 without the i has no
    // motion sensor, and a USB 2 link will refuse the extra bandwidth -- in
    // both cases the correct outcome is depth without the extra, not a dead
    // camera. So a failure here is recorded and swallowed.
    haveIR_ = false; haveIMU_ = false; haveIR2_ = false;
    if (wantIR) {
        Err ei;
        // Index 1 is the LEFT imager. Depth is computed in its frame, so it is
        // the one already registered with depth; index 2 would need alignment.
        g.config_enable_stream(cfg, STREAM_INFRARED, 1, width, height,
                               FORMAT_Y8, fps, &ei);
        haveIR_ = !ei.bad();
    }
    if (wantIR && wantIR2 && haveIR_) {
        Err ei2;
        g.config_enable_stream(cfg, STREAM_INFRARED, 2, width, height,
                               FORMAT_Y8, fps, &ei2);
        haveIR2_ = !ei2.bad();
    }
    if (wantIMU) {
        Err eg, ea;
        // Motion streams carry no resolution. Rate 0 asks for the device
        // default, which avoids guessing at a value the firmware may not offer.
        g.config_enable_stream(cfg, STREAM_GYRO,  0, 0, 0, FORMAT_MOTION_XYZ32F, 0, &eg);
        g.config_enable_stream(cfg, STREAM_ACCEL, 0, 0, 0, FORMAT_MOTION_XYZ32F, 0, &ea);
        haveIMU_ = !eg.bad() && !ea.bad();
    }

    haveColor_ = false;
    if (wantColor) {
        Err ec;
        g.config_enable_stream(cfg, STREAM_COLOR, 0, colorW, colorH, FORMAT_BGR8, fps, &ec);
        haveColor_ = !ec.bad();
    }

    Err e5;
    if (g.pipeline_start_with_config_and_callback) {
        cb_ = std::make_shared<Inbox>();
        profile_ = g.pipeline_start_with_config_and_callback(pipe_, cfg, &Pipeline::onFrame, cb_.get(), &e5);
    } else {
        profile_ = g.pipeline_start_with_config(pipe_, cfg, &e5);
    }
    g.delete_config(cfg);
    if ((e5.bad() || !profile_) && haveColor_) {
        // THE COLOUR STREAM MUST NOT COST DEPTH. The request above cannot fail
        // on its own -- the device refuses at start, usually for bandwidth on
        // a USB 2 link. Start again without it.
        std::string first = e5.msg();
        if (profile_) { g.delete_pipeline_profile(profile_); profile_ = nullptr; }
        const bool ok = start(width, height, fps, wantIR, wantIMU, wantIR2, false);
        if (ok) err_ = "colour stream refused (" + first + "); running without it";
        return ok;
    }
    if (e5.bad() || !profile_) {
        err_ = "start: " + e5.msg();
        stop();
        return false;
    }

    // Depth scale and the emitter both live on the DEPTH SENSOR, which has to
    // be picked out of the device's sensor list -- there is no first_depth_sensor
    // in the C API, that is a convenience of the C++ and Python wrappers.
    Err e6;
    void* dev = g.pipeline_profile_get_device(profile_, &e6);
    if (!e6.bad() && dev) {
        Err e7;
        void* list = g.query_sensors(dev, &e7);
        if (!e7.bad() && list) {
            Err e8;
            const int n = g.get_sensors_count(list, &e8);
            for (int i = 0; i < n && !sensor_; ++i) {
                Err e9;
                void* s = g.create_sensor(list, i, &e9);
                if (e9.bad() || !s) continue;
                Err e10;
                if (g.is_sensor_extendable_to(s, EXTENSION_DEPTH_SENSOR, &e10) &&
                    !e10.bad()) {
                    sensor_ = s;
                } else {
                    g.delete_sensor(s);
                }
            }
            g.delete_sensor_list(list);
        }
        g.delete_device(dev);
    }
    if (sensor_) {
        Err e11;
        const float sc = g.get_depth_scale(sensor_, &e11);
        if (!e11.bad() && sc > 0.f) depthScale_ = sc;
    }
    err_.clear();
    return true;
}

void Pipeline::stop() {
    if (sensor_)  { g.delete_sensor(sensor_); sensor_ = nullptr; }
    if (profile_) { g.delete_pipeline_profile(profile_); profile_ = nullptr; }
    if (pipe_) {
        Err e;
        g.pipeline_stop(pipe_, &e);
        g.delete_pipeline(pipe_);
        pipe_ = nullptr;
    }
    cb_.reset();                         // after the stop: no callback can be running
    if (ctx_) { g.delete_context(ctx_); ctx_ = nullptr; }
}

bool Pipeline::setEmitter(bool on) {
    if (!sensor_) return false;
    Err e;
    if (!g.supports_option(sensor_, OPTION_EMITTER_ENABLED, &e) || e.bad()) return false;
    Err e2;
    g.set_option(sensor_, OPTION_EMITTER_ENABLED, on ? 1.f : 0.f, &e2);
    return !e2.bad();
}

bool Pipeline::setEmitterStrobe(bool on) {
    if (!sensor_) return false;
    Err e;
    if (!g.supports_option(sensor_, OPTION_EMITTER_ON_OFF, &e) || e.bad()) return false;
    if (on) setEmitter(true);            // strobe needs the emitter enabled at all
    Err e2;
    g.set_option(sensor_, OPTION_EMITTER_ON_OFF, on ? 1.f : 0.f, &e2);
    return !e2.bad();
}

std::string Pipeline::deviceInfo(int info) const {
    if (!profile_) return "";
    Err e;
    void* dev = g.pipeline_profile_get_device(profile_, &e);
    if (e.bad() || !dev) return "";
    Err e2;
    const char* s = g.get_device_info(dev, info, &e2);
    std::string out = (!e2.bad() && s) ? s : "";
    g.delete_device(dev);
    return out;
}

bool Pipeline::waitDepth(std::vector<uint16_t>& out, int& w, int& h, int timeoutMs) {
    return waitFrames(out, w, h, nullptr, nullptr, timeoutMs);
}

bool Pipeline::waitFrames(std::vector<uint16_t>& out, int& w, int& h,
                          std::vector<uint8_t>* ir, std::vector<Motion>* motion,
                          int timeoutMs, std::vector<uint8_t>* ir2, ColorFrame* color) {
    if (!pipe_) { err_ = "pipeline not started"; return false; }
    void* fs = nullptr;
    if (cb_) {
        std::unique_lock<std::mutex> lk(cb_->m);
        if (!cb_->cv.wait_for(lk, std::chrono::milliseconds(timeoutMs), [&] { return cb_->frameset != nullptr; })) {
            err_ = "no frame from the camera for " + std::to_string(timeoutMs) + " ms";
            return false;
        }
        std::swap(fs, cb_->frameset);
        if (motion) motion->insert(motion->end(), cb_->motion.begin(), cb_->motion.end());
        if (motion) cb_->motion.clear();
    } else {
        Err e;
        fs = g.pipeline_wait_for_frames(pipe_, unsigned(timeoutMs), &e);
        if (e.bad() || !fs) { err_ = "wait_for_frames: " + e.msg(); return false; }
    }

    Err e2;
    const int n = g.embedded_frames_count(fs, &e2);
    bool got = false;
    const void* irProf[3] = {nullptr, nullptr, nullptr};   // for the extrinsics
    const void* depthProf = nullptr;
    const void* colorProf = nullptr;
    for (int i = 0; i < n; ++i) {
        Err e3;
        void* f = g.extract_frame(fs, i, &e3);
        if (e3.bad() || !f) continue;

        // WHICH STREAM IS THIS? Asking the profile is the only reliable answer:
        // classifying by size would confuse a Y8 infrared frame with nothing in
        // particular, and motion frames have no width at all.
        int st = -1, fmt = 0, idx = 0, uid = 0, rate = 0;
        { Err ep;
          const void* sp = g.get_frame_stream_profile(f, &ep);
          if (!ep.bad() && sp) {
              Err ed;
              g.get_stream_profile_data(sp, &st, &fmt, &idx, &uid, &rate, &ed);
              if (ed.bad()) st = -1;
          } }

        if (motion && (st == STREAM_GYRO || st == STREAM_ACCEL)) {
            Motion m;
            if (motionOf(f, st, m)) motion->push_back(m);
            g.release_frame(f);
            continue;
        }

        if (st == STREAM_INFRARED && idx == 2) {
            // The RIGHT imager. Kept apart from index 1: they share a stream
            // type, and copying both into one buffer would hand the tracker
            // whichever arrived last.
            if (ir2) {
                Err ew, eh2, em;
                const int iw = g.get_frame_width(f, &ew), ih = g.get_frame_height(f, &eh2);
                const void* d = g.get_frame_data(f, &em);
                if (!ew.bad() && !eh2.bad() && !em.bad() && d && iw > 0 && ih > 0) {
                    ir2->resize(size_t(iw) * ih);
                    std::memcpy(ir2->data(), d, ir2->size());
                }
            }
            Err ep; irProf[2] = g.get_frame_stream_profile(f, &ep);
            if (ep.bad()) irProf[2] = nullptr;
            g.release_frame(f);
            continue;
        }
        if (st == STREAM_COLOR) {
            if (color) {
                Err ew, eh2, em;
                const int cw = g.get_frame_width(f, &ew), ch = g.get_frame_height(f, &eh2);
                const void* d = g.get_frame_data(f, &em);
                if (!ew.bad() && !eh2.bad() && !em.bad() && d && cw > 0 && ch > 0) {
                    color->bgr.resize(size_t(cw) * ch * 3);
                    std::memcpy(color->bgr.data(), d, color->bgr.size());
                    color->w = cw; color->h = ch;
                }
            }
            Err ep; colorProf = g.get_frame_stream_profile(f, &ep);
            if (ep.bad()) colorProf = nullptr;
            g.release_frame(f);
            continue;
        }
        if (ir && st == STREAM_INFRARED) {
            Err ew, eh2, em;
            const int iw = g.get_frame_width(f, &ew), ih = g.get_frame_height(f, &eh2);
            const void* d = g.get_frame_data(f, &em);
            if (!ew.bad() && !eh2.bad() && !em.bad() && d && iw > 0 && ih > 0) {
                ir->resize(size_t(iw) * ih);
                std::memcpy(ir->data(), d, ir->size());
            }
            Err et;
            const double ts = g.get_frame_timestamp ? g.get_frame_timestamp(f, &et) : -1.0;
            lastIrMs_ = et.bad() ? -1.0 : ts;
            Err ep; irProf[1] = g.get_frame_stream_profile(f, &ep);
            if (ep.bad()) irProf[1] = nullptr;

            lastIrEmitter_ = -1;
            if (g.supports_frame_metadata && g.get_frame_metadata) {
                for (int key : {int(METADATA_EMITTER_MODE), int(METADATA_LASER_POWER_MODE)}) {
                    Err es;
                    if (!g.supports_frame_metadata(f, key, &es) || es.bad()) continue;
                    Err ev;
                    const long long v = g.get_frame_metadata(f, key, &ev);
                    if (!ev.bad()) { lastIrEmitter_ = v != 0 ? 1 : 0; break; }
                }
            }
            g.release_frame(f);
            continue;
        }

        if (got || (st != -1 && st != STREAM_DEPTH)) { g.release_frame(f); continue; }

        Err e4, e5;
        const int fw = g.get_frame_width(f, &e4), fh = g.get_frame_height(f, &e5);
        if (!e4.bad() && !e5.bad() && fw > 0 && fh > 0) {
            Err e6;
            const void* data = g.get_frame_data(f, &e6);
            if (!e6.bad() && data) {
                w = fw; h = fh;
                out.resize(size_t(fw) * fh);
                std::memcpy(out.data(), data, out.size() * sizeof(uint16_t));
                // Intrinsics come from THIS frame's profile, so they always
                // describe the stream actually being delivered rather than the
                // one that was requested -- which differ whenever the device
                // substitutes a mode, as a USB 2 link routinely does.
                Err e7;
                const void* sp = g.get_frame_stream_profile(f, &e7);
                if (!e7.bad() && sp) {
                    Err e8;
                    g.get_video_stream_intrinsics(sp, &intr_, &e8);
                    depthProf = sp;
                }
                Err et;
                const double ts = g.get_frame_timestamp ? g.get_frame_timestamp(f, &et) : -1.0;
                lastDepthMs_ = et.bad() ? -1.0 : ts;
                got = true;
            }
        }
        g.release_frame(f);
    }
    // THE BASELINE from the device's own calibration, once: IR1 -> IR2 is a
    // pure translation along x for the rectified pair. Profiles belong to the
    // pipeline, not the frame, so they outlive the release above.
    if (!haveBaseline_ && irProf[1] && irProf[2] && g.get_extrinsics) {
        float ex[12] = {0};
        Err ee;
        g.get_extrinsics(irProf[1], irProf[2], ex, &ee);
        const float b = std::fabs(ex[9]);
        if (!ee.bad() && b > 0.01f && b < 0.5f) { baseline_ = b; haveBaseline_ = true; }
    }
    // THE COLOUR CALIBRATION, once: the RGB camera's intrinsics and the
    // depth -> colour extrinsics, both from the device -- nothing assumed.
    if (!haveColorCal_ && depthProf && colorProf && g.get_extrinsics) {
        Err ei, ee;
        g.get_video_stream_intrinsics(colorProf, &colorIntr_, &ei);
        g.get_extrinsics(depthProf, colorProf, d2c_, &ee);
        haveColorCal_ = !ei.bad() && !ee.bad() && colorIntr_.fx > 0.f;
    }
    g.release_frame(fs);
    if (!got) err_ = "frameset contained no usable depth frame";
    return got;
}

bool Pipeline::colorCalibration(Intrinsics& colorIntr, float depthToColor[12]) const {
    if (!haveColorCal_) return false;
    colorIntr = colorIntr_;
    for (int i = 0; i < 12; ++i) depthToColor[i] = d2c_[i];
    return true;
}

}  // namespace rsdyn
