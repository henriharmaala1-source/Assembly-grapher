#include "atr.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>

#include <opencv2/imgproc.hpp>
#if KESTREL_HAVE_OBJDETECT
#include <opencv2/objdetect.hpp>
#endif

#include "depth_camera.hpp"

namespace katr {

namespace {
bool isVehicleMat(uint8_t m) {
    return m == sim::M_CAR_RED || m == sim::M_CAR_BLUE || m == sim::M_CAR_WHITE || m == sim::M_CAR_DARK ||
           m == sim::M_TYRE;
}
}  // namespace

double iou(const cv::Rect& a, const cv::Rect& b) {
    const double i = (a & b).area();
    const double u = double(a.area()) + double(b.area()) - i;
    return u > 0 ? i / u : 0.0;
}

// ---------------------------------------------------------------------------
void VehicleIndex::build(const sim::VoxelWorld& w) {
    id_.clear();
    centres_.clear();
    n_ = 0;
    nx_ = w.nx(); ny_ = w.ny();
    auto key = [&](int x, int y, int z) { return (long long)z * nx_ * ny_ + (long long)y * nx_ + x; };
    struct Comp { int x0, y0, z0, x1, y1, z1; double sx = 0, sy = 0, sz = 0; long n = 0; };
    std::vector<Comp> comps;
    auto visit = [&](int x, int y, int z) {
                if (!w.solid(x, y, z) || !isVehicleMat(w.matAt(x, y, z)) || id_.count(key(x, y, z))) return;
                // A new piece: flood it.
                const int id = int(comps.size()) + 1;
                Comp c{x, y, z, x, y, z};
                std::deque<cv::Point3i> q{{x, y, z}};
                id_[key(x, y, z)] = id;
                while (!q.empty()) {
                    const cv::Point3i p = q.front(); q.pop_front();
                    float wx, wy, wz;
                    w.cellCentre(p.x, p.y, p.z, wx, wy, wz);
                    c.sx += wx; c.sy += wy; c.sz += wz; ++c.n;
                    c.x0 = std::min(c.x0, p.x); c.y0 = std::min(c.y0, p.y); c.z0 = std::min(c.z0, p.z);
                    c.x1 = std::max(c.x1, p.x); c.y1 = std::max(c.y1, p.y); c.z1 = std::max(c.z1, p.z);
                    for (int dz = -1; dz <= 1; ++dz)
                        for (int dy = -1; dy <= 1; ++dy)
                            for (int dx = -1; dx <= 1; ++dx) {
                                const int a = p.x + dx, b = p.y + dy, e = p.z + dz;
                                if (!w.solid(a, b, e) || !isVehicleMat(w.matAt(a, b, e))) continue;
                                const long long k = key(a, b, e);
                                if (id_.count(k)) continue;
                                id_[k] = id;
                                q.push_back({a, b, e});
                            }
                }
                comps.push_back(c);
    };
    if (!w.sparse()) {
        for (int z = 0; z < w.nz(); ++z)
            for (int y = 0; y < w.ny(); ++y)
                for (int x = 0; x < w.nx(); ++x) visit(x, y, z);
    } else {
        // A sparse world (a kilometre of country) is mostly empty bricks or
        // bricks of ground: skipped whole.
        const int B = sim::VoxelWorld::BRICK;
        for (int bz = 0; bz * B < w.nz(); ++bz)
            for (int by = 0; by * B < w.ny(); ++by)
                for (int bx = 0; bx * B < w.nx(); ++bx) {
                    bool bv; float bt; uint8_t bm;
                    const int st = w.brickState(bx, by, bz, bv, bt, bm);
                    if (st == 0 || (st == 1 && !isVehicleMat(bm))) continue;
                    for (int z = bz * B; z < std::min(w.nz(), bz * B + B); ++z)
                        for (int y = by * B; y < std::min(w.ny(), by * B + B); ++y)
                            for (int x = bx * B; x < std::min(w.nx(), bx * B + B); ++x) visit(x, y, z);
                }
    }
    // ONE VEHICLE, SEVERAL PIECES: a car's roof sits on a band of glass,
    // which is not car paint, so the flood finds the body and the cabin
    // apart. Pieces whose footprints overlap (2 cells of slack) and that are
    // stacked within 4 cells are one vehicle.
    std::vector<int> root(comps.size());
    for (size_t i = 0; i < root.size(); ++i) root[i] = int(i);
    std::function<int(int)> find = [&](int i) { return root[size_t(i)] == i ? i : root[size_t(i)] = find(root[size_t(i)]); };
    for (size_t i = 0; i < comps.size(); ++i)
        for (size_t j = i + 1; j < comps.size(); ++j) {
            const Comp &a = comps[i], &b = comps[j];
            const bool overlapXY = a.x0 <= b.x1 + 2 && b.x0 <= a.x1 + 2 && a.y0 <= b.y1 + 2 && b.y0 <= a.y1 + 2;
            const bool stacked = a.z0 <= b.z1 + 4 && b.z0 <= a.z1 + 4;
            if (overlapXY && stacked) root[size_t(find(int(i)))] = find(int(j));
        }
    std::map<int, int> vid;                 // root -> vehicle id
    std::vector<Comp> veh;
    for (size_t i = 0; i < comps.size(); ++i) {
        const int r = find(int(i));
        if (!vid.count(r)) { vid[r] = int(veh.size()) + 1; veh.push_back({}); }
        Comp& v = veh[size_t(vid[r] - 1)];
        v.sx += comps[i].sx; v.sy += comps[i].sy; v.sz += comps[i].sz; v.n += comps[i].n;
    }
    for (auto& kv : id_) kv.second = vid[find(kv.second - 1)];
    n_ = int(veh.size());
    for (const Comp& v : veh) centres_.push_back({float(v.sx / v.n), float(v.sy / v.n), float(v.sz / v.n)});
}

int VehicleIndex::idAt(int x, int y, int z) const {
    if (x < 0 || y < 0 || z < 0 || x >= nx_ || y >= ny_) return 0;
    const auto it = id_.find((long long)z * nx_ * ny_ + (long long)y * nx_ + x);
    return it == id_.end() ? 0 : it->second;
}

std::vector<TruthBox> truthVehicles(const sim::VoxelWorld& w, const VehicleIndex& vi, const sim::CamPose& cam,
                                    int W, int H, float hfovDeg, int step, int minPx) {
    sim::CamParams cp;
    cp.width = W; cp.height = H; cp.hfovDeg = hfovDeg; cp.maxRangeM = 60.f;
    const sim::DepthCamera dc(cp);
    std::map<int, TruthBox> boxes;
    for (int v = step / 2; v < H; v += step)
        for (int u = step / 2; u < W; u += step) {
            float dx, dy, dz;
            dc.rayFor(cam, float(u), float(v), dx, dy, dz);
            const float t = w.raycast(cam.e, cam.n, cam.u, dx, dy, dz, 60.f);
            if (t >= 60.f) continue;
            int x, y, z;
            w.worldToCell(cam.e + (t + 0.02f) * dx, cam.n + (t + 0.02f) * dy, cam.u + (t + 0.02f) * dz, x, y, z);
            const int id = vi.idAt(x, y, z);
            if (!id) continue;
            TruthBox& b = boxes[id];
            const cv::Rect px(u - step / 2, v - step / 2, step, step);
            b.box = b.px ? (b.box | px) : px;
            b.px += step * step;
            b.id = id;
        }
    std::vector<TruthBox> out;
    for (auto& kv : boxes)
        if (kv.second.px >= minPx) out.push_back(kv.second);
    return out;
}

// ---------------------------------------------------------------------------
VehicleAtr::~VehicleAtr() {
#if KESTREL_HAVE_OBJDETECT
    delete static_cast<cv::HOGDescriptor*>(hog_);
#endif
}

bool VehicleAtr::loadFile(const std::string& path, std::string& note) {
#if KESTREL_HAVE_OBJDETECT
    auto* h = new cv::HOGDescriptor;
    if (!h->load(path) || h->svmDetector.empty()) {
        delete h;
        note = "cannot read an ATR model from " + path;
        return false;
    }
    delete static_cast<cv::HOGDescriptor*>(hog_);
    hog_ = h;
    ready_ = true;
    note = "vehicle ATR: HOG+SVM, " + std::to_string(h->winSize.width) + "x" + std::to_string(h->winSize.height);
    return true;
#else
    (void)path;
    note = "this build has no OpenCV objdetect: no ATR";
    return false;
#endif
}

bool VehicleAtr::loadBytes(const unsigned char* bytes, size_t size, const char* what, std::string& note) {
#if KESTREL_HAVE_OBJDETECT
    if (size == 0) { note = std::string("this build has no ") + what + " compiled in"; return false; }
    // HOGDescriptor reads only from a FileNode; a memory FileStorage gives one.
    cv::FileStorage fs(std::string(reinterpret_cast<const char*>(bytes), size),
                       cv::FileStorage::READ | cv::FileStorage::MEMORY);
    auto* h = new cv::HOGDescriptor;
    cv::FileNode node = fs.isOpened() ? fs.getFirstTopLevelNode() : cv::FileNode();
    if (!fs.isOpened() || !h->read(node) || h->svmDetector.empty()) {
        delete h;
        note = std::string("the compiled-in ") + what + " does not read";
        return false;
    }
    delete static_cast<cv::HOGDescriptor*>(hog_);
    hog_ = h;
    ready_ = true;
    note = what;
    return true;
#else
    (void)bytes; (void)size; (void)what;
    note = "this build has no OpenCV objdetect: no ATR";
    return false;
#endif
}

bool VehicleAtr::loadBuiltin(std::string& note) {
    return loadBytes(atrModelBytes(), atrModelSize(), "vehicle ATR: HOG+SVM trained on simulated towns", note);
}

bool VehicleAtr::loadBuiltinAerial(std::string& note) {
    return loadBytes(atrAerialModelBytes(), atrAerialModelSize(),
                     "aerial vehicle ATR: HOG+SVM trained on simulated towns from 17-23 m up, 45 deg down", note);
}

std::vector<Detection> VehicleAtr::detect(const cv::Mat& bgr, float hitThreshold, float upscale) const {
    std::vector<Detection> out;
#if KESTREL_HAVE_OBJDETECT
    if (!ready_ || bgr.empty()) return out;
    const auto* h = static_cast<const cv::HOGDescriptor*>(hog_);
    cv::Mat g;
    cv::cvtColor(bgr, g, cv::COLOR_BGR2GRAY);
    if (upscale != 1.f) cv::resize(g, g, {}, upscale, upscale, cv::INTER_LINEAR);
    std::vector<cv::Rect> found;
    std::vector<double> wts;
    h->detectMultiScale(g, found, wts, hitThreshold, cv::Size(8, 8), cv::Size(0, 0), 1.1, 2.0, false);
    for (size_t i = 0; i < found.size(); ++i) {
        const cv::Rect& r = found[i];
        Detection d;
        d.box = cv::Rect(int(r.x / upscale), int(r.y / upscale), int(r.width / upscale), int(r.height / upscale)) &
                cv::Rect(0, 0, bgr.cols, bgr.rows);
        d.score = i < wts.size() ? float(wts[i]) : 0.f;
        out.push_back(d);
    }
    // A BOX INSIDE A BOX: the cabin of a car the window also finds whole. The
    // smaller goes when most of it lies inside the larger.
    std::vector<Detection> kept;
    for (size_t i = 0; i < out.size(); ++i) {
        bool inside = false;
        for (size_t j = 0; j < out.size() && !inside; ++j)
            inside = j != i && out[j].box.area() > out[i].box.area() &&
                     (out[i].box & out[j].box).area() >= 0.6 * out[i].box.area();
        if (!inside) kept.push_back(out[i]);
    }
    out.swap(kept);
#else
    (void)bgr; (void)hitThreshold; (void)upscale;
#endif
    return out;
}

}  // namespace katr
