#include "fiducial.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace fid {

namespace {

constexpr float kBlack = 0.06f, kWhite = 0.85f;

// Inner-grid bit (r, c) of a marker's code, 1 = black.
int codeBit(const MarkerDef& m, int r, int c) {
    const int n = m.cells - 2;
    const int idx = r * n + c;
    return int((m.code >> (n * n - 1 - idx)) & 1u);
}

bool inHole(const MarkerDef& m, int r, int c) {
    if (m.hole <= 0) return false;
    const int n = m.cells - 2, lo = (n - m.hole) / 2, hi = lo + m.hole;
    return r >= lo && r < hi && c >= lo && c < hi;
}

// The code rotated k quarter-turns CLOCKWISE: rot(g)[r][c] = g[n-1-c][r],
// which takes the top-left cell to the top-right.
int rotatedBit(const MarkerDef& m, int k, int r, int c) {
    const int n = m.cells - 2;
    for (int i = 0; i < k; ++i) {
        const int r0 = n - 1 - c, c0 = r;
        r = r0;
        c = c0;
    }
    return codeBit(m, r, c);
}

cv::Point2f lineCross(cv::Point2f a, cv::Point2f b, cv::Point2f c, cv::Point2f d) {
    const cv::Point2f r = b - a, s = d - c;
    const float den = r.x * s.y - r.y * s.x;
    if (std::fabs(den) < 1e-9f) return 0.25f * (a + b + c + d);
    const float t = ((c.x - a.x) * s.y - (c.y - a.y) * s.x) / den;
    return a + t * r;
}

// Try one quad (clockwise in the image, TL TR BR BL of the warp) as marker m.
bool decode(const cv::Mat& grey, const std::vector<cv::Point2f>& q, const MarkerDef& m, Detection& out) {
    constexpr int k = 10;                         // px per cell in the canonical view
    const int W = m.cells * k;
    const cv::Point2f dst[4] = {{0.f, 0.f}, {float(W), 0.f}, {float(W), float(W)}, {0.f, float(W)}};
    const cv::Point2f src[4] = {q[0], q[1], q[2], q[3]};
    cv::Mat w;
    cv::warpPerspective(grey, w, cv::getPerspectiveTransform(src, dst), cv::Size(W, W), cv::INTER_LINEAR,
                        cv::BORDER_REPLICATE);
    std::vector<float> mean(size_t(m.cells * m.cells));
    float lo = 1e9f, hi = -1e9f;
    for (int r = 0; r < m.cells; ++r)
        for (int c = 0; c < m.cells; ++c) {
            const cv::Rect cell(c * k + k / 4, r * k + k / 4, k / 2, k / 2);
            // In LOG brightness: a wall's shadow MULTIPLIES the light, so a
            // shaded white cell and a lit black one are a ratio apart that is
            // still far smaller than white/black (~14x) -- one threshold in
            // log space splits both, where one in linear space reads shaded
            // white as black.
            const float v = std::log(std::max(1.0f, float(cv::mean(w(cell))[0])));
            mean[size_t(r * m.cells + c)] = v;
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
    if (hi - lo < 1.0f) return false;             // under ~2.7x contrast: not a marker
    // The threshold between the two clusters of cell means (Otsu on few values).
    float thr = 0.5f * (lo + hi);
    for (int it = 0; it < 5; ++it) {
        double sa = 0, sb = 0;
        int na = 0, nb = 0;
        for (float v : mean) (v < thr ? (sa += v, ++na) : (sb += v, ++nb));
        if (!na || !nb) break;
        thr = float(0.5 * (sa / na + sb / nb));
    }
    // The border must be black.
    int borderWhite = 0;
    for (int r = 0; r < m.cells; ++r)
        for (int c = 0; c < m.cells; ++c)
            if ((r == 0 || c == 0 || r == m.cells - 1 || c == m.cells - 1) && mean[size_t(r * m.cells + c)] > thr)
                ++borderWhite;
    if (borderWhite > 1) return false;
    // The code, against each of its four rotations.
    const int n = m.cells - 2;
    int best = 1 << 20, bestK = -1, second = 1 << 20;
    for (int rk = 0; rk < 4; ++rk) {
        int err = 0;
        for (int r = 0; r < n; ++r)
            for (int c = 0; c < n; ++c) {
                // The hole is the same cells in every rotation (it is centred).
                if (inHole(m, r, c)) continue;
                const int obs = mean[size_t((r + 1) * m.cells + (c + 1))] < thr ? 1 : 0;
                if (obs != rotatedBit(m, rk, r, c)) ++err;
            }
        if (err < best) { second = best; best = err; bestK = rk; }
        else if (err < second) second = err;
    }
    if (best > m.maxBitErrors || second - best < 3) return false;
    out.id = m.id;
    out.bitErrors = best;
    // Seen as the code turned bestK quarter-turns clockwise: the marker's own
    // corner i sits at the warp's corner (i + bestK) % 4.
    for (int i = 0; i < 4; ++i) out.corners[i] = q[size_t((i + bestK) % 4)];
    return true;
}

float bilinear(const cv::Mat& g, float x, float y) {
    const int x0 = int(std::floor(x)), y0 = int(std::floor(y));
    if (x0 < 0 || y0 < 0 || x0 + 1 >= g.cols || y0 + 1 >= g.rows) return -1.f;
    const float fx = x - float(x0), fy = y - float(y0);
    const uint8_t* r0 = g.ptr<uint8_t>(y0);
    const uint8_t* r1 = g.ptr<uint8_t>(y0 + 1);
    return (1 - fy) * ((1 - fx) * r0[x0] + fx * r0[x0 + 1]) + fy * ((1 - fx) * r1[x0] + fx * r1[x0 + 1]);
}

// THE CORNERS FROM THE EDGES. A corner is a few pixels; an edge is the whole
// side. Where a wall's shadow crosses a corner, the corner itself walks (4 cm
// at 1.7 m on one OpenCV build), but most of each edge is still a clean
// dark-inside / bright-outside step. So: along each side, find that step on
// many short profiles across it, fit a line through them (robustly), and take
// the corners as the lines' intersections. A shadow's edge steps the OTHER way
// (bright to dark going outward) and is not picked.
void refineEdges(const cv::Mat& g, Detection& d) {
    cv::Vec4f ln[4];
    bool ok[4] = {};
    float side = 0.f;
    for (int i = 0; i < 4; ++i) side += float(cv::norm(d.corners[i] - d.corners[(i + 1) % 4]));
    side *= 0.25f;
    const float reach = std::max(1.5f, std::min(4.f, side / 40.f));
    for (int i = 0; i < 4; ++i) {
        const cv::Point2f a = d.corners[i], b = d.corners[(i + 1) % 4];
        const float len = float(cv::norm(b - a));
        if (len < 8.f) continue;
        const cv::Point2f dir = (b - a) * (1.f / len);
        const cv::Point2f out(dir.y, -dir.x);       // clockwise corners: this points outward
        const int n = std::max(8, std::min(40, int(len / 3.f)));
        std::vector<cv::Point2f> pts;
        for (int k = 0; k < n; ++k) {
            const float t = 0.12f + 0.76f * float(k) / float(n - 1);
            const cv::Point2f p = a + (b - a) * t;
            float best = 0.f, bestS = 0.f, dm = 0.f, dp = 0.f;
            for (float s = -reach; s <= reach + 1e-3f; s += 0.5f) {
                const float lo = bilinear(g, p.x + (s - 0.5f) * out.x, p.y + (s - 0.5f) * out.y);
                const float hi = bilinear(g, p.x + (s + 0.5f) * out.x, p.y + (s + 0.5f) * out.y);
                if (lo < 0.f || hi < 0.f) continue;
                const float dv = hi - lo;                 // dark inside -> bright outside
                if (dv > best) { best = dv; bestS = s; }
            }
            if (best < 12.f) continue;
            // Sub-sample: a parabola through the step's neighbours.
            auto D = [&](float s) {
                const float lo = bilinear(g, p.x + (s - 0.5f) * out.x, p.y + (s - 0.5f) * out.y);
                const float hi = bilinear(g, p.x + (s + 0.5f) * out.x, p.y + (s + 0.5f) * out.y);
                return (lo < 0.f || hi < 0.f) ? 0.f : hi - lo;
            };
            dm = D(bestS - 0.5f);
            dp = D(bestS + 0.5f);
            const float den = dm - 2.f * best + dp;
            const float off = std::fabs(den) > 1e-3f ? std::max(-0.5f, std::min(0.5f, 0.5f * (dm - dp) / den)) * 0.5f : 0.f;
            pts.push_back(p + out * (bestS + off));
        }
        if (pts.size() < 6) continue;
        cv::fitLine(pts, ln[i], cv::DIST_HUBER, 0, 0.01, 0.01);
        ok[i] = true;
    }
    cv::Point2f nc[4];
    for (int i = 0; i < 4; ++i) {
        const int e0 = (i + 3) % 4, e1 = i;        // corner i: where edge (i-1 -> i) meets edge (i -> i+1)
        if (!ok[e0] || !ok[e1]) return;
        const cv::Point2f p0(ln[e0][2], ln[e0][3]), v0(ln[e0][0], ln[e0][1]);
        const cv::Point2f p1(ln[e1][2], ln[e1][3]), v1(ln[e1][0], ln[e1][1]);
        nc[i] = lineCross(p0, p0 + v0, p1, p1 + v1);
        if (cv::norm(nc[i] - d.corners[i]) > 0.1f * side) return;   // not the same corner: keep the old
    }
    for (int i = 0; i < 4; ++i) d.corners[i] = nc[i];
}

}  // namespace

PadLayout defaultPad() {
    PadLayout p;
    p.padM = 1.4f;
    MarkerDef big;
    big.id = 0;
    big.cells = 8;
    big.code = 0x43d8b166dull;
    big.hole = 2;
    big.sizeM = 1.2f;
    big.maxBitErrors = 2;
    MarkerDef small;
    small.id = 1;
    small.cells = 6;
    small.code = 0xf85ull;
    small.sizeM = 0.24f;
    small.maxBitErrors = 0;
    p.markers = {big, small};
    return p;
}

float padAlbedo(const PadLayout& pad, float x, float y) {
    if (std::fabs(x) > 0.5f * pad.padM || std::fabs(y) > 0.5f * pad.padM) return -1.f;
    // Smallest first: a nested marker covers its host's hole.
    std::vector<const MarkerDef*> ms;
    for (const MarkerDef& m : pad.markers) ms.push_back(&m);
    std::sort(ms.begin(), ms.end(), [](const MarkerDef* a, const MarkerDef* b) { return a->sizeM < b->sizeM; });
    for (const MarkerDef* m : ms) {
        const float h = 0.5f * m->sizeM;
        if (std::fabs(x - m->cx) >= h || std::fabs(y - m->cy) >= h) continue;
        const float cs = m->sizeM / float(m->cells);
        const int c = std::min(m->cells - 1, int((x - (m->cx - h)) / cs));
        const int r = std::min(m->cells - 1, int(((m->cy + h) - y) / cs));
        if (r == 0 || c == 0 || r == m->cells - 1 || c == m->cells - 1) return kBlack;
        if (inHole(*m, r - 1, c - 1)) return kWhite;   // nothing smaller covered it
        return codeBit(*m, r - 1, c - 1) ? kBlack : kWhite;
    }
    return kWhite;
}

cv::Mat drawPad(const PadLayout& pad, int px) {
    cv::Mat out(px, px, CV_8U);
    const float s = pad.padM / float(px);
    for (int i = 0; i < px; ++i)
        for (int j = 0; j < px; ++j) {
            const float a = padAlbedo(pad, -0.5f * pad.padM + (j + 0.5f) * s, 0.5f * pad.padM - (i + 0.5f) * s);
            out.at<uint8_t>(i, j) = uint8_t(std::lround(std::max(0.f, a) * 255.f));
        }
    return out;
}

std::vector<Detection> detect(const cv::Mat& in, const PadLayout& pad, const DetectParams& dp) {
    cv::Mat grey;
    if (in.type() == CV_8U) grey = in;
    else if (in.type() == CV_32F) in.convertTo(grey, CV_8U, 255.0);
    else if (in.channels() == 3) cv::cvtColor(in, grey, cv::COLOR_BGR2GRAY);
    else in.convertTo(grey, CV_8U);
    std::vector<Detection> found;
    const int minDim = std::min(grey.rows, grey.cols);
    for (int block : dp.blocks) {
        if (block >= minDim) block = (minDim - 1) | 1;
        if (block < 3) continue;
        cv::Mat bin;
        cv::adaptiveThreshold(grey, bin, 255, cv::ADAPTIVE_THRESH_MEAN_C, cv::THRESH_BINARY_INV, block, 7);
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(bin, contours, cv::RETR_LIST, cv::CHAIN_APPROX_NONE);
        for (const auto& ct : contours) {
            if (int(ct.size()) < 4 * dp.minSidePx) continue;
            const double per = cv::arcLength(ct, true);
            std::vector<cv::Point> ap;
            cv::approxPolyDP(ct, ap, dp.polyEps * per, true);
            if (ap.size() != 4 || !cv::isContourConvex(ap)) continue;
            std::vector<cv::Point2f> q(4);
            bool edge = false;
            float minSide = 1e9f;
            for (int i = 0; i < 4; ++i) {
                q[size_t(i)] = cv::Point2f(ap[size_t(i)]);
                if (ap[size_t(i)].x <= 1 || ap[size_t(i)].y <= 1 || ap[size_t(i)].x >= grey.cols - 2 ||
                    ap[size_t(i)].y >= grey.rows - 2)
                    edge = true;
            }
            if (edge) continue;
            for (int i = 0; i < 4; ++i) minSide = std::min(minSide, float(cv::norm(q[size_t(i)] - q[size_t((i + 1) % 4)])));
            if (minSide < float(dp.minSidePx)) continue;
            // Clockwise in the image (y down): TL -> TR -> BR turns positive.
            const cv::Point2f a = q[1] - q[0], b = q[2] - q[1];
            if (a.x * b.y - a.y * b.x < 0.f) std::reverse(q.begin(), q.end());
            // Corners to the subpixel, on the image itself.
            // The window stays inside one cell of the finer grid (8 cells a
            // side): wider, it reaches the code's own inner corners and the
            // refined corner walks onto them (3-5 px, seen at 2-4 m).
            const int win = std::max(1, std::min(6, int(minSide / 24.f)));
            cv::cornerSubPix(grey, q, cv::Size(win, win), cv::Size(-1, -1),
                             cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 20, 0.02));
            for (const MarkerDef& m : pad.markers) {
                Detection d;
                if (!decode(grey, q, m, d)) continue;
                refineEdges(grey, d);
                d.centre = lineCross(d.corners[0], d.corners[2], d.corners[1], d.corners[3]);
                float s = 0.f;
                for (int i = 0; i < 4; ++i) s += float(cv::norm(d.corners[i] - d.corners[(i + 1) % 4]));
                d.sidePx = 0.25f * s;
                // The same marker from another threshold window: keep one.
                bool dup = false;
                for (Detection& o : found)
                    if (o.id == d.id && cv::norm(o.centre - d.centre) < 0.2f * std::max(o.sidePx, d.sidePx)) {
                        if (d.bitErrors < o.bitErrors) o = d;
                        dup = true;
                        break;
                    }
                if (!dup) found.push_back(d);
                break;
            }
        }
    }
    return found;
}

PadFix padFix(const std::vector<Detection>& dets, const PadLayout& pad, float fx) {
    PadFix f;
    // THE HAND-OVER. From high up only the big marker is readable; close in
    // its corners crowd the frame's edges and the walls' shadows (at 1.1 m it
    // put the centre 5 cm out), while the small one sits compact in the
    // middle. So the SMALLEST marker seen at least kTrustPx across is used,
    // else the largest seen.
    constexpr float kTrustPx = 40.f;
    const Detection* best = nullptr;
    const MarkerDef* def = nullptr;
    for (const Detection& d : dets)
        for (const MarkerDef& m : pad.markers) {
            if (m.id != d.id) continue;
            bool better;
            if (!best) better = true;
            else if (d.sidePx >= kTrustPx && best->sidePx >= kTrustPx) better = m.sizeM < def->sizeM;
            else better = d.sidePx > best->sidePx;
            if (better) { best = &d; def = &m; }
        }
    if (!best) return f;
    const float h = 0.5f * def->sizeM;
    const cv::Point2f metric[4] = {{def->cx - h, def->cy + h}, {def->cx + h, def->cy + h},
                                   {def->cx + h, def->cy - h}, {def->cx - h, def->cy - h}};
    const cv::Mat H = cv::getPerspectiveTransform(metric, best->corners);
    std::vector<cv::Point2f> pts = {{0.f, 0.f}, {0.f, 0.1f}}, img;
    cv::perspectiveTransform(pts, img, H);
    f.ok = true;
    f.id = best->id;
    f.centre = img[0];
    const cv::Point2f north = img[1] - img[0];
    f.padNorthDeg = float(std::atan2(north.x, -north.y) * 180.0 / 3.14159265358979);
    f.sidePx = best->sidePx;
    f.distM = fx > 0.f ? fx * def->sizeM / best->sidePx : -1.f;
    return f;
}

}  // namespace fid
