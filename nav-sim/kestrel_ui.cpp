#include "kestrel_ui.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <mutex>
#include <sstream>
#include <unordered_map>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace kui {
// Generated at build time from fonts/b612_atlas.{png,txt} (embed_file.cmake).
const unsigned char* b612AtlasPngBytes();
std::size_t b612AtlasPngSize();
const unsigned char* b612AtlasTxtBytes();
std::size_t b612AtlasTxtSize();

namespace {

struct Glyph { int x = 0, y = 0, w = 0, h = 0, top = 0, left = 0; float adv = 0; };
struct Font { int asc = 0, desc = 0; std::unordered_map<uint32_t, Glyph> g; };

struct Atlas {
    bool ok = false;
    cv::Mat img;                                       // 8-bit coverage
    std::map<std::pair<int, int>, Font> fonts;         // (face, px)
    std::map<int, std::vector<int>> sizes;             // face -> sizes, ascending
};

int faceIndex(const std::string& n) {
    return n == "sans" ? SANS : n == "sansb" ? SANS_BOLD : n == "mono" ? MONO : n == "monob" ? MONO_BOLD : -1;
}

const Atlas& atlas() {
    static Atlas a;
    static std::once_flag once;
    std::call_once(once, [] {
        if (!b612AtlasPngSize() || !b612AtlasTxtSize()) return;
        const std::vector<uchar> png(b612AtlasPngBytes(), b612AtlasPngBytes() + b612AtlasPngSize());
        a.img = cv::imdecode(png, cv::IMREAD_GRAYSCALE);
        if (a.img.empty()) return;
        std::istringstream in(std::string(reinterpret_cast<const char*>(b612AtlasTxtBytes()), b612AtlasTxtSize()));
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream ls(line);
            std::string kind, face;
            int px = 0;
            ls >> kind >> face >> px;
            const int f = faceIndex(face);
            if (f < 0) continue;
            Font& F = a.fonts[{f, px}];
            if (kind == "m") {
                ls >> F.asc >> F.desc;
                a.sizes[f].push_back(px);
            } else if (kind == "g") {
                uint32_t cp; Glyph g;
                ls >> cp >> g.x >> g.y >> g.w >> g.h >> g.top >> g.left >> g.adv;
                F.g[cp] = g;
            }
        }
        for (auto& kv : a.sizes) std::sort(kv.second.begin(), kv.second.end());
        a.ok = !a.fonts.empty();
    });
    return a;
}

// The size actually drawn for a request: the largest at or below it.
const Font* pick(int px, Face f) {
    const Atlas& a = atlas();
    if (!a.ok) return nullptr;
    const auto it = a.sizes.find(f);
    if (it == a.sizes.end() || it->second.empty()) return nullptr;
    int use = it->second.front();
    for (int s : it->second) if (s <= px) use = s;
    const auto fi = a.fonts.find({f, use});
    return fi == a.fonts.end() ? nullptr : &fi->second;
}

std::vector<uint32_t> decode(const std::string& s) {
    std::vector<uint32_t> out;
    for (size_t i = 0; i < s.size();) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        uint32_t cp = c;
        int n = 0;
        if (c >= 0xF0) { cp = c & 0x07; n = 3; }
        else if (c >= 0xE0) { cp = c & 0x0F; n = 2; }
        else if (c >= 0xC0) { cp = c & 0x1F; n = 1; }
        for (int k = 1; k <= n && i + k < s.size(); ++k) cp = (cp << 6) | (static_cast<unsigned char>(s[i + k]) & 0x3F);
        out.push_back(cp);
        i += size_t(n) + 1;
    }
    return out;
}

const Glyph* glyphOf(const Font& F, uint32_t cp) {
    auto it = F.g.find(cp);
    if (it == F.g.end()) it = F.g.find('?');
    return it == F.g.end() ? nullptr : &it->second;
}

double herscheyScale(int px) { return px / 30.0; }

}  // namespace

bool haveAtlas() { return atlas().ok; }

int width(const std::string& s, int px, Face f) {
    const Font* F = pick(px, f);
    if (!F) {
        int base = 0;
        return cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, herscheyScale(px), 1, &base).width;
    }
    float w = 0;
    for (uint32_t cp : decode(s))
        if (const Glyph* g = glyphOf(*F, cp)) w += g->adv;
    return int(std::lround(w));
}

int capHeight(int px, Face f) {
    const Font* F = pick(px, f);
    if (!F) return int(px * 0.7);
    const Glyph* g = glyphOf(*F, 'H');
    return g ? -g->top : int(px * 0.7);
}

std::string fit(const std::string& s, int maxW, int px, Face f) {
    if (width(s, px, f) <= maxW) return s;
    std::string t = s;
    while (!t.empty()) {
        // drop whole UTF-8 sequences, never half of one
        do { t.pop_back(); } while (!t.empty() && (static_cast<unsigned char>(t.back()) & 0xC0) == 0x80);
        if (!t.empty() && (static_cast<unsigned char>(t.back()) & 0xC0) == 0xC0) t.pop_back();
        if (width(t + "…", px, f) <= maxW) return t + "…";
    }
    return "";
}

int text(cv::Mat& im, const std::string& s, int x, int y, int px, const cv::Scalar& c, Face f, Align al) {
    const int w = width(s, px, f);
    if (al == CENTER) x -= w / 2;
    else if (al == RIGHT) x -= w;
    const Font* F = pick(px, f);
    if (!F) {
        const int th = (f == SANS_BOLD || f == MONO_BOLD) ? 2 : 1;
        cv::putText(im, s, {x, y}, cv::FONT_HERSHEY_SIMPLEX, herscheyScale(px), c, th, cv::LINE_AA);
        return w;
    }
    const cv::Mat& A = atlas().img;
    const int nc = im.channels();
    float pen = float(x);
    for (uint32_t cp : decode(s)) {
        const Glyph* g = glyphOf(*F, cp);
        if (!g) continue;
        const int gx = int(std::lround(pen)) + g->left, gy = y + g->top;
        pen += g->adv;
        if (g->w <= 0 || g->h <= 0) continue;
        const int x0 = std::max(0, gx), y0 = std::max(0, gy);
        const int x1 = std::min(im.cols, gx + g->w), y1 = std::min(im.rows, gy + g->h);
        for (int yy = y0; yy < y1; ++yy) {
            const uchar* src = A.ptr<uchar>(g->y + yy - gy) + g->x;
            uchar* d = im.ptr<uchar>(yy);
            for (int xx = x0; xx < x1; ++xx) {
                const int a = src[xx - gx];
                if (!a) continue;
                uchar* p = d + xx * nc;
                for (int k = 0; k < std::min(nc, 3); ++k)
                    p[k] = uchar((p[k] * (255 - a) + int(c[k]) * a + 127) / 255);
            }
        }
    }
    return w;
}

}  // namespace kui
