#pragma once
// A SMALL REMEMBERED MAP, AND THE WAY THROUGH IT. What the depth camera's ring of
// distances has seen for the last tens of metres, on a 0.4 m grid 51 m across that
// moves with the aircraft, in the position estimate's frame; and the shortest way
// over it to a place that is not KNOWN to be blocked.
//
// UNKNOWN IS NOT FREE, and nothing here says it is: unknown ground costs more than
// ground seen free, and the way only says which direction to look in. Every leg is
// still certified by the voxel map before it is flown, and the brake still looks
// ahead. What this ends is guessing: a pocket once seen is not gone into again,
// and a way round is taken because it leads there, not because it was open.
//
// The estimate drifts, so a wall is certain only for a while: seen more than
// staleM of flight ago it can be passed, at a price.
//
// 128 x 128 cells: 160 kB, and one search every couple of seconds.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <utility>
#include <vector>

#include "world_model.hpp"

class LocalRoute {
public:
    static constexpr int N = 128;
    struct Params {
        bool  on       = true;
        float cellM    = 0.4f;
        float rangeM   = 10.f;     // returns farther than this are not marked
        float hardM    = 0.5f;     // nearer a wall than this: no way
        float softM    = 0.9f;     // nearer than this: a way, a dearer one
        float unknown  = 1.5f;     // what unknown ground costs against seen free
        float nearCost = 2.5f;
        float staleM   = 60.f;     // flown since a wall was seen: no longer certain...
        float staleCost = 8.f;     // ...passable at this
        float refusedCost = 10.f;  // where the voxel map would not certify a leg (refuse())
        float refusedForM = 25.f;  // ...until this much has been flown since
        float keepWay  = 0.7f;     // the way last chosen costs this much of its price: two of a length do not take turns
        float lookM    = 5.f;      // how far along the way the bearing is taken
        double everyS  = 1.5;      // a search
        double ringStaleS = 0.5;
        float jumpM    = 0.8f;     // the estimate moved this much in a tick: start over
    };
    struct Way {
        bool  ok = false;          // there is one not known to be blocked
        float brgDeg = 0;          // which way it begins...
        float legM = 0;            // ...and for how far that holds
        float lenM = 0;
    };

    LocalRoute() = default;
    explicit LocalRoute(const Params& p) : p_(p) {}
    void reset() { cells_.clear(); last_.clear(); had_ = false; way_ = Way(); wayT_ = -1e9; flown_ = 0; }
    bool on() const { return p_.on; }

    // Every tick: what the ring sees now.
    void see(const WorldState& s) {
        if (!p_.on || !s.estValid) return;
        if (cells_.empty()) cells_.assign(size_t(N * N), Cell());
        if (had_) {
            const double d = std::hypot(s.estPe - lastE_, s.estPn - lastN_);
            if (d > p_.jumpM) std::fill(cells_.begin(), cells_.end(), Cell());
            else flown_ += float(d);
        }
        had_ = true; lastE_ = s.estPe; lastN_ = s.estPn;
        if (s.voxProxN <= 0 || s.voxProxStampS == ringT_ || s.tickMonoS - s.voxProxStampS > p_.ringStaleS) return;
        ringT_ = s.voxProxStampS;
        // (hits below; then what the voxel map certified, which has the last word)
        const float bin = 360.f / float(s.voxProxN);
        for (int i = 0; i < s.voxProxN && i < WorldState::kProxBins; ++i) {
            const float d = s.voxProx[i];
            if (d <= 0.f) continue;                               // no return: unknown, not open
            const float b = (s.vehYawDeg + float(i) * bin) * kRad;
            const float se = std::sin(b), cn = std::cos(b);
            const float end = std::min(d - 0.6f * p_.cellM, p_.rangeM);
            for (float r = 0; r < end; r += 0.5f * p_.cellM) {
                Cell& c = at_(idx_(s.estPe + r * se), idx_(s.estPn + r * cn));
                if (c.hits > 0 && c.ring != ringT_) { --c.hits; c.ring = ringT_; }
                c.seen = true;
            }
            if (d > p_.rangeM) continue;
            const float he = float(s.estPe) + d * se, hn = float(s.estPn) + d * cn;
            Cell& c = at_(idx_(he), idx_(hn));
            c.hits = std::min(c.hits + 2, 12);
            c.e = he; c.n = hn; c.at = flown_; c.ring = ringT_; c.seen = true;
        }
    }

    // WHAT THE VOXEL MAP CERTIFIED FROM THIS STOP, every way it has looked: free as
    // far as a leg goes, and dear where the body would come too near something SEEN
    // (air not confirmed is neither: it stays unknown).
    void seeFan(const WorldState& s, int minFrames) {
        if (!p_.on || !s.estValid || cells_.empty() || s.voxFanN <= 0 || !s.voxValid || s.voxMoving ||
            s.voxFrames < minFrames || s.voxStampS == fanT_ || s.tickMonoS - s.voxStampS > p_.ringStaleS) return;
        fanT_ = s.voxStampS;
        const float bin = 360.f / float(s.voxFanN), half = 0.5f * p_.cellM;
        for (int pass = 0; pass < 2; ++pass)                      // the ends first: beside one, free is free
            for (int i = 0; i < s.voxFanN; ++i) {
                const float len = s.voxFan[i];
                if (len < 0.f) continue;
                const float b = float(i) * bin * kRad, se = std::sin(b), cn = std::cos(b);
                const float at = s.voxFanSeenM[i];
                if (pass == 0 && at < s.voxFanCapM - 0.3f)
                    for (float r = at + half; r <= at + 1.0f; r += half)
                        at_(idx_(s.estPe + r * se), idx_(s.estPn + r * cn)).refusedAt = flown_;
                if (pass == 1)
                    for (float r = 0; r <= len; r += half) {
                        Cell& c = at_(idx_(s.estPe + r * se), idx_(s.estPn + r * cn));
                        c.refusedAt = -1e9f;
                        c.seen = true;
                    }
            }
    }

    // The way from here to (e, n), searched again when it is due.
    const Way& to(const WorldState& s, double e, double n) {
        if (!p_.on || cells_.empty()) { way_ = Way(); return way_; }
        if (s.tickMonoS - wayT_ < p_.everyS && std::hypot(e - ge_, n - gn_) < 0.5) return way_;
        wayT_ = s.tickMonoS; ge_ = e; gn_ = n;
        search_(s, e, n);
        return way_;
    }

    // THE VOXEL MAP WOULD NOT CERTIFY A LEG THAT WAY (undergrowth, a branch, air it
    // has not confirmed: the ring sees none of them). Dear for a while, so that the
    // next search looks elsewhere instead of asking again.
    void refuse(const WorldState& s, float brgDeg) {
        if (cells_.empty()) return;
        const float b = brgDeg * kRad, se = std::sin(b), cn = std::cos(b);
        for (float r = 0.7f; r <= 2.4f; r += 0.5f * p_.cellM)
            for (float q = -0.5f; q <= 0.51f; q += 0.25f) {
                Cell& c = at_(idx_(s.estPe + r * se + q * cn), idx_(s.estPn + r * cn - q * se));
                c.refusedAt = flown_;
            }
        wayT_ = -1e9;
    }

private:
    static constexpr float kRad = 3.14159265f / 180.f;
    static constexpr int kMargin = 2;
    struct Cell {
        int32_t x = INT32_MIN, y = INT32_MIN;                     // whose cell this slot holds
        float e = 0, n = 0, at = 0, refusedAt = -1e9f;
        double ring = -1e9;
        int hits = 0;
        bool seen = false;
    };
    int idx_(double v) const { return int(std::floor(v / p_.cellM)); }
    static int wrap_(int i) { return ((i % N) + N) % N; }
    Cell& at_(int x, int y) {
        Cell& c = cells_[size_t(wrap_(y) * N + wrap_(x))];
        if (c.x != x || c.y != y) { c = Cell(); c.x = x; c.y = y; }
        return c;
    }
    const Cell* get_(int x, int y) const {
        const Cell& c = cells_[size_t(wrap_(y) * N + wrap_(x))];
        return c.x == x && c.y == y ? &c : nullptr;
    }

    void search_(const WorldState& s, double ge, double gn) {
        way_ = Way();
        const int cx = idx_(s.estPe), cy = idx_(s.estPn), x0 = cx - N / 2, y0 = cy - N / 2;
        const auto L = [](int i, int j) { return size_t(j * N + i); };
        // What each cell costs to be in. < 0: known blocked.
        cost_.assign(size_t(N * N), p_.unknown);
        for (int j = 0; j < N; ++j)
            for (int i = 0; i < N; ++i) {
                const Cell* c = get_(x0 + i, y0 + j);
                if (c && c->seen) cost_[L(i, j)] = 1.f;
                if (c && flown_ - c->refusedAt < p_.refusedForM) cost_[L(i, j)] = p_.refusedCost;
            }
        const int R = int(std::ceil(p_.softM / p_.cellM)) + 1;
        for (int j = 0; j < N; ++j)
            for (int i = 0; i < N; ++i) {
                const Cell* c = get_(x0 + i, y0 + j);
                if (!c || c->hits < 2) continue;
                const bool stale = flown_ - c->at > p_.staleM;
                for (int b = std::max(0, j - R); b <= std::min(N - 1, j + R); ++b)
                    for (int a = std::max(0, i - R); a <= std::min(N - 1, i + R); ++a) {
                        const float de = (float(x0 + a) + 0.5f) * p_.cellM - c->e, dn = (float(y0 + b) + 0.5f) * p_.cellM - c->n;
                        const float d = std::hypot(de, dn);
                        float& q = cost_[L(a, b)];
                        if (d < p_.hardM) q = stale ? (q < 0 ? q : std::max(q, p_.staleCost)) : -1.f;
                        else if (d < p_.softM && q >= 0) q = std::max(q, p_.nearCost);
                    }
            }
        // It is standing where it stands: out of there is always allowed.
        const int sx = N / 2, sy = N / 2;
        for (int b = -1; b <= 1; ++b)
            for (int a = -1; a <= 1; ++a)
                if (cost_[L(sx + a, sy + b)] < 0) cost_[L(sx + a, sy + b)] = p_.staleCost;

        for (const auto& c : last_) {
            const int i = c.first - x0, j = c.second - y0;
            if (i >= 0 && j >= 0 && i < N && j < N && cost_[L(i, j)] > 0) cost_[L(i, j)] *= p_.keepWay;
        }

        // The place, or the edge of the map on the way to it.
        double te = ge, tn = gn;
        const double half = (N / 2 - kMargin) * p_.cellM, farM = std::max(std::fabs(ge - s.estPe), std::fabs(gn - s.estPn));
        if (farM > half) { te = s.estPe + (ge - s.estPe) * half / farM; tn = s.estPn + (gn - s.estPn) * half / farM; }
        const int tx = std::clamp(idx_(te) - x0, 0, N - 1), ty = std::clamp(idx_(tn) - y0, 0, N - 1);

        // A*, from here to within 1.2 m of it.
        const auto h = [&](int i, int j) { return p_.keepWay * std::hypot(float(i - tx), float(j - ty)); };
        dist_.assign(size_t(N * N), 1e9f);
        from_.assign(size_t(N * N), -1);
        using Q = std::pair<float, int>;
        std::priority_queue<Q, std::vector<Q>, std::greater<Q>> open;
        dist_[L(sx, sy)] = 0;
        open.push({h(sx, sy), int(L(sx, sy))});
        int end = -1;
        while (!open.empty()) {
            const auto [f, k] = open.top();
            open.pop();
            const int i = k % N, j = k / N;
            if (f > dist_[size_t(k)] + h(i, j) + 1e-3f) continue;
            if (h(i, j) * p_.cellM <= 1.2f * p_.keepWay) { end = k; break; }
            for (int b = -1; b <= 1; ++b)
                for (int a = -1; a <= 1; ++a) {
                    if (!a && !b) continue;
                    const int x = i + a, y = j + b;
                    if (x < 0 || y < 0 || x >= N || y >= N || cost_[L(x, y)] < 0) continue;
                    if (a && b && (cost_[L(i + a, j)] < 0 || cost_[L(i, j + b)] < 0)) continue;       // not round a corner's edge
                    const float g = dist_[size_t(k)] + (a && b ? 1.4142f : 1.f) * cost_[L(x, y)];
                    if (g < dist_[L(x, y)]) { dist_[L(x, y)] = g; from_[L(x, y)] = k; open.push({g + h(x, y), int(L(x, y))}); }
                }
        }
        if (end < 0) return;
        path_.clear();
        for (int k = end; k >= 0; k = from_[size_t(k)]) path_.push_back(k);
        std::reverse(path_.begin(), path_.end());
        last_.clear();
        for (const int k : path_) last_.push_back({x0 + k % N, y0 + k / N});
        way_.ok = true;
        way_.lenM = float(path_.size()) * p_.cellM;
        // The farthest point of it in a straight line from here.
        int best = std::min(int(path_.size()) - 1, 1);
        for (int q = best; q < int(path_.size()); ++q) {
            const int x = path_[size_t(q)] % N, y = path_[size_t(q)] / N;
            if (std::hypot(float(x - sx), float(y - sy)) * p_.cellM > p_.lookM) break;
            bool clear = true;
            const int n = std::max(1, 2 * std::max(std::abs(x - sx), std::abs(y - sy)));
            for (int t = 2; t <= n && clear; ++t)
                clear = cost_[L(sx + int(std::lround(double(x - sx) * t / n)), sy + int(std::lround(double(y - sy) * t / n)))] >= 0;
            if (clear) best = q;
        }
        const double e = (x0 + path_[size_t(best)] % N + 0.5) * p_.cellM - s.estPe, n = (y0 + path_[size_t(best)] / N + 0.5) * p_.cellM - s.estPn;
        way_.legM = float(std::hypot(e, n));
        way_.brgDeg = float(std::atan2(e, n)) / kRad;
        if (way_.brgDeg < 0) way_.brgDeg += 360.f;
    }

    Params p_;
    std::vector<Cell> cells_;
    std::vector<float> cost_, dist_;
    std::vector<int> from_, path_;
    std::vector<std::pair<int, int>> last_;                       // the way last chosen
    Way way_;
    double wayT_ = -1e9, ringT_ = -1e9, fanT_ = -1e9, lastE_ = 0, lastN_ = 0, ge_ = 1e9, gn_ = 1e9;
    float flown_ = 0;
    bool had_ = false;
};
