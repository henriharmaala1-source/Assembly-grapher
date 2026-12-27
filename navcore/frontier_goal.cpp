#include "frontier_goal.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <utility>

#include "voxel_map.hpp"

namespace sim {

bool FrontierGoal::update(const VoxelMap& m, float px, float py, float pz, int steps, float yawDeg) {
    const VoxelMapParams& mp = m.params();
    const int NX = mp.nx, NY = mp.ny, N = NX * NY;
    const float c = mp.cell;
    steps_ += steps;

    int ax, ay, az;
    m.worldToCell(px, py, pz, ax, ay, az);
    if (ax < 0 || ay < 0 || ax >= NX || ay >= NY) { have_ = false; return false; }
    // The band is the BODY's: above, bandHalfM; below, only what the body
    // could touch (floor(robotR / cell) cells). A symmetric band took in the
    // floor whenever the aircraft dipped 0.25 m -- the map's grid is anchored
    // at the spawn, not the world, so its floor cell reaches ~0.4 m -- and
    // every column turned BLOCKED: the frontier vanished and came back with
    // a 20 cm wobble (maze seed 102), pinning the arm in a corner.
    const int band = std::max(1, int(std::ceil(p_.bandHalfM / c)));
    const int below = std::max(1, int(std::floor(p_.robotR / c)));

    // 1. the band, projected: 0 unknown, 1 free, 2 blocked. BLOCKED is any
    // occupied cell in the whole band; FREE needs only SOME cell of the
    // aircraft's own layer (+-1 cell) seen free. Demanding the whole band free made every
    // column beside the aircraft "unknown": the camera's vertical field of
    // view does not reach 0.75 m above and below at close range, so the
    // search found the aircraft walled in by its own blind spot (measured:
    // maze seed 101, no frontier at all for stretches of the flight). Even
    // "the +-1 layers all free" failed whenever the aircraft dipped 0.3 m
    // below where it had been looking. This is only a bias: the veto checks
    // the body's actual volume.
    col_.assign(size_t(N), 0);
    for (int y = 0; y < NY; ++y)
        for (int x = 0; x < NX; ++x) {
            bool anyOcc = false, coreFree = false;
            for (int z = az - below; z <= az + band; ++z) {
                if (z < 0 || z >= mp.nz) continue;
                const float l = m.logAt(x, y, z);
                if (l > mp.occThresh) { anyOcc = true; break; }
                if (std::abs(z - az) <= 1 && l < mp.freeThresh) coreFree = true;
            }
            col_[size_t(y) * NX + x] = anyOcc ? 2 : coreFree ? 1 : 0;
        }

    // 1b. THE BODY'S OWN DISC IS FREE: the aircraft is standing in it, and
    // the forward camera does not see the columns right beside and behind
    // it. (Added while chasing the maze-102 flicker; it did NOT fix that --
    // the band below did -- but it is true, so it stays.)
    {
        const int br = std::max(1, int(std::ceil(0.75f / c)));
        for (int dy = -br; dy <= br; ++dy)
            for (int dx = -br; dx <= br; ++dx) {
                const int xx = ax + dx, yy = ay + dy;
                if (dx * dx + dy * dy > br * br || xx < 0 || yy < 0 || xx >= NX || yy >= NY) continue;
                uint8_t& v = col_[size_t(yy) * NX + xx];
                if (v == 0) v = 1;
            }
    }

    // 2. blocked, inflated by the body radius. Free cells inside it stay
    // traversable but cost more: an aircraft already that close to a wall
    // (a maze corridor) must still be able to leave.
    infl_.assign(size_t(N), 0);
    const int r = std::max(1, int(std::ceil(p_.robotR / c)));
    for (int y = 0; y < NY; ++y)
        for (int x = 0; x < NX; ++x) {
            if (col_[size_t(y) * NX + x] != 2) continue;
            for (int dy = -r; dy <= r; ++dy)
                for (int dx = -r; dx <= r; ++dx) {
                    if (dx * dx + dy * dy > r * r) continue;
                    const int xx = x + dx, yy = y + dy;
                    if (xx >= 0 && yy >= 0 && xx < NX && yy < NY) infl_[size_t(yy) * NX + xx] = 1;
                }
        }

    // 3. Dijkstra through free columns. dist_ is the COST (5x inside the
    // inflation), len_ the path's length in metres: every distance test and
    // the look-ahead use len_. Using the cost there was a bug -- in a maze
    // corridor nearly every cell is inflated, so a frontier 2.2 m away read
    // as 9.5 m and the look-ahead point sat 0.5 m from the aircraft.
    dist_.assign(size_t(N), 1e30f);
    len_.assign(size_t(N), 0.f);
    parent_.assign(size_t(N), -1);
    using Q = std::pair<float, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    const int s = ay * NX + ax;
    dist_[size_t(s)] = 0.f;
    q.push({0.f, s});
    static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static const float DL[8] = {1, 1, 1, 1, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};
    while (!q.empty()) {
        const Q t = q.top(); q.pop();
        if (t.first > dist_[size_t(t.second)]) continue;
        const int x = t.second % NX, y = t.second / NX;
        for (int k = 0; k < 8; ++k) {
            const int xx = x + DX[k], yy = y + DY[k];
            if (xx < 0 || yy < 0 || xx >= NX || yy >= NY) continue;
            const int j = yy * NX + xx;
            if (col_[size_t(j)] != 1) continue;
            // no corner-cutting between two non-free cells
            if (k >= 4 && (col_[size_t(y * NX + xx)] != 1 || col_[size_t(yy * NX + x)] != 1)) continue;
            const float w = DL[k] * c * (infl_[size_t(j)] ? 5.f : 1.f);
            if (t.first + w < dist_[size_t(j)]) {
                dist_[size_t(j)] = t.first + w;
                len_[size_t(j)] = len_[size_t(t.second)] + DL[k] * c;
                parent_[size_t(j)] = t.second;
                q.push({dist_[size_t(j)], j});
            }
        }
    }

    // 4. frontier cells: reached, free, with an unknown 4-neighbour (outside
    // the map's window counts as unknown -- it is).
    front_.assign(size_t(N), 0);
    nFrontier_ = 0;
    for (int y = 0; y < NY; ++y)
        for (int x = 0; x < NX; ++x) {
            const int i = y * NX + x;
            if (col_[size_t(i)] != 1 || dist_[size_t(i)] >= 1e29f || infl_[size_t(i)]) continue;
            bool f = false;
            for (int k = 0; k < 4 && !f; ++k) {
                const int xx = x + DX[k], yy = y + DY[k];
                f = xx < 0 || yy < 0 || xx >= NX || yy >= NY || col_[size_t(yy * NX + xx)] == 0;
            }
            if (f) { front_[size_t(i)] = 1; ++nFrontier_; }
        }

    // Clusters, 8-connected; per cluster its size and its nearest cell.
    lab_.assign(size_t(N), -1);
    struct Cl { int size = 0, best = -1; };
    std::vector<Cl> cls;
    std::vector<int> stack;
    for (int i = 0; i < N; ++i) {
        if (!front_[size_t(i)] || lab_[size_t(i)] >= 0) continue;
        const int id = int(cls.size());
        cls.push_back({});
        stack.assign(1, i);
        lab_[size_t(i)] = id;
        while (!stack.empty()) {
            const int u = stack.back(); stack.pop_back();
            Cl& C = cls[size_t(id)];
            ++C.size;
            if (C.best < 0 || dist_[size_t(u)] < dist_[size_t(C.best)]) C.best = u;
            const int x = u % NX, y = u / NX;
            for (int k = 0; k < 8; ++k) {
                const int xx = x + DX[k], yy = y + DY[k];
                if (xx < 0 || yy < 0 || xx >= NX || yy >= NY) continue;
                const int j = yy * NX + xx;
                if (front_[size_t(j)] && lab_[size_t(j)] < 0) { lab_[size_t(j)] = id; stack.push_back(j); }
            }
        }
    }

    auto centre = [&](int i, float& e, float& n) {
        float wz;
        m.cellCentre(i % NX, i / NX, az, e, n, wz);
    };
    auto banned = [&](float e, float n) {
        for (const P& b : black_)
            if (std::hypot(e - b.e, n - b.n) < p_.blacklistM) return true;
        return false;
    };

    // 5. keep the current target while it is still a frontier and not
    // reached; otherwise the nearest acceptable cluster.
    int target = -1;
    if (have_) {
        int keep = -1;
        float kd = 1e30f;
        for (int i = 0; i < N; ++i) {
            if (!front_[size_t(i)] || cls[size_t(lab_[size_t(i)])].size < p_.minCluster) continue;
            float e, n; centre(i, e, n);
            const float d = std::hypot(e - tE_, n - tN_);
            if (d < kd) { kd = d; keep = i; }
        }
        if (keep >= 0 && kd < 1.5f && len_[size_t(keep)] >= p_.reachedM) {
            // the stall watchdog: progress is the path length shrinking
            if (len_[size_t(keep)] < stallBest_ - p_.stallGainM) { stallBest_ = len_[size_t(keep)]; stallSince_ = steps_; }
            if (steps_ - stallSince_ > p_.stallSteps) {
                black_.push_back({tE_, tN_});
            } else {
                target = keep;
            }
        }
    }
    if (target < 0) {
        // Nearest by path, plus FUEL's turning cost: a frontier straight
        // behind costs turnM more than one straight ahead. Hand-set.
        float bd = 1e30f;
        for (const Cl& C : cls) {
            if (C.size < p_.minCluster || C.best < 0) continue;
            const float L = len_[size_t(C.best)];
            if (L < p_.minDistM) continue;
            float e, n; centre(C.best, e, n);
            if (banned(e, n)) continue;
            float dy = std::atan2(e - px, n - py) * 180.f / 3.14159265f - yawDeg;
            while (dy > 180.f) dy -= 360.f;
            while (dy < -180.f) dy += 360.f;
            const float score = L + p_.turnM * std::fabs(dy) / 180.f;
            if (score >= bd) continue;
            bd = score; target = C.best;
        }
        stallBest_ = target >= 0 ? len_[size_t(target)] : 1e9f;
        stallSince_ = steps_;
    }
    if (target < 0) { have_ = false; return false; }

    // 6. the point lookAheadM along the path.
    int look = target;
    for (int u = target; u >= 0; u = parent_[size_t(u)]) {
        if (len_[size_t(u)] <= p_.lookAheadM) { look = u; break; }
    }
    if (look == s) look = target;
    centre(target, tE_, tN_);
    centre(look, lE_, lN_);
    pathM_ = len_[size_t(target)];
    bearingDeg_ = std::atan2(lE_ - px, lN_ - py) * 180.f / 3.14159265f;
    have_ = true;
    return true;
}

}  // namespace sim
