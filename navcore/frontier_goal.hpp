#pragma once
// ---------------------------------------------------------------------------
// FrontierGoal -- WHERE TO GO NEXT, the half of FUEL (Zhou et al., RA-L 2021)
// this tree lacked.
//
// The reactive planner answers "which way is open right now". It has no
// memory of where the map still ends, so in a big open space it will happily
// fly back over ground it has already seen, and in a maze it finds a dead end
// only by flying into it. A FRONTIER is a known-free place next to unknown
// space: by definition, going there shows something new.
//
// What this does, every few steps:
//
//   1. projects the voxel map's altitude band (bandHalfM above the aircraft,
//      what the body could touch below) to 2D: a column is BLOCKED if any
//      cell in the band is occupied, FREE if some cell of the aircraft's own
//      layer (+-1) has been seen free, UNKNOWN otherwise; the body's own
//      disc is free;
//   2. inflates BLOCKED by the body radius (unknown is NOT inflated: the
//      frontier itself borders unknown, and that is the point);
//   3. Dijkstra outward from the aircraft through FREE columns, 8-connected;
//   4. frontier cells are reachable FREE columns with an UNKNOWN 4-neighbour,
//      clustered; clusters below minCluster cells are noise;
//   5. the target is the nearest cluster at least minDistM away by PATH, kept
//      until it is reached, stops being a frontier, or makes no progress
//      (then it is blacklisted);
//   6. what it hands out is the bearing to the point lookAheadM along the
//      PATH -- so in a maze it points round the wall, not into it.
//
// MEASURED (nav-sim/docs/frontier_bench.md): it did not pay. Leaning
// freeM toward it lost on every column on fresh seeds (-4119 +/- 2866 on
// net x cells, 4 crashes in 24 against 1), and EGO flying to it crashed 6
// times in 24: the lean trades confirmed-free length for direction.
//
// IT ONLY ADVISES. The caller biases its choice of primitive toward the
// bearing; the swept-volume veto and the confirmed-free length still decide
// what is flyable (voxel_planner.hpp, "THE ARBITRATION RULE"). A wrong
// frontier -- a drifted map, a stale target -- can cost distance, never a
// collision the live map can see.
//
// FUEL plans a global tour over all frontiers (an ATSP) and refines
// viewpoints; this is the nearest-frontier version (Yamauchi 1997) with
// FUEL's path-distance cost and commitment. If it earns its place, the tour
// is the next step.
// ---------------------------------------------------------------------------

#include <cstdint>
#include <vector>

namespace sim {

class VoxelMap;

struct FrontierParams {
    float bandHalfM   = 0.75f;   // altitude band projected to 2D
    float robotR      = 0.6f;    // occupied columns inflated by this
    float minDistM    = 2.0f;    // nearer frontiers are being seen right now
    int   minCluster  = 4;       // 2D cells; smaller is stereo noise
    float lookAheadM  = 3.0f;    // steer at this point along the path
    float reachedM    = 1.5f;    // a target this close by path is reached
    int   stallSteps  = 80;      // updates' worth of steps with no progress...
    float stallGainM  = 0.5f;    // ...of at least this much -> blacklist it
    float blacklistM  = 2.5f;    // blacklisted targets veto frontiers this near
    float turnM       = 2.0f;    // a frontier straight behind costs this much more
};

class FrontierGoal {
public:
    explicit FrontierGoal(const FrontierParams& p = {}) : p_(p) {}
    void reset() { have_ = false; black_.clear(); stallBest_ = 1e9f; stallSince_ = 0; steps_ = 0; }

    // Recompute from the map at the aircraft's position. `steps` is how many
    // env steps have passed since the last call (for the stall watchdog).
    // Returns true when there is a target to steer at.
    bool update(const VoxelMap& m, float px, float py, float pz, int steps = 1, float yawDeg = 0.f);

    bool  have() const { return have_; }
    float bearingDeg() const { return bearingDeg_; }   // world azimuth, 0 = north, east positive
    float pathM() const { return pathM_; }             // path length to the target
    float targetE() const { return tE_; }
    float targetN() const { return tN_; }
    float lookE() const { return lE_; }
    float lookN() const { return lN_; }
    int   frontierCells() const { return nFrontier_; }
    int   blacklisted() const { return int(black_.size()); }

private:
    FrontierParams p_;
    bool  have_ = false;
    float bearingDeg_ = 0, pathM_ = 0, tE_ = 0, tN_ = 0, lE_ = 0, lN_ = 0;
    int   nFrontier_ = 0;
    struct P { float e, n; };
    std::vector<P> black_;
    float stallBest_ = 1e9f;
    int   stallSince_ = 0, steps_ = 0;
    // scratch, kept to avoid reallocating every update
    std::vector<uint8_t> col_, infl_, front_;
    std::vector<float> dist_, len_;
    std::vector<int> parent_, lab_;
};

}  // namespace sim
