#pragma once
// ---------------------------------------------------------------------------
// A PERCEPTION MODULE WITH ITS OWN SENSOR, ON ITS OWN THREAD.
//
// The voxel layer waits for its own camera (the D435i), so it was put on the
// Deliberator -- which only wakes when the FPV camera delivers a frame. Losing
// the FPV camera therefore also stopped the map, the obstacle ring sent to the
// flight controller and the VIO its estimator flies on; and a depth or
// detector network ahead of it in the same loop held the ring back past its
// freshness limit. Its own sensor, its own thread.
//
// Started before the fly loop raises its priority, so it runs at normal
// priority, as the Deliberator does.
// ---------------------------------------------------------------------------

#include <atomic>
#include <chrono>
#include <cstdio>
#include <exception>
#include <thread>

#include "perception_module.hpp"
#include "perf_stats.hpp"
#include "world_model.hpp"

class SensorThread {
public:
    ~SensorThread() { stop(); }

    void start(IPerceptionModule& mod, WorldModel& wm) {
        if (run_.exchange(true)) return;
        lastTickS_.store(monoNowS());
        thr_ = std::thread([this, &mod, &wm] { loop_(mod, wm); });
    }
    void stop() {
        run_.store(false);
        if (thr_.joinable()) thr_.join();
    }
    bool   running() const { return run_.load(); }
    double lastTickAgeS() const { return monoNowS() - lastTickS_.load(); }
    long   passes() const { return passes_.load(); }

private:
    void loop_(IPerceptionModule& mod, WorldModel& wm) {
        const cv::Mat none;
        long failed = 0;
        while (run_.load()) {
            const double t0 = monoNowS();
            lastTickS_.store(t0);
            try {
                PerfStats::Scope t(perf(), mod.name());
                mod.run(none, wm);
                failed = 0;
            } catch (const std::exception& e) {
                // One bad frame must not end the process in the air. What the
                // module last published goes stale, which its readers handle.
                if (failed++ % 100 == 0)
                    std::fprintf(stderr, "[%s] exception (%ld in a row): %s\n", mod.name(), failed, e.what());
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            passes_.fetch_add(1);
            // A source that answers at once with nothing (unplugged, a
            // repeated frame) must not become a busy loop.
            if (monoNowS() - t0 < 0.001) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    std::thread thr_;
    std::atomic<bool> run_{false};
    std::atomic<double> lastTickS_{-1e9};
    std::atomic<long> passes_{0};
};
