#pragma once
// ---------------------------------------------------------------------------
// START OPENCV'S WORKER THREADS AT NORMAL PRIORITY.
//
// The pool is created by the first parallel OpenCV call, and its threads
// inherit the caller's scheduling. That caller used to be the fly loop's first
// colour conversion, just after it had raised itself to SCHED_FIFO: every
// worker then ran at the fly loop's own real-time priority, and the voxel
// map's heavy parallel work competed with flight control as an equal
// (measured, onboard/test/test_cv_pool.cpp). Call this first thing in main.
// ---------------------------------------------------------------------------

#include <chrono>
#include <thread>

#include <opencv2/core/utility.hpp>

inline void startCvPool() {
    const int n = 16 * (cv::getNumThreads() > 0 ? cv::getNumThreads() : 1);
    // Stripes that take a moment, so that every worker is woken to share them.
    cv::parallel_for_(cv::Range(0, n), [](const cv::Range& r) {
        for (int i = r.start; i < r.end; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }, n);
}
