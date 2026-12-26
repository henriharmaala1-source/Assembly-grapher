#pragma once
// ---------------------------------------------------------------------------
// THE FPV CAMERA, ON ITS OWN THREAD.
//
// The fly loop used to call cap.read() and do nothing else until a frame came
// back. That made an analog video dongle the heartbeat of the aircraft: with
// no frame there was no failsafe check, no radio, no mission -- and the branch
// that handled "no frame" commanded a hover over whatever was in force, which
// cancelled a return home and took the sticks from a pilot in FLY.
//
// Here the camera is a SOURCE like any other. The fly loop asks for the newest
// frame and gets "none" when there is none; everything that is not about that
// frame runs regardless. A camera that is missing, unplugged or hung is
// retried for ever, off the flight path.
//
// The capture itself is injected (Capture), so the thread is tested without
// one; main.cpp gives it cv::VideoCapture.
// ---------------------------------------------------------------------------

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

class FpvCamera {
public:
    struct Capture {
        virtual ~Capture() = default;
        virtual bool open() = 0;                 // (re)open; false = not there
        virtual bool read(cv::Mat& out) = 0;     // blocks for the next frame; false = lost
        virtual void close() = 0;
    };

    explicit FpvCamera(std::unique_ptr<Capture> cap, double retryS = 2.0, const char* what = "FPV camera")
        : cap_(std::move(cap)), retryS_(retryS), what_(what) {}
    ~FpvCamera() { stop(); }

    // No capture (the aircraft flies without an FPV camera): start() does
    // nothing and next() always waits and says "none".
    void start() {
        if (!cap_ || run_.exchange(true)) return;
        thr_ = std::thread([this] { loop_(); });
    }
    // Joins, so a capture hung in read() is waited for (V4L2 gives up in 10 s).
    void stop() {
        run_.store(false);
        cv_.notify_all();
        if (thr_.joinable()) thr_.join();
    }

    // The newest frame not handed out before, waiting up to `timeoutS` for
    // one. False: none came. The fly loop's pace: a frame, or the timeout.
    // stampS: when it arrived (steady seconds, monoNowS's clock).
    bool next(cv::Mat& out, double timeoutS, double* stampS = nullptr) {
        std::unique_lock<std::mutex> lk(m_);
        if (!cv_.wait_for(lk, std::chrono::duration<double>(timeoutS), [this] { return seq_ != taken_; }))
            return false;
        cv::swap(out, latest_);          // the caller's old buffer is reused for the next frame
        taken_ = seq_;
        if (stampS) *stampS = stamp_;
        return true;
    }

    bool up() const { return up_.load(); }
    long frames() const { return frames_.load(); }

private:
    void loop_() {
        cv::Mat f;
        while (run_.load()) {
            if (!up_.load()) {
                if (cap_->open()) {
                    std::fprintf(stderr, "[camera] %s open\n", what_.c_str());
                    up_.store(true);
                    said_ = false;
                } else {
                    if (!said_) std::fprintf(stderr, "[camera] no %s: going on without it, looking again every %.0f s\n",
                                             what_.c_str(), retryS_);
                    said_ = true;
                    wait_(retryS_);
                    continue;
                }
            }
            if (!cap_->read(f) || f.empty()) {
                std::fprintf(stderr, "[camera] %s lost: the flight goes on without it, reopening\n", what_.c_str());
                cap_->close();
                up_.store(false);
                said_ = true;
                wait_(retryS_);
                continue;
            }
            {
                std::lock_guard<std::mutex> lk(m_);
                cv::swap(f, latest_);
                stamp_ = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
                ++seq_;
            }
            frames_.fetch_add(1);
            cv_.notify_all();
        }
        if (up_.load()) cap_->close();
    }
    void wait_(double s) {
        std::unique_lock<std::mutex> lk(m_);
        cv_.wait_for(lk, std::chrono::duration<double>(s), [this] { return !run_.load(); });
    }

    std::unique_ptr<Capture> cap_;
    double retryS_;
    std::string what_;               // in the messages
    std::thread thr_;
    std::atomic<bool> run_{false}, up_{false};
    std::atomic<long> frames_{0};
    bool said_ = false;
    std::mutex m_;
    std::condition_variable cv_;
    cv::Mat latest_;
    uint64_t seq_ = 0, taken_ = 0;
    double stamp_ = 0;
};
