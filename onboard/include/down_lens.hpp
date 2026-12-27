#pragma once
// ---------------------------------------------------------------------------
// THE DOWNWARD CAMERA'S PICTURE, AS THE PROGRAM WANTS IT: 480 x 360, grey, an ideal
// pinhole looking straight down with the image's top towards the nose -- what every
// number in navcore's odometry, marker and ground memory was measured on.
//
// What the sensor gives is not that: it is larger, turned as the camera is mounted, and
// a 100-degree lens bends. Each of the 480 x 360 pixels is looked up in the raw picture
// through the lens's own calibration (OpenCV's models: `pinhole` k1 k2 p1 p2 k3, or
// `fisheye` k1..k4). No calib3d: the aircraft needs only the way INTO the lens.
// ---------------------------------------------------------------------------
#include <algorithm>
#include <cmath>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "geo_memory.hpp"      // navcore: geo::Pinhole

class DownLens {
public:
    struct Params {
        int    w = 1280, h = 800;                    // the picture the calibration was made on
        double fx = 0, fy = 0, cx = -1, cy = -1;     // 0: from hfovDeg; -1: the middle
        double hfovDeg = 100;
        bool   fisheye = false;
        double k[5] = {0, 0, 0, 0, 0};
        int    turnDeg = 0;      // the picture's top is this far CLOCKWISE of the nose, seen from above: 0 90 180 270
        int    outW = 480, outH = 360;
        double outHfovDeg = 100;
    };
    void init(const Params& p) {
        p_ = p;
        if (p_.fx <= 0) p_.fx = 0.5 * p_.w / std::tan(0.5 * p_.hfovDeg * kDeg);
        if (p_.fy <= 0) p_.fy = p_.fx;
        if (p_.cx < 0) p_.cx = 0.5 * (p_.w - 1);
        if (p_.cy < 0) p_.cy = 0.5 * (p_.h - 1);
        // AS WIDE AS THE LENS ALLOWS: a corner that is not in the raw picture would be black, and a
        // black corner that moves with the aircraft is a landmark to the odometry.
        double fov = p_.outHfovDeg;
        for (; fov > 40; fov -= 1) {
            out_ = geo::Pinhole::fromHfov(p_.outW, p_.outH, float(fov));
            bool in = true;
            for (const auto& q : {cv::Point2d(0, 0), cv::Point2d(p_.outW - 1, 0), cv::Point2d(0, p_.outH - 1), cv::Point2d(p_.outW - 1, p_.outH - 1),
                                  cv::Point2d(0.5 * p_.outW, 0), cv::Point2d(0, 0.5 * p_.outH), cv::Point2d(p_.outW - 1, 0.5 * p_.outH), cv::Point2d(0.5 * p_.outW, p_.outH - 1)}) {
                double u, v;
                raw(q.x, q.y, u, v);
                in = in && u > -0.5 && v > -0.5 && u < p_.w - 0.5 && v < p_.h - 0.5;
            }
            if (in) break;
        }
        hfov_ = fov;
        mapFor_ = cv::Size();
    }
    const geo::Pinhole& cam() const { return out_; }
    double hfovDeg() const { return hfov_; }

    // Where output pixel (u, v) is in the raw picture of the calibration's size.
    void raw(double u, double v, double& ru, double& rv) const {
        double x = (u - out_.cx) / out_.fx, y = (v - out_.cy) / out_.fy;
        // Into the camera as it is mounted: its image is the wanted one turned back by turnDeg.
        const double a = p_.turnDeg * kDeg, c = std::cos(a), s = std::sin(a);
        const double X = x * c + y * s, Y = -x * s + y * c;
        x = X; y = Y;
        const double r2 = x * x + y * y, r = std::sqrt(r2);
        const double* k = p_.k;
        double dx, dy;
        if (p_.fisheye) {
            const double th = std::atan(r), t2 = th * th;
            const double td = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))));
            const double f = r > 1e-9 ? td / r : 1.0;
            dx = x * f; dy = y * f;
        } else {
            const double f = 1 + r2 * (k[0] + r2 * (k[1] + r2 * k[4]));
            dx = x * f + 2 * k[2] * x * y + k[3] * (r2 + 2 * x * x);
            dy = y * f + k[2] * (r2 + 2 * y * y) + 2 * k[3] * x * y;
        }
        ru = p_.fx * dx + p_.cx;
        rv = p_.fy * dy + p_.cy;
    }
    // The raw picture (any size of the same field: a binned mode; grey or BGR) -> the wanted one.
    void rectify(const cv::Mat& in, cv::Mat& out) {
        if (in.empty()) { out.release(); return; }
        const cv::Mat* g = &in;
        if (in.channels() == 3) { cv::cvtColor(in, grey_, cv::COLOR_BGR2GRAY); g = &grey_; }
        else if (in.channels() == 2) { cv::cvtColor(in, grey_, cv::COLOR_YUV2GRAY_YUY2); g = &grey_; }
        if (g->type() != CV_8U) { g->convertTo(wide_, CV_8U, 1.0 / 4.0); g = &wide_; }       // 10 bits in 16
        if (g->size() != mapFor_) {
            mapFor_ = g->size();
            const double sx = double(g->cols) / p_.w, sy = double(g->rows) / p_.h;
            cv::Mat mx(p_.outH, p_.outW, CV_32F), my(p_.outH, p_.outW, CV_32F);
            for (int v = 0; v < p_.outH; ++v)
                for (int u = 0; u < p_.outW; ++u) {
                    double ru, rv;
                    raw(u, v, ru, rv);
                    mx.at<float>(v, u) = float((ru + 0.5) * sx - 0.5);
                    my.at<float>(v, u) = float((rv + 0.5) * sy - 0.5);
                }
            cv::convertMaps(mx, my, m1_, m2_, CV_16SC2);
        }
        // Three raw pixels to one of these: averaged first, or fine grass flickers.
        const cv::Mat* src = g;
        if (g->cols > 2 * p_.outW) { cv::blur(*g, soft_, {3, 3}); src = &soft_; }
        cv::remap(*src, out, m1_, m2_, cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    }

private:
    static constexpr double kDeg = 0.017453292519943295;
    Params p_;
    geo::Pinhole out_;
    double hfov_ = 100;
    cv::Size mapFor_;
    cv::Mat m1_, m2_, grey_, wide_, soft_;
};
