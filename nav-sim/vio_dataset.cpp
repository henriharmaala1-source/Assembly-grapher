#include "vio_dataset.hpp"

#include <algorithm>
#include <cctype>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <random>
#include <sstream>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "dock_video.hpp"
#include "geo_memory.hpp"
#include "map_synth.hpp"
#include "place_world.hpp"
#include "voxel_world.hpp"

namespace kvd {
namespace fs = std::filesystem;
namespace {
constexpr double kPi = 3.14159265358979323846;

using M3 = std::array<double, 9>;          // row-major
M3 mul(const M3& a, const M3& b) {
    M3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) r[i * 3 + j] += a[i * 3 + k] * b[k * 3 + j];
    return r;
}
M3 tr(const M3& a) { return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]}; }
// The camera's rotation (world ENU <- camera: x right, y down the image, z the
// optical axis) at an airframe attitude -- DownCam's own (geo::CamPose).
M3 rWC(float rollDeg, float pitchDeg, float yawDeg) {
    const geo::CamPose cp = geo::CamPose::fromAttitude(0, 0, 1.f, rollDeg, pitchDeg, yawDeg);
    M3 r;
    for (int i = 0; i < 9; ++i) r[size_t(i)] = cp.R[i];
    return r;
}
// THE BODY (= IMU) FRAME: forward, left, up -- fixed to the camera, whose image
// top is the nose (geo::CamPose: camera y = tail). R_CB's columns are the
// body's axes in camera coordinates; it is its own transpose.
const M3 R_CB = {0, -1, 0, -1, 0, 0, 0, 0, -1};
M3 rWB(float r, float p, float y) { return mul(rWC(r, p, y), R_CB); }
void quat(const M3& R, double& w, double& x, double& y, double& z) {
    const double t = R[0] + R[4] + R[8];
    if (t > 0) {
        const double s = 0.5 / std::sqrt(t + 1.0);
        w = 0.25 / s; x = (R[7] - R[5]) * s; y = (R[2] - R[6]) * s; z = (R[3] - R[1]) * s;
    } else if (R[0] > R[4] && R[0] > R[8]) {
        const double s = 2.0 * std::sqrt(1.0 + R[0] - R[4] - R[8]);
        w = (R[7] - R[5]) / s; x = 0.25 * s; y = (R[1] + R[3]) / s; z = (R[2] + R[6]) / s;
    } else if (R[4] > R[8]) {
        const double s = 2.0 * std::sqrt(1.0 + R[4] - R[0] - R[8]);
        w = (R[2] - R[6]) / s; x = (R[1] + R[3]) / s; y = 0.25 * s; z = (R[5] + R[7]) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + R[8] - R[0] - R[4]);
        w = (R[3] - R[1]) / s; x = (R[2] + R[6]) / s; y = (R[5] + R[7]) / s; z = 0.25 * s;
    }
    if (w < 0) { w = -w; x = -x; y = -y; z = -z; }
}
// The rotation vector of a (small) rotation.
void logSO3(const M3& R, double v[3]) {
    const double c = std::max(-1.0, std::min(1.0, 0.5 * (R[0] + R[4] + R[8] - 1.0)));
    const double th = std::acos(c);
    const double k = th < 1e-9 ? 0.5 : th / (2.0 * std::sin(th));
    v[0] = k * (R[7] - R[5]); v[1] = k * (R[2] - R[6]); v[2] = k * (R[3] - R[1]);
}

struct Sample { double t, e, n, u, ve, vn, vu; float roll, pitch, yaw; };

struct Opts {
    std::string out, world = "region", placeDir, trip = "0,-100;-60,-100;-60,0";
    unsigned seed = 1;
    float alt = 40.f, speed = 5.f, wind = 0.f, hfov = 100.f, snow = 0.f;
    int camHz = 20, imuHz = 200, w = 480, h = 360, maxFrames = 0;
    bool real = false, stereo = false, own = true;
    float baselineM = 0.12f;
};

// ------------------------------------------------------------------ the flight
// The revisit trip's shape -- the legs (N, E metres from the start), turning
// on the spot, accelerating at <= 1 m/s^2 to --speed, stopping at each corner
// -- after 12 s of WIGGLE (a slow figure of +-1.5 m, a little climb and yaw):
// a VIO must see acceleration and rotation to find its scale and gravity, and
// a hover-then-straight-line start is the textbook way to fail to initialise.
// The attitude is what the acceleration and the drag on the AIRSPEED need,
// plus a sway; everything at 1 kHz.
std::vector<Sample> fly(const Opts& o, double e0, double n0, double u0) {
    std::vector<std::pair<double, double>> legs;
    {
        std::stringstream ss(o.trip);
        std::string part;
        while (std::getline(ss, part, ';')) {
            double nn, ee;
            if (std::sscanf(part.c_str(), "%lf,%lf", &nn, &ee) == 2) legs.push_back({nn, ee});
        }
        legs.push_back({0, 0});
    }
    std::mt19937 rng(o.seed * 7919u + 13u);
    std::normal_distribution<double> N(0.0, 1.0);
    const double dt = 0.001;
    std::vector<Sample> S;
    double e = e0, n = n0, ve = 0, vn = 0, ae = 0, an = 0, yaw = 0, yawRate = 0, t = 0;
    double swayR = 0, swayP = 0, gustE = 0, gustN = 0;
    const double wdir = (240.0 + 180.0) * kPi / 180.0;
    const double W = 12.0;
    auto wig = [&](double tt, double out[4]) {          // E, N, U offsets and yaw (deg)
        if (tt >= W) { out[0] = out[1] = out[2] = out[3] = 0; return; }
        const double env = std::pow(std::sin(kPi * tt / W), 2);
        out[0] = env * 1.5 * std::sin(2 * kPi * 0.22 * tt);
        out[1] = env * 1.0 * std::sin(2 * kPi * 0.31 * tt + 1.0);
        out[2] = env * 0.6 * std::sin(2 * kPi * 0.17 * tt);
        out[3] = env * 20.0 * std::sin(2 * kPi * 0.13 * tt);
    };
    auto push = [&](double aCmdE, double aCmdN) {
        // the commanded acceleration, through the airframe's lag
        ae += (aCmdE - ae) * dt / 0.3;
        an += (aCmdN - an) * dt / 0.3;
        ve += ae * dt; vn += an * dt;
        e += ve * dt; n += vn * dt;
        double w0[4], wm[4], wp[4];
        wig(t, w0); wig(t - 1e-3, wm); wig(t + 1e-3, wp);
        const double aWe = (wp[0] - 2 * w0[0] + wm[0]) / 1e-6, aWn = (wp[1] - 2 * w0[1] + wm[1]) / 1e-6;
        const double vWe = (wp[0] - wm[0]) / 2e-3, vWn = (wp[1] - wm[1]) / 2e-3, vWu = (wp[2] - wm[2]) / 2e-3;
        const double yw = yaw + w0[3];
        const double cy = std::cos(yw * kPi / 180), sy = std::sin(yw * kPi / 180);
        gustE += (-0.2 * gustE + 0.6 * N(rng)) * dt * double(o.wind > 0.f);
        gustN += (-0.2 * gustN + 0.6 * N(rng)) * dt * double(o.wind > 0.f);
        const double wE = o.wind * std::sin(wdir) + gustE, wN = o.wind * std::cos(wdir) + gustN;
        const double vE = ve + vWe, vN = vn + vWn;
        const double aE = vE - wE, aN = vN - wN;
        const double vF = aE * sy + aN * cy, vR = aE * cy - aN * sy;
        const double AE = ae + aWe, AN = an + aWn;
        const double fwdAcc = AE * sy + AN * cy, latAcc = AE * cy - AN * sy;
        swayR += (-swayR * 0.8 + 1.2 * N(rng)) * dt;
        swayP += (-swayP * 0.8 + 1.2 * N(rng)) * dt;
        const double pitch = -std::atan((fwdAcc + 0.37 * vF) / 9.81) * 180 / kPi + swayP;
        const double roll = std::atan((latAcc + 0.37 * vR) / 9.81) * 180 / kPi + swayR;
        S.push_back({t, e + w0[0], n + w0[1], u0 + w0[2], vE, vN, vWu, float(roll), float(pitch), float(yw)});
        t += dt;
    };
    for (int k = 0; k < int(W / dt) + 1000; ++k) push(0, 0);    // the wiggle, then a second still
    double tE = e0, tN = n0;
    for (const auto& L : legs) {
        const double gE = e0 + L.second, gN = n0 + L.first;
        const double brg = std::atan2(gE - tE, gN - tN) * 180 / kPi;
        double dy = std::remainder(brg - yaw, 360.0);
        for (int guard = 0; std::fabs(dy) > 0.05 && guard < 200000; ++guard) {
            const double want = std::max(-30.0, std::min(30.0, 2.0 * dy));
            yawRate += (want - yawRate) * dt / 0.25;
            yaw += yawRate * dt;
            dy = std::remainder(brg - yaw, 360.0);
            push(-ve / 0.5, -vn / 0.5);
        }
        yawRate = 0;
        const double ux = std::sin(brg * kPi / 180), uy = std::cos(brg * kPi / 180);
        for (int guard = 0; guard < 2000000; ++guard) {
            const double rem = (gE - e) * ux + (gN - n) * uy;
            const double v = ve * ux + vn * uy;
            if (rem < 0.05 && std::fabs(v) < 0.05) break;
            const double vWant = std::min(double(o.speed), std::sqrt(std::max(0.0, 2.0 * 0.8 * rem)));
            const double a = std::max(-1.0, std::min(1.0, (vWant - v) / 0.5));
            const double ct = (e - tE) * uy - (n - tN) * ux;
            const double vc = ve * uy - vn * ux;
            const double ac = std::max(-1.0, std::min(1.0, -0.5 * ct - 1.0 * vc));
            push(a * ux + ac * uy, a * uy - ac * ux);
        }
        tE = gE; tN = gN;
    }
    for (int k = 0; k < 2000; ++k) push(-ve / 0.5, -vn / 0.5);
    return S;
}

// ------------------------------------------------------------------- writing
std::string yamlMat(const M3& R, const double p[3], const char* indent) {
    char b[512];
    std::snprintf(b, sizeof b,
                  "%s  cols: 4\n%s  rows: 4\n%s  data: [%.9f, %.9f, %.9f, %.6f,\n%s         %.9f, %.9f, %.9f, %.6f,\n"
                  "%s         %.9f, %.9f, %.9f, %.6f,\n%s         0.0, 0.0, 0.0, 1.0]\n",
                  indent, indent, indent, R[0], R[1], R[2], p[0], indent, R[3], R[4], R[5], p[1], indent, R[6], R[7],
                  R[8], p[2], indent);
    return b;
}
std::string row4(const M3& R, const double p[3], int r) {
    char b[128];
    std::snprintf(b, sizeof b, "[%.9f, %.9f, %.9f, %.6f]", R[size_t(r * 3)], R[size_t(r * 3 + 1)], R[size_t(r * 3 + 2)], p[r]);
    return b;
}
// EuRoC's ADIS16448, from its imu0/sensor.yaml.
constexpr double GYR_ND = 1.6968e-04, GYR_RW = 1.9393e-05, ACC_ND = 2.0e-3, ACC_RW = 3.0e-3;

void writeConfigs(const std::string& dir, const Opts& o, const geo::Pinhole& pin) {
    fs::create_directories(dir + "/configs");
    const M3 R_BC = R_CB;                       // its own transpose
    const double p0[3] = {0, 0, 0}, p1[3] = {0, -double(o.baselineM), 0};   // cam1: to the RIGHT (body y is left)
    const double fx = pin.fx, fy = pin.fy, cx = pin.cx, cy = pin.cy;
    auto camYaml = [&](int k) {
        std::ofstream f(dir + "/mav0/cam" + std::to_string(k) + "/sensor.yaml");
        f << "# General sensor definitions.\nsensor_type: camera\ncomment: kestrel DownCam, looking down"
          << (o.real ? " (rolling shutter, motion blur, swaying canopy: --real)" : " (global shutter)") << "\n\n"
          << "# Sensor extrinsics wrt. the body-frame (the IMU's: forward, left, up).\nT_BS:\n"
          << yamlMat(R_BC, k ? p1 : p0, "") << "\n# Camera specific definitions.\nrate_hz: " << o.camHz
          << "\nresolution: [" << o.w << ", " << o.h << "]\ncamera_model: pinhole\nintrinsics: [" << fx << ", " << fy
          << ", " << cx << ", " << cy << "] #fu, fv, cu, cv\ndistortion_model: radial-tangential\n"
          << "distortion_coefficients: [0.0, 0.0, 0.0, 0.0]\n";
    };
    camYaml(0);
    if (o.stereo) camYaml(1);
    {
        std::ofstream f(dir + "/mav0/imu0/sensor.yaml");
        const M3 I = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        f << "#Default imu sensor yaml file\nsensor_type: imu\ncomment: synthesised from the 1 kHz truth, EuRoC's ADIS16448 "
             "noise\n\n# Sensor extrinsics wrt. the body-frame.\nT_BS:\n"
          << yamlMat(I, p0, "") << "rate_hz: " << o.imuHz << "\n\n# inertial sensor noise model parameters (static)\n"
          << "gyroscope_noise_density: " << GYR_ND << "     # [ rad / s / sqrt(Hz) ]\n"
          << "gyroscope_random_walk: " << GYR_RW << "       # [ rad / s^2 / sqrt(Hz) ]\n"
          << "accelerometer_noise_density: " << ACC_ND << "  # [ m / s^2 / sqrt(Hz) ]\n"
          << "accelerometer_random_walk: " << ACC_RW << "    # [ m / s^3 / sqrt(Hz) ]\n";
    }
    {
        std::ofstream f(dir + "/mav0/body.yaml");
        f << "# the body frame is the IMU's: x forward, y left, z up; the world's z is up (ENU)\n";
    }
    // ORB-SLAM3 (Settings v1.0): mono-inertial, or stereo-inertial with --stereo.
    {
        std::ofstream f(dir + "/configs/orbslam3.yaml");
        // Its reals must look real: "IMU.Frequency: 200" aborts ORB-SLAM3
        // ("must be a real number"). The integers below are ints, and stay so.
        f << std::fixed << std::setprecision(6);
        f << "%YAML:1.0\nFile.version: \"1.0\"\n\nCamera.type: \"PinHole\"\n"
          << "Camera1.fx: " << fx << "\nCamera1.fy: " << fy << "\nCamera1.cx: " << cx << "\nCamera1.cy: " << cy
          << "\nCamera1.k1: 0.0\nCamera1.k2: 0.0\nCamera1.p1: 0.0\nCamera1.p2: 0.0\n";
        if (o.stereo)
            f << "Camera2.fx: " << fx << "\nCamera2.fy: " << fy << "\nCamera2.cx: " << cx << "\nCamera2.cy: " << cy
              << "\nCamera2.k1: 0.0\nCamera2.k2: 0.0\nCamera2.p1: 0.0\nCamera2.p2: 0.0\n"
              << "Stereo.ThDepth: 60.0\nStereo.T_c1_c2: !!opencv-matrix\n  rows: 4\n  cols: 4\n  dt: f\n  data: [1.0, 0.0, 0.0, "
              << o.baselineM << ", 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]\n";
        f << "Camera.width: " << o.w << "\nCamera.height: " << o.h << "\nCamera.fps: " << o.camHz << "\nCamera.RGB: 1\n\n"
          << "IMU.T_b_c1: !!opencv-matrix\n  rows: 4\n  cols: 4\n  dt: f\n  data: [";
        for (int r = 0; r < 3; ++r) f << R_BC[size_t(r * 3)] << ", " << R_BC[size_t(r * 3 + 1)] << ", " << R_BC[size_t(r * 3 + 2)] << ", 0.0, ";
        f << "0.0, 0.0, 0.0, 1.0]\n"
          << "IMU.NoiseGyro: " << GYR_ND << "\nIMU.NoiseAcc: " << ACC_ND << "\nIMU.GyroWalk: " << GYR_RW
          << "\nIMU.AccWalk: " << ACC_RW << "\nIMU.Frequency: " << double(o.imuHz) << "\n\n"
          << "ORBextractor.nFeatures: 1500\nORBextractor.scaleFactor: 1.2\nORBextractor.nLevels: 8\n"
          << "ORBextractor.iniThFAST: 20\nORBextractor.minThFAST: 7\n\n"
          << "Viewer.KeyFrameSize: 0.05\nViewer.KeyFrameLineWidth: 1.0\nViewer.GraphLineWidth: 0.9\nViewer.PointSize: 2.0\n"
          << "Viewer.CameraSize: 0.08\nViewer.CameraLineWidth: 3.0\nViewer.ViewpointX: 0.0\nViewer.ViewpointY: -0.7\n"
          << "Viewer.ViewpointZ: -3.5\nViewer.ViewpointF: 500.0\n";
    }
    // OpenVINS: the Kalibr pair and an estimator config.
    {
        std::ofstream f(dir + "/configs/kalibr_imucam_chain.yaml");
        auto cam = [&](int k) {
            f << "cam" << k << ":\n  T_imu_cam: # camera -> IMU\n";
            for (int r = 0; r < 3; ++r) f << "    - " << row4(R_BC, k ? p1 : p0, r) << "\n";
            f << "    - [0.0, 0.0, 0.0, 1.0]\n  cam_overlaps: [" << (o.stereo ? (k ? "0" : "1") : "") << "]\n"
              << "  camera_model: pinhole\n  distortion_coeffs: [0.0, 0.0, 0.0, 0.0]\n  distortion_model: radtan\n"
              << "  intrinsics: [" << fx << ", " << fy << ", " << cx << ", " << cy << "]\n  resolution: [" << o.w << ", "
              << o.h << "]\n  rostopic: /cam" << k << "/image_raw\n";
        };
        f << "%YAML:1.0\n\n";
        cam(0);
        if (o.stereo) cam(1);
    }
    {
        std::ofstream f(dir + "/configs/kalibr_imu_chain.yaml");
        f << "%YAML:1.0\n\nimu0:\n  T_i_b:\n    - [1.0, 0.0, 0.0, 0.0]\n    - [0.0, 1.0, 0.0, 0.0]\n"
             "    - [0.0, 0.0, 1.0, 0.0]\n    - [0.0, 0.0, 0.0, 1.0]\n"
          << "  accelerometer_noise_density: " << ACC_ND << "\n  accelerometer_random_walk: " << ACC_RW
          << "\n  gyroscope_noise_density: " << GYR_ND << "\n  gyroscope_random_walk: " << GYR_RW
          << "\n  rostopic: /imu0\n  time_offset: 0.0\n  update_rate: " << double(o.imuHz)
          << "\n  model: \"kalibr\"\n  Tw:\n    - [1.0, 0.0, 0.0]\n    - [0.0, 1.0, 0.0]\n    - [0.0, 0.0, 1.0]\n"
             "  R_IMUtoGYRO:\n    - [1.0, 0.0, 0.0]\n    - [0.0, 1.0, 0.0]\n    - [0.0, 0.0, 1.0]\n"
             "  Ta:\n    - [1.0, 0.0, 0.0]\n    - [0.0, 1.0, 0.0]\n    - [0.0, 0.0, 1.0]\n"
             "  R_IMUtoACC:\n    - [1.0, 0.0, 0.0]\n    - [0.0, 1.0, 0.0]\n    - [0.0, 0.0, 1.0]\n"
             "  Tg:\n    - [0.0, 0.0, 0.0]\n    - [0.0, 0.0, 0.0]\n    - [0.0, 0.0, 0.0]\n";
    }
    {
        std::ofstream f(dir + "/configs/estimator_config.yaml");
        f << "%YAML:1.0 # OpenVINS (ov_msckf), from its euroc_mav config; the keys not here keep their defaults\n\n"
          << "verbosity: \"INFO\"\nuse_fej: true\nintegration: \"rk4\"\nuse_stereo: " << (o.stereo ? "true" : "false")
          << "\nmax_cameras: " << (o.stereo ? 2 : 1) << "\n\ncalib_cam_extrinsics: true\ncalib_cam_intrinsics: true\n"
          << "calib_cam_timeoffset: true\ncalib_imu_intrinsics: false\ncalib_imu_g_sensitivity: false\n\n"
          << "max_clones: 11\nmax_slam: 50\nmax_slam_in_update: 25\nmax_msckf_in_update: 40\ndt_slam_delay: 1\n\n"
          << "gravity_mag: 9.81\n\nfeat_rep_msckf: \"GLOBAL_3D\"\nfeat_rep_slam: \"ANCHORED_MSCKF_INVERSE_DEPTH\"\n"
          << "feat_rep_aruco: \"ANCHORED_MSCKF_INVERSE_DEPTH\"\n\n"
          << "try_zupt: false\n\ninit_window_time: 2.0\ninit_imu_thresh: 0.5\ninit_max_disparity: 10.0\n"
          << "init_max_features: 50\n\nuse_klt: true\nnum_pts: 200\nfast_threshold: 20\ngrid_x: 5\ngrid_y: 5\n"
          << "min_px_dist: 10\nknn_ratio: 0.70\ntrack_frequency: " << o.camHz + 1 << ".0\ndownsample_cameras: false\n"
          << "num_opencv_threads: 4\nhistogram_method: \"HISTOGRAM\"\n\n"
          << "relative_config_imu: \"kalibr_imu_chain.yaml\"\nrelative_config_imucam: \"kalibr_imucam_chain.yaml\"\n";
    }
    // VINS-Fusion.
    {
        std::ofstream f(dir + "/configs/vins_fusion.yaml");
        f << std::fixed << std::setprecision(6);
        f << "%YAML:1.0\n\nimu: 1\nnum_of_cam: " << (o.stereo ? 2 : 1)
          << "\n\nimu_topic: \"/imu0\"\nimage0_topic: \"/cam0/image_raw\"\nimage1_topic: \"/cam1/image_raw\"\n"
          << "output_path: \"/tmp/vins_output/\"\n\ncam0_calib: \"vins_cam0.yaml\"\ncam1_calib: \"vins_cam0.yaml\"\n"
          << "image_width: " << o.w << "\nimage_height: " << o.h << "\n\nestimate_extrinsic: 1\n"
          << "body_T_cam0: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n   data: [";
        for (int r = 0; r < 3; ++r) f << R_BC[size_t(r * 3)] << ", " << R_BC[size_t(r * 3 + 1)] << ", " << R_BC[size_t(r * 3 + 2)] << ", 0.0, ";
        f << "0, 0, 0, 1]\n";
        if (o.stereo) {
            f << "body_T_cam1: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n   data: [";
            for (int r = 0; r < 3; ++r)
                f << R_BC[size_t(r * 3)] << ", " << R_BC[size_t(r * 3 + 1)] << ", " << R_BC[size_t(r * 3 + 2)] << ", " << p1[r] << ", ";
            f << "0, 0, 0, 1]\n";
        }
        f << "\nmultiple_thread: 1\nmax_cnt: 150\nmin_dist: 30\nfreq: 10\nF_threshold: 1.0\nshow_track: 0\nflow_back: 1\n\n"
          << "max_solver_time: 0.04\nmax_num_iterations: 8\nkeyframe_parallax: 10.0\n\n"
          << "acc_n: 0.1\ngyr_n: 0.01\nacc_w: 0.001\ngyr_w: 0.0001\ng_norm: 9.81\n\n"
          << "estimate_td: 0\ntd: 0.0\n\nload_previous_pose_graph: 0\npose_graph_save_path: \"/tmp/vins_output/pose_graph/\"\n"
          << "save_image: 0\n";
        std::ofstream c(dir + "/configs/vins_cam0.yaml");
        c << "%YAML:1.0\n---\nmodel_type: PINHOLE\ncamera_name: camera\nimage_width: " << o.w << "\nimage_height: " << o.h
          << "\ndistortion_parameters:\n   k1: 0.0\n   k2: 0.0\n   p1: 0.0\n   p2: 0.0\nprojection_parameters:\n   fx: " << fx
          << "\n   fy: " << fy << "\n   cx: " << cx << "\n   cy: " << cy << "\n";
    }
    // Basalt (stereo only: its VIO is a stereo system).
    if (o.stereo) {
        std::ofstream f(dir + "/configs/basalt_calib.json");
        double qw, qx, qy, qz;
        quat(R_BC, qw, qx, qy, qz);
        auto Tc = [&](const double* p) {
            char b[256];
            std::snprintf(b, sizeof b,
                          "{\"px\": %.6f, \"py\": %.6f, \"pz\": %.6f, \"qx\": %.9f, \"qy\": %.9f, \"qz\": %.9f, \"qw\": %.9f}",
                          p[0], p[1], p[2], qx, qy, qz, qw);
            return std::string(b);
        };
        char in[256];
        std::snprintf(in, sizeof in, "{\"camera_type\": \"pinhole\", \"intrinsics\": {\"fx\": %.6f, \"fy\": %.6f, \"cx\": %.6f, \"cy\": %.6f}}",
                      fx, fy, cx, cy);
        const double an = ACC_ND * std::sqrt(double(o.imuHz)), gn = GYR_ND * std::sqrt(double(o.imuHz));
        f << "{\n  \"value0\": {\n    \"T_imu_cam\": [" << Tc(p0) << ", " << Tc(p1) << "],\n    \"intrinsics\": [" << in
          << ", " << in << "],\n    \"resolution\": [[" << o.w << ", " << o.h << "], [" << o.w << ", " << o.h << "]],\n"
          << "    \"calib_accel_bias\": [0, 0, 0, 0, 0, 0, 0, 0, 0],\n    \"calib_gyro_bias\": [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],\n"
          << "    \"imu_update_rate\": " << double(o.imuHz) << ",\n    \"accel_noise_std\": [" << an << ", " << an << ", " << an
          << "],\n    \"gyro_noise_std\": [" << gn << ", " << gn << ", " << gn << "],\n    \"accel_bias_std\": [" << ACC_RW
          << ", " << ACC_RW << ", " << ACC_RW << "],\n    \"gyro_bias_std\": [" << GYR_RW << ", " << GYR_RW << ", " << GYR_RW
          << "],\n    \"cam_time_offset_ns\": 0,\n    \"vignette\": []\n  }\n}\n";
    }
    // A ROS 1 bag for the ROS-based ones (OpenVINS, VINS-Fusion), with the
    // pure-python `rosbags` -- no ROS install needed to make it.
    {
        std::ofstream f(dir + "/configs/make_rosbag.py");
        f << R"PY(#!/usr/bin/env python3
"""The EuRoC folder as a ROS 1 bag: /cam0/image_raw (and /cam1), /imu0.
    <python> -m pip install rosbags numpy pillow
    <python> make_rosbag.py DATASET_DIR OUT.bag
"""
import csv, os, sys
import numpy as np
from PIL import Image
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

ts = get_typestore(Stores.ROS1_NOETIC)
Img, Imu, Hdr = ts.types["sensor_msgs/msg/Image"], ts.types["sensor_msgs/msg/Imu"], ts.types["std_msgs/msg/Header"]
Time, V3, Q = ts.types["builtin_interfaces/msg/Time"], ts.types["geometry_msgs/msg/Vector3"], ts.types["geometry_msgs/msg/Quaternion"]

def stamp(ns):
    return Time(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))

def main(src, out):
    mav = os.path.join(src, "mav0")
    with Writer(out) as w:
        cams = [c for c in ("cam0", "cam1") if os.path.isdir(os.path.join(mav, c))]
        conns = {c: w.add_connection("/%s/image_raw" % c, Img.__msgtype__, typestore=ts) for c in cams}
        ci = w.add_connection("/imu0", Imu.__msgtype__, typestore=ts)
        msgs = []
        for c in cams:
            with open(os.path.join(mav, c, "data.csv")) as f:
                for row in csv.reader(f):
                    if row and not row[0].startswith("#"):
                        msgs.append((int(row[0]), c, row[1].strip()))
        with open(os.path.join(mav, "imu0", "data.csv")) as f:
            for row in csv.reader(f):
                if row and not row[0].startswith("#"):
                    msgs.append((int(row[0]), "imu", [float(x) for x in row[1:7]]))
        msgs.sort(key=lambda m: (m[0], m[1] != "imu"))
        for k, (ns, what, val) in enumerate(msgs):
            if what == "imu":
                m = Imu(header=Hdr(seq=k, stamp=stamp(ns), frame_id="imu0"),
                        orientation=Q(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=np.full(9, -1.0),
                        angular_velocity=V3(x=val[0], y=val[1], z=val[2]), angular_velocity_covariance=np.zeros(9),
                        linear_acceleration=V3(x=val[3], y=val[4], z=val[5]), linear_acceleration_covariance=np.zeros(9))
                w.write(ci, ns, ts.serialize_ros1(m, Imu.__msgtype__))
            else:
                a = np.asarray(Image.open(os.path.join(mav, what, "data", val)).convert("L"))
                m = Img(header=Hdr(seq=k, stamp=stamp(ns), frame_id=what), height=a.shape[0], width=a.shape[1],
                        encoding="mono8", is_bigendian=0, step=a.shape[1], data=a.reshape(-1))
                w.write(conns[what], ns, ts.serialize_ros1(m, Img.__msgtype__))
    print("wrote", out)

if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
)PY";
    }
    {
        std::ofstream f(dir + "/README.txt");
        f << "A kestrel flight as a EuRoC MAV dataset (kestrel vio export). The body frame is the IMU's:\n"
             "x forward, y left, z up; the world is ENU (z up), so gravity is -z. cam0 looks DOWN.\n\n"
             "  mav0/cam0  " << o.camHz << " Hz, " << o.w << "x" << o.h << ", pinhole, no distortion"
          << (o.real ? ", ROLLING SHUTTER + motion blur (--real)" : "") << "\n"
          << "  mav0/imu0  " << o.imuHz << " Hz, EuRoC's ADIS16448 noise and bias walk\n"
             "  mav0/state_groundtruth_estimate0  the truth (EuRoC columns)\n"
             "  mav0/range0, baro0  the downward rangefinder (m along the body's down axis) and the baro\n"
             "  groundtruth.tum     the same truth, TUM format (t x y z qx qy qz qw, seconds)\n"
             "  est_kestrel_*.tum   this tree's own downward VIO on the same frames (position; its\n"
             "                      attitude is the IMU's, given): the baseline\n\n"
             "ORB-SLAM3 (reads this folder as is):\n"
             "  ./Examples/Monocular-Inertial/mono_inertial_euroc Vocabulary/ORBvoc.txt DIR/configs/orbslam3.yaml \\\n"
             "      DIR DIR/timestamps.txt kestrel\n"
             "  -> f_kestrel.txt (TUM; timestamps in ns are understood by kestrel vio eval)\n"
          << (o.stereo ? "  stereo: ./Examples/Stereo-Inertial/stereo_inertial_euroc ... (same arguments)\n" : "")
          << "OpenVINS (ROS): python make_rosbag.py DIR kestrel.bag, then\n"
             "  roslaunch ov_msckf subscribe.launch config_path:=DIR/configs/estimator_config.yaml\n"
             "  and rosbag play kestrel.bag; record its odometry as TUM\n"
             "VINS-Fusion (ROS): the same bag; rosrun vins vins_node DIR/configs/vins_fusion.yaml\n"
          << "slam-rs (rerun-io/examples-monorepo, packages/slam-rs; mono/stereo + IMU, loop closing):\n"
             "  dataforge-convert euroc --root DIR     (its converter: EuRoC -> a Rerun recording)\n"
             "  then slam-rs replay ... --out slam_rs.csv  (see its docs/reproduce.md for the catalog step);\n"
             "  kestrel vio eval reads its CSV by the column names in the header\n"
          << (o.stereo ? "Basalt: basalt_vio --dataset-path DIR --cam-calib DIR/configs/basalt_calib.json "
                         "--dataset-type euroc --config-path <basalt>/data/euroc_config.json --save-trajectory tum\n"
                       : "Basalt needs a stereo pair: export again with --stereo\n")
          << "\nScore any of them:\n  kestrel vio eval --truth DIR --est f_kestrel.txt --est DIR/est_kestrel_plane.tum\n"
             "\nThese configs are written from the calibration above; they have not been run against\n"
             "every system here. A key a system's version wants that is missing: take it from that\n"
             "system's own EuRoC config -- the IMU and the camera model are the same kind.\n";
    }
}

// ---------------------------------------------------------------------- export
int runExport(const std::vector<std::string>& a) {
    Opts o;
    for (size_t i = 0; i < a.size(); ++i) {
        const bool more = i + 1 < a.size();
        const std::string& s = a[i];
        if (s == "--out" && more) o.out = a[++i];
        else if (s == "--world" && more) o.world = a[++i];
        else if (s == "--place" && more) { o.placeDir = a[++i]; o.world = "place"; }
        else if (s == "--seed" && more) o.seed = unsigned(std::atoi(a[++i].c_str()));
        else if (s == "--alt" && more) o.alt = float(std::atof(a[++i].c_str()));
        else if (s == "--speed" && more) o.speed = float(std::atof(a[++i].c_str()));
        else if (s == "--trip" && more) o.trip = a[++i];
        else if (s == "--cam-hz" && more) o.camHz = std::atoi(a[++i].c_str());
        else if (s == "--imu-hz" && more) o.imuHz = std::atoi(a[++i].c_str());
        else if (s == "--size" && more) std::sscanf(a[++i].c_str(), "%dx%d", &o.w, &o.h);
        else if (s == "--hfov" && more) o.hfov = float(std::atof(a[++i].c_str()));
        else if (s == "--real") o.real = true;
        else if (s == "--wind" && more) o.wind = float(std::atof(a[++i].c_str()));
        else if (s == "--stereo") o.stereo = true;
        else if (s == "--snow") o.snow = 1.f;
        else if (s == "--frames" && more) o.maxFrames = std::atoi(a[++i].c_str());
        else if (s == "--no-baseline") o.own = false;
        else { std::fprintf(stderr, "kestrel vio export: bad argument '%s'\n%s", s.c_str(), usageText()); return 2; }
    }
    if (o.out.empty()) { std::fprintf(stderr, "kestrel vio export needs --out DIR\n%s", usageText()); return 2; }
    if (o.world != "region" && o.world != "place" && o.world != "town" && o.world != "woodland") {
        std::fprintf(stderr, "kestrel vio export: --world region|town|woodland, or --place MAPDIR\n");
        return 2;
    }
    if (o.camHz < 1 || o.camHz > 100 || o.imuHz < o.camHz || 1000 % o.imuHz != 0 || 1000 % o.camHz != 0 || o.w < 64 ||
        o.h < 48 || o.alt < 2.f || o.speed <= 0.f) {
        std::fprintf(stderr, "kestrel vio export: --cam-hz and --imu-hz must divide 1000 (imu >= cam), --size at "
                             "least 64x48, --alt >= 2, --speed > 0\n");
        return 2;
    }
    // THE WORLD.
    std::shared_ptr<sim::VoxelWorld> world;
    sim::WorldSpawn sp;
    std::string why;
    if (o.world == "place") {
        world = kplace::placeShared(o.placeDir, &sp, nullptr, why);
        if (!world) { std::fprintf(stderr, "kestrel vio export: %s\n", why.c_str()); return 3; }
    } else if (o.world == "region") {
        sim::RegionParams rp;
        rp.seed = o.seed;
        world = sim::regionShared(rp, &sp);
    } else {
        // The small worlds (a 96 m town, an 80 m wood): seconds to build, for
        // a short trip -- and the smoke test.
        world = std::make_shared<sim::VoxelWorld>();
        if (o.world == "town") { sim::TownParams t; t.seed = o.seed; sim::genTown(*world, t, &sp); }
        else { sim::WoodlandParams t; t.seed = o.seed; sim::genWoodland(*world, t, &sp); }
    }
    const sim::VoxelWorld& w = *world;
    const float floorZ = sp.sGround;
    const double u0 = floorZ + o.alt - 0.08;          // the lens's height (the body origin)
    const std::vector<Sample> S = fly(o, sp.sx, sp.sy, u0);
    const double T = S.back().t;
    std::printf("[vio] %s, %.0f s of flight at %.0f m, %d Hz camera, %d Hz IMU%s%s -> %s\n",
                o.world == "place" ? ("place " + o.placeDir).c_str() : (o.world + " seed " + std::to_string(o.seed)).c_str(),
                T, double(o.alt), o.camHz, o.imuHz, o.real ? ", REAL camera" : "", o.stereo ? ", stereo" : "",
                o.out.c_str());
    fs::create_directories(o.out + "/mav0/cam0/data");
    if (o.stereo) fs::create_directories(o.out + "/mav0/cam1/data");
    fs::create_directories(o.out + "/mav0/imu0");
    fs::create_directories(o.out + "/mav0/state_groundtruth_estimate0");
    fs::create_directories(o.out + "/mav0/range0");
    fs::create_directories(o.out + "/mav0/baro0");
    const long long T0 = 1'700'000'000'000'000'000LL;     // ns: an epoch-like zero
    auto ns = [&](double t) { return T0 + (long long)std::llround(t * 1e9); };
    // The origin: positions are written relative to the start (EuRoC-sized numbers).
    const double oe = S.front().e, on = S.front().n, ou = S.front().u;
    // THE IMU: at imuHz, the truth differentiated at 1 kHz, then the noise.
    {
        std::mt19937 rng(o.seed * 104729u + 7u);
        std::normal_distribution<double> N(0.0, 1.0);
        double bg[3] = {0.0021, -0.0013, 0.0008}, ba[3] = {0.04, -0.03, 0.06};
        const double dtI = 1.0 / o.imuHz;
        const int step = 1000 / o.imuHz;
        std::ofstream f(o.out + "/mav0/imu0/data.csv");
        f << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],"
             "a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
        std::ofstream g(o.out + "/mav0/state_groundtruth_estimate0/data.csv");
        g << "#timestamp, p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z [], "
             "v_RS_R_x [m s^-1], v_RS_R_y [m s^-1], v_RS_R_z [m s^-1], b_w_RS_S_x [rad s^-1], b_w_RS_S_y [rad s^-1], "
             "b_w_RS_S_z [rad s^-1], b_a_RS_S_x [m s^-2], b_a_RS_S_y [m s^-2], b_a_RS_S_z [m s^-2]\n";
        std::ofstream tum(o.out + "/groundtruth.tum");
        char b[512];
        for (size_t k = 1; k + 1 < S.size(); k += size_t(step)) {
            const Sample &p = S[k - 1], &c = S[k], &q = S[k + 1];
            const M3 Rp = rWB(p.roll, p.pitch, p.yaw), Rc = rWB(c.roll, c.pitch, c.yaw), Rq = rWB(q.roll, q.pitch, q.yaw);
            double wv[3];
            logSO3(mul(tr(Rp), Rq), wv);
            for (double& x : wv) x /= 2e-3;
            const double aw[3] = {(q.e - 2 * c.e + p.e) / 1e-6, (q.n - 2 * c.n + p.n) / 1e-6, (q.u - 2 * c.u + p.u) / 1e-6 + 9.81};
            const M3 Rt = tr(Rc);
            double fb[3];
            for (int r = 0; r < 3; ++r) fb[r] = Rt[size_t(r * 3)] * aw[0] + Rt[size_t(r * 3 + 1)] * aw[1] + Rt[size_t(r * 3 + 2)] * aw[2];
            for (int r = 0; r < 3; ++r) {
                bg[r] += GYR_RW * std::sqrt(dtI) * N(rng);
                ba[r] += ACC_RW * std::sqrt(dtI) * N(rng);
            }
            double gm[3], am[3];
            for (int r = 0; r < 3; ++r) {
                gm[r] = wv[r] + bg[r] + GYR_ND / std::sqrt(dtI) * N(rng);
                am[r] = fb[r] + ba[r] + ACC_ND / std::sqrt(dtI) * N(rng);
            }
            std::snprintf(b, sizeof b, "%lld,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n", ns(c.t), gm[0], gm[1], gm[2], am[0], am[1], am[2]);
            f << b;
            double qw, qx, qy, qz;
            quat(Rc, qw, qx, qy, qz);
            std::snprintf(b, sizeof b, "%lld,%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.9f,%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n",
                          ns(c.t), c.e - oe, c.n - on, c.u - ou, qw, qx, qy, qz, c.ve, c.vn, c.vu, bg[0], bg[1], bg[2],
                          ba[0], ba[1], ba[2]);
            g << b;
            std::snprintf(b, sizeof b, "%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", double(ns(c.t)) * 1e-9, c.e - oe,
                          c.n - on, c.u - ou, qx, qy, qz, qw);
            tum << b;
        }
    }
    // THE CAMERA(S), and this tree's own VIO on the same frames.
    kvid::DownCam cam(o.w, o.h, o.hfov), cam1(o.w, o.h, o.hfov);
    {
        kvid::DownCam::Realism r;
        r.on = o.real;
        r.windMps = std::max(1.f, o.wind);
        cam.setRealism(r);
        cam1.setRealism(r);
        cam.setSnow(o.snow);
        cam1.setSnow(o.snow);
    }
    writeConfigs(o.out, o, cam.cam());
    struct Own { std::string name; std::unique_ptr<kvid::DownVio> v; std::ofstream f; };
    std::vector<Own> own;
    if (o.own) {
        for (const char* nm : {"plane", "fused"}) {
            Own x;
            x.name = nm;
            x.v.reset(new kvid::DownVio);
            x.v->init(cam);
            kvid::DownVio::FusedParams fp;
            if (std::string(nm) == "fused") { fp.on = true; fp.parallax = true; fp.beamStat = 2; }
            x.v->setFused(fp);
            x.v->setSurfaceAware(std::string(nm) == "plane");
            kvid::DownVio::Sensors sn;
            sn.on = o.real;
            x.v->setSensors(sn);
            x.f.open(o.out + "/est_kestrel_" + x.name + ".tum");
            own.push_back(std::move(x));
        }
    }
    std::ofstream c0(o.out + "/mav0/cam0/data.csv"), c1, ts(o.out + "/timestamps.txt");
    c0 << "#timestamp [ns],filename\n";
    if (o.stereo) { c1.open(o.out + "/mav0/cam1/data.csv"); c1 << "#timestamp [ns],filename\n"; }
    std::ofstream rf(o.out + "/mav0/range0/data.csv"), bf(o.out + "/mav0/baro0/data.csv");
    rf << "#timestamp [ns],range [m]\n";
    bf << "#timestamp [ns],height [m] (above the start, drifting)\n";
    std::mt19937 rng(o.seed * 7u + 3u);
    std::normal_distribution<double> N(0.0, 1.0);
    double baroDrift = 0;
    const int step = 1000 / o.camHz;
    const int ownEvery = std::max(1, o.camHz / 10);     // the onboard VIO's 10 Hz
    int frame = 0;
    const auto tc0 = std::chrono::steady_clock::now();
    auto airframe = [&](const Sample& s, double de = 0, double dn = 0) {
        sim::CamPose a;
        a.e = float(s.e + de); a.n = float(s.n + dn); a.u = float(s.u + 0.08);
        a.rollDeg = s.roll; a.pitchDeg = s.pitch; a.yawDeg = s.yaw;
        return a;
    };
    bool ownStarted = false;
    for (size_t k = size_t(step); k + 1 < S.size(); k += size_t(step)) {
        if (o.maxFrames > 0 && frame >= o.maxFrames) break;
        const Sample& s = S[k];
        const Sample& p = S[k - size_t(step)];
        const double dtF = s.t - p.t;
        const sim::CamPose a = airframe(s);
        cam.setMotion(float(s.ve), float(s.vn), float(s.vu), float((s.roll - p.roll) / dtF), float((s.pitch - p.pitch) / dtF),
                      float(std::remainder(s.yaw - p.yaw, 360.0) / dtF), s.t);
        cam.render(w, a, floorZ, sp.sx, sp.sy, unsigned(frame + 2));
        const long long tn = ns(s.t);
        const std::string name = std::to_string(tn) + ".png";
        cv::imwrite(o.out + "/mav0/cam0/data/" + name, cam.grey());
        c0 << tn << "," << name << "\n";
        ts << tn << "\n";
        if (o.stereo) {
            // cam1 is to the RIGHT of cam0 by the baseline: body -y.
            const M3 R = rWB(s.roll, s.pitch, s.yaw);
            const double off[3] = {-R[1] * o.baselineM, -R[4] * o.baselineM, -R[7] * o.baselineM};
            sim::CamPose a1 = airframe(s, off[0], off[1]);
            a1.u = float(s.u + 0.08 + off[2]);
            cam1.setMotion(float(s.ve), float(s.vn), float(s.vu), float((s.roll - p.roll) / dtF),
                           float((s.pitch - p.pitch) / dtF), float(std::remainder(s.yaw - p.yaw, 360.0) / dtF), s.t);
            cam1.render(w, a1, floorZ, sp.sx, sp.sy, unsigned(frame + 2));
            cv::imwrite(o.out + "/mav0/cam1/data/" + name, cam1.grey());
            c1 << tn << "," << name << "\n";
        }
        // The baro: drift and noise; what the FC's EKF would call the height.
        baroDrift += 0.02 * std::sqrt(dtF) * N(rng);
        const double ekfH = (s.u - S.front().u) + o.alt + baroDrift + 0.05 * N(rng);
        bf << tn << "," << ekfH - o.alt << "\n";
        if (o.own && frame % ownEvery == 0) {
            for (Own& x : own) {
                if (!ownStarted) x.v->reset(a, ekfH, w);
                // the IMU's horizontal acceleration since the last step, world frame
                const Sample& q = S[k + 1];
                const Sample& m = S[k - 1];
                const double aE = (q.e - 2 * s.e + m.e) / 1e-6, aN = (q.n - 2 * s.n + m.n) / 1e-6;
                x.v->imuAccel(aE + 0.03 + 0.05 * N(rng), aN - 0.02 + 0.05 * N(rng), s.t);
                x.v->step(cam, a, ekfH, w, s.t);
                double qw, qx, qy, qz;
                quat(rWB(s.roll, s.pitch, s.yaw), qw, qx, qy, qz);
                char b[256];
                std::snprintf(b, sizeof b, "%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", double(tn) * 1e-9, x.v->e() - oe,
                              x.v->n() - on, ekfH - o.alt, qx, qy, qz, qw);
                x.f << b;
            }
            if (!own.empty()) rf << tn << "," << own[0].v->rangefinder() << "\n";
            ownStarted = true;
        }
        ++frame;
        if (frame % 200 == 0) {
            const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - tc0).count();
            std::printf("[vio] %d frames (%.0f s of %.0f), %.0f ms a frame\n", frame, s.t, T, 1000.0 * el / frame);
            std::fflush(stdout);
        }
    }
    std::printf("[vio] wrote %d frames%s to %s; see its README.txt\n", frame, o.stereo ? " (x2)" : "", o.out.c_str());
    return 0;
}

// ------------------------------------------------------------------------ eval
struct Pose { double t, p[3], q[4]; };          // q: x y z w
bool readTraj(const std::string& path, std::vector<Pose>& out, std::string& why) {
    std::string file = path;
    if (fs::is_directory(path)) {
        if (fs::exists(path + "/groundtruth.tum")) file = path + "/groundtruth.tum";
        else file = path + "/mav0/state_groundtruth_estimate0/data.csv";
    }
    std::ifstream f(file);
    if (!f) { why = "cannot read " + file; return false; }
    const bool euroc = file.find(".csv") != std::string::npos;
    std::string line;
    // A HEADER WITH NAMES (any CSV a system writes: slam-rs, evo, a script):
    // the columns found by name -- t/timestamp, x y z (or p_*_x, tx, px),
    // qx qy qz qw (or q_*_x ...). Without one: TUM or EuRoC by position.
    int ct = -1, cp[3] = {-1, -1, -1}, cq[4] = {-1, -1, -1, -1};   // q: x y z w
    auto lower = [](std::string v) { for (char& ch : v) ch = char(std::tolower(static_cast<unsigned char>(ch))); return v; };
    while (std::getline(f, line)) {
        std::string h = line;
        if (!h.empty() && h[0] == '#') h = h.substr(1);
        if (!h.empty() && (std::isalpha(static_cast<unsigned char>(h[0])) || line[0] == '#') &&
            h.find_first_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ") != std::string::npos) {
            // Split on commas if there are any (EuRoC's "p_RS_R_x [m]" has a
            // space in a name), else on blanks; units in brackets dropped.
            std::vector<std::string> names;
            const bool commas = h.find(',') != std::string::npos;
            std::string cur;
            auto flush = [&]() {
                const size_t br = cur.find('[');
                std::string n = br == std::string::npos ? cur : cur.substr(0, br);
                n.erase(0, n.find_first_not_of(" \t"));
                n.erase(n.find_last_not_of(" \t") + 1);
                if (!n.empty() || commas) names.push_back(lower(n));
                cur.clear();
            };
            for (char ch : h) {
                if (commas ? ch == ',' : (ch == '\t' || ch == ' ')) flush();
                else cur += ch;
            }
            flush();
            for (int k = 0; k < int(names.size()); ++k) {
                const std::string& n = names[size_t(k)];
                auto ends = [&](const char* suf) { const std::string sf(suf); return n.size() >= sf.size() && n.compare(n.size() - sf.size(), sf.size(), sf) == 0; };
                const bool isQ = n.rfind("q", 0) == 0;
                if (ct < 0 && (n.rfind("t", 0) == 0 || n.find("time") != std::string::npos) && !isQ && n.find("_x") == std::string::npos && n != "tx" && n != "ty" && n != "tz") ct = k;
                for (int d = 0; d < 3; ++d) {
                    const char* ax[3] = {"x", "y", "z"};
                    if (!isQ && cp[d] < 0 && (n == ax[d] || n == std::string("t") + ax[d] || n == std::string("p") + ax[d] ||
                                               n == std::string("pos_") + ax[d] || (n.rfind("p", 0) == 0 && ends((std::string("_") + ax[d]).c_str()))))
                        cp[d] = k;
                }
                const char* qa[4] = {"x", "y", "z", "w"};
                for (int d = 0; d < 4; ++d)
                    if (isQ && cq[d] < 0 && (n == std::string("q") + qa[d] || ends((std::string("_") + qa[d]).c_str()))) cq[d] = k;
            }
            continue;
        }
        if (line.empty() || line[0] == '#') continue;
        for (char& c : line)
            if (c == ',') c = ' ';
        std::stringstream ss(line);
        std::vector<double> v;
        double x;
        while (ss >> x) v.push_back(x);
        const bool named = ct >= 0 && cp[0] >= 0 && cp[1] >= 0 && cp[2] >= 0;
        if (named) {
            int mx = std::max({ct, cp[0], cp[1], cp[2]});
            for (int d = 0; d < 4; ++d) mx = std::max(mx, cq[d]);
            if (int(v.size()) <= mx) continue;
            Pose p;
            p.t = v[size_t(ct)] > 1e12 ? v[size_t(ct)] * 1e-9 : v[size_t(ct)];
            for (int d = 0; d < 3; ++d) p.p[d] = v[size_t(cp[d])];
            for (int d = 0; d < 4; ++d) p.q[d] = cq[d] >= 0 ? v[size_t(cq[d])] : (d == 3 ? 1.0 : 0.0);
            out.push_back(p);
            continue;
        }
        if (v.size() < 8) continue;
        Pose p;
        p.t = v[0] > 1e12 ? v[0] * 1e-9 : v[0];      // ns, or s
        p.p[0] = v[1]; p.p[1] = v[2]; p.p[2] = v[3];
        if (v.size() >= 17 || euroc) {                                    // EuRoC: w x y z
            p.q[3] = v[4]; p.q[0] = v[5]; p.q[1] = v[6]; p.q[2] = v[7];
        } else {                                                           // TUM: x y z w
            p.q[0] = v[4]; p.q[1] = v[5]; p.q[2] = v[6]; p.q[3] = v[7];
        }
        out.push_back(p);
    }
    std::sort(out.begin(), out.end(), [](const Pose& a, const Pose& b) { return a.t < b.t; });
    if (out.size() < 3) { why = file + ": fewer than 3 poses"; return false; }
    return true;
}

// est (aligned) = s R x + t, fitted to truth y; mode posyaw: R about z only, s = 1.
void align(const std::vector<std::array<double, 3>>& x, const std::vector<std::array<double, 3>>& y,
           const std::string& mode, double R[9], double t[3], double& s) {
    const size_t n = x.size();
    double mx[3] = {0, 0, 0}, my[3] = {0, 0, 0};
    for (size_t i = 0; i < n; ++i)
        for (int d = 0; d < 3; ++d) { mx[d] += x[i][size_t(d)] / double(n); my[d] += y[i][size_t(d)] / double(n); }
    for (int i = 0; i < 9; ++i) R[i] = (i % 4 == 0) ? 1 : 0;
    s = 1;
    if (mode == "none") { t[0] = t[1] = t[2] = 0; return; }
    if (mode == "posyaw") {
        double sxx = 0, sxy = 0;
        for (size_t i = 0; i < n; ++i) {
            const double ax = x[i][0] - mx[0], ay = x[i][1] - mx[1], bx = y[i][0] - my[0], by = y[i][1] - my[1];
            sxx += ax * bx + ay * by;
            sxy += ax * by - ay * bx;
        }
        const double th = std::atan2(sxy, sxx), c = std::cos(th), sn = std::sin(th);
        R[0] = c; R[1] = -sn; R[3] = sn; R[4] = c;
    } else {
        cv::Matx33d C = cv::Matx33d::zeros();
        double vx = 0;
        for (size_t i = 0; i < n; ++i) {
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) C(a, b) += (y[i][size_t(a)] - my[a]) * (x[i][size_t(b)] - mx[b]) / double(n);
            for (int a = 0; a < 3; ++a) vx += std::pow(x[i][size_t(a)] - mx[a], 2) / double(n);
        }
        cv::Mat Wm, U, Vt;
        cv::SVD::compute(cv::Mat(C), Wm, U, Vt);
        cv::Matx33d Sg = cv::Matx33d::eye();
        if (cv::determinant(U) * cv::determinant(Vt) < 0) Sg(2, 2) = -1;
        const cv::Matx33d Rm = cv::Matx33d(U) * Sg * cv::Matx33d(Vt);
        for (int i = 0; i < 9; ++i) R[i] = Rm.val[i];
        if (mode == "sim3") {
            double tr = 0;
            for (int k = 0; k < 3; ++k) tr += Wm.at<double>(k) * Sg(k, k);
            s = vx > 1e-12 ? tr / vx : 1.0;
        }
    }
    for (int a = 0; a < 3; ++a) t[a] = my[a] - s * (R[a * 3] * mx[0] + R[a * 3 + 1] * mx[1] + R[a * 3 + 2] * mx[2]);
}

int runEval(const std::vector<std::string>& a) {
    std::string truthPath, plot, mode = "posyaw";
    std::vector<std::string> ests;
    double maxDt = 0.02, firstS = 10.0;
    for (size_t i = 0; i < a.size(); ++i) {
        const bool more = i + 1 < a.size();
        if (a[i] == "--truth" && more) truthPath = a[++i];
        else if (a[i] == "--est" && more) ests.push_back(a[++i]);
        else if (a[i] == "--align" && more) mode = a[++i];
        else if (a[i] == "--plot" && more) plot = a[++i];
        else if (a[i] == "--max-dt" && more) maxDt = std::atof(a[++i].c_str());
        else if (a[i] == "--first" && more) firstS = std::atof(a[++i].c_str());
        else { std::fprintf(stderr, "kestrel vio eval: bad argument '%s'\n%s", a[i].c_str(), usageText()); return 2; }
    }
    if (truthPath.empty() || ests.empty() || (mode != "posyaw" && mode != "sim3" && mode != "se3" && mode != "none")) {
        std::fprintf(stderr, "kestrel vio eval needs --truth DIR|FILE and --est FILE; --align posyaw|sim3|se3|none\n");
        return 2;
    }
    std::vector<Pose> truth;
    std::string why;
    if (!readTraj(truthPath, truth, why)) { std::fprintf(stderr, "kestrel vio eval: %s\n", why.c_str()); return 3; }
    auto truthAt = [&](double t, double out[3]) {
        auto it = std::lower_bound(truth.begin(), truth.end(), t, [](const Pose& p, double v) { return p.t < v; });
        if (it == truth.end() || it == truth.begin()) return false;
        const Pose &b = *it, &a0 = *(it - 1);
        if (b.t - a0.t > 0.1 || std::min(t - a0.t, b.t - t) > maxDt + 0.5 * (b.t - a0.t)) return false;
        const double f = (t - a0.t) / std::max(1e-9, b.t - a0.t);
        for (int d = 0; d < 3; ++d) out[d] = a0.p[d] + f * (b.p[d] - a0.p[d]);
        return true;
    };
    std::printf("%-34s %6s %8s %8s %8s %7s %9s %10s\n", "estimate", "poses", "ATE rms", "mean", "max", "scale", "path m",
                "end (10s)");
    struct Curve { std::string name; std::vector<std::array<double, 3>> pts; };
    std::vector<Curve> curves;
    std::vector<std::array<double, 3>> truthPts;
    for (const Pose& p : truth) truthPts.push_back({p.p[0], p.p[1], p.p[2]});
    int rc = 0;
    for (const std::string& e : ests) {
        std::vector<Pose> est;
        if (!readTraj(e, est, why)) { std::fprintf(stderr, "  %s: %s\n", e.c_str(), why.c_str()); rc = 3; continue; }
        std::vector<std::array<double, 3>> X, Y;
        std::vector<double> tt;
        for (const Pose& p : est) {
            double y[3];
            if (!truthAt(p.t, y)) continue;
            X.push_back({p.p[0], p.p[1], p.p[2]});
            Y.push_back({y[0], y[1], y[2]});
            tt.push_back(p.t);
        }
        if (X.size() < 10) { std::fprintf(stderr, "  %s: only %zu poses match the truth's times\n", e.c_str(), X.size()); rc = 3; continue; }
        double R[9], t[3], s;
        align(X, Y, mode, R, t, s);
        double sum2 = 0, sum = 0, mx = 0, path = 0;
        std::vector<std::array<double, 3>> Z(X.size());
        for (size_t i = 0; i < X.size(); ++i) {
            for (int d = 0; d < 3; ++d) Z[i][size_t(d)] = s * (R[d * 3] * X[i][0] + R[d * 3 + 1] * X[i][1] + R[d * 3 + 2] * X[i][2]) + t[d];
            const double err = std::sqrt(std::pow(Z[i][0] - Y[i][0], 2) + std::pow(Z[i][1] - Y[i][1], 2) + std::pow(Z[i][2] - Y[i][2], 2));
            sum2 += err * err; sum += err; mx = std::max(mx, err);
            if (i) path += std::sqrt(std::pow(Y[i][0] - Y[i - 1][0], 2) + std::pow(Y[i][1] - Y[i - 1][1], 2) + std::pow(Y[i][2] - Y[i - 1][2], 2));
        }
        // THE END, aligned on the first `firstS` seconds only (4 DoF): where it
        // thinks it finished against where it did.
        double endErr = -1;
        {
            std::vector<std::array<double, 3>> X0, Y0;
            for (size_t i = 0; i < X.size() && tt[i] - tt[0] <= firstS; ++i) { X0.push_back(X[i]); Y0.push_back(Y[i]); }
            if (X0.size() >= 5) {
                double R0[9], t0[3], s0;
                align(X0, Y0, "posyaw", R0, t0, s0);
                const auto& xe = X.back();
                const auto& ye = Y.back();
                double z[3];
                for (int d = 0; d < 3; ++d) z[d] = (R0[d * 3] * xe[0] + R0[d * 3 + 1] * xe[1] + R0[d * 3 + 2] * xe[2]) + t0[d];
                endErr = std::hypot(z[0] - ye[0], z[1] - ye[1]);
            }
        }
        const double n = double(X.size());
        std::printf("%-34s %6zu %8.2f %8.2f %8.2f %7.3f %9.0f %10.2f\n", fs::path(e).filename().string().c_str(), X.size(),
                    std::sqrt(sum2 / n), sum / n, mx, s, path, endErr);
        curves.push_back({fs::path(e).filename().string(), Z});
    }
    std::printf("(m; aligned %s over the whole run; \"end\": horizontal error at the last pose with the estimate "
                "aligned on its first %.0f s only)\n", mode.c_str(), firstS);
    if (!plot.empty() && !curves.empty()) {
        double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
        for (const auto& p : truthPts) { x0 = std::min(x0, p[0]); x1 = std::max(x1, p[0]); y0 = std::min(y0, p[1]); y1 = std::max(y1, p[1]); }
        const double m = 0.12 * std::max(x1 - x0, y1 - y0) + 5;
        x0 -= m; x1 += m; y0 -= m; y1 += m;
        const int W = 900, H = 900;
        const double sc = std::min(W / (x1 - x0), (H - 60) / (y1 - y0));
        cv::Mat img(H, W, CV_8UC3, cv::Scalar(26, 30, 34));
        auto P = [&](const std::array<double, 3>& p) { return cv::Point(int((p[0] - x0) * sc), H - 10 - int((p[1] - y0) * sc)); };
        const cv::Scalar cols[] = {{90, 200, 255}, {120, 230, 120}, {255, 170, 90}, {200, 120, 255}, {80, 80, 240}};
        std::vector<cv::Point> tp;
        for (const auto& p : truthPts) tp.push_back(P(p));
        cv::polylines(img, tp, false, cv::Scalar(235, 235, 235), 2, cv::LINE_AA);
        cv::putText(img, "truth", {12, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
        for (size_t c = 0; c < curves.size(); ++c) {
            std::vector<cv::Point> pp;
            for (const auto& p : curves[c].pts) pp.push_back(P(p));
            cv::polylines(img, pp, false, cols[c % 5], 1, cv::LINE_AA);
            cv::putText(img, curves[c].name, {12, 48 + 22 * int(c)}, cv::FONT_HERSHEY_SIMPLEX, 0.55, cols[c % 5], 1, cv::LINE_AA);
        }
        cv::imwrite(plot, img);
        std::printf("wrote %s\n", plot.c_str());
    }
    return rc;
}
}  // namespace

const char* usageText() {
    return "kestrel vio export --out DIR [--world region|town|woodland [--seed N] | --place MAPDIR] [--alt M]\n"
           "                   [--speed M/S]\n"
           "                   [--trip \"N,E;N,E...\"] [--cam-hz HZ] [--imu-hz HZ] [--size WxH] [--hfov DEG]\n"
           "                   [--real] [--wind M/S] [--snow] [--stereo] [--frames N] [--no-baseline]\n"
           "  A flight of the downward camera as a EuRoC MAV dataset -- the folder layout\n"
           "  OpenVINS, VINS-Mono/Fusion, ORB-SLAM3, Basalt, OKVIS and Kimera read -- with\n"
           "  configs for them written from the same calibration (DIR/configs, DIR/README.txt),\n"
           "  the truth, and this tree's own downward VIO on the same frames (est_kestrel_*.tum).\n"
           "  Defaults: the revisit trip at 40 m, 5 m/s, 20 Hz 480x360 100 deg, IMU 200 Hz with\n"
           "  EuRoC's noise; 12 s of wiggle first, so a VIO can initialise. --snow: fresh snow\n"
           "  on every open surface -- the fields go blank, the trees and walls still show.\n"
           "kestrel vio eval --truth DIR|FILE --est FILE [--est FILE ...] [--align posyaw|sim3|se3|none]\n"
           "                 [--plot FILE.png] [--first S]\n"
           "  Each estimate (TUM or EuRoC CSV; seconds or ns) scored against the truth: ATE after\n"
           "  alignment (posyaw: what a VIO cannot observe; sim3 adds scale), and the error at the\n"
           "  end with the estimate aligned on its first S seconds (10) only.\n";
}

int run(const std::vector<std::string>& args) {
    if (args.empty() || args[0] == "--help" || args[0] == "-h") { std::fputs(usageText(), stdout); return args.empty() ? 2 : 0; }
    const std::vector<std::string> rest(args.begin() + 1, args.end());
    if (args[0] == "export") return runExport(rest);
    if (args[0] == "eval") return runEval(rest);
    std::fprintf(stderr, "kestrel vio: export or eval (got '%s')\n%s", args[0].c_str(), usageText());
    return 2;
}

}  // namespace kvd
