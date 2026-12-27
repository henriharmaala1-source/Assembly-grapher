// kestrel-orbslam-euroc -- ORB-SLAM3 over a EuRoC MAV folder (`kestrel vio
// export`, or EuRoC itself), mono-inertial or stereo-inertial, writing the
// pose it reports frame by frame as TUM: what an aircraft flying it would have
// had, then and there (not the trajectory re-optimised after the flight).
//
//   kestrel-orbslam-euroc VOCAB SETTINGS.yaml DATASET [mono|stereo|vision] [OUT.tum]
//
// vision: monocular WITHOUT the IMU (scale arbitrary: score it with --align
// sim3) -- the check that the images track, apart from the inertial part.
//
// The examples upstream (mono_inertial_euroc) do the same but are not built
// by the headless patch. GPLv3, like everything in this folder.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "System.h"

namespace {
struct Img { long long ns; std::string file; };
struct Imu { long long ns; double g[3], a[3]; };

std::vector<Img> readCam(const std::string& dir) {
    std::vector<Img> v;
    std::ifstream f(dir + "/data.csv");
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        const size_t c = line.find(',');
        if (c == std::string::npos) continue;
        std::string name = line.substr(c + 1);
        name.erase(name.find_last_not_of(" \r\n") + 1);
        name.erase(0, name.find_first_not_of(' '));
        v.push_back({std::stoll(line.substr(0, c)), dir + "/data/" + name});
    }
    return v;
}
std::vector<Imu> readImu(const std::string& file) {
    std::vector<Imu> v;
    std::ifstream f(file);
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::stringstream ss(line);
        Imu s;
        if (ss >> s.ns >> s.g[0] >> s.g[1] >> s.g[2] >> s.a[0] >> s.a[1] >> s.a[2]) v.push_back(s);
    }
    return v;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: kestrel-orbslam-euroc VOCAB SETTINGS.yaml DATASET [mono|stereo|vision] [OUT.tum]\n");
        return 2;
    }
    const std::string vocab = argv[1], settings = argv[2], ds = argv[3];
    const bool stereo = argc > 4 && std::string(argv[4]) == "stereo";
    const bool vision = argc > 4 && std::string(argv[4]) == "vision";
    const std::string out = argc > 5 ? argv[5] : ds + "/est_orbslam3.tum";
    const std::vector<Img> c0 = readCam(ds + "/mav0/cam0");
    const std::vector<Img> c1 = stereo ? readCam(ds + "/mav0/cam1") : std::vector<Img>{};
    const std::vector<Imu> imu = readImu(ds + "/mav0/imu0/data.csv");
    if (c0.empty() || imu.empty() || (stereo && c1.size() != c0.size())) {
        std::fprintf(stderr, "no cam0/imu0 (or cam1) under %s/mav0\n", ds.c_str());
        return 3;
    }
    ORB_SLAM3::System slam(vocab, settings,
                           stereo ? ORB_SLAM3::System::IMU_STEREO
                                  : vision ? ORB_SLAM3::System::MONOCULAR : ORB_SLAM3::System::IMU_MONOCULAR,
                           false);
    std::ofstream f(out);
    size_t k = 0;
    int ok = 0, lostN = 0;
    double ms = 0;
    // The IMU before the first frame starts the preintegration.
    while (k < imu.size() && imu[k].ns <= c0[0].ns) ++k;
    for (size_t i = 0; i < c0.size(); ++i) {
        const cv::Mat im = cv::imread(c0[i].file, cv::IMREAD_GRAYSCALE);
        if (im.empty()) { std::fprintf(stderr, "cannot read %s\n", c0[i].file.c_str()); return 3; }
        std::vector<ORB_SLAM3::IMU::Point> meas;
        if (i > 0)
            for (; k < imu.size() && imu[k].ns <= c0[i].ns; ++k)
                meas.emplace_back(float(imu[k].a[0]), float(imu[k].a[1]), float(imu[k].a[2]), float(imu[k].g[0]),
                                  float(imu[k].g[1]), float(imu[k].g[2]), double(imu[k].ns) * 1e-9);
        const double t = double(c0[i].ns) * 1e-9;
        const auto t0 = std::chrono::steady_clock::now();
        Sophus::SE3f Tcw;
        if (stereo) {
            const cv::Mat r = cv::imread(c1[i].file, cv::IMREAD_GRAYSCALE);
            Tcw = slam.TrackStereo(im, r, t, meas);
        } else {
            Tcw = vision ? slam.TrackMonocular(im, t) : slam.TrackMonocular(im, t, meas);
        }
        ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        const int st = slam.GetTrackingState();   // 2: OK, 3: recently lost
        if (st == 2) {
            ++ok;
            const Sophus::SE3f Twc = Tcw.inverse();
            const Eigen::Vector3f p = Twc.translation();
            const Eigen::Quaternionf q = Twc.unit_quaternion();
            char b[256];
            std::snprintf(b, sizeof b, "%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", t, p.x(), p.y(), p.z(), q.x(), q.y(),
                          q.z(), q.w());
            f << b;
        } else if (i > 0) {
            ++lostN;
        }
        if (i % 200 == 0) {
            std::printf("[orbslam3] frame %zu of %zu: state %d, %d tracked, %.1f ms a frame\n", i, c0.size(), st, ok,
                        ms / double(i + 1));
            std::fflush(stdout);
        }
    }
    slam.Shutdown();
    std::printf("[orbslam3] %d of %zu frames tracked (%d not), %.1f ms a frame -> %s\n", ok, c0.size(), lostN,
                ms / double(c0.size()), out.c_str());
    return 0;
}
