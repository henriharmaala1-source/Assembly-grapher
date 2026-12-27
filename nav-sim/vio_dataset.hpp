#pragma once
// ---------------------------------------------------------------------------
// THE OTHER VIO SYSTEMS: the simulator's flights as datasets they read, and
// their answers scored against the truth.
//
//   kestrel vio export --out DIR [--world region | --place MAPDIR] ...
//       A flight of the downward camera (DownCam, with --real its rolling
//       shutter, blur and swaying canopy) over the world, written as a EuRoC
//       MAV dataset (the ASL folder layout OpenVINS, VINS-Mono/Fusion,
//       ORB-SLAM3, Basalt, OKVIS and Kimera all read):
//         DIR/mav0/cam0/data/<ns>.png + data.csv + sensor.yaml   (20 Hz)
//         DIR/mav0/cam1/...                                      (--stereo)
//         DIR/mav0/imu0/data.csv + sensor.yaml                   (200 Hz)
//         DIR/mav0/state_groundtruth_estimate0/data.csv          (the truth)
//         DIR/mav0/range0/data.csv, baro0/data.csv               (extras: the
//                                       downward rangefinder and the baro)
//       and beside it: groundtruth.tum, timestamps.txt (ORB-SLAM3's list),
//       configs/ for ORB-SLAM3, OpenVINS, VINS-Fusion and Basalt written from
//       the SAME calibration, README.txt with the command lines -- and this
//       tree's own downward VIO run on the same frames (est_kestrel_*.tum),
//       the baseline the others are compared with.
//
//   kestrel vio eval --truth DIR|FILE --est FILE [--est FILE ...] [--align
//                    posyaw|sim3|se3|none] [--plot FILE.png]
//       Each estimate (TUM "t x y z qx qy qz qw", or EuRoC CSV) associated
//       with the truth by timestamp, aligned (posyaw: the 4 degrees of freedom
//       a VIO cannot observe, the default; sim3 adds scale, for monocular
//       systems without an IMU), and scored: ATE (RMSE, mean, max), the
//       scale, and the error at the END with the estimate aligned on its
//       first 10 s only -- the revisit question: back where it started, how
//       far off does it think it is.
//
// The IMU is synthesised from the trajectory exactly (specific force and body
// rate by differentiating the 1 kHz truth), then given EuRoC's ADIS16448
// noise densities and bias random walks, so the defaults those systems ship
// for EuRoC are the right ones here too.
// ---------------------------------------------------------------------------

#include <string>
#include <vector>

namespace kvd {

int run(const std::vector<std::string>& args);     // kestrel vio export|eval ...
const char* usageText();

}  // namespace kvd
