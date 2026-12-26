cmake_minimum_required(VERSION 3.16)
project(kestrel CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS
  core imgproc video videoio highgui tracking dnn)
# calib3d carries StereoBM/StereoSGBM; only the stereo bench needs it, so it is
# looked up separately and the tool is skipped rather than failing the build.
find_package(OpenCV QUIET COMPONENTS calib3d)

# THE NAVIGATION CORE, shared with nav-sim: camera model, frame sources (the
# D435i through librealsense loaded at RUN time, so this builds and runs with no
# SDK installed), voxel map, bearing field, primitive planner and swept-volume
# veto. One copy -- see ../navcore/CMakeLists.txt.
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../navcore
                 ${CMAKE_CURRENT_BINARY_DIR}/navcore)

add_executable(kestrel
  src/main.cpp
  # D435i stereo -> voxel map -> swept-volume plan (navcore's NavPipeline).
  src/voxel_nav.cpp
  # A drone in a box, no GPS: --station. StationTrip is also what nav-sim flies.
  src/station_trip.cpp
  src/station_app.cpp
  src/world_model.cpp
  src/perception.cpp
  src/scheduler.cpp
  src/road_follow.cpp
  src/controller.cpp
  src/state_estimator.cpp
  src/serial_port.cpp
  src/byte_link.cpp
  src/msp_backend.cpp
  src/mavlink_v2.cpp
  src/mavlink_backend.cpp
  src/lock_tracker.cpp
  src/kalman_center.cpp
  # One seam over both tracker cores, so the runtime, the recorder and
  # replay drive the same thing. See include/tracker_core.hpp.
  src/tracker_core.cpp
  src/lock_tracker_fused.cpp
  src/gray_frame.cpp
  src/crop_filters.cpp
  src/optical_flow.cpp
  src/depth_nav.cpp
  src/i2c_hal.cpp
  src/vl53_tof_source.cpp
  src/mcu_tof_source.cpp
  src/sim_fc_backend.cpp
  src/deliberator.cpp
  src/mission.cpp
  # SCRIPT mode: the compiled-mission interpreter. The COMPILER
  # (src/mission_compile.cpp) is deliberately not here -- missions are
  # translated where they are written, never on the aircraft.
  src/script_mode.cpp
  src/mission_program.cpp
  src/nav_map.cpp
  src/control_mode.cpp
  src/config.cpp
  src/rc_command.cpp
  src/fc_link.cpp
  src/black_box.cpp
  src/realtime.cpp)

target_include_directories(kestrel PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${OpenCV_INCLUDE_DIRS})

target_link_libraries(kestrel PRIVATE navcore ${OpenCV_LIBS} Threads::Threads)

# Offline black-box decoder — a ground tool, not flight code. Links only the
# format code + world_model (for monoNowS / WorldState), no threads/no camera.
add_executable(blackbox_decode
  tools/blackbox_decode.cpp
  src/black_box.cpp
  src/world_model.cpp)
target_include_directories(blackbox_decode PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(blackbox_decode PRIVATE ${OpenCV_LIBS})

# Pi bring-up harness, stage one: do RC/AUX signals reach the Pi at all?
# READ ONLY on the FC -- it links MavlinkBackend for telemetry and never calls
# sendControl. Keep it that way: this is the tool you run before you trust the
# link, so it must not be able to move anything.
add_executable(rc_probe
  tools/rc_probe.cpp
  src/mavlink_backend.cpp
  src/mavlink_v2.cpp
  src/serial_port.cpp
  src/byte_link.cpp)
target_include_directories(rc_probe PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rc_probe PRIVATE Threads::Threads)

# A fake ArduPilot on a PTY, so the harness can be developed without hardware.
# Emits a KNOWN pattern (ch1 sweeps, ch7 flicks) so rc_probe has a right answer
# to be checked against, not merely a signal to display.
add_executable(fake_fc tools/fake_fc.cpp src/mavlink_v2.cpp)
target_include_directories(fake_fc PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(fake_fc PRIVATE util)

# Field-test recorder for the lock-on tracker: AUX switch on the FC arms the
# lock, everything is recorded with the overlay burned in plus a CSV.
# READ ONLY on the FC -- it links MspBackend for telemetry and never calls
# sendControl. Keep it that way; control belongs in kestrel behind the arbiter.
add_executable(lockon_rec
  tools/lockon_rec.cpp
  src/lock_tracker_fused.cpp
  src/gray_frame.cpp
  src/crop_filters.cpp
  src/optical_flow.cpp
  src/msp_backend.cpp
  src/serial_port.cpp)
target_include_directories(lockon_rec PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(lockon_rec PRIVATE ${OpenCV_LIBS} Threads::Threads)

# Stereo matching cost on the Pi 5 CPU -- the number the IMX296 bet rests on.
# Needs no cameras and nothing else from the tree; run it on the Pi directly.
include(CheckCXXCompilerFlag)
if(OpenCV_calib3d_FOUND OR TARGET opencv_calib3d)
  add_executable(stereo_bench tools/stereo_bench.cpp)
  target_include_directories(stereo_bench PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(stereo_bench PRIVATE ${OpenCV_LIBS})
  check_cxx_compiler_flag("-mcpu=cortex-a76" HAS_A76_SB)
  if(HAS_A76_SB AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    target_compile_options(stereo_bench PRIVATE -mcpu=cortex-a76)
  endif()
endif()

# Where the aircraft's per-frame time goes: the real VoxelNavModule over a
# scripted flight through a simulated world, every stage timed, and a
# fingerprint of every output so an optimisation is shown to change only the
# time (tools/voxnav_bench.cpp). Run it on the Pi.
add_executable(voxnav_bench tools/voxnav_bench.cpp src/voxel_nav.cpp src/mission.cpp
               src/nav_map.cpp src/world_model.cpp)
target_include_directories(voxnav_bench PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(voxnav_bench PRIVATE navcore ${OpenCV_LIBS} Threads::Threads)

# The fused tracker over synthetic scenarios: quality, ms/frame, and a per-frame
# trace that refactors must reproduce byte for byte (tools/tracker_bench.cpp).
add_executable(tracker_bench tools/tracker_bench.cpp src/lock_tracker_fused.cpp
               src/gray_frame.cpp src/crop_filters.cpp src/optical_flow.cpp)
target_include_directories(tracker_bench PRIVATE include)

# Cortex-A76 tuning when building natively on the Pi 5.
include(CheckCXXCompilerFlag)
check_cxx_compiler_flag("-mcpu=cortex-a76" HAS_A76)
# voxnav_bench compiles the module itself, so it gets the same tuning: its
# numbers are meant to be the aircraft's.
if(HAS_A76 AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_compile_options(kestrel PRIVATE -mcpu=cortex-a76)
  target_compile_options(voxnav_bench PRIVATE -mcpu=cortex-a76)
endif()

# ---------------------------------------------------------------------------
# Headless software-in-the-loop validation of AUTONOMY (pick-a-direction, GO).
# Compiles the REAL sim FC + estimator + mission against a synthetic obstacle
# field and asserts the drone stays safe (never breaches its standoff) and
# reaches the goal in the scenarios the reactive layer is designed for.
#   cmake -B build -DBUILD_TESTS=ON && cmake --build build && ctest --test-dir build
# ---------------------------------------------------------------------------
option(BUILD_TESTS "Build the SITL validation harness + unit tests" OFF)
if(BUILD_TESTS)
  enable_testing()

  function(kestrel_test name)                 # kestrel_test(<name> <extra srcs...>)
    add_executable(${name} test/${name}.cpp ${ARGN})
    target_include_directories(${name} PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(${name} PRIVATE ${OpenCV_LIBS} Threads::Threads)
    add_test(NAME ${name} COMMAND ${name})
  endfunction()

  # The per-stage timing behind `--perf N` (perf_stats.hpp).
  kestrel_test(test_perf_stats)

  add_executable(sim_autonomy
    test/sim_autonomy.cpp
    src/sim_fc_backend.cpp
    src/state_estimator.cpp
    src/mission.cpp
    src/nav_map.cpp
    src/world_model.cpp)
  target_include_directories(sim_autonomy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(sim_autonomy PRIVATE ${OpenCV_LIBS} Threads::Threads)
  add_test(NAME autonomy_sitl COMMAND sim_autonomy)

  kestrel_test(test_estimator src/state_estimator.cpp)
  kestrel_test(test_modes src/control_mode.cpp src/controller.cpp
               src/mission.cpp src/nav_map.cpp src/world_model.cpp
               src/script_mode.cpp src/mission_program.cpp)
  # Mission scripts end to end: compiler, .kmb loader, SCRIPT mode flying the
  # real MissionController. The compiler is linked HERE (and in nav-sim's
  # kestrel), never into the aircraft's binary.
  kestrel_test(test_script src/mission_compile.cpp src/mission_program.cpp
               src/script_mode.cpp src/control_mode.cpp src/controller.cpp src/mission.cpp
               src/nav_map.cpp src/world_model.cpp)
  kestrel_test(route_mass src/mission_compile.cpp src/mission_program.cpp
               src/script_mode.cpp src/control_mode.cpp src/controller.cpp src/mission.cpp
               src/nav_map.cpp src/world_model.cpp)
  target_compile_definitions(test_script PRIVATE
    KESTREL_MISSIONS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/missions")
  kestrel_test(test_msp src/msp_backend.cpp src/serial_port.cpp)
  target_link_libraries(test_msp PRIVATE util)   # openpty
  # MAVLink codec against golden frames from pymavlink. No serial, no hardware:
  # the frames ARE the specification, so this runs anywhere.
  kestrel_test(test_mavlink src/mavlink_v2.cpp)
  # The typed decoders/encoders both the companion and the ground station use,
  # and the codec's raw-frame sink (the .tlog's source).
  kestrel_test(test_mavlink_msgs src/mavlink_v2.cpp)
  # The backend over a PTY: proves it USES the codec correctly, which is a
  # different failure mode from the codec being right.
  kestrel_test(test_mavlink_backend src/mavlink_backend.cpp src/mavlink_v2.cpp
               src/serial_port.cpp src/byte_link.cpp)
  target_link_libraries(test_mavlink_backend PRIVATE util)   # openpty
  # The attitude the downward odometry is given: the IMU's alone, not the FC's.
  kestrel_test(test_own_attitude)
  target_link_libraries(test_own_attitude PRIVATE navcore)
  # A trip from the box and back into it, no GPS (--station): StationTrip on drawn
  # pictures, scene by scene, so they run side by side.
  add_executable(test_station test/test_station.cpp src/station_trip.cpp)
  target_include_directories(test_station PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_station PRIVATE navcore ${OpenCV_LIBS} Threads::Threads)
  foreach(scene lens feed calm drift async storm blind dead charge tree hands restart)
    add_test(NAME station_${scene} COMMAND test_station ${scene})
    set_tests_properties(station_${scene} PROPERTIES TIMEOUT 400)
  endforeach()
  kestrel_test(test_config src/config.cpp src/controller.cpp
               src/mission.cpp src/nav_map.cpp src/control_mode.cpp src/world_model.cpp
               src/rc_command.cpp)
  kestrel_test(test_rc src/rc_command.cpp src/control_mode.cpp
               src/controller.cpp src/mission.cpp src/nav_map.cpp src/world_model.cpp
               src/script_mode.cpp src/mission_program.cpp)
  kestrel_test(test_nav_map src/nav_map.cpp)
  # The ESP32 ToF firmware's frame packer against the Pi's parser.
  kestrel_test(test_mcu_tof src/mcu_tof_source.cpp src/serial_port.cpp)
  kestrel_test(test_fc_link src/fc_link.cpp src/sim_fc_backend.cpp
               src/world_model.cpp src/realtime.cpp)
  kestrel_test(test_realtime src/realtime.cpp)
  # VIO into EKF3: continuity across re-anchors, yaw held to the FC's; and the
  # D435i IMU timestamp gate (navcore/frame_source.hpp).
  kestrel_test(test_vio_align)
  target_link_libraries(test_vio_align PRIVATE navcore)
  # Each depth frame mapped with the attitude at ITS OWN time, not after the
  # newest IMU sample delivered with it (navcore/attitude_history.hpp).
  kestrel_test(test_attitude_history)
  target_link_libraries(test_attitude_history PRIVATE navcore)
  kestrel_test(test_prox_ground_hold)
  kestrel_test(test_black_box src/black_box.cpp src/world_model.cpp)

  # The fused tracker is deliberately OpenCV-free, so its tests link nothing but
  # the tracker itself -- they run anywhere a compiler does, including a machine
  # with no OpenCV dev packages. Kept out of kestrel_test() for that reason.
  add_executable(test_lock_tracker_fused
    test/test_lock_tracker_fused.cpp
    src/lock_tracker_fused.cpp
    src/gray_frame.cpp
    src/crop_filters.cpp
    src/optical_flow.cpp)
  target_include_directories(test_lock_tracker_fused PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  add_test(NAME lock_tracker_fused COMMAND test_lock_tracker_fused)

  # CoastFlow used to answer a featureless frame with a constant -18,-18 --
  # not noise, the negative corner of its own search window, every point every
  # frame. This pins that it refuses instead, and that refusing did not cost it
  # the ability to measure a real shift.
  add_executable(test_coast_flow_flat
    test/test_coast_flow_flat.cpp
    src/optical_flow.cpp
    src/gray_frame.cpp)
  target_include_directories(test_coast_flow_flat PRIVATE include)
  add_test(NAME coast_flow_flat COMMAND test_coast_flow_flat)

  # BOTH cores through the one interface they now share. Until this existed, a
  # green tracker suite said nothing about the tracker running inside kestrel.
  kestrel_test(test_tracker_core
    src/tracker_core.cpp src/lock_tracker.cpp src/kalman_center.cpp
    src/lock_tracker_fused.cpp src/gray_frame.cpp src/crop_filters.cpp
    src/optical_flow.cpp)

  # The voxel layer aboard: the module against a simulated D435i in a world
  # with a known wall, and the mission flying its plan. Needs no camera -- the
  # module takes any FrameSource, and the sim one has ground truth.
  kestrel_test(test_voxel_nav src/voxel_nav.cpp src/mission.cpp
               src/nav_map.cpp src/world_model.cpp)
  target_link_libraries(test_voxel_nav PRIVATE navcore)

  # The fly loop's seams with the FPV camera failing; the script's height above
  # home; OpenCV's worker priority.
  kestrel_test(test_flight_loop src/fc_link.cpp src/realtime.cpp src/world_model.cpp
               src/control_mode.cpp src/controller.cpp src/mission.cpp src/nav_map.cpp
               src/script_mode.cpp src/mission_program.cpp src/mission_compile.cpp)

  # The live D435i path against a stand-in librealsense, found the way the real
  # one is: by the loader. Once more as an SDK without the callback.
  if(UNIX)
    foreach(variant "" "_old")
      add_library(fake_realsense${variant} SHARED test/fake_realsense.cpp)
      target_link_libraries(fake_realsense${variant} PRIVATE Threads::Threads)
      set_target_properties(fake_realsense${variant} PROPERTIES OUTPUT_NAME realsense2
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/fake_realsense${variant})
    endforeach()
    target_compile_definitions(fake_realsense_old PRIVATE FAKE_RS_OLD)
    kestrel_test(test_live_source)
    target_link_libraries(test_live_source PRIVATE navcore)
    add_dependencies(test_live_source fake_realsense fake_realsense_old)
    set_tests_properties(test_live_source PROPERTIES
      ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_CURRENT_BINARY_DIR}/fake_realsense")
    add_test(NAME test_live_source_old_sdk COMMAND test_live_source)
    set_tests_properties(test_live_source_old_sdk PROPERTIES
      ENVIRONMENT "LD_LIBRARY_PATH=${CMAKE_CURRENT_BINARY_DIR}/fake_realsense_old;KESTREL_FAKE_OLD=1")
  endif()

  # DepthVio (navcore) against ground-truth trajectories in a textured room.
  kestrel_test(test_vio)
  target_link_libraries(test_vio PRIVATE navcore)

  # SlamLink/SlamClient against a fake server; with KESTREL_ORBSLAM and
  # KESTREL_ORBVOC set, the real ORB-SLAM3 bridge on rendered stereo IR.
  kestrel_test(test_slam_link)
  target_link_libraries(test_slam_link PRIVATE navcore)

  # The OLD tracker -- the one perception.hpp still instantiates, and so the
  # one that actually flies. It had no test at all until a review found the
  # template scale-convention bug this pins.
  kestrel_test(test_lock_tracker_reacquire src/lock_tracker.cpp src/kalman_center.cpp)

  # The FLIGHT CONTROLLER's half of the OSD line (ardupilot/kestrel_osd.lua),
  # against a mock of ArduPilot's scripting bindings. ArduPilot embeds Lua 5.3.
  find_program(KESTREL_LUA NAMES lua5.3 lua53 lua5.4 lua)
  if(KESTREL_LUA)
    add_test(NAME kestrel_osd_lua
             COMMAND ${KESTREL_LUA} ${CMAKE_CURRENT_SOURCE_DIR}/test/kestrel_osd_test.lua
                     ${CMAKE_CURRENT_SOURCE_DIR}/ardupilot/kestrel_osd.lua)
  else()
    message(STATUS "no Lua interpreter: kestrel_osd_lua test skipped")
  endif()
endif()
