# ---------------------------------------------------------------------------
# navcore -- THE NAVIGATION CORE, and the one copy of it.
#
# Depth in, a flyable direction out: the camera model, the frame sources
# (sim / replay / live RealSense), the three-rung voxel map, the far-field
# bearing field, the primitive library and the swept-volume veto. This is the
# pipeline voxel_live runs, and it is the pipeline that FLIES -- onboard links
# this library rather than carrying a second navigation stack beside it.
#
# WHY A LIBRARY. These files used to be listed by name in every nav-sim target
# that needed them: voxel_world.cpp was compiled separately into 24 of them,
# depth_camera.cpp into 23. Each target was free to pick a different subset,
# and onboard could not use any of it without reaching across into nav-sim's
# source tree -- which is exactly how a header change in one tree broke the
# other twice without either tree's own tests noticing.
#
# WHAT IS DELIBERATELY NOT HERE: rendering windows (highgui), the OMPL global
# planner, the CUDA depth renderer, the RL environment and the tracker. The
# core needs OpenCV core + imgproc and nothing else, so it builds on a Pi 5 as
# it stands. voxel_world IS here, because depth_camera and frame_source take a
# VoxelWorld for their simulated sources; it is inert on the aircraft.
#
# The only conditional compilation inside is realsense_dyn's dlopen/LoadLibrary
# -- a one-line platform call, the exception CLAUDE.md allows. No per-target
# switches, so compiling once is behaviour-identical to compiling per target.
# ---------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.16)

if(NOT TARGET navcore)
  # video (pyramidal LK) is for vio.cpp. It ships in the Pi's apt OpenCV and
  # in the Windows prebuilt, so the core still builds everywhere it did.
  find_package(OpenCV REQUIRED COMPONENTS core imgproc video)

  add_library(navcore STATIC
    voxel_world.cpp
    voxel_world_hd.cpp
    depth_camera.cpp
    depth_record.cpp
    realsense_dyn.cpp
    frame_source.cpp
    voxel_map.cpp
    bearing_field.cpp
    voxel_planner.cpp
    voxel_traj.cpp
    frontier_goal.cpp
    scan_match.cpp
    depth_vis.cpp
    nav_pipeline.cpp
    footage.cpp
    vio.cpp
    down_odometry.cpp
    # Where am I, from what the ground looks like: satellite imagery and places
    # learned in flight (docs: nav-sim/docs/geoloc.md).
    geo_memory.cpp
    # The dock's pad marker and its detector (core + imgproc only).
    fiducial.cpp
    # External SLAM over a local socket (kestrel-orbslam), and the one pose
    # layer onboard and the desktop tools share.
    slam_link.cpp
    slam_client.cpp
    visual_pose.cpp)

  target_compile_features(navcore PUBLIC cxx_std_17)
  # PUBLIC, so anything that links navcore finds its headers by basename --
  # the way every file in both trees already includes them.
  target_include_directories(navcore PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  find_package(Threads REQUIRED)
  target_link_libraries(navcore PUBLIC ${OpenCV_LIBS} ${CMAKE_DL_LIBS} Threads::Threads)
  if(WIN32)
    target_link_libraries(navcore PUBLIC ws2_32)   # slam_link.cpp's sockets
  endif()
  # The python extension module is a shared object that links this, so the
  # objects must be position-independent. It costs nothing measurable.
  set_target_properties(navcore PROPERTIES POSITION_INDEPENDENT_CODE ON)

  # errno and floating-point traps: nothing here reads either, and without
  # these two a square root or a comparison in a loop keeps it from being
  # vectorised. Neither changes a result (unlike -ffast-math, which does).
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND NOT MSVC)
    target_compile_options(navcore PRIVATE -fno-math-errno -fno-trapping-math)
  endif()

  # THE PI 5's CORE, for the code that runs every frame. onboard/ tuned only
  # the `kestrel` executable for the Cortex-A76 -- and that file is the
  # glue: the voxel map, the planner, the VIO and the obstacle ring are all
  # here, and were built for a generic ARMv8. Native aarch64 builds only, so
  # a desktop build (and its numbers) is unchanged; never on a cross build,
  # where the host decides. PRIVATE: what links navcore keeps its own flags.
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag("-mcpu=cortex-a76" NAVCORE_HAS_A76)
  if(NAVCORE_HAS_A76 AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64" AND NOT CMAKE_CROSSCOMPILING)
    target_compile_options(navcore PRIVATE -mcpu=cortex-a76)
  endif()
endif()
