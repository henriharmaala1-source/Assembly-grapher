cmake_minimum_required(VERSION 3.16)
project(nav_sim CXX)

# The simulator, the planner baselines, the trainer's environment and the
# `kestrel` desk tool. NOT self-contained any more, on purpose: the navigation
# core it simulates is ../navcore, the one copy the aircraft also flies, and the
# tracker is ../onboard/src. A second copy of either is how the two trees broke
# each other before.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# calib3d: point_map's motion stereo (StereoSGBM).
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)
find_package(OpenCV QUIET COMPONENTS highgui)
find_package(OpenCV QUIET OPTIONAL_COMPONENTS videoio)

# THE NAVIGATION CORE lives in ../navcore and is shared with onboard, which is
# the whole point of it: the pipeline voxel_live runs is the pipeline the
# aircraft runs. Every target below links it instead of listing its sources.
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../navcore
                 ${CMAKE_CURRENT_BINARY_DIR}/navcore)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../navcore)
# OPTIONAL, AND THE DEMO DEGRADES RATHER THAN FAILING. objdetect carries the
# trained HOG people detector, so it is the one that needs no model file; dnn
# runs an exported policy and an ONNX person detector when either is supplied.
# Both ship with almost every OpenCV build, and neither is worth making the
# whole tree un-buildable over -- `demo` names on screen what it could not load.
find_package(OpenCV QUIET OPTIONAL_COMPONENTS objdetect)
find_package(OpenCV QUIET OPTIONAL_COMPONENTS dnn)

add_executable(nav_sim
  sim_main.cpp
  sim_world.cpp
  occupancy_grid.cpp
  planners.cpp
  move_stop_sense.cpp
  explore.cpp)

target_include_directories(nav_sim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(nav_sim PRIVATE ${OpenCV_LIBS})

if(OpenCV_highgui_FOUND OR TARGET opencv_highgui)
  target_compile_definitions(nav_sim PRIVATE SIM_HAVE_HIGHGUI=1)
  message(STATUS "nav_sim: highgui found — --display enabled")
else()
  message(STATUS "nav_sim: no highgui — headless only (--save= PNG dumps still work)")
endif()

# ---------------------------------------------------------------------------
# Test suite: exercises the planners AND the ported move-stop-sense controller
# headlessly, asserting they reach the goal and keep obstacle standoff.
#   cmake -B build -DBUILD_TESTS=ON && cmake --build build && ctest --test-dir build
# ---------------------------------------------------------------------------
option(BUILD_TESTS "Build the nav-sim test suite" OFF)
if(BUILD_TESTS)
  enable_testing()
  add_executable(test_nav
    test/test_nav.cpp
    sim_world.cpp
    occupancy_grid.cpp
    planners.cpp
    move_stop_sense.cpp
    explore.cpp)
  target_include_directories(test_nav PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_nav PRIVATE ${OpenCV_LIBS})
  add_test(NAME test_nav COMMAND test_nav)
endif()

# --- 3D voxel world / stereo depth / voxel map -------------------------------
# Headless renderer check. No window needed, so it runs in CI and over ssh --
# which matters, because the defect it exists to catch (one-pixel cubes) is
# invisible in every other test and obvious in its output.
add_executable(iso_render_check
  test/iso_render_check.cpp

)
target_link_libraries(iso_render_check PRIVATE navcore)
target_include_directories(iso_render_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(iso_render_check PRIVATE ${OpenCV_LIBS})

# Depth improver checks, including a brute-force differential test of the
# O(1)-per-pixel window minimum. Needs only opencv core, so it runs anywhere.
add_executable(depth_improve_check
  test/depth_improve_check.cpp
  depth_improve.cpp)
target_include_directories(depth_improve_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(depth_improve_check PRIVATE ${OpenCV_LIBS})
if(BUILD_TESTS)
  add_test(NAME depth_improve_check COMMAND depth_improve_check)
endif()

# THE DEMO WORLDS ARE ON THE LATTICE, asserted rather than eyeballed. gallery
# and hall exist to make the first-person voxel view consistent across the
# 2.0/1.0/0.25 m ladder, and that rests on one geometric claim: every solid
# voxel fills a whole 2 m lattice cell. A cell that is part solid and part air
# is a wall that MOVES as you fly at it, and at 2 m voxels the defect is
# invisible until you are close -- which is when a demo is being watched. This
# found two off-by-one errors that the render did not.
add_executable(gallery_lattice_check
  test/gallery_lattice_check.cpp
)
target_link_libraries(gallery_lattice_check PRIVATE navcore)
target_include_directories(gallery_lattice_check PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(gallery_lattice_check PRIVATE ${OpenCV_LIBS})
if(BUILD_TESTS)
  add_test(NAME gallery_lattice_check COMMAND gallery_lattice_check)
endif()

# Yaw-coupled sideslip: asserts |v| is preserved, straight primitives are
# untouched, and the lateral gain is where the header claims it is.
add_executable(sideslip_check test/sideslip_check.cpp)
target_include_directories(sideslip_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sideslip_check PRIVATE ${OpenCV_LIBS})
if(BUILD_TESTS)
  add_test(NAME sideslip_check COMMAND sideslip_check)
endif()

# Calibrates the forest world's trunk-visibility parameter against a REAL
# photograph, so that number stops being a guess read off someone's screenshot.
add_executable(bark_contrast test/bark_contrast.cpp)
target_include_directories(bark_contrast PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(bark_contrast PRIVATE ${OpenCV_LIBS})

# Defined after the OMPL probe below, since it flies a real planned run.

# Debian and Ubuntu install omplConfig.cmake to /usr/share/ompl/cmake, which is
# NOT on CMake's default search path -- so `find_package(ompl QUIET)` reported
# "no OMPL" on a machine where libompl-dev was installed, and the forward
# planner silently fell back to a straight-line probe.
#
# That failure is quiet in exactly the wrong way. The run still completes and
# still prints a forward-planner cost, so a sweep reads as "the global planner
# did not help" when the global planner never ran: measured here at 0.02 ms per
# replan against RRTConnect's 1.0 ms, which is the tell if anyone looks.
#
# HINTS rather than a hard path, so a source build or a different prefix still
# wins. The status line now names which planner is actually compiled in.
find_package(ompl QUIET HINTS /usr/share/ompl/cmake /usr/local/share/ompl/cmake)
if(ompl_FOUND)
  message(STATUS "nav_sim: OMPL found - forward planner uses RRTConnect")
else()
  message(STATUS "nav_sim: no OMPL - forward planner falls back to a straight-line probe"
                 " (Debian/Ubuntu: apt install libompl-dev libboost-serialization-dev)")
endif()

add_executable(voxel_sim
  voxel_sim.cpp
  ompl_planner.cpp

  depth_improve.cpp

)
target_link_libraries(voxel_sim PRIVATE navcore)
target_include_directories(voxel_sim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(voxel_sim PRIVATE ${OpenCV_LIBS})
if(OpenCV_highgui_FOUND OR TARGET opencv_highgui)
  target_compile_definitions(voxel_sim PRIVATE SIM_HAVE_HIGHGUI=1)
endif()
if(ompl_FOUND)
  target_compile_definitions(voxel_sim PRIVATE NAVSIM_HAVE_OMPL=1)
  target_include_directories(voxel_sim PRIVATE ${OMPL_INCLUDE_DIRS})
  target_link_libraries(voxel_sim PRIVATE ${OMPL_LIBRARIES})
endif()

# Headless render of the GUI's flight layout. The window is the one artefact in
# this tree that cannot be checked over ssh or in CI, so this writes the same
# 2x2 composite to a PNG that anyone can look at without building the GUI.
add_executable(gui_preview
  test/gui_preview.cpp
  ompl_planner.cpp


)
target_link_libraries(gui_preview PRIVATE navcore)
target_include_directories(gui_preview PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(gui_preview PRIVATE ${OpenCV_LIBS})
if(ompl_FOUND)
  target_compile_definitions(gui_preview PRIVATE NAVSIM_HAVE_OMPL=1)
  target_include_directories(gui_preview PRIVATE ${OMPL_INCLUDE_DIRS})
  target_link_libraries(gui_preview PRIVATE ${OMPL_LIBRARIES})
endif()

# --- point-and-click front end (needs highgui) --------------------------------
if(OpenCV_highgui_FOUND OR TARGET opencv_highgui)
  add_executable(voxel_gui
    voxel_gui.cpp



    ompl_planner.cpp)
  target_link_libraries(voxel_gui PRIVATE navcore)
  target_include_directories(voxel_gui PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(voxel_gui PRIVATE ${OpenCV_LIBS})
  if(ompl_FOUND)
    target_compile_definitions(voxel_gui PRIVATE NAVSIM_HAVE_OMPL=1)
    target_include_directories(voxel_gui PRIVATE ${OMPL_INCLUDE_DIRS})
    target_link_libraries(voxel_gui PRIVATE ${OMPL_LIBRARIES})
  endif()
  message(STATUS "nav_sim: voxel_gui enabled")
endif()

# --- the live sim -----------------------------------------------------------
# voxel_live.cpp is compiled into kestrel only (`kestrel sim`). It used to be
# built a second time as a standalone voxel_live executable -- the same source,
# the same flags, two binaries -- which is a thing to keep in sync and nothing
# else. librealsense is loaded at RUN time (realsense_dyn.hpp), so no target
# here has a build-time SDK dependency.

# .kdr recording format: round trip, truncation, refusals, and that the replay
# source rebuilds a camera from the file's own intrinsics.
add_executable(depth_record_check
  test/depth_record_check.cpp


)
target_link_libraries(depth_record_check PRIVATE navcore)
target_include_directories(depth_record_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(depth_record_check PRIVATE ${OpenCV_LIBS})
if(NOT WIN32)
  target_link_libraries(depth_record_check PRIVATE ${CMAKE_DL_LIBS})
endif()
if(BUILD_TESTS)
  add_test(NAME depth_record_check COMMAND depth_record_check)
  # Python writes / C++ reads, and back. Needs the C++ test to have run first,
  # so it reads the file that one wrote.
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_FOUND)
    add_test(NAME kdr_crosscheck
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test/kdr_crosscheck.py
                     $<TARGET_FILE:kestrel> sim)
    set_tests_properties(kdr_crosscheck PROPERTIES DEPENDS depth_record_check)
  endif()
endif()

# Stereo occlusion shadow: asserts the SIDE (a mirrored shadow would look
# plausible and bias every obstacle boundary) and the WIDTH against
# f*B*(1/Zn - 1/Zf).
add_executable(occlusion_check
  test/occlusion_check.cpp
)
target_link_libraries(occlusion_check PRIVATE navcore)
target_include_directories(occlusion_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(occlusion_check PRIVATE ${OpenCV_LIBS})
if(BUILD_TESTS)
  add_test(NAME occlusion_check COMMAND occlusion_check)
endif()


# Overlay alignment: the voxel render must land on the same pixels as the depth
# image it was built from. Explicitly rejects a left/right and an up/down flip,
# because on a forest a mirrored render looks entirely plausible.
add_executable(overlay_align_check
  test/overlay_align_check.cpp

)
target_link_libraries(overlay_align_check PRIVATE navcore)
target_include_directories(overlay_align_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(overlay_align_check PRIVATE ${OpenCV_LIBS})
if(BUILD_TESTS)
  add_test(NAME overlay_align_check COMMAND overlay_align_check)
endif()

# The far-field bearing field: confirmation, the running-minimum trap, the
# sample floor (test/bearing_field_check.cpp says why each one matters).
add_executable(bearing_field_check
  test/bearing_field_check.cpp

)
target_link_libraries(bearing_field_check PRIVATE navcore)
target_include_directories(bearing_field_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(bearing_field_check PRIVATE ${OpenCV_LIBS})
add_test(NAME bearing_field_check COMMAND bearing_field_check)

# Velocity from optical flow + depth, against known motion.
add_executable(flow_velocity_check
  test/flow_velocity_check.cpp
  flow_velocity.cpp
)
target_link_libraries(flow_velocity_check PRIVATE navcore)

# The high-definition worlds (navcore/voxel_world_hd.cpp): town and woodland
# build the same for the same seed, spawn in open air, carry the materials
# that make each place, and render. `--shot PREFIX` writes the views.
add_executable(world_hd_check test/world_hd_check.cpp)
target_link_libraries(world_hd_check PRIVATE navcore)
add_test(NAME world_hd_check COMMAND world_hd_check)
# The same viewpoints under one look or the other, to judge the renderer by eye.
if(NOT MSVC)      # errno and FP traps, which nothing here reads: sqrt inlines
  set_source_files_properties(film.cpp PROPERTIES COMPILE_OPTIONS "-fno-math-errno;-fno-trapping-math")
endif()
add_executable(look_shots test/look_shots.cpp film.cpp)
target_include_directories(look_shots PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(look_shots PRIVATE navcore)
# The film look against the voxels it is a picture of.
add_executable(film_check test/film_check.cpp film.cpp)
target_include_directories(film_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(film_check PRIVATE navcore)
add_test(NAME film_check COMMAND film_check)

# VoxelWorld's two storage layouts -- dense, and sparse 2 m bricks for worlds
# too big for it -- built from the same generators: every cell and every ray
# equal, bit for bit, before and after compact().
add_executable(world_layout_check test/world_layout_check.cpp)
target_link_libraries(world_layout_check PRIVATE navcore)
add_test(NAME world_layout_check COMMAND world_layout_check)

# genRegion: town, forest, lake, fields, roads and power lines in one sparse
# world -- all present, the dock's meadow clear, the jetty at the water,
# small for its size, and the same seed the same region.
add_executable(region_check test/region_check.cpp)
target_link_libraries(region_check PRIVATE navcore)
add_test(NAME region_check COMMAND region_check)
set_tests_properties(region_check PROPERTIES TIMEOUT 300)

# The banded (multi-core) map integrator against the serial loop, every cell
# to the bit, on both HD worlds with a turning, wobbling, moving camera.
add_executable(integrate_bands_check test/integrate_bands_check.cpp)
target_link_libraries(integrate_bands_check PRIVATE navcore)
add_test(NAME integrate_bands_check COMMAND integrate_bands_check)

# The inflated layer: block counts against a recount, and sphereClear against
# the cell scan, through a randomised life of a map; then the planner's time.
add_executable(inflated_layer_check test/inflated_layer_check.cpp)
target_link_libraries(inflated_layer_check PRIVATE navcore)
add_test(NAME inflated_layer_check COMMAND inflated_layer_check)

# The ground-appearance localiser: satellite and learned places, ambiguity,
# save/load and the fusion gate (navcore/geo_memory.hpp).
add_executable(geo_memory_check test/geo_memory_check.cpp)
target_link_libraries(geo_memory_check PRIVATE navcore)
add_test(NAME geo_memory_check COMMAND geo_memory_check)

# The dock's pad marker, on frames of the dock scene: descent, hand-over from
# the big marker to the small, and no detection on ground without a pad.
add_executable(fiducial_check test/fiducial_check.cpp dock_world.cpp geo_world.cpp)
target_link_libraries(fiducial_check PRIVATE navcore ${OpenCV_LIBS})
target_include_directories(fiducial_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
add_test(NAME fiducial_check COMMAND fiducial_check)
# ~60 s alone on a Windows runner; beside the other renderers in ctest -j 4
# it passed CI's blanket 90 s only while nothing heavy ran with it.
set_tests_properties(fiducial_check PROPERTIES TIMEOUT 300)

# THE VEHICLE ATR's trainer: towns 1-24 rendered and labelled from their own
# voxels, HOG + linear SVM, measured on seed 101 (atr.hpp). Writes the model
# kestrel compiles in, models/atr_vehicle_hog.yml.
if(OpenCV_objdetect_FOUND OR TARGET opencv_objdetect)
  add_executable(atr_train test/atr_train.cpp atr.cpp)
  target_link_libraries(atr_train PRIVATE navcore ${OpenCV_LIBS})
  target_include_directories(atr_train PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_compile_definitions(atr_train PRIVATE KESTREL_HAVE_OBJDETECT=1)
  # The model kestrel compiles in, on the town it never saw (seed 101):
  # precision and recall at the film's threshold may not fall below these.
  add_test(NAME atr_check COMMAND atr_train --eval ${CMAKE_CURRENT_SOURCE_DIR}/models/atr_vehicle_hog.yml
                                            --test-views 60 --assert 0.5 0.85 0.35)
  set_tests_properties(atr_check PROPERTIES TIMEOUT 300)
  # The AERIAL model (kestrel sitl --gcs-mission's gimbal camera, 17-23 m up),
  # on the same unseen town from its own height. Trained: P 0.78 R 0.40 at 1.0
  # on 100 views; the film confirms a car on 3 frames before photographing it.
  add_test(NAME atr_aerial_check COMMAND atr_train --eval ${CMAKE_CURRENT_SOURCE_DIR}/models/atr_vehicle_aerial_hog.yml
                                                   --height 17-23 --dist 12-28 --test-views 60 --assert 1.0 0.6 0.3)
  set_tests_properties(atr_aerial_check PROPERTIES TIMEOUT 300)
endif()
target_include_directories(flow_velocity_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(flow_velocity_check PRIVATE ${OpenCV_LIBS})
add_test(NAME flow_velocity_check COMMAND flow_velocity_check)

# Python bindings, optional: the C++ tree builds and tests without them.
# pybind11's newer CMake needs Python found with Development.Module first,
# otherwise pybind11_add_module fails on an unknown python3_add_library.
find_package(Python3 COMPONENTS Interpreter Development.Module QUIET)
find_package(pybind11 QUIET)
if(pybind11_FOUND)
  pybind11_add_module(voxelenv
    python/voxelenv_py.cpp
    kestrel_report.cpp
    rl_env.cpp
    ego_planner.cpp
)
  target_link_libraries(voxelenv PRIVATE navcore)
  target_include_directories(voxelenv PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(voxelenv PRIVATE ${OpenCV_LIBS})
  message(STATUS "nav_sim: pybind11 found - building the voxelenv python module")
else()
  message(STATUS "nav_sim: no pybind11 - skipping the voxelenv python module"
                 " (pip install pybind11, then -Dpybind11_DIR=$(python3 -m pybind11 --cmakedir))")
endif()

# ---------------------------------------------------------------------------
# CUDA depth render. OFF by default and it must stay that way: the .cu kernel
# has never been compiled by its author, and cuda_depth_check is the gate that
# decides whether it may be trusted on a given machine.
#
# Only the RENDERER may leave the CPU. The map, the planner and the veto are
# the code that flies (see frame_source.hpp) and a second GPU implementation of
# them would drift from what is deployed.
option(NAVSIM_WITH_CUDA "Build the CUDA depth renderer (needs a toolkit)" OFF)
set(NAVSIM_DEPTH_CUDA_SRC depth_cuda.cpp)
set(NAVSIM_CUDA_LIBS "")
if(NAVSIM_WITH_CUDA)
  include(CheckLanguage)
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    enable_language(CUDA)
    set(NAVSIM_DEPTH_CUDA_SRC depth_cuda.cu)
    add_compile_definitions(NAVSIM_HAVE_CUDA=1)
    message(STATUS "nav_sim: CUDA depth renderer ENABLED - run cuda_depth_check before trusting it")
  else()
    message(WARNING "nav_sim: NAVSIM_WITH_CUDA=ON but no CUDA compiler found; using the CPU renderer")
  endif()
endif()

add_executable(cuda_depth_check
  test/cuda_depth_check.cpp
  ${NAVSIM_DEPTH_CUDA_SRC}
)
target_link_libraries(cuda_depth_check PRIVATE navcore)
target_include_directories(cuda_depth_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(cuda_depth_check PRIVATE ${OpenCV_LIBS} ${NAVSIM_CUDA_LIBS})
add_test(NAME cuda_depth_check COMMAND cuda_depth_check)

# ---------------------------------------------------------------------------
# kestrel -- one binary over the three things this project can demonstrate.
# It reaches into ../onboard for the tracker, which is the only place these two
# trees are linked together; everything else stays separate on purpose.
#
# videoio is OPTIONAL, exactly as highgui already is. Without it `track` still
# runs over an IMAGE SEQUENCE, which is deterministic and diffable where a video
# decode is neither -- the better thing to regression-test against anyway.
# NO second find_package here. Re-running it with a COMPONENTS list that the
# install does not have FAILS HARD and clears OpenCV_LIBS for everything below,
# so a missing videoio took the whole configure down with it. The find at the
# top of this file already ran; just ask whether the target came out of it.
# What the aircraft decides with, from onboard/src, verbatim. perception_module.hpp
# keeps OpenCV contrib out of it, so the Windows build (prebuilt OpenCV) compiles
# it too.
set(KESTREL_AUTONOMY_SRC
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/voxel_nav.cpp
  # the companion on a trip from the box, and back into it
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/station_trip.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/mission.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/nav_map.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/world_model.cpp
  # SCRIPT mode and the compiled-mission format: the showcase can fly a
  # mission (`kestrel mission sim`) on the aircraft's own interpreter.
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/script_mode.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/mission_program.cpp)
# termios where there is one, the Win32 COM port on Windows: a telemetry radio
# plugged into either.
if(WIN32)
  set(KESTREL_SERIAL_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/serial_port_win.cpp)
else()
  set(KESTREL_SERIAL_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/src/serial_port.cpp)
endif()
# kui: instrument-window text in B612 (fonts/, OFL 1.1), the glyph atlas
# compiled in at build time like the detector model. A small library so the
# ground station, its map and their tests all draw the same text.
set(KUI_ATLAS_PNG ${CMAKE_CURRENT_SOURCE_DIR}/fonts/b612_atlas.png)
set(KUI_ATLAS_TXT ${CMAKE_CURRENT_SOURCE_DIR}/fonts/b612_atlas.txt)
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/embedded_b612_png.cpp
  COMMAND ${CMAKE_COMMAND} -DIN=${KUI_ATLAS_PNG} -DOUT=${CMAKE_CURRENT_BINARY_DIR}/embedded_b612_png.cpp
          -DNS=kui -DSYM=b612AtlasPng -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
  DEPENDS ${KUI_ATLAS_PNG} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
  COMMENT "Embedding the B612 glyph atlas")
add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/embedded_b612_txt.cpp
  COMMAND ${CMAKE_COMMAND} -DIN=${KUI_ATLAS_TXT} -DOUT=${CMAKE_CURRENT_BINARY_DIR}/embedded_b612_txt.cpp
          -DNS=kui -DSYM=b612AtlasTxt -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
  DEPENDS ${KUI_ATLAS_TXT} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
  COMMENT "Embedding the B612 glyph metrics")
add_library(kui STATIC kestrel_ui.cpp ${CMAKE_CURRENT_BINARY_DIR}/embedded_b612_png.cpp
            ${CMAKE_CURRENT_BINARY_DIR}/embedded_b612_txt.cpp)
target_include_directories(kui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(kui PUBLIC ${OpenCV_LIBS})

add_executable(kestrel
  kestrel.cpp
  kestrel_gui.cpp
  kestrel_report.cpp
  kestrel_python.cpp
  # The live sim, compiled IN rather than spawned: `kestrel sim`.
  voxel_live.cpp
  # The demo: four panes, four threads, no second implementation of anything.
  kestrel_demo.cpp
  # `kestrel mission`: the mission COMPILER lives here, on the ground.
  kestrel_mission.cpp
  # `kestrel mission scenarios`: randomised encounters, rendered as FPV video.
  kestrel_scenarios.cpp
  ../onboard/src/mission_compile.cpp
  # People in the camera image: built-in YOLOX-nano, HOG, or an .onnx file.
  person_detector.cpp
  # The showcase flight: the AIRCRAFT'S OWN voxel module and mission, compiled
  # from onboard/src -- not a copy -- flown against a simulated D435i.
  flight_show.cpp
  # `kestrel sitl`: the same flight with ArduPilot SITL as the airframe, over
  # onboard's own MAVLink backend (serial or tcp:/udp:, byte_link.hpp).
  kestrel_sitl.cpp
  kestrel_sortie.cpp
  sitl_plant.cpp
  child_proc.cpp
  # `kestrel geoloc`: GNSS-denied flight home on the ground's appearance
  # (navcore/geo_memory.hpp), over a procedural landscape with seasons.
  kestrel_geoloc.cpp
  geo_world.cpp
  # `kestrel dock`: drone in a box on SITL, precision landing on the pad.
  kestrel_dock.cpp
  dock_world.cpp
  dock_video.cpp
  # the downward camera's own 3D map (motion stereo) and its views
  point_map.cpp
  # `kestrel gcs`: a ground station on the same codec and links
  # (onboard/docs/GCS_PLAN.md). The core has no OpenCV; the views do.
  kestrel_gcs_core.cpp
  kestrel_gcs.cpp
  kestrel_map.cpp
  # Objects from the satellite view (DETECT / OBJECTS on the GPS map), and
  # the synthetic map folder it is scored on and can be tried with.
  map_detect.cpp
  map_synth.cpp
  map_known.cpp
  # `kestrel sitl --place DIR`: a world built from a map folder.
  place_world.cpp
  # `kestrel vio`: EuRoC datasets for the other VIO systems, and their scores.
  vio_dataset.cpp
  ../onboard/src/mavlink_backend.cpp
  ../onboard/src/mavlink_v2.cpp
  ../onboard/src/byte_link.cpp
  ../onboard/src/state_estimator.cpp
  ${KESTREL_SERIAL_SRC}
  # ... and its pictures, drawn from snapshots of it; read-only.
  flight_view.cpp
  film.cpp
  ${KESTREL_AUTONOMY_SRC}

  rl_env.cpp
  ego_planner.cpp
  ../onboard/src/lock_tracker_fused.cpp
  ../onboard/src/crop_filters.cpp
  ../onboard/src/gray_frame.cpp
  ../onboard/src/optical_flow.cpp)
target_link_libraries(kestrel PRIVATE navcore kui)
target_include_directories(kestrel PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(kestrel PRIVATE ${OpenCV_LIBS} ${CMAKE_DL_LIBS})
if(WIN32)
  target_link_libraries(kestrel PRIVATE ws2_32)   # byte_link.cpp's sockets
endif()
# The visual mission editor and the example missions travel with the exe, so
# `kestrel mission editor` and the window's mission list find them beside it.
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/mission_editor.html
               ${CMAKE_CURRENT_BINARY_DIR}/mission_editor.html COPYONLY)
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/control_playground.html
               ${CMAKE_CURRENT_BINARY_DIR}/control_playground.html COPYONLY)
file(GLOB KESTREL_MISSIONS ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/missions/*.kms)
foreach(m ${KESTREL_MISSIONS})
  get_filename_component(mn ${m} NAME)
  configure_file(${m} ${CMAKE_CURRENT_BINARY_DIR}/missions/${mn} COPYONLY)
endforeach()
# The showcase maps flown by the real stack: no collision, and it gets somewhere.
if(BUILD_TESTS)
  # Every example mission compiles cleanly with the real compiler, and one is
  # flown end to end on the aircraft's SCRIPT mode in the gallery.
  foreach(m ${KESTREL_MISSIONS})
    get_filename_component(mn ${m} NAME_WE)
    add_test(NAME mission_check_${mn} COMMAND kestrel mission check ${m})
  endforeach()
  add_test(NAME mission_sim_rooms
           COMMAND kestrel mission sim ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/missions/rooms.kms
                   --seconds 240)
  # The whole mission at the resolution the aircraft flies (at 424x240 the
  # map honestly cannot certify the open room it needs): ~40 s here, over 90 s
  # on the Windows runner. Its own timeout, and alone -- run in parallel it
  # starved rl_env_check past ITS limit too.
  set_tests_properties(mission_sim_rooms PROPERTIES TIMEOUT 400 RUN_SERIAL TRUE)
  # Randomised encounters on the real SCRIPT mode: cruise from a random height
  # until a door comes into view, then the behaviour -- no crash, not stopped.
  add_test(NAME mission_scenarios_door
           COMMAND kestrel mission scenarios
                   ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/missions/cruise_door.kms
                   --runs 4 --seed 3 --target door --no-video)
  set_tests_properties(mission_scenarios_door PROPERTIES TIMEOUT 300)
  # Pass right over a crate that leaves the view below, in a crosswind, with a
  # late and lossy detector -- no crash, not stopped.
  add_test(NAME mission_scenarios_passover
           COMMAND kestrel mission scenarios
                   ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/missions/cruise_passover.kms
                   --runs 4 --seed 4 --target crate --dist 40 70 --wind 1.5
                   --dropout 0.2 --latency 2 --no-video)
  set_tests_properties(mission_scenarios_passover PROPERTIES TIMEOUT 300)
  # The control playground's copy of the crosshair law against the C++ one's
  # numbers -- when there is a node to run it with.
  find_program(NODE_EXE node)
  if(NODE_EXE)
    add_test(NAME crosshair_parity
             COMMAND ${NODE_EXE} ${CMAKE_CURRENT_SOURCE_DIR}/test/crosshair_parity.js)
  endif()
  add_executable(flight_show_check test/flight_show_check.cpp flight_show.cpp
                 ${KESTREL_AUTONOMY_SRC})
  target_include_directories(flight_show_check PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include
    ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(flight_show_check PRIVATE navcore ${OpenCV_LIBS})
  # 30 s per world at 424x240 in CI: the default 848x480 x 45 s timed out at
  # 90 s on the Windows runner. Full resolution is for sweeps, by hand.
  add_test(NAME flight_show_check COMMAND flight_show_check 30)
  # The simulator's own judgement -- contact, clock, and what a flight steers on
  # (test/scoring_check.cpp): every number in docs/ rests on it.
  add_executable(scoring_check test/scoring_check.cpp flight_show.cpp rl_env.cpp ego_planner.cpp
                 ../onboard/src/mission_compile.cpp ${KESTREL_AUTONOMY_SRC})
  target_include_directories(scoring_check PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include
    ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(scoring_check PRIVATE navcore ${OpenCV_LIBS})
  add_test(NAME scoring_check COMMAND scoring_check)
  # nav::HomeSearch: coming home to the box on a position that has drifted.
  add_executable(home_search_check test/home_search_check.cpp)
  target_link_libraries(home_search_check PRIVATE navcore)
  add_test(NAME home_search_check COMMAND home_search_check)
  add_executable(home_search_mass test/home_search_mass.cpp)
  target_link_libraries(home_search_mass PRIVATE navcore)
  add_test(NAME home_search_mass COMMAND home_search_mass)
  # ...and on a trip over treetops: nav::AheadGuard.
  add_executable(trip_ahead_mass test/trip_ahead_mass.cpp)
  target_link_libraries(trip_ahead_mass PRIVATE navcore)
  add_test(NAME trip_ahead_mass COMMAND trip_ahead_mass)
  # nav::WindHold: standing still with the camera gone.
  add_executable(wind_hold_check test/wind_hold_check.cpp)
  target_link_libraries(wind_hold_check PRIVATE navcore)
  add_test(NAME wind_hold_check COMMAND wind_hold_check)
  # nav::LeanSpeed: the camera's scale, by the lean (--lean-speed on).
  add_executable(lean_speed_check test/lean_speed_check.cpp)
  target_link_libraries(lean_speed_check PRIVATE navcore)
  add_test(NAME lean_speed_check COMMAND lean_speed_check)
  # kestrel sitl --revisit's camera half: learn the dock from 25 m, find it
  # again from up to 15 m off (dock_video's DownCam, navcore's place memory).
  add_executable(revisit_check test/revisit_check.cpp dock_video.cpp geo_world.cpp atr.cpp flight_show.cpp
                 flight_view.cpp film.cpp ${KESTREL_AUTONOMY_SRC}
                 ../onboard/src/lock_tracker_fused.cpp ../onboard/src/crop_filters.cpp
                 ../onboard/src/gray_frame.cpp ../onboard/src/optical_flow.cpp)
  target_include_directories(revisit_check PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(revisit_check PRIVATE navcore ${OpenCV_LIBS})
  target_compile_definitions(revisit_check PRIVATE KESTREL_HAVE_OBJDETECT=1)
  add_test(NAME revisit_check COMMAND revisit_check)
  # The downward VIO's depth models, arm against arm on the same frames, over
  # the revisit trip (docs/sorties.md). A bench, not a test: minutes a seed.
  add_executable(downvio_bench test/downvio_bench.cpp dock_video.cpp geo_world.cpp atr.cpp flight_show.cpp
                 flight_view.cpp film.cpp ${KESTREL_AUTONOMY_SRC}
                 ../onboard/src/lock_tracker_fused.cpp ../onboard/src/crop_filters.cpp
                 ../onboard/src/gray_frame.cpp ../onboard/src/optical_flow.cpp)
  target_include_directories(downvio_bench PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(downvio_bench PRIVATE navcore ${OpenCV_LIBS})
  target_compile_definitions(downvio_bench PRIVATE KESTREL_HAVE_OBJDETECT=1)
  set_tests_properties(revisit_check PROPERTIES TIMEOUT 300)
  # The downward camera's own map (point_map.cpp): a straight pass over a
  # region's woods at 40 m, motion stereo on the true poses, every point's
  # height against the true surface under it.
  add_executable(point_map_check test/point_map_check.cpp point_map.cpp dock_video.cpp geo_world.cpp atr.cpp
                 flight_show.cpp flight_view.cpp film.cpp ${KESTREL_AUTONOMY_SRC}
                 ../onboard/src/lock_tracker_fused.cpp ../onboard/src/crop_filters.cpp
                 ../onboard/src/gray_frame.cpp ../onboard/src/optical_flow.cpp)
  target_include_directories(point_map_check PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(point_map_check PRIVATE navcore ${OpenCV_LIBS})
  target_compile_definitions(point_map_check PRIVATE KESTREL_HAVE_OBJDETECT=1)
  add_test(NAME point_map_check COMMAND point_map_check)
  set_tests_properties(point_map_check PROPERTIES TIMEOUT 300)
  set_tests_properties(flight_show_check PROPERTIES ENVIRONMENT "FLIGHT_LOWRES=1")
endif()
# THE VEHICLE ATR's model (atr.hpp; trained by test/atr_train on simulated
# towns), compiled in as YOLOX is: 21 KB of HOG + linear SVM.
set(ATR_MODEL ${CMAKE_CURRENT_SOURCE_DIR}/models/atr_vehicle_hog.yml)
set(ATR_CPP ${CMAKE_CURRENT_BINARY_DIR}/embedded_atr.cpp)
add_custom_command(OUTPUT ${ATR_CPP}
  COMMAND ${CMAKE_COMMAND} -DIN=${ATR_MODEL} -DOUT=${ATR_CPP} -DNS=katr
          -DSYM=atrModel -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
  DEPENDS ${ATR_MODEL} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
  COMMENT "Embedding the vehicle ATR into kestrel")
# ...and the AERIAL one: the same detector trained on the gimbal camera's view
# from 17-23 m up (atr_train --height 17-23 --dist 12-28), for
# `kestrel sitl --gcs-mission`'s photographs.
set(ATR_AERIAL_MODEL ${CMAKE_CURRENT_SOURCE_DIR}/models/atr_vehicle_aerial_hog.yml)
set(ATR_AERIAL_CPP ${CMAKE_CURRENT_BINARY_DIR}/embedded_atr_aerial.cpp)
add_custom_command(OUTPUT ${ATR_AERIAL_CPP}
  COMMAND ${CMAKE_COMMAND} -DIN=${ATR_AERIAL_MODEL} -DOUT=${ATR_AERIAL_CPP} -DNS=katr
          -DSYM=atrAerialModel -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
  DEPENDS ${ATR_AERIAL_MODEL} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
  COMMENT "Embedding the aerial vehicle ATR into kestrel")
target_sources(kestrel PRIVATE atr.cpp ${ATR_CPP} ${ATR_AERIAL_CPP})
# kestrel's own SITL parameter files (sitl/kestrel_*.parm), compiled in:
# `kestrel sitl --ardupilot` writes them beside an ArduPilot SITL that has
# none (the one --get-ardupilot fetches), so the exe alone is enough.
foreach(P sitl dock vio oa gpslog)
  set(_parm ${CMAKE_CURRENT_SOURCE_DIR}/sitl/kestrel_${P}.parm)
  set(_cpp ${CMAKE_CURRENT_BINARY_DIR}/embedded_parm_${P}.cpp)
  add_custom_command(OUTPUT ${_cpp}
    COMMAND ${CMAKE_COMMAND} -DIN=${_parm} -DOUT=${_cpp} -DNS=ksitl -DSYM=parm_${P}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
    DEPENDS ${_parm} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
    COMMENT "Embedding kestrel_${P}.parm into kestrel")
  target_sources(kestrel PRIVATE ${_cpp})
endforeach()
if(OpenCV_objdetect_FOUND OR TARGET opencv_objdetect)
  target_compile_definitions(kestrel PRIVATE KESTREL_HAVE_OBJDETECT=1)
  message(STATUS "kestrel: objdetect found - demo can detect people")
else()
  message(STATUS "kestrel: no objdetect - demo's people pane says so on screen")
endif()
if(OpenCV_dnn_FOUND OR TARGET opencv_dnn)
  target_compile_definitions(kestrel PRIVATE KESTREL_HAVE_DNN=1)
  # YOLOX-nano (Megvii, Apache-2.0 -- models/LICENSE-YOLOX) COMPILED IN, so the
  # demo finds people with no model file beside the exe. The .onnx is turned
  # into a source file at build time; 3.7 MB on the binary.
  set(YOLOX_MODEL ${CMAKE_CURRENT_SOURCE_DIR}/models/yolox_nano.onnx)
  set(YOLOX_CPP ${CMAKE_CURRENT_BINARY_DIR}/embedded_yolox.cpp)
  add_custom_command(OUTPUT ${YOLOX_CPP}
    COMMAND ${CMAKE_COMMAND} -DIN=${YOLOX_MODEL} -DOUT=${YOLOX_CPP} -DNS=kdemo
            -DSYM=yoloxNano -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
    DEPENDS ${YOLOX_MODEL} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_file.cmake
    COMMENT "Embedding YOLOX-nano into kestrel")
  target_sources(kestrel PRIVATE ${YOLOX_CPP})
  target_compile_definitions(kestrel PRIVATE KESTREL_EMBED_YOLOX=1)
  # The detector's decoders against known answers, and the embedded model.
  if(BUILD_TESTS)
    add_executable(person_detector_check test/person_detector_check.cpp
                   person_detector.cpp ${YOLOX_CPP})
    target_include_directories(person_detector_check PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(person_detector_check PRIVATE ${OpenCV_LIBS})
    target_compile_definitions(person_detector_check PRIVATE
      KESTREL_HAVE_DNN=1 KESTREL_EMBED_YOLOX=1)
    if(OpenCV_objdetect_FOUND OR TARGET opencv_objdetect)
      target_compile_definitions(person_detector_check PRIVATE KESTREL_HAVE_OBJDETECT=1)
    endif()
    add_test(NAME person_detector_check COMMAND person_detector_check)
  endif()
  message(STATUS "kestrel: dnn found - demo can fly an exported .onnx policy")
else()
  message(STATUS "kestrel: no dnn - demo flies a classical planner, and says so")
endif()
# TRAINING IS THE ONE COMMAND THAT LEAVES THE PROCESS, and embedding CPython
# would not change that. The trainer is PyTorch and stable-baselines3: linking
# libpython in still requires that exact interpreter, its ABI and its
# site-packages to be present, so the dependency is identical and the failure
# modes are worse -- a version mismatch becomes a link error or a crash instead
# of a message naming the pip command. So kestrel calls python3 for `train` and
# checks the imports first (see cmdTrain), and does everything else itself.
# highgui gates the WINDOW only. Without it kestrel still runs every command;
# `gui` and a bare double-click fall back to the text menu and say why.
if(OpenCV_highgui_FOUND OR TARGET opencv_highgui)
  target_compile_definitions(kestrel PRIVATE SIM_HAVE_HIGHGUI=1)
  message(STATUS "nav_sim: kestrel built WITH highgui - the window is available")
else()
  message(STATUS "nav_sim: kestrel built without highgui - text menu only")
endif()
# The window is the one thing in this binary that cannot be inspected over ssh,
# so it gets a headless layout check the way the sim's flight view already has
# gui_preview. `kestrel gui --shot PREFIX` writes the panels to PNG; --check
# asserts nothing overlaps, runs off the canvas, or is squeezed unreadable.
if(BUILD_TESTS AND (OpenCV_highgui_FOUND OR TARGET opencv_highgui))
  add_test(NAME kestrel_gui_check COMMAND kestrel gui --check)
endif()

# The failure report has the same problem the window has -- it is a picture, so
# nobody reviews it over ssh -- and gets the same answer. `report --check` lays
# out every panel from synthetic records covering all ten outcome classes and
# asserts the things that go wrong: text off the canvas, text over text, a class
# with no colour of its own, a class no input can reach, and a panel that came
# out uniformly flat because nothing was drawn. No python, no checkpoint, no
# flying, so it runs in CI beside the GUI check.
if(BUILD_TESTS)
  add_test(NAME kestrel_report_check COMMAND kestrel report --check)
endif()

# The demo's layout, asserted with no camera and no display -- four panes that
# do not overlap, fit the canvas, clear the status strip, and captions that
# survive elision with their first word intact. That last rule is what stops a
# pane captioned "classical: cover" from rendering as "..." and claiming to be
# the learned policy by omission.
if(BUILD_TESTS)
  add_test(NAME kestrel_demo_check COMMAND kestrel demo --check)
endif()

if(TARGET opencv_videoio)
  target_compile_definitions(kestrel PRIVATE KESTREL_HAVE_VIDEOIO=1)
  message(STATUS "nav_sim: kestrel built WITH videoio - `track` accepts video files")
else()
  message(STATUS "nav_sim: kestrel built without videoio - `track` takes image sequences")
endif()

add_executable(loop_closure_check
  test/loop_closure_check.cpp
  place_descriptor.cpp)
target_link_libraries(loop_closure_check PRIVATE navcore)
target_include_directories(loop_closure_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(loop_closure_check PRIVATE ${OpenCV_LIBS})
add_test(NAME loop_closure_check COMMAND loop_closure_check)

# VIO from a DOWNWARD camera: tilt, rotation rate, field of view, speed,
# height, ground (test/downvio_sweep.cpp; the grid: test/downvio_sweep.sh).
add_executable(downvio_sweep test/downvio_sweep.cpp ground_texture.cpp)
target_link_libraries(downvio_sweep PRIVATE navcore)
target_include_directories(downvio_sweep PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(downvio_sweep PRIVATE ${OpenCV_LIBS})
# The one thing in it that is not navcore's: the body -> downward-camera
# rotation, checked against navcore's own projection (gimbal lock included).
add_test(NAME downvio_sweep_selftest COMMAND downvio_sweep --selftest)
# Downward VIO tracks real gravel at 4 m/s, 1.5 m, 60 deg (1.1 % drift; fine
# texture, ~49 px of motion a frame). Needs
# nav-sim/textures/fetch_ground_textures.sh; skipped without. (It does NOT
# isolate VioParams::reacquireFrames: over the final textures it passes
# with or without it.)
add_test(NAME downvio_gravel_track
         COMMAND downvio_sweep --ground gravel --tex-dir ${CMAKE_CURRENT_SOURCE_DIR}/textures
                 --alt 1.5 --fov 60 --tilt 20 --speed 4 --dist 20 --seed 1 --check-drift 5)
set_tests_properties(downvio_gravel_track PROPERTIES SKIP_RETURN_CODE 77)
if(TARGET opencv_videoio)
  # --write-video: the rendered flight as a video, for footage_vio below.
  target_compile_definitions(downvio_sweep PRIVATE DOWNVIO_HAVE_VIDEOIO=1)
  target_link_libraries(downvio_sweep PRIVATE opencv_videoio)
  # The same estimators on RECORDED footage (a DJI Neo 2 looking down), with
  # the height above the ground set by hand, from a log, or from the
  # subtitles (test/footage_vio.cpp; nav-sim/docs/footage_vio.md).
  add_executable(footage_vio test/footage_vio.cpp)
  target_link_libraries(footage_vio PRIVATE navcore)
  target_include_directories(footage_vio PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(footage_vio PRIVATE ${OpenCV_LIBS} opencv_videoio)
  # Subtitle parser (the DJI layouts), yaw sign against navcore, projection.
  add_test(NAME footage_vio_selftest COMMAND footage_vio --selftest)
  # End to end: downvio_sweep renders a looped flight to a video + DJI-style
  # subtitles with the truth known; footage_vio must close the loop.
  add_test(NAME footage_vio_synthetic
           COMMAND sh ${CMAKE_CURRENT_SOURCE_DIR}/test/footage_vio_synthetic.sh
                   $<TARGET_FILE:downvio_sweep> $<TARGET_FILE:footage_vio> ${CMAKE_CURRENT_BINARY_DIR}/footage_synth)
  # Five runs over one rendered clip (two to three minutes on a CI runner),
  # past ctest's 90 s default there -- the same as the other long checks.
  set_tests_properties(footage_vio_synthetic PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 400)
endif()

# The veto's fast path equals its reference (test/sphere_clear_check.cpp).
add_executable(sphere_clear_check test/sphere_clear_check.cpp)
target_link_libraries(sphere_clear_check PRIVATE navcore)
target_include_directories(sphere_clear_check PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sphere_clear_check PRIVATE ${OpenCV_LIBS})
add_test(NAME sphere_clear_check COMMAND sphere_clear_check)

# The map's in-place shift equals copying to a new grid (test/voxel_recentre_check.cpp).
add_executable(voxel_recentre_check test/voxel_recentre_check.cpp)
target_link_libraries(voxel_recentre_check PRIVATE navcore)
target_include_directories(voxel_recentre_check PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(voxel_recentre_check PRIVATE ${OpenCV_LIBS})
add_test(NAME voxel_recentre_check COMMAND voxel_recentre_check)

# The EGO-style bench baseline routes round a trunk, stays straight in the
# open, and treats unknown as free only when told to (test/ego_planner_check.cpp).
add_executable(ego_planner_check test/ego_planner_check.cpp ego_planner.cpp)
target_link_libraries(ego_planner_check PRIVATE navcore)
target_include_directories(ego_planner_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ego_planner_check PRIVATE ${OpenCV_LIBS})
add_test(NAME ego_planner_check COMMAND ego_planner_check)

add_executable(rl_env_check
  test/rl_env_check.cpp
  rl_env.cpp
  ego_planner.cpp


)
target_link_libraries(rl_env_check PRIVATE navcore)
target_include_directories(rl_env_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rl_env_check PRIVATE ${OpenCV_LIBS})
add_test(NAME rl_env_check COMMAND rl_env_check)

add_executable(lookaround_check
  test/lookaround_check.cpp

)
target_link_libraries(lookaround_check PRIVATE navcore)
target_include_directories(lookaround_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(lookaround_check PRIVATE ${OpenCV_LIBS})
add_test(NAME lookaround_check COMMAND lookaround_check)

add_executable(attitude_check test/attitude_check.cpp)
target_include_directories(attitude_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME attitude_check COMMAND attitude_check)

add_executable(scan_match_check
  test/scan_match_check.cpp

)
target_link_libraries(scan_match_check PRIVATE navcore)
target_include_directories(scan_match_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(scan_match_check PRIVATE ${OpenCV_LIBS})
add_test(NAME scan_match_check COMMAND scan_match_check)

add_executable(flow_odometry_check
  test/flow_odometry_check.cpp
  flow_velocity.cpp
)
target_link_libraries(flow_odometry_check PRIVATE navcore)
target_include_directories(flow_odometry_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(flow_odometry_check PRIVATE ${OpenCV_LIBS})
add_test(NAME flow_odometry_check COMMAND flow_odometry_check)

add_executable(imu_odometry_check test/imu_odometry_check.cpp)
target_include_directories(imu_odometry_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME imu_odometry_check COMMAND imu_odometry_check)

# "The planner only wants to go up now, because it's the most open." Unknown
# bearings were scoring as maximally open, so the aircraft steered toward
# whatever it could not see -- which outdoors is the sky.
add_executable(sky_open_check
  test/sky_open_check.cpp


)
target_link_libraries(sky_open_check PRIVATE navcore)
target_include_directories(sky_open_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sky_open_check PRIVATE ${OpenCV_LIBS})
add_test(NAME sky_open_check COMMAND sky_open_check)

# Depth re-projected into the D435i's RGB camera: what gives a person found in
# colour a measured range. Known geometry, no camera.
add_executable(colour_register_check test/colour_register_check.cpp)
target_link_libraries(colour_register_check PRIVATE navcore)
target_include_directories(colour_register_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(colour_register_check PRIVATE ${OpenCV_LIBS})
add_test(NAME colour_register_check COMMAND colour_register_check)

# Chase view: a path with fixed BODY shape must land on the same pixels at every
# heading. The two panes that show the plan use different references -- the
# top-down one is world-referenced and does not rotate -- so they cannot be
# checked against each other by eye, and each of the three yaw conventions in
# the chain could invert without any single view looking wrong.
add_executable(chase_turn_check
  test/chase_turn_check.cpp


)
target_link_libraries(chase_turn_check PRIVATE navcore)
target_include_directories(chase_turn_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(chase_turn_check PRIVATE ${OpenCV_LIBS})
if(BUILD_TESTS)
  add_test(NAME chase_turn_check COMMAND chase_turn_check)
endif()

# `kestrel gcs`'s core: the Vehicle state machine, the .tlog round trip,
# replay, and the live link against a fake autopilot on a UDP loopback
# (test/gcs_check.cpp). No OpenCV: the core has none.
find_package(Threads REQUIRED)
add_executable(gcs_check test/gcs_check.cpp kestrel_gcs_core.cpp
  ../onboard/src/mavlink_v2.cpp ../onboard/src/byte_link.cpp ${KESTREL_SERIAL_SRC})
target_include_directories(gcs_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include)
target_link_libraries(gcs_check PRIVATE Threads::Threads)
if(WIN32)
  target_link_libraries(gcs_check PRIVATE ws2_32)
endif()
add_test(NAME gcs_check COMMAND gcs_check)

# M2: commands against a fake autopilot -- refusals with ArduPilot's words,
# retries with the confirmation counted, no-reply, read-only, mode-change
# attribution, and the --do runner (test/gcs_commands_check.cpp).
add_executable(gcs_commands_check test/gcs_commands_check.cpp kestrel_gcs_core.cpp
  ../onboard/src/mavlink_v2.cpp ../onboard/src/byte_link.cpp ${KESTREL_SERIAL_SRC})
target_include_directories(gcs_commands_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include)
target_link_libraries(gcs_commands_check PRIVATE Threads::Threads)
if(WIN32)
  target_link_libraries(gcs_commands_check PRIVATE ws2_32)
endif()
add_test(NAME gcs_commands_check COMMAND gcs_commands_check)

# M3: parameters against a fake autopilot that drops 15% of the list --
# the fetch, set-with-echo, .parm files, what a file never copies, and the
# rules the Pi and the ground share (test/gcs_params_check.cpp).
add_executable(gcs_params_check test/gcs_params_check.cpp kestrel_gcs_core.cpp
  ../onboard/src/mavlink_v2.cpp ../onboard/src/byte_link.cpp ${KESTREL_SERIAL_SRC})
target_include_directories(gcs_params_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/../onboard/include)
target_link_libraries(gcs_params_check PRIVATE Threads::Threads)
if(WIN32)
  target_link_libraries(gcs_params_check PRIVATE ws2_32)
endif()
add_test(NAME gcs_params_check COMMAND gcs_params_check)
# Its whole-list refetches take ~14 s each on a Windows runner: past CI's 90 s default.
set_tests_properties(gcs_params_check PROPERTIES TIMEOUT 300)

# The ground station, end to end with no autopilot and no display: gcs_check
# leaves a .tlog of a synthetic 20 s flight (the fixture), and `kestrel gcs`
# replays it through the same Vehicle and renders the station to PNG. Exit 3
# would mean the replay never found an autopilot in it.
if(BUILD_TESTS)
  set_tests_properties(gcs_check PROPERTIES FIXTURES_SETUP gcs_tlog)
  add_test(NAME kestrel_gcs_replay
           COMMAND kestrel gcs --replay gcs_replay_fixture.tlog --speed 0 --headless 0
                   --shot gcs_replay_fixture.png)
  set_tests_properties(kestrel_gcs_replay PROPERTIES FIXTURES_REQUIRED gcs_tlog)
endif()

# The GPS and 3D maps on a synthetic map folder (test/gcs_map_check.cpp):
# which source paints a pixel, fog where none does, terrarium elevation, the
# change outlines and the 3D view. It leaves the folder as a fixture, and
# kestrel_gcs_map replays the synthetic flight over it in both views.
add_executable(gcs_map_check test/gcs_map_check.cpp kestrel_map.cpp)
target_include_directories(gcs_map_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(gcs_map_check PRIVATE ${OpenCV_LIBS} kui)
add_test(NAME gcs_map_check COMMAND gcs_map_check)

# The detection engine end to end on a rendered town with a known answer
# (test/map_detect_check.cpp): precision and recall per class, nothing found
# twice across squares, no-imagery squares as NOT LOOKED AT, the store.
add_executable(map_detect_check test/map_detect_check.cpp map_detect.cpp map_synth.cpp map_known.cpp kestrel_map.cpp)
target_include_directories(map_detect_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(map_detect_check PRIVATE navcore ${OpenCV_LIBS} kui)
add_test(NAME map_detect_check COMMAND map_detect_check)

# What is MAPPED (map_known.hpp) and the classic rules scored and TUNED
# against it: a rendered town's truth as the known map, the same town
# lightened as real photos are, the tune on half the squares measured on the
# other half, and the folder's classic.txt used by DETECT.
add_executable(map_known_check test/map_known_check.cpp map_detect.cpp map_synth.cpp map_known.cpp kestrel_map.cpp)
target_include_directories(map_known_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(map_known_check PRIVATE navcore ${OpenCV_LIBS} kui)
add_test(NAME map_known_check COMMAND map_known_check)

# A world from a map folder (place_world.hpp, sim::genPlace): a folder made
# here with a known answer -- terrain, imagery, OSM buildings, road, lake and
# field -- built, and each thing checked where it should be.
add_executable(place_check test/place_check.cpp place_world.cpp map_detect.cpp map_synth.cpp map_known.cpp kestrel_map.cpp)
target_include_directories(place_check PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(place_check PRIVATE navcore ${OpenCV_LIBS} kui)
add_test(NAME place_check COMMAND place_check)
set_tests_properties(place_check PROPERTIES TIMEOUT 600)
if(BUILD_TESTS)
  # The CLI end to end: a synthetic town as a map folder, the DETECT scan of
  # its whole area headless, and the station drawn over it with the OBJECTS
  # layer on (a replayed SITL flight -- SITL's home is where the town is put).
  add_test(NAME kestrel_gcs_synth_map COMMAND kestrel gcs --synth-map gcs_synth_town --world town --seed 7)
  # The other VIO systems' dataset, end to end on the small town: a EuRoC
  # folder written, and this tree's own VIO on it scored against the truth.
  add_test(NAME kestrel_vio_export
           COMMAND kestrel vio export --out vio_smoke --world town --alt 10 --speed 3
                   --trip "0,-25;-25,-25;-25,0" --frames 80 --size 320x240)
  add_test(NAME kestrel_vio_eval
           COMMAND kestrel vio eval --truth vio_smoke --est vio_smoke/est_kestrel_plane.tum
                   --est vio_smoke/est_kestrel_fused.tum --plot vio_smoke_eval.png)
  set_tests_properties(kestrel_vio_eval PROPERTIES DEPENDS kestrel_vio_export TIMEOUT 300)
  # CI's --timeout 90 is the default for a test without its own: this one
  # renders, and a Windows runner took longer than 90 s at 160 frames.
  set_tests_properties(kestrel_vio_export PROPERTIES TIMEOUT 300)
  add_test(NAME kestrel_gcs_detect_map
           COMMAND kestrel gcs --detect-map gcs_synth_town --box all --shot gcs_detect.png)
  set_tests_properties(kestrel_gcs_synth_map PROPERTIES FIXTURES_SETUP gcs_synth)
  set_tests_properties(kestrel_gcs_detect_map PROPERTIES FIXTURES_REQUIRED gcs_synth
                       FIXTURES_SETUP gcs_objects PASS_REGULAR_EXPRESSION "saved .*objects.geojson")
  add_test(NAME kestrel_gcs_objects
           COMMAND kestrel gcs --replay gcs_replay_fixture.tlog --speed 0 --headless 0
                   --tiles gcs_synth_town --map gps --objects --shot gcs_objects.png)
  set_tests_properties(kestrel_gcs_objects PROPERTIES FIXTURES_REQUIRED "gcs_tlog;gcs_objects"
                       PASS_REGULAR_EXPRESSION "detected objects saved here")
endif()
if(BUILD_TESTS)
  # A small GNSS-denied sortie (nav-sim/docs/geoloc.md): it must come home on
  # map fixes, and a WRONG fix taken into the estimate fails it. (A pass
  # regex makes ctest ignore the exit code, 7, so the count is matched.)
  add_test(NAME kestrel_geoloc_sortie
           COMMAND kestrel geoloc --seed 3 --size 600 --out 200 --alt 30 --quiet --shot geoloc_ctest)
  # It renders a few hundred frames: CI's 90 s default is too tight under -j 4.
  set_tests_properties(kestrel_geoloc_sortie PROPERTIES TIMEOUT 300 PASS_REGULAR_EXPRESSION "with map : arrived"
                       FAIL_REGULAR_EXPRESSION "[1-9][0-9]* WRONG ACCEPTED")
endif()
if(BUILD_TESTS)
  set_tests_properties(gcs_map_check PROPERTIES FIXTURES_SETUP gcs_map)
  add_test(NAME kestrel_gcs_map_gps
           COMMAND kestrel gcs --replay gcs_replay_fixture.tlog --speed 0 --headless 0
                   --tiles gcs_map_fixture --map gps --shot gcs_map_gps.png)
  add_test(NAME kestrel_gcs_map_3d
           COMMAND kestrel gcs --replay gcs_replay_fixture.tlog --speed 0 --headless 0
                   --tiles gcs_map_fixture --map 3d --shot gcs_map_3d.png)
  # Exit 0 is not enough: the flight must have been PLACED over the map
  # (an origin the station ignored once left it "not placed" and passed).
  set_tests_properties(kestrel_gcs_map_gps kestrel_gcs_map_3d PROPERTIES
                       FIXTURES_REQUIRED "gcs_tlog;gcs_map"
                       PASS_REGULAR_EXPRESSION "aircraft at -35\\.36")
endif()

# The map fetcher's offline parts -- the Sentinel-2 tile id, the tile maths,
# the elevation encoding -- wherever a python with its modules is found at
# configure time. (Its network half is checked by running it; see GCS_PLAN.)
if(BUILD_TESTS)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_FOUND)
    execute_process(COMMAND ${Python3_EXECUTABLE} -c "import rasterio, numpy, PIL.Image"
                    RESULT_VARIABLE _fetch_map_mods OUTPUT_QUIET ERROR_QUIET)
    if(_fetch_map_mods EQUAL 0)
      add_test(NAME fetch_map_selftest
               COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/python/fetch_map.py --selftest)
    else()
      message(STATUS "nav_sim: fetch_map_selftest skipped (${Python3_EXECUTABLE} lacks rasterio/numpy/pillow)")
    endif()
  endif()
endif()

# ---------------------------------------------------------------------------
# ONE EXECUTABLE. Everything above this line is a target, and a plain
# `cmake --build build` used to drop a dozen binaries next to each other --
# voxel_live, voxel_sim, rl_bench, gui_preview and ten *_check programs. That is
# a directory of executables, not a deliverable, and it is impossible to tell
# from the outside which one a reviewer is supposed to run.
#
# So the default build produces exactly ONE: kestrel. It has the live sim, the
# tracker and the planner baselines compiled into it, so nothing that was
# reachable before became unreachable -- the entry point moved from a filename
# to a subcommand.
#
# The rest are not deleted, they are taken off the `all` target. Each is still
# buildable by name (`cmake --build build --target scan_match_check`), and the
# test suite still builds all of them, because ctest depends on the binaries:
#   -DBUILD_TESTS=ON   builds and registers everything
#   -DNAV_SIM_ALL_TARGETS=ON  builds everything without turning on ctest
option(NAV_SIM_ALL_TARGETS "Build every tool and check, not just kestrel" OFF)
if(NOT NAV_SIM_ALL_TARGETS AND NOT BUILD_TESTS)
  get_property(_nav_sim_targets DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
               PROPERTY BUILDSYSTEM_TARGETS)
  foreach(_t IN LISTS _nav_sim_targets)
    # voxelenv is the python extension `kestrel train` imports; it is part of
    # the deliverable even though it is not an executable.
    if(NOT _t STREQUAL "kestrel" AND NOT _t STREQUAL "voxelenv")
      set_target_properties(${_t} PROPERTIES EXCLUDE_FROM_ALL TRUE)
    endif()
  endforeach()
  message(STATUS "nav_sim: default build produces ONE executable (kestrel);"
                 " -DNAV_SIM_ALL_TARGETS=ON or -DBUILD_TESTS=ON for the rest")
endif()
