# Your own place, the other VIO systems, and a faster simulator

Three additions to the simulator, and what they measured.

## 1. Fly your own place: `kestrel sitl --place DIR`

The world is built from a map folder (`kestrel gcs --fetch-map DIR`), by
`place_world.cpp` and `sim::genPlace` (navcore/voxel_world_hd.cpp).

| comes from | what |
|---|---|
| `DIR/terrain` (AWS Terrain Tiles) | the ground, read bilinearly every 2 m; flat if the folder has none |
| `DIR/known/known.txt` (OpenStreetMap) | building footprints, with storeys, height and flat roofs where OSM gives them; roads with their width and surface |
| the same file's `area` lines | land use: forest, water, fields, meadows, gardens, bare ground |
| the imagery, where OSM is silent | land cover per 2 m from colour and texture: dark textured green is forest, dark smooth is water, smooth green is meadow, brown is a field |

What is **not** real: every tree (genWoodland's, planted where the land use
says forest), the detail of every house (walls, windows and a roof over the
real footprint), and the ground's shape between the terrain's posts.

- **Water:** each lake's level is set from the low end of the ground round its
  edge, and its bed slopes down from the shore. A road across water becomes a
  bridge deck.
- **Buildings:** each stands on the lowest ground under it, and the ground is
  eased up to it over 3 m.
- **The dock:** on the open, dry, level spot nearest the middle.
- **SITL's home** is set there, at the terrain's real height. A sortie's
  ground station shows the folder's own imagery under the aircraft.

**An older folder has no land use.** `fetch_map.py` fetches it since this was
added: ways, and multipolygons with their member ways stitched into rings.
Add it to an existing folder without fetching the imagery again:

    kestrel gcs --fetch-map DIR --osm-only

**Checked by `place_check` (ctest).** It builds a folder whose answer is known:

- terrain rising 3 m per 100 m;
- imagery with a forest to the west and a dark pond;
- OSM with three buildings (one 2-storey, one flat-roofed 7.5 m), a road, a lake and a field.

It then checks that each thing is where it should be and as tall as it should
be, and that the dock is on open, dry, level ground. All 17 checks pass.

Not tried here: a real folder. Kämmenniemi's is on your machine, and this
container cannot reach Overpass or the terrain tiles to fetch one.

## 2. The other VIO systems: `kestrel vio export` / `eval`

`export` flies the downward camera over a world and writes a **EuRoC MAV**
folder: `mav0/cam0` (and `cam1` with `--stereo`), `imu0`, and
`state_groundtruth_estimate0`. That is the layout OpenVINS, VINS-Mono/Fusion,
ORB-SLAM3, Basalt, OKVIS, Kimera and slam-rs (through its `dataforge-convert
euroc`) read. It also writes:

- `configs/` for ORB-SLAM3, OpenVINS (the Kalibr pair and an estimator config),
  VINS-Fusion and Basalt, all from one calibration;
- `make_rosbag.py`, to make a bag for the ROS-based systems;
- `README.txt`, with each system's command line;
- `est_kestrel_plane.tum` and `est_kestrel_fused.tum`: this tree's own VIO on
  the same frames.

**The flight** is the revisit trip: out and back to the spot, at 40 m and
5 m/s by default. The first 12 s are a slow wiggle (±1.5 m, a little climb
and yaw). A VIO must see acceleration and rotation to find its scale and
gravity, and a hover followed by a straight line is the textbook way to fail
to initialise.

**The IMU** is synthesised from the 1 kHz truth by differentiation: specific
force in the body frame, and body rates from successive attitudes. It then
gets EuRoC's ADIS16448 noise densities and bias walks, so each system's EuRoC
defaults are the right ones here too.

**Checked:** dead-reckoning the exported IMU from the true start stays within
0.1 m and 0.11° of the truth after 5 s, and 3.2 m and 0.26° after 20 s. That
is the drift EuRoC-grade noise should give, so the frames and signs are right.

`eval` reads a trajectory (TUM; EuRoC CSV; or any CSV with named columns, such
as slam-rs's output). It associates it with the truth by timestamp and aligns
the four degrees of freedom a VIO cannot observe (`posyaw`; `sim3` adds
scale). It reports ATE, and the error at the **end** with only the first 10 s
aligned: back at the spot, how far off the system thinks it is.

The `kestrel_vio_export` and `kestrel_vio_eval` ctests run both on the small
town.

RESULTS_ORBSLAM3

## 3. Faster

RESULTS_SPEED

## 4. The downward VIO's depth, again

RESULTS_DEPTH
