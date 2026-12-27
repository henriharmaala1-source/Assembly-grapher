# Objects from the satellite view

2026-12-07. The ground station's detection engine (`nav-sim/map_detect.hpp`):
draw a box on the GPS map, watch it be read square by square, and keep what
was found -- buildings, cars, roads, trees, water -- as a layer on the map.

## Using it

    kestrel gcs --tiles DIR --map gps          # the station, on a map folder
      GPS tab: DETECT, then drag a box (right-drag pans, wheel zooms)
               SCAN -- each square flashes while it is read
               OBJECTS -- draws what DIR/objects/objects.geojson holds

    kestrel gcs --detect-map DIR --box LAT0,LON0,LAT1,LON1|all [--shot FILE]
    kestrel gcs --synth-map DIR [--world town|woodland] [--seed N]

`--detector classic` (default) or `--detector FILE.onnx` (with `--labels`,
default FILE.txt beside it). In the `kestrel` window: GCS -> "map objects"
(scan a folder, or make a synthetic one), and "objects on" / "classic rules"
for the station.

No map folder and no internet? `--synth-map` renders one of the simulator's
HD worlds from straight above into the same tiles a fetch writes, placed at
ArduPilot SITL's home -- so a SITL flight appears over it. Its legend says
it is synthetic.

## How it works

- **The box is cut into squares** of the sharpest imagery the folder has
  under it (512 px at that layer's finest zoom, overlapping by 64), each
  stitched from the folder's tiles. If the finest zoom would need more than
  600 squares, it scans one zoom coarser and says so.
- **Each square is read by the detector** on a worker thread with its own
  copy of the map store. The window shows each square at least 0.15 s so the
  scan can be followed; headless runs at full speed.
- **Counted once.** An object (building, car) belongs to the square whose
  central part (the square minus half the overlap) holds its centre; a
  region (road, tree, water) is clipped to that central part. Measured:
  nothing found twice across four seeds.
- **Unknown is not free.** A square with less than 30% imagery is saved as
  NOT LOOKED AT, and so is the empty part of any square -- drawn hatched,
  never as "nothing here".
- **Saved as GeoJSON**, one feature per line, any GIS opens it: objects
  (class, score, area, length, detector, imagery layer and date, zoom, run),
  the scanned boxes, and the not-looked-at parts. A rescan of an area
  replaces what the same detector found there before; another detector's
  objects stay.

## The built-in detector, scored

`classic` is colour, texture and shape rules in metres, so they mean the
same at any resolution -- no model, no download:

| class | rule |
|---|---|
| tree | vegetation (excess green) that is rough (texture > 0.05 over 1.5 m) and darker than lawn |
| road | grey and dark (asphalt, not the light concrete of paths), closed over cars and markings, 2.5-30 m wide and at least 3x as long |
| building | a k-means colour region, 20-2500 m2, at least 3 m wide, at most 4:1, filling >= 72% of its rotated box, not vegetation/road/water, scored up by a shadow against it |
| car | a patch of not-asphalt inside the (closed) carriageway, 3.2-6.2 x 1.4-2.8 m, opened by a 1.1 m disc first so lane lines and zebra stripes cannot pass; only at 0.6 m/px or finer |
| water | blue over green over red, dark, smooth |

The thresholds were set from MEASURED feature statistics per true material
(texture 0.10 canopy vs 0.015 lawn; brightness 0.22 asphalt vs 0.62
concrete; saturation 10 asphalt vs 41 slate), not guessed. Two first guesses
failed visibly and are recorded in the code: "paving" that included the
concrete paths, which joined every house to the road network; and car
candidates closed before opened, which fused a zebra crossing into a 21 x 12 m
"object" that swallowed the cars beside it.

**Measured** (`test/map_detect_check.cpp`): the HD town rendered from above
(`sim::renderOrtho`) at z20 (0.12 m/px), every pixel's true material known,
seeds 3/7/11/15:

| class | precision | recall | IoU |
|---|---|---|---|
| buildings | 1.00 | 0.93 | |
| cars | 0.50 | 0.50 | |
| roads | | | 0.68 |
| trees and hedges | | | 0.35 |

**Read those numbers for what they are.** It is a rendered town with one
palette, no seasons, no haze, no lean, no motion blur -- the best case. On
real imagery expect buildings to hold up best (roofs, shadows and right
angles are real everywhere) and cars worst (they need 0.3-0.5 m/px; Esri's
default fetch zoom 17 is ~1 m/px at mid latitudes, where a car is 4 x 2
pixels and the rule does not run). Use `--hires-zoom 19` or 20 when
fetching if cars matter. The next step is an aerial model:

## An aerial model

`--detector FILE.onnx` takes the Ultralytics export layouts: YOLOv8/YOLO11
boxes `[1, 4+C, N]` or oriented boxes `[1, 4+C+1, N]` (DOTA-style: small and
large vehicles, buildings depending on the dataset). Class names come from
the labels file and are drawn as the nearest built-in class (vehicle -> car,
house -> building, ...), or under their own name. Mind the licence:
Ultralytics' models are AGPL-3.0. No model is shipped: none with a
permissive licence that detects all of these from above was found.
