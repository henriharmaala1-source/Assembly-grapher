#!/usr/bin/env python3
"""Fetch a multi-source map of an area for `kestrel gcs`'s GPS and 3D views.

    kestrel gcs --fetch-map DIR --at LAT LON [--radius KM] ...   (runs this)
    <python> fetch_map.py --out DIR --at LAT LON [--radius-km KM] ...

WHAT IT BUILDS. A folder the ground station reads offline -- nothing is
fetched in flight, and the field has no internet anyway:

  DIR/map.txt                 the manifest: layers, their dates and sources,
                              change outlines, and notes
  DIR/sentinel2/z/x/y.png     FRESH, 10 m: the newest clear Sentinel-2 pass
  DIR/hires/z/x/y.jpg         SHARP, old: Esri World Imagery or any XYZ
                              template (a national orthophoto service)
  DIR/ortho/z/x/y.png         your own: an OpenDroneMap orthophoto (--ortho)
  DIR/terrain/z/x/y.png       elevation, terrarium-encoded (AWS Terrain Tiles)
  DIR/dsm/z/x/y.png           your own surface model, same encoding (--dsm)

FRESH FOR THE OVERVIEW, SHARP FOR THE CLOSE-UP. The station shows Sentinel-2
where its 10 m pixels hold up and the sharp layer when zoomed past that. And
the fresh layer checks the old one: both are compared at 10 m and the places
that differ are outlined as POSSIBLE CHANGE, so a close-up of a three-year-old
photo says where it may no longer be true. Clouds, their shadows and snow are
masked out of that comparison by Sentinel-2's own per-pixel classification,
and when too little is left it says so instead of guessing.

Sources, all free:
  Sentinel-2 L2A   AWS open data (sentinel-cogs), no account. Scenes are found
                   by listing the bucket, not through a search API.
  Terrain Tiles    AWS open data (elevation-tiles-prod), terrarium PNGs.
  Esri imagery     server.arcgisonline.com; free with attribution under Esri's
                   terms. Its capture date is asked for, best effort.
  Esri streets     the same server's World Street Map: roads, names and
                   buildings drawn as a map, for the station's STREETS view.
  OpenStreetMap    every highway and building in the area, from the Overpass
                   API (ODbL, (c) OpenStreetMap contributors): the station's
                   MAPPED layer, and the answer key `kestrel gcs --score-map`
                   and `--tune-map` measure the detector against.

Needs rasterio, numpy and pillow in the interpreter that runs this; if one is
missing it prints the pip line for THIS interpreter, by absolute path.
"""
import argparse
import concurrent.futures
import datetime as dt
import json
import math
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET


def need_modules():
    # PIL.Image, not PIL: a Pillow left over from ANOTHER python imports as
    # "PIL" and fails only at its compiled core. Seen on a Debian box whose
    # system Pillow belonged to a different interpreter.
    missing = []
    for m in ("numpy", "rasterio", "PIL.Image"):
        try:
            __import__(m)
        except ImportError:
            missing.append(m.split(".")[0])
    if missing:
        print("fetch_map: missing %s. Install into THIS interpreter:\n  \"%s\" -m pip install rasterio numpy pillow"
              % (", ".join(missing), sys.executable))
        sys.exit(3)


UA = "kestrel-gcs map prefetch (https://github.com/henriharmaala1-source/Assembly-grapher)"
S2_BUCKET = "https://sentinel-cogs.s3.us-west-2.amazonaws.com"
TERRAIN_URL = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"
ESRI_URL = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"
ESRI_STREETS_URL = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/MapServer/tile/{z}/{y}/{x}"
ESRI_IDENTIFY = ("https://services.arcgisonline.com/arcgis/rest/services/World_Imagery/MapServer/identify"
                 "?geometry={lon},{lat}&geometryType=esriGeometryPoint&sr=4326&layers=all&tolerance=1"
                 "&mapExtent={w},{s},{e},{n}&imageDisplay=400,400,96&returnGeometry=false&f=json")
OVERPASS_URL = "https://overpass-api.de/api/interpreter"
R_EARTH = 6378137.0


def log(*a):
    print("[map]", *a, flush=True)


def http_post(url, data, tries=3, timeout=120):
    last = None
    for k in range(tries):
        try:
            req = urllib.request.Request(url, data=data, headers={"User-Agent": UA})
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return r.read()
        except Exception as e:  # Overpass is busy now and then: back off and retry
            last = e
        time.sleep(5.0 * (k + 1))
    raise RuntimeError("POST %s failed: %s" % (url, last))


def http_get(url, tries=3, timeout=30):
    last = None
    for k in range(tries):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": UA})
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return r.read()
        except urllib.error.HTTPError as e:
            if e.code == 404:
                return None
            last = e
        except Exception as e:  # network trouble: back off and retry
            last = e
        time.sleep(1.5 * (k + 1))
    raise RuntimeError("GET %s failed: %s" % (url, last))


# ------------------------------------------------------------ web mercator
def lonlat_to_tilef(lon, lat, z):
    n = 2 ** z
    x = (lon + 180.0) / 360.0 * n
    y = (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n
    return x, y


def tile_bounds_3857(x, y, z):
    size = 2 * math.pi * R_EARTH / 2 ** z
    minx = -math.pi * R_EARTH + x * size
    maxy = math.pi * R_EARTH - y * size
    return minx, maxy - size, minx + size, maxy


def tiles_covering(bbox, z):
    w, s, e, n = bbox
    x0, y0 = lonlat_to_tilef(w, n, z)
    x1, y1 = lonlat_to_tilef(e, s, z)
    return [(x, y) for x in range(int(x0), int(x1) + 1) for y in range(int(y0), int(y1) + 1)]


def m_per_px(lat, z):
    return 156543.03392 * math.cos(math.radians(lat)) / 2 ** z


def area_bbox(lat, lon, rkm):
    dlat = rkm / 111.32
    dlon = rkm / (111.32 * max(0.05, math.cos(math.radians(lat))))
    return lon - dlon, lat - dlat, lon + dlon, lat + dlat


# ------------------------------------------------------------ MGRS tile id
def mgrs_tile(lat, lon):
    """The Sentinel-2 tile (MGRS 100 km square) containing a point, e.g.
    35VLG for Helsinki, 55HFA for SITL's CMAC. Standard UTM zones; the
    Norway/Svalbard exceptions are tried as a fallback by the caller."""
    from rasterio.warp import transform
    zone = int((lon + 180) // 6) + 1
    band = "CDEFGHJKLMNPQRSTUVWXX"[int((lat + 80) // 8)]
    epsg = (32600 if lat >= 0 else 32700) + zone
    xs, ys = transform("EPSG:4326", "EPSG:%d" % epsg, [lon], [lat])
    e, n = xs[0], ys[0]
    col_sets = {1: "ABCDEFGH", 2: "JKLMNPQR", 0: "STUVWXYZ"}
    col = col_sets[zone % 3][int(e // 100000) - 1]
    rows = "ABCDEFGHJKLMNPQRSTUV"
    row = rows[(int(n // 100000) + (5 if zone % 2 == 0 else 0)) % 20]
    return zone, band, col + row


def s3_list_prefixes(prefix):
    out, token = [], None
    while True:
        url = "%s/?list-type=2&prefix=%s&delimiter=/" % (S2_BUCKET, prefix)
        if token:
            url += "&continuation-token=" + urllib.request.quote(token)
        body = http_get(url)
        if body is None:
            return out
        root = ET.fromstring(body)
        ns = {"s": root.tag.split("}")[0].strip("{")} if root.tag.startswith("{") else {}
        q = (lambda t: "s:" + t) if ns else (lambda t: t)
        for cp in root.findall(q("CommonPrefixes"), ns):
            out.append(cp.find(q("Prefix"), ns).text)
        tok = root.find(q("NextContinuationToken"), ns)
        if tok is None:
            return out
        token = tok.text


def s2_scenes(lat, lon, since, until):
    """Every L2A scene of the tile containing (lat, lon) between two dates,
    newest first: (date, scene-prefix)."""
    zone, band, sq = mgrs_tile(lat, lon)
    tile = "%d%s%s" % (zone, band, sq)
    found = []
    d = dt.date(until.year, until.month, 1)
    while d >= dt.date(since.year, since.month, 1):
        prefix = "sentinel-s2-l2a-cogs/%d/%s/%s/%d/%d/" % (zone, band, sq, d.year, d.month)
        for p in s3_list_prefixes(prefix):
            name = p.rstrip("/").split("/")[-1]          # S2B_55HFA_20261122_0_L2A
            try:
                day = dt.datetime.strptime(name.split("_")[2], "%Y%m%d").date()
            except (IndexError, ValueError):
                continue
            if since <= day <= until:
                found.append((day, p))
        d = (d - dt.timedelta(days=1)).replace(day=1)
    found.sort(reverse=True)
    return tile, found


SCL_VALID = (4, 5, 6, 7)       # vegetation, bare soil, water, unclassified
SCL_CLOUD = (3, 8, 9, 10)      # cloud shadow, cloud medium/high, cirrus
SCL_SNOW = (11,)


def read_window(url, bbox_ll, out_res=None):
    """A window of a remote COG covering bbox (lon/lat), in the file's own
    CRS: (array, transform, crs). Range requests only; the scene is never
    downloaded whole."""
    import rasterio
    from rasterio.warp import transform_bounds
    from rasterio.windows import from_bounds
    with rasterio.open(url) as src:
        b = transform_bounds("EPSG:4326", src.crs, *bbox_ll, densify_pts=21)
        win = from_bounds(*b, transform=src.transform).round_offsets().round_lengths()
        win = win.intersection(rasterio.windows.Window(0, 0, src.width, src.height))
        if out_res:
            sh = (src.count, max(1, int(round(win.height * src.res[1] / out_res))),
                  max(1, int(round(win.width * src.res[0] / out_res))))
            arr = src.read(window=win, out_shape=sh, resampling=rasterio.enums.Resampling.nearest)
            t = src.window_transform(win) * rasterio.Affine.scale(win.width / sh[2], win.height / sh[1])
        else:
            arr = src.read(window=win)
            t = src.window_transform(win)
        return arr, t, src.crs


def scene_quality(prefix, bbox):
    """Fractions of the AREA (not the whole 100 km scene) that are clear,
    cloud/shadow and snow, from the scene's own SCL layer."""
    import numpy as np
    scl, _, _ = read_window("%s/%sSCL.tif" % (S2_BUCKET, prefix), bbox)
    s = scl[0]
    tot = float((s > 0).sum()) or 1.0
    return (float(np.isin(s, SCL_VALID).sum()) / tot, float(np.isin(s, SCL_CLOUD).sum()) / tot,
            float(np.isin(s, SCL_SNOW).sum()) / tot, float((s > 0).sum()) / s.size)


def pick_scene(scenes, bbox, want_clear=0.9, max_checks=10, label="fresh"):
    best = None
    for day, prefix in scenes[:max_checks]:
        try:
            clear, cloud, snow, cover = scene_quality(prefix, bbox)
        except Exception as e:
            log("  %s: %s" % (day, e))
            continue
        log("  %s %s: %3.0f%% clear, %3.0f%% cloud/shadow, %3.0f%% snow, covers %3.0f%%"
            % (label, day, 100 * clear, 100 * cloud, 100 * snow, 100 * cover))
        if cover < 0.5:
            continue
        cand = (day, prefix, clear, cloud, snow)
        if clear >= want_clear:
            return cand
        if best is None or clear > best[2]:
            best = cand
    return best


# ------------------------------------------------------------ tile writing
def write_tiles(arr, src_t, src_crs, bbox, zooms, out_dir, ext, nodata=0, rgb=True, encode=None):
    """Reprojects an in-memory raster into XYZ tiles for every zoom in `zooms`.
    Tiles with no data at all are not written: the station draws "no
    imagery" there rather than a black square that looks like ground."""
    import numpy as np
    from PIL import Image
    from rasterio.warp import reproject, Resampling
    from rasterio.transform import from_bounds
    n = 0
    for z in zooms:
        for (x, y) in tiles_covering(bbox, z):
            dst_t = from_bounds(*tile_bounds_3857(x, y, z), 256, 256)
            bands = arr.shape[0]
            dst = np.zeros((bands, 256, 256), dtype=arr.dtype)
            for b in range(bands):
                reproject(arr[b], dst[b], src_transform=src_t, src_crs=src_crs, dst_transform=dst_t,
                          dst_crs="EPSG:3857", src_nodata=nodata, dst_nodata=nodata,
                          resampling=Resampling.bilinear if z < 15 or not rgb else Resampling.cubic)
            if encode is not None:
                img, valid = encode(dst[0])
            else:
                valid = (dst != nodata).any(axis=0)
                if rgb:
                    rgbA = np.dstack([dst[0], dst[1], dst[2], np.where(valid, 255, 0).astype(np.uint8)])
                    img = Image.fromarray(rgbA.astype(np.uint8), "RGBA")
            if not valid.any():
                continue
            p = os.path.join(out_dir, str(z), str(x))
            os.makedirs(p, exist_ok=True)
            img.save(os.path.join(p, "%d.%s" % (y, ext)))
            n += 1
    return n


def terrarium(elev, nodata_mask=None):
    """Elevation in metres -> the terrarium PNG encoding: v + 32768 =
    R*256 + G + B/256. The same encoding as the AWS tiles, so the station
    reads one format for both."""
    import numpy as np
    from PIL import Image
    valid = np.isfinite(elev) if nodata_mask is None else ~nodata_mask
    v = np.clip(np.nan_to_num(elev.astype(np.float64), nan=0.0) + 32768.0, 0, 65535.99)
    r = np.floor(v / 256)
    g = np.floor(v - r * 256)
    b = np.floor((v - np.floor(v)) * 256)
    a = np.where(valid, 255, 0)
    img = Image.fromarray(np.dstack([r, g, b, a]).astype(np.uint8), "RGBA")
    return img, valid


# ------------------------------------------------------------ the layers
def fetch_sentinel(args, bbox, out, manifest, notes):
    import numpy as np
    lat, lon = args.at
    today = dt.date.today()
    tile, scenes = s2_scenes(lat, lon, today - dt.timedelta(days=args.days), today)
    log("Sentinel-2 tile %s: %d scenes in the last %d days" % (tile, len(scenes), args.days))
    if not scenes:
        notes.append("no Sentinel-2 scene of tile %s in the last %d days" % (tile, args.days))
        return None
    pick = pick_scene(scenes, bbox)
    if pick is None:
        notes.append("no usable Sentinel-2 scene in the last %d days (all cloud, or off the area)" % args.days)
        return None
    day, prefix, clear, cloud, snow = pick
    name = prefix.rstrip("/").split("/")[-1]
    tci, t, crs = read_window("%s/%sTCI.tif" % (S2_BUCKET, prefix), bbox)
    zmax = int(math.floor(math.log2(m_per_px(lat, 0) / 10.0))) + 1
    zooms = list(range(max(1, zmax - 6), zmax + 1))
    n = write_tiles(tci, t, crs, bbox, zooms, os.path.join(out, "sentinel2"), "png")
    log("Sentinel-2 %s: %d tiles, zoom %d-%d" % (day, n, zooms[0], zooms[-1]))
    manifest.append(("layer", dict(name="sentinel2", kind="imagery", dir="sentinel2", ext="png",
                                   zmin=zooms[0], zmax=zmax, date=day.isoformat(),
                                   source="Copernicus Sentinel-2 L2A %s, 10 m (contains modified Copernicus "
                                          "Sentinel data)" % name,
                                   quality="%.0f%% clear, %.0f%% cloud, %.0f%% snow" % (100 * clear, 100 * cloud,
                                                                                       100 * snow))))
    if clear < 0.9:
        notes.append("the freshest Sentinel-2 view (%s) is only %.0f%% clear over the area" % (day, 100 * clear))
    scl, _, _ = read_window("%s/%sSCL.tif" % (S2_BUCKET, prefix), bbox, out_res=10.0)
    return dict(day=day, tci=tci, t=t, crs=crs, scl=scl[0][:tci.shape[1], :tci.shape[2]], zmax=zmax, tile=tile,
                scenes=scenes)


def esri_date(lat, lon):
    """Esri's citation for the imagery under a point: a capture date, if its
    metadata service answers. Best effort; '' if not."""
    try:
        d = 0.01
        body = http_get(ESRI_IDENTIFY.format(lon=lon, lat=lat, w=lon - d, s=lat - d, e=lon + d, n=lat + d), tries=1)
        res = json.loads(body or b"{}").get("results", [])
        for r in res:
            for k, v in r.get("attributes", {}).items():
                if "DATE" in k.upper() and v not in (None, "", "Null"):
                    return str(v)
    except Exception:
        pass
    return ""


def download_xyz(tmpl, d, ext, jobs):
    """XYZ tiles into d/z/x/y.ext, four at a time (polite). A tile already on
    disk is kept, so fetching a folder again only adds what is missing.
    Returns (tiles there, the error that stopped it or None)."""
    def one(job):
        z, x, y = job
        p = os.path.join(d, str(z), str(x), "%d.%s" % (y, ext))
        if os.path.exists(p):
            return 1
        body = http_get(tmpl.format(z=z, x=x, y=y))
        if not body:
            return 0
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, "wb") as f:
            f.write(body)
        return 1

    got = 0
    try:
        with concurrent.futures.ThreadPoolExecutor(4) as ex:
            for r in ex.map(one, jobs):
                got += r
    except RuntimeError as e:
        return got, e
    return got, None


def fetch_streets(args, bbox, out, manifest, notes):
    """A STREET MAP of the area -- roads, names, buildings drawn as a map --
    for the station's STREETS view: what the operator reads to say where
    the aircraft is, where a photo only shows roofs. Zoom 10 up to the
    high-res zoom; past that it is enlarged, which a drawn map survives."""
    if args.streets == "none":
        return
    tmpl = ESRI_STREETS_URL if args.streets == "esri" else args.streets
    zooms = list(range(10, args.streets_zoom + 1))
    jobs = [(z, x, y) for z in zooms for (x, y) in tiles_covering(bbox, z)]
    while len(jobs) > args.max_tiles and len(zooms) > 1:
        zooms.pop()
        jobs = [(z, x, y) for z in zooms for (x, y) in tiles_covering(bbox, z)]
    got, err = download_xyz(tmpl, os.path.join(out, "streets"), "jpg", jobs)   # decoded by content
    if err:
        notes.append("street map not fetched: %s" % err)
        log("streets: %s" % err)
        if got == 0:
            return
    src = "Esri World Street Map (Esri, HERE, Garmin, (c) OpenStreetMap contributors, and the GIS User Community)" \
        if args.streets == "esri" else args.streets
    log("streets: %d tiles, zoom %d-%d" % (got, zooms[0], zooms[-1]))
    # A drawn map has no capture date; the day it was fetched is the honest one.
    manifest.append(("layer", dict(name="streets", kind="streets", dir="streets", ext="jpg", zmin=zooms[0],
                                   zmax=zooms[-1], date=dt.date.today().isoformat(), source=src)))


# Carriageway width by highway= (metres): a guess, used only to draw the road
# and to say where its surface is. Footways and paths are kept, thin, and
# never scored as road.
ROAD_WIDTH = {"motorway": 12, "trunk": 10, "primary": 8, "secondary": 7, "tertiary": 6, "unclassified": 5,
              "residential": 5, "living_street": 4.5, "service": 3.5, "track": 3, "road": 5,
              "motorway_link": 6, "trunk_link": 6, "primary_link": 6, "secondary_link": 6, "tertiary_link": 5}
NOT_CARRIAGEWAY = {"footway", "path", "cycleway", "steps", "bridleway", "pedestrian", "corridor", "platform"}
PAVED = {"asphalt", "paved", "concrete", "concrete:plates", "concrete:lanes", "paving_stones", "sett", "chipseal",
         "metal", "wood"}
UNPAVED = {"unpaved", "gravel", "fine_gravel", "compacted", "dirt", "earth", "ground", "grass", "sand", "mud",
           "pebblestone", "rock", "woodchips"}
MAJOR = {"motorway", "trunk", "primary", "secondary", "tertiary", "motorway_link", "trunk_link", "primary_link",
         "secondary_link", "tertiary_link"}


# OSM land use -> the land cover `kestrel sitl --place` builds: what grows or
# lies on the ground between the roads and houses.
AREA_KIND = [
    ("natural", {"water": "water", "wetland": "meadow", "wood": "forest", "scrub": "meadow", "heath": "meadow",
                 "grassland": "meadow", "bare_rock": "bare", "sand": "bare", "beach": "bare", "shingle": "bare"}),
    ("waterway", {"riverbank": "water", "dock": "water"}),
    ("water", None),                                   # any water=*: water
    ("landuse", {"forest": "forest", "farmland": "field", "meadow": "meadow", "grass": "meadow",
                 "orchard": "garden", "residential": "garden", "allotments": "garden", "village_green": "meadow",
                 "recreation_ground": "meadow", "cemetery": "garden", "farmyard": "bare", "industrial": "bare",
                 "commercial": "bare", "retail": "bare", "construction": "bare", "quarry": "bare",
                 "brownfield": "bare", "reservoir": "water", "basin": "water"}),
    ("leisure", {"park": "garden", "garden": "garden", "pitch": "meadow", "golf_course": "meadow",
                 "playground": "bare", "nature_reserve": None}),
]


def area_kind(tags):
    for key, table in AREA_KIND:
        v = tags.get(key)
        if v is None:
            continue
        if table is None:
            return "water"
        if table.get(v):
            return table[v]
    return None


def stitch(ways):
    """Member ways (lists of (lat, lon)) joined end to end into closed rings.
    A chain that cannot be closed is dropped: a land-use area whose outline
    left the query (the relation's FULL geometry is asked for, so this is rare)."""
    rings, open_ = [], [list(w) for w in ways if len(w) >= 2]
    while open_:
        cur = open_.pop()
        grew = True
        while cur[0] != cur[-1] and grew:
            grew = False
            for i, w in enumerate(open_):
                if w[0] == cur[-1]:
                    cur += w[1:]
                elif w[-1] == cur[-1]:
                    cur += w[::-1][1:]
                elif w[-1] == cur[0]:
                    cur = w[:-1] + cur
                elif w[0] == cur[0]:
                    cur = w[::-1][:-1] + cur
                else:
                    continue
                open_.pop(i)
                grew = True
                break
        if cur[0] == cur[-1] and len(cur) >= 4:
            rings.append(cur[:-1])
    return rings


def fetch_areas(bbox):
    w, s_, e, n = bbox
    b = "(%f,%f,%f,%f)" % (s_, w, n, e)
    sel = "".join('way["%s"]%s;relation["%s"]%s;' % (k, b, k, b) for k, _ in AREA_KIND)
    q = "[out:json][timeout:180];(" + sel + ");out geom;"
    body = http_post(OVERPASS_URL, urllib.parse.urlencode({"data": q}).encode(), timeout=240)
    data = json.loads(body.decode("utf-8"))

    def pts(ring):
        return ";".join("%.7f,%.7f" % (a, o) for a, o in ring)

    outers, inners = [], []
    for el in data.get("elements", []):
        kind = area_kind(el.get("tags", {}))
        if not kind:
            continue
        if el.get("type") == "way":
            g = [(p["lat"], p["lon"]) for p in el.get("geometry") or []]
            if len(g) >= 4 and g[0] == g[-1]:
                outers.append((kind, g[:-1]))
        elif el.get("type") == "relation":
            mo, mi = [], []
            for m in el.get("members", []):
                if m.get("type") != "way" or not m.get("geometry"):
                    continue
                g = [(p["lat"], p["lon"]) for p in m["geometry"]]
                (mi if m.get("role") == "inner" else mo).append(g)
            outers += [(kind, r) for r in stitch(mo)]
            inners += [("open", r) for r in stitch(mi)]
    # Big areas first, so a small one inside (a field in a forest) is drawn over it;
    # islands and clearings (inner rings) last.
    def size(r):
        la = [p[0] for p in r]
        lo = [p[1] for p in r]
        return (max(la) - min(la)) * (max(lo) - min(lo))
    outers.sort(key=lambda kr: -size(kr[1]))
    return ["area\tkind=%s\tring=%s" % (k, pts(r)) for k, r in outers + inners]


def fetch_known(args, bbox, out, notes):
    """Every highway and building in the area, from OpenStreetMap, into
    OUT/known/known.txt -- the station's MAPPED layer and the answer key the
    detector is scored and tuned against. A surface the map does not give is
    written as unknown, not guessed (a major road is taken as paved)."""
    if args.no_osm:
        return
    w, s_, e, n = bbox
    q = ('[out:json][timeout:90];(way["highway"](%f,%f,%f,%f);way["building"](%f,%f,%f,%f););out geom;'
         % (s_, w, n, e, s_, w, n, e))
    body = http_post(OVERPASS_URL, urllib.parse.urlencode({"data": q}).encode())
    data = json.loads(body.decode("utf-8"))
    lines, nb, nr, unk = [], 0, 0, 0

    def pts(geom):
        return ";".join("%.7f,%.7f" % (g["lat"], g["lon"]) for g in geom)

    for el in data.get("elements", []):
        if el.get("type") != "way" or not el.get("geometry"):
            continue
        tags = el.get("tags", {})
        geom = el["geometry"]
        if "building" in tags and len(geom) >= 4:
            extra = ""
            # What `kestrel sitl --place` raises it to: storeys, a height, a flat roof.
            lv = tags.get("building:levels", "")
            if lv.replace(".", "", 1).isdigit():
                extra += "\tlevels=%d" % max(1, int(round(float(lv))))
            ht = tags.get("height", "").replace("m", "").strip()
            try:
                if ht:
                    extra += "\theight=%.1f" % float(ht)
            except ValueError:
                pass
            if tags.get("roof:shape", "") == "flat":
                extra += "\troof=flat"
            lines.append("building\tring=" + pts(geom[:-1] if geom[0] == geom[-1] else geom) + extra)
            nb += 1
        elif "highway" in tags and len(geom) >= 2:
            hw = tags["highway"]
            surf = tags.get("surface", "")
            if surf in PAVED or (not surf and hw in MAJOR):
                sv = "paved"
            elif surf in UNPAVED or (not surf and hw == "track"):
                sv = "unpaved"
            else:
                sv = "unknown"
                unk += 1
            cw = 0 if hw in NOT_CARRIAGEWAY else 1
            width = ROAD_WIDTH.get(hw, 1.5 if not cw else 4)
            try:
                width = float(tags.get("width", width))
            except ValueError:
                pass
            lines.append("road\ttype=%s\twidth=%g\tsurface=%s\tcarriageway=%d\tline=%s" % (hw, width, sv, cw, pts(geom)))
            nr += 1
    na = 0
    try:
        al = fetch_areas(bbox)
        lines += al
        na = len(al)
    except Exception as e:
        notes.append("OpenStreetMap land use not fetched: %s" % e)
        log(notes[-1])
    d = os.path.join(out, "known")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "known.txt"), "w", encoding="utf-8") as f:
        f.write("kestrel-known\t1\n")
        f.write("source\ttext=OpenStreetMap (ODbL, (c) OpenStreetMap contributors)\tdate=%s\n" % dt.date.today().isoformat())
        f.write("\n".join(lines) + ("\n" if lines else ""))
    log("mapped (OpenStreetMap): %d buildings, %d roads (%d of unknown surface), %d land-use areas" % (nb, nr, unk, na))
    if not nb and not nr:
        notes.append("OpenStreetMap has nothing mapped here")


def fetch_xyz(args, bbox, out, manifest, notes, s2zmax):
    if args.hires == "none":
        return None
    tmpl = ESRI_URL if args.hires == "esri" else args.hires
    lat, lon = args.at
    zooms = list(range(s2zmax + 1, args.hires_zoom + 1))
    jobs = [(z, x, y) for z in zooms for (x, y) in tiles_covering(bbox, z)]
    if len(jobs) > args.max_tiles:
        notes.append("high-res capped at %d tiles; zoom %d would need %d" % (args.max_tiles, args.hires_zoom, len(jobs)))
        while len(jobs) > args.max_tiles and zooms:
            zooms.pop()
            jobs = [(z, x, y) for z in zooms for (x, y) in tiles_covering(bbox, z)]
    ext = "jpg"
    d = os.path.join(out, "hires")
    got, err = download_xyz(tmpl, d, ext, jobs)
    if err:
        notes.append("high-res imagery not fetched: %s" % err)
        log("high-res: %s" % err)
        if got == 0:
            return None
    date = args.hires_date or (esri_date(lat, lon) if args.hires == "esri" else "")
    src = "Esri World Imagery (Esri, Maxar, Earthstar Geographics, and the GIS User Community)" \
        if args.hires == "esri" else args.hires
    log("high-res: %d tiles, zoom %d-%d, captured %s" % (got, zooms[0], zooms[-1], date or "(date unknown)"))
    manifest.append(("layer", dict(name="hires", kind="imagery", dir="hires", ext=ext, zmin=zooms[0],
                                   zmax=zooms[-1], date=date or "unknown", source=src)))
    return dict(dir=d, ext=ext, zooms=zooms, date=date or "unknown")


def fetch_terrain(args, bbox, out, manifest, notes):
    z = args.terrain_zoom
    d = os.path.join(out, "terrain")
    n = 0
    for (x, y) in tiles_covering(bbox, z):
        p = os.path.join(d, str(z), str(x), "%d.png" % y)
        if not os.path.exists(p):
            body = http_get(TERRAIN_URL.format(z=z, x=x, y=y))
            if not body:
                continue
            os.makedirs(os.path.dirname(p), exist_ok=True)
            with open(p, "wb") as f:
                f.write(body)
        n += 1
    log("terrain: %d tiles at zoom %d (%.0f m/px)" % (n, z, m_per_px(args.at[0], z)))
    manifest.append(("layer", dict(name="terrain", kind="elevation", dir="terrain", ext="png", zmin=z, zmax=z,
                                   encoding="terrarium", date="mixed (SRTM era and later)",
                                   source="AWS Terrain Tiles (Mapzen): SRTM, GMTED, ETOPO1 and national "
                                          "data; BARE EARTH, ~30 m: no trees, no buildings")))


def import_geotiff(args, path, kind, bbox, out, manifest):
    import numpy as np
    import rasterio
    from rasterio.warp import transform_bounds
    with rasterio.open(path) as src:
        b = transform_bounds(src.crs, "EPSG:4326", *src.bounds)
        res = abs(src.res[0]) if src.crs and src.crs.is_projected else abs(src.res[0]) * 111320.0
        arr = src.read()
        t, crs = src.transform, src.crs
        nod = src.nodata
        when = (src.tags().get("TIFFTAG_DATETIME") or
                dt.datetime.fromtimestamp(os.path.getmtime(path)).strftime("%Y-%m-%d"))
    lat = (b[1] + b[3]) / 2
    zmax = max(10, min(22, int(math.floor(math.log2(m_per_px(lat, 0) / max(res, 0.01))))))
    zooms = list(range(max(1, zmax - 5), zmax + 1))
    name = "ortho" if kind == "imagery" else "dsm"
    if kind == "imagery":
        rgb = arr[:3].astype(np.uint8) if arr.dtype == np.uint8 else np.clip(arr[:3], 0, 255).astype(np.uint8)
        if arr.shape[0] >= 4:          # ODM orthophotos carry alpha: zero where nothing was flown
            rgb = np.where(arr[3:4] == 0, 0, rgb)
        n = write_tiles(rgb, t, crs, b, zooms, os.path.join(out, name), "png")
        ext = "png"
    else:
        e = arr[0].astype(np.float32)
        if nod is not None:
            e[e == nod] = np.nan
        fill = -32768.0
        e2 = np.where(np.isfinite(e), e, fill)
        n = write_tiles(e2[None], t, crs, b, zooms, os.path.join(out, name), "png", nodata=fill, rgb=False,
                        encode=lambda a: terrarium(np.where(a == fill, np.nan, a)))
        ext = "png"
    log("%s: %s -> %d tiles, zoom %d-%d" % (name, path, n, zooms[0], zooms[-1]))
    layer = dict(name=name, kind=kind, dir=name, ext=ext, zmin=zooms[0], zmax=zmax, date=when,
                 source="your survey: %s (%.2f m)" % (os.path.basename(path), res))
    if kind == "elevation":
        layer["encoding"] = "terrarium"
        layer["source"] += "; SURFACE model: trees and buildings included"
    manifest.append(("layer", layer))


# ------------------------------------------------------------ change detection
def detect_changes(args, s2, base, base_label, base_date, bbox, manifest, notes):
    """Outlines where the fresh Sentinel-2 view and the baseline differ, at
    10 m. Both images are standardised per channel over the pixels clear in
    both -- which takes out an overall shift of season, sun or sensor -- and
    what still differs, in connected patches of 600 m^2 and up, is a POSSIBLE
    change. It is not identified: a felled stand and a harvested field look
    alike from here."""
    import numpy as np
    from rasterio import features
    from rasterio.warp import transform_geom
    new = s2["tci"].astype(np.float32)
    old = base["rgb"].astype(np.float32)
    # One common shape: the 20 m SCL resampled to 10 m can come out a pixel
    # short of the 10 m image it masks.
    shapes = [new.shape[1:], old.shape[1:], s2["scl"].shape]
    if base.get("scl") is not None:
        shapes.append(base["scl"].shape)
    h, w = min(sh[0] for sh in shapes), min(sh[1] for sh in shapes)
    new, old = new[:, :h, :w], old[:, :h, :w]
    scl = s2["scl"][:h, :w]
    valid = np.isin(scl, SCL_VALID) & (old.sum(axis=0) > 0) & (new.sum(axis=0) > 0)
    if base.get("scl") is not None:
        valid &= np.isin(base["scl"][:h, :w], SCL_VALID)
    frac = valid.mean()
    if frac < 0.4:
        snow = np.isin(scl, SCL_SNOW).mean()
        cloud = np.isin(scl, SCL_CLOUD).mean()
        notes.append("no change outlines: only %.0f%% of the area is clear in both views (%.0f%% snow, %.0f%% "
                     "cloud/shadow in the fresh one)" % (100 * frac, 100 * snow, 100 * cloud))
        log(notes[-1])
        return

    def standardise(a):
        z = np.zeros_like(a)
        for c in range(3):
            v = a[c][valid]
            med = np.median(v)
            iqr = np.subtract(*np.percentile(v, [75, 25])) or 1.0
            z[c] = (a[c] - med) / iqr
        return z

    d = np.sqrt(((standardise(new) - standardise(old)) ** 2).sum(axis=0))
    # 3x3 mean: a single noisy pixel is not a change.
    p = np.pad(d, 1, mode="edge")
    d = sum(p[i:i + h, j:j + w] for i in range(3) for j in range(3)) / 9.0
    dv = d[valid]
    med = np.median(dv)
    mad = np.median(np.abs(dv - med)) or 1e-6
    thr = max(med + 6.0 * 1.4826 * mad, 1.5)
    mask = ((d > thr) & valid).astype(np.uint8)
    mask = features.sieve(mask, size=6, connectivity=8)
    polys = []
    for geom, val in features.shapes(mask, mask=mask.astype(bool), transform=s2["t"]):
        g = transform_geom(s2["crs"], "EPSG:4326", geom)
        ring = g["coordinates"][0]
        area = float(abs(sum(geom["coordinates"][0][i][0] * geom["coordinates"][0][i + 1][1] -
                             geom["coordinates"][0][i + 1][0] * geom["coordinates"][0][i][1]
                             for i in range(len(geom["coordinates"][0]) - 1))) / 2.0)
        polys.append((area, ring))
    polys.sort(key=lambda a: -a[0])
    for area, ring in polys[:args.max_changes]:
        manifest.append(("change", dict(area_m2="%.0f" % area,
                                        label="possible change since %s" % base_date,
                                        ring=";".join("%.7f,%.7f" % (la, lo) for lo, la in ring))))
    notes.append("change outlines: %s (%s) vs Sentinel-2 %s, at 10 m, over the %.0f%% of the area clear in both; "
                 "%d patches, %d shown" % (base_label, base_date, s2["day"], 100 * frac, len(polys),
                                         min(len(polys), args.max_changes)))
    log(notes[-1])


def baseline_from_hires(hi, s2):
    """The sharp layer resampled onto Sentinel-2's own 10 m grid, by area
    average: the two are then compared pixel for pixel."""
    import numpy as np
    from PIL import Image
    from rasterio.warp import reproject, Resampling
    from rasterio.transform import from_bounds
    z = min(hi["zooms"][-1], s2["zmax"] + 3)
    h, w = s2["tci"].shape[1], s2["tci"].shape[2]
    dst = np.zeros((3, h, w), dtype=np.uint8)
    tdir = os.path.join(hi["dir"], str(z))
    if not os.path.isdir(tdir):
        return None
    for xs in os.listdir(tdir):
        for yf in os.listdir(os.path.join(tdir, xs)):
            x, y = int(xs), int(yf.split(".")[0])
            img = np.asarray(Image.open(os.path.join(tdir, xs, yf)).convert("RGB")).transpose(2, 0, 1)
            src_t = from_bounds(*tile_bounds_3857(x, y, z), img.shape[2], img.shape[1])
            tmp = np.zeros_like(dst)
            for b in range(3):
                reproject(img[b], tmp[b], src_transform=src_t, src_crs="EPSG:3857", dst_transform=s2["t"],
                          dst_crs=s2["crs"], src_nodata=None, dst_nodata=0, resampling=Resampling.average)
            dst = np.where(tmp > 0, tmp, dst)
    return dict(rgb=dst, scl=None)


def baseline_from_sentinel(s2, bbox, days_back):
    """An EARLIER Sentinel-2 view as the baseline: what changed since then.
    The scene nearest `days_back` days ago that is clear over the area."""
    target = s2["day"] - dt.timedelta(days=days_back)
    lat = (bbox[1] + bbox[3]) / 2
    lon = (bbox[0] + bbox[2]) / 2
    _, scenes = s2_scenes(lat, lon, target - dt.timedelta(days=45), target + dt.timedelta(days=45))
    scenes.sort(key=lambda s: abs((s[0] - target).days))
    pick = pick_scene(scenes, bbox, label="baseline")
    if pick is None:
        return None, None
    day, prefix = pick[0], pick[1]
    tci, _, _ = read_window("%s/%sTCI.tif" % (S2_BUCKET, prefix), bbox)
    scl, _, _ = read_window("%s/%sSCL.tif" % (S2_BUCKET, prefix), bbox, out_res=10.0)
    return dict(rgb=tci, scl=scl[0]), day


# ------------------------------------------------------------ manifest
def write_manifest(out, args, manifest, notes):
    lines = ["kestrel-map\t1",
             "area\tlat=%.7f\tlon=%.7f\tradius_km=%.3f\tfetched=%s" % (
                 args.at[0], args.at[1], args.radius_km, dt.datetime.utcnow().strftime("%Y-%m-%dT%H:%MZ"))]
    for kind, kv in manifest:
        lines.append(kind + "\t" + "\t".join("%s=%s" % (k, str(v).replace("\t", " ").replace("\n", " "))
                                             for k, v in kv.items()))
    for n in notes:
        lines.append("note\ttext=" + n.replace("\t", " "))
    with open(os.path.join(out, "map.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def selftest():
    """The parts with no network: the tile id, the tile maths and the
    elevation encoding. `fetch_map.py --selftest`."""
    import numpy as np
    from PIL import Image
    fails = 0

    def check(ok, what):
        nonlocal fails
        print("  %-60s %s" % (what, "ok" if ok else "FAIL"))
        fails += 0 if ok else 1

    # Known Sentinel-2 tiles (they are on the bucket under these names).
    check(mgrs_tile(60.1699, 24.9384) == (35, "V", "LG"), "Helsinki is tile 35VLG")
    check(mgrs_tile(-35.3632621, 149.1652374) == (55, "H", "FA"), "SITL's CMAC is tile 55HFA")
    # A borderline one: central London is at easting 699,316 m, 684 m short
    # of the 700 km line, so its square is XC. YC, the next one east, also
    # covers it through Sentinel-2's 10 km tile overlap, which is how the
    # wrong answer gets remembered.
    check(mgrs_tile(51.5074, -0.1278) == (30, "U", "XC"), "London (easting 699.3 km) is tile 30UXC")
    # Tile maths: a point lies inside its own tile's bounds.
    for (lat, lon, z) in ((60.17, 24.94, 14), (-35.36, 149.17, 17), (0.0, 0.0, 3)):
        x, y = lonlat_to_tilef(lon, lat, z)
        b = tile_bounds_3857(int(x), int(y), z)
        mx = math.radians(lon) * R_EARTH
        my = math.log(math.tan(math.pi / 4 + math.radians(lat) / 2)) * R_EARTH
        check(b[0] <= mx <= b[2] and b[1] <= my <= b[3], "(%.2f, %.2f) inside its zoom-%d tile" % (lat, lon, z))
    n = len(tiles_covering(area_bbox(60.17, 24.94, 2.0), 15))
    check(30 <= n <= 80, "a 2 km radius at 60N is %d zoom-15 tiles (30-80 expected)" % n)
    # Elevation round trip through the PNG encoding, to the centimetre.
    e = np.array([[-12.37, 0.0, 584.09], [1234.5, 8848.86, -400.0]], dtype=np.float64)
    img, valid = terrarium(e)
    a = np.asarray(img).astype(np.float64)
    back = a[..., 0] * 256 + a[..., 1] + a[..., 2] / 256 - 32768
    check(valid.all() and np.abs(back - e).max() < 0.01, "terrarium round trip within 1 cm")
    _, v2 = terrarium(np.array([[np.nan, 5.0]]))
    check((not v2[0, 0]) and v2[0, 1], "no-data stays no-data (alpha 0)")
    print("fetch_map selftest: %s" % ("all passed" if not fails else "%d FAILURE(S)" % fails))
    return 1 if fails else 0


def main():
    if "--selftest" in sys.argv:
        need_modules()
        return selftest()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--at", nargs=2, type=float, required=True, metavar=("LAT", "LON"))
    ap.add_argument("--radius-km", type=float, default=2.0)
    ap.add_argument("--days", type=int, default=45, help="how far back to look for a clear Sentinel-2 pass")
    ap.add_argument("--hires", default="esri", help="esri, none, or an XYZ URL template with {z} {x} {y}")
    ap.add_argument("--hires-zoom", type=int, default=17)
    ap.add_argument("--hires-date", default="", help="capture date of a custom --hires source")
    ap.add_argument("--streets", default="esri", help="esri, none, or an XYZ URL template: the street map")
    ap.add_argument("--streets-zoom", type=int, default=17)
    ap.add_argument("--no-osm", action="store_true", help="skip OpenStreetMap's roads and buildings")
    ap.add_argument("--osm-only", action="store_true",
                    help="fetch ONLY OpenStreetMap (roads, buildings, land use) into an existing folder")
    ap.add_argument("--max-tiles", type=int, default=3000)
    ap.add_argument("--changes", default="auto",
                    help="auto (vs the high-res layer, else Sentinel-2 180 days back), "
                         "hires, sentinel:DAYS, or off")
    ap.add_argument("--max-changes", type=int, default=60)
    ap.add_argument("--terrain-zoom", type=int, default=13)
    ap.add_argument("--no-terrain", action="store_true")
    ap.add_argument("--ortho", default="", help="an OpenDroneMap orthophoto GeoTIFF to add as a layer")
    ap.add_argument("--dsm", default="", help="an OpenDroneMap DSM GeoTIFF: the 3D view's surface")
    args = ap.parse_args()
    need_modules()
    os.environ.setdefault("GDAL_DISABLE_READDIR_ON_OPEN", "EMPTY_DIR")
    os.environ.setdefault("GDAL_HTTP_MAX_RETRY", "3")
    os.makedirs(args.out, exist_ok=True)
    lat, lon = args.at
    bbox = area_bbox(lat, lon, args.radius_km)
    log("area: %.6f %.6f, radius %.1f km -> %s" % (lat, lon, args.radius_km, args.out))
    manifest, notes = [], []
    if args.osm_only:
        fetch_known(args, bbox, args.out, notes)
        for t in notes:
            log(t)
        return 0

    s2 = None
    try:
        s2 = fetch_sentinel(args, bbox, args.out, manifest, notes)
    except Exception as e:
        notes.append("Sentinel-2 not fetched: %s" % e)
        log(notes[-1])
    s2zmax = s2["zmax"] if s2 else int(math.floor(math.log2(m_per_px(lat, 0) / 10.0))) + 1
    hi = None
    try:
        hi = fetch_xyz(args, bbox, args.out, manifest, notes, s2zmax)
    except Exception as e:
        notes.append("high-res not fetched: %s" % e)
        log(notes[-1])
    try:
        fetch_streets(args, bbox, args.out, manifest, notes)
    except Exception as e:
        notes.append("street map not fetched: %s" % e)
        log(notes[-1])
    try:
        fetch_known(args, bbox, args.out, notes)
    except Exception as e:
        notes.append("OpenStreetMap roads and buildings not fetched: %s" % e)
        log(notes[-1])
    if not args.no_terrain:
        try:
            fetch_terrain(args, bbox, args.out, manifest, notes)
        except Exception as e:
            notes.append("terrain not fetched: %s" % e)
            log(notes[-1])
    if args.ortho:
        import_geotiff(args, args.ortho, "imagery", bbox, args.out, manifest)
    if args.dsm:
        import_geotiff(args, args.dsm, "elevation", bbox, args.out, manifest)

    if s2 and args.changes != "off":
        try:
            if args.changes in ("auto", "hires") and hi:
                base = baseline_from_hires(hi, s2)
                if base is not None:
                    detect_changes(args, s2, base, "high-res imagery", hi["date"], bbox, manifest, notes)
            elif args.changes == "auto" or args.changes.startswith("sentinel"):
                days = int(args.changes.split(":")[1]) if ":" in args.changes else 180
                base, day = baseline_from_sentinel(s2, bbox, days)
                if base is None:
                    notes.append("no change outlines: no clear Sentinel-2 view ~%d days earlier" % days)
                else:
                    detect_changes(args, s2, base, "Sentinel-2", day.isoformat(), bbox, manifest, notes)
            else:
                notes.append("no change outlines: no high-res layer to compare against")
        except Exception as e:
            notes.append("change detection failed: %s" % e)
            log(notes[-1])

    write_manifest(args.out, args, manifest, notes)
    layers = [kv["name"] for k, kv in manifest if k == "layer"]
    log("wrote %s: layers %s, %d change outlines" % (os.path.join(args.out, "map.txt"), ", ".join(layers) or "none",
                                                      sum(1 for k, _ in manifest if k == "change")))
    return 0 if layers else 1


if __name__ == "__main__":
    sys.exit(main())
