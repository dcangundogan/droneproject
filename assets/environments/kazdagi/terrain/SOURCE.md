# `heightmap.png` — provenance and terrain numbers

Produced by task **B1-T0**, which took over Steps 1–3 of Task 3 in
`docs/superpowers/plans/2026-09-05-plan-b1-terrain-and-scenario-foundations.md`.
Task 3 writes `pack.json` from the numbers below without re-running anything.

## Numbers for `pack.json` and `scenario.json`

| Field | Value | Meaning |
|---|---:|---|
| `worldSize` | `30000` | box edge in metres, the `--size` argument |
| `maxHeight` | `1765.99` | relief, `maximum - minimum`, in metres |
| `groundAltitude` | `0.00` | `minimum`, in metres; the elevation that texel value 0 means |

The absolute elevation range sampled is **0.00 m to 1765.99 m** above the
EGM2008 geoid. Texel value `v` means `groundAltitude + v / 65535 * maxHeight`
metres orthometric.

**Quantisation:** 1765.99 m over 65536 levels is **2.69 cm per level**, against
**6.93 m per level** at 8 bits. 63 121 of the 65 536 available levels are
occupied; an 8-bit file could hold 256. This is the reason Task 2 widens
`Heightmap` — the fire model in B2 differentiates this surface, and 6.93 m
terraces on a 29.33 m grid are a 13° slope artefact on ground that is flat.

`groundAltitude` is `0.00` because the box reaches the sea: its southern edge
crosses the coast of the Gulf of Edremit, and 0.84 % of the grid (8 764 of
1 048 576 samples) is at or below 0.5 m. This is real coastline, not a nodata
fill — these tiles declare no nodata value and the window contains no missing
samples. So the relief figure is summit-to-sea, not summit-to-valley-floor,
which is why it sits at the top of the plausible band rather than in the middle
of it.

**Elevation at the anchor itself is 1400.35 m.** Task 1's test fixture and any
scenario that anchors here uses `GeodeticAnchor{39.7061, 26.8925, ...}` with a
`ground_altitude_m` of `480.0`; that value is not the terrain height at that
point. Whoever writes the scenario should decide deliberately between 1400.35
(anchor sits on the ground) and 0.00 (anchor altitude agrees with this pack's
`groundAltitude`, so heightmap zero is local z zero). B1-T0 does not make that
choice.

## Source data

| | |
|---|---|
| Product | Copernicus DEM GLO-30 (COP-DEM_GLO-30), the free global 30 m instance |
| Model | DSM (surface, not terrain), EGM2008 vertical datum, EPSG:4326 |
| Tiles | `Copernicus_DSM_COG_10_N39_00_E026_00_DEM.tif`, `Copernicus_DSM_COG_10_N39_00_E027_00_DEM.tif` |
| Distribution | AWS Open Data registry, bucket `copernicus-dem-30m` (no account or key needed) |
| Retrieved | 2026-09-06 |
| Grid | 3600 × 3600 float32 per tile, 1.000 × 1.000 arcsec, `AREA_OR_POINT=Point`, no nodata value declared |

```bash
curl -O https://copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_N39_00_E026_00_DEM/Copernicus_DSM_COG_10_N39_00_E026_00_DEM.tif
curl -O https://copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_N39_00_E027_00_DEM/Copernicus_DSM_COG_10_N39_00_E027_00_DEM.tif
```

SHA-256 of the tiles as retrieved:

```
eecdbb4bd8ebe400e41ef5f9aa80a80f81ea48a4ee81c85f39e48af90284ba6d  Copernicus_DSM_COG_10_N39_00_E026_00_DEM.tif  (32,257,749 bytes)
43d2d0264d028d833ec43afe4ebbc900a17a70db03428da07286016127a182d8  Copernicus_DSM_COG_10_N39_00_E027_00_DEM.tif  (45,414,878 bytes)
```

Two tiles are needed because the box straddles 27° E. The tiles are inputs,
not assets: they are not committed, and nothing in the build reads them.

### Licence and required attribution

Free licence for the general public, per the Copernicus Contributing Missions
COP-DEM collection description
(<https://dataspace.copernicus.eu/explore-data/data-collections/copernicus-contributing-missions/collections-description/COP-DEM>),
governed by the ESA-User licence for the use of CCM data.

`heightmap.png` is a **derived** product — resampled, cropped and requantised —
so the attribution that must accompany it is the derived-product form:

> produced using Copernicus WorldDEM-30 © DLR e.V. 2010-2014 and © Airbus
> Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European
> Union and ESA; all rights reserved

Also recorded in `docs/asset-licenses.md`. Any manuscript figure or release
archive carrying this terrain must reproduce that line.

## The conversion

```bash
python scripts/dem_to_heightmap.py \
    --dem Copernicus_DSM_COG_10_N39_00_E026_00_DEM.tif \
          Copernicus_DSM_COG_10_N39_00_E027_00_DEM.tif \
    --lat 39.7061 --lon 26.8925 --size 30000 --samples 1024 \
    --out assets/environments/kazdagi
```

Converter output, verbatim:

```
Anchor           39.7061 N, 26.8925 E
Metres/degree    north 111028.9901, east 85758.8298  (scale_at, src/core/geo.cpp)
Bounding box     south 39.571000, north 39.841200, west 26.717591, east 27.067409
Grid             1024 x 1024 samples, 29.33 m spacing, row 0 = south edge
DEM mosaic       1269 x 983 nodes at 1.000 x 1.000 arcsec from 2 tile(s)

Elevation range  0.00 m .. 1765.99 m (EGM2008 orthometric)
Heightmap        assets/environments/kazdagi/terrain/heightmap.png (1496391 bytes, 16-bit greyscale, written by Pillow 11.1.0)
Quantisation     2.69 cm per level at 16 bits, against 6.93 m at 8 bits

Pack numbers (paste into pack.json and scenario.json):
  worldSize       30000
  maxHeight       1765.99
  groundAltitude  0.00
```

Environment: Python 3.13.2, rasterio 1.5.1 (GDAL 3.12.4), numpy 2.2.4,
Pillow 11.1.0.

Output: `heightmap.png`, 1024 × 1024, PNG bit depth 16, colour type 0
(greyscale), 1 496 391 bytes, SHA-256
`d7607b52b6d30a445c71b7c514426a52c3b1ce659bf268eb5cfff3363a719da7`. Stored
through Git LFS by the `*.png` rule in `.gitattributes`.

### Bounding box

The box is **not** an independently chosen lat/lon rectangle. It is 30 000 m
square in the local ENU frame `src/core/geo.cpp` defines, projected out through
the same `scale_at` the runtime uses — one metres-per-degree scale taken at the
anchor and applied to every offset, exactly as `geodetic_from_local` does:

| | metres per degree at 39.7061 N |
|---|---:|
| north (meridian radius of curvature) | 111028.9901 |
| east (prime-vertical radius × cos φ) | 85758.8298 |

giving the sampled extent

| | |
|---|---|
| south | 39.571000 |
| north | 39.841200 |
| west | 26.717591 |
| east | 27.067409 |

Sample spacing is 29.33 m, against the source's ~23.7 m east / ~30.9 m north at
this latitude, so the grid is a mild resample rather than an upsample.

If a bounding box computed with the flat `111320 · cos φ` approximation is used
instead, the east and west edges move by about 25 m (to 26.7173 / 27.0677).
That is the discrepancy the "must match `src/core/geo.cpp`" requirement exists
to prevent; the numbers above are the ones the runtime will agree with.

### Two conventions a reader will otherwise get wrong

**Row 0 is the south edge.** `src/render/terrain.cpp` samples with
`v = y / worldSize + 0.5` and reads texel row `v * (height - 1)`, so `v = 0` —
the first row in the file — is `y = -worldSize/2`. Viewed as an ordinary
image the terrain therefore appears upside down; that is correct. Writing a
conventional north-up image would mirror the terrain about the east-west axis
and put the Gulf of Edremit inland.

**The tiles are `AREA_OR_POINT=Point`.** Sample nodes sit on whole arcseconds
and the affine describes the pixel *area* around each node, so the affine
origin is offset by half a pixel (25.999861111°, not 26.0°). Sampling in raw
affine coordinates rather than node coordinates shifts the terrain by about
15 m. `scripts/dem_to_heightmap.py` checks the convention against the file
instead of assuming it.

## What was verified, not assumed

- **PNG really is 16-bit.** The IHDR is parsed back off disk — width 1024,
  height 1024, bit depth 16, colour type 0 — and the decoded samples compared
  element-wise against the array that was written. They are identical. Pillow
  11.1.0 preserved the depth; the converter falls back to a self-contained
  16-bit writer if a future version does not.
- **The georeferencing is right.** The highest sample in the grid is 1765.99 m
  at 39.69963 N, 26.85711 E — the summit of Babadağ (Karataş Tepe), whose
  published height is about 1774 m. The 8 m shortfall is bilinear resampling of
  a 1-arcsec grid onto a 29.33 m grid that does not land on the summit node.
  A mirrored, shifted, or mis-projected box would not put the peak within
  ~50 m of the real summit.
- **The relief is real, north and south are not swapped.** Row 0 (south) has a
  mean of 10.8 m and a maximum of 78.8 m — the Gulf of Edremit and its coastal
  plain. Row 1023 (north) has a mean of 479.9 m and a minimum of 286.1 m — the
  inland highlands. Sea occurs only in rows 0–55.
- **No holes.** The mosaic window contains zero non-finite samples, so no
  interpolated cliff was quantised into the asset.

## Reproducing this asset

Fetch the two tiles with the `curl` commands above, check the SHA-256s, then
run the converter command above. `pip install rasterio numpy pillow`. The
output is deterministic; the SHA-256 of `heightmap.png` should match.
