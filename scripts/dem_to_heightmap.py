"""Convert a DEM tile to a 16-bit heightmap and the pack's terrain numbers.

Usage:
  python scripts/dem_to_heightmap.py --dem <tile.tif> [<tile.tif> ...] \
      --lat 39.7061 --lon 26.8925 --size 30000 --samples 1024 \
      --out assets/environments/kazdagi

Prints the worldSize, maxHeight and groundAltitude to paste into pack.json and
scenario.json, so the two files cannot disagree about the same terrain.

Requires: pip install rasterio numpy pillow

Three things here are easy to get wrong and are therefore checked, not assumed:

1. The metres-per-degree scaling is a behavioural copy of `scale_at` in
   `src/core/geo.cpp`. If the two disagree, the pack and the runtime disagree
   about where a metre is and every fire perimeter is misplaced. Do not
   "improve" one without the other.
2. The Copernicus GeoTIFFs carry AREA_OR_POINT=Point: the sample nodes sit at
   whole arcseconds, and the affine describes the pixel *area* around each
   node, so its origin is offset by half a pixel. Sampling in raw affine
   coordinates instead of node coordinates shifts the whole terrain by ~15 m.
   The affine convention is verified against the file rather than assumed.
3. Pillow can silently degrade an I;16 image to 8 bits depending on version.
   The PNG's IHDR is parsed back off disk and the samples are compared to the
   array that was written; on any mismatch the script falls back to a
   self-contained 16-bit writer rather than shipping an 8-bit file.
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
import zlib
from pathlib import Path

import numpy as np
import rasterio
from rasterio.windows import Window

# WGS-84 semi-major axis and first-eccentricity squared, as in src/core/geo.cpp.
EARTH_RADIUS_M = 6378137.0
ECCENTRICITY_SQUARED = 0.00669437999014


class MetresPerDegree:
    """Mirror of the struct of the same role in src/core/geo.cpp."""

    def __init__(self, north: float, east: float) -> None:
        self.north = north
        self.east = east


def scale_at(latitude_deg: float) -> MetresPerDegree:
    """Metres per degree at this latitude, from the meridian and prime-vertical
    radii of curvature rather than a spherical earth.

    Behavioural copy of `scale_at` in src/core/geo.cpp. A sphere is roughly
    0.5% wrong in latitude at these values, which is 550 m over one degree.
    """
    lat = math.radians(latitude_deg)
    sin_lat = math.sin(lat)
    denominator = 1.0 - ECCENTRICITY_SQUARED * sin_lat * sin_lat
    meridian = (
        EARTH_RADIUS_M * (1.0 - ECCENTRICITY_SQUARED) / math.pow(denominator, 1.5)
    )
    prime_vertical = EARTH_RADIUS_M / math.sqrt(denominator)
    return MetresPerDegree(
        meridian * math.pi / 180.0,
        prime_vertical * math.cos(lat) * math.pi / 180.0,
    )


class DemMosaic:
    """A regular lat/lon grid of DEM sample nodes assembled from one or more
    tiles, together with the node coordinates of its top-left sample."""

    def __init__(self, values: np.ndarray, lon0: float, lat0: float,
                 lon_step: float, lat_step: float) -> None:
        self.values = values          # float64, row 0 is the northernmost
        self.lon0 = lon0              # longitude of node column 0
        self.lat0 = lat0              # latitude of node row 0
        self.lon_step = lon_step      # degrees per column, positive eastward
        self.lat_step = lat_step      # degrees per row, negative southward


def node_origin(dataset: rasterio.DatasetReader) -> tuple[float, float]:
    """Return the (lon, lat) of the dataset's first sample node.

    GDAL writes the affine in corner convention regardless of AREA_OR_POINT, so
    the node for pixel (row, col) is at transform * (col + 0.5, row + 0.5) --
    which is exactly what rasterio's `xy` returns. Verified here rather than
    trusted: a file that placed nodes on the affine origin instead would shift
    the terrain half a pixel, about 15 m at 1 arcsecond.
    """
    lon, lat = dataset.xy(0, 0)
    expected_lon = dataset.transform.c + dataset.transform.a * 0.5
    expected_lat = dataset.transform.f + dataset.transform.e * 0.5
    if abs(lon - expected_lon) > 1e-12 or abs(lat - expected_lat) > 1e-12:
        raise SystemExit(
            f"{dataset.name}: unexpected affine convention; rasterio.xy(0,0) "
            f"= ({lon}, {lat}) but the pixel-centre affine gives "
            f"({expected_lon}, {expected_lat})"
        )
    return lon, lat


def build_mosaic(paths: list[Path], west: float, south: float,
                 east: float, north: float, pad_pixels: int = 4) -> DemMosaic:
    """Read the window covering the bounding box out of every tile and paste
    them onto one aligned node grid.

    Done by hand rather than with rasterio.merge because merge snaps its output
    grid to the bounds it is given, which can offset the result from the source
    nodes by a fraction of a pixel and then resolve that offset by nearest
    neighbour -- a silent shift of up to half a pixel.
    """
    datasets = [rasterio.open(path) for path in paths]
    try:
        first = datasets[0]
        lon_step = first.transform.a
        lat_step = first.transform.e
        for dataset in datasets:
            if dataset.crs is None or dataset.crs.to_epsg() != 4326:
                raise SystemExit(
                    f"{dataset.name}: expected EPSG:4326, got {dataset.crs}"
                )
            if (abs(dataset.transform.a - lon_step) > 1e-15
                    or abs(dataset.transform.e - lat_step) > 1e-15):
                raise SystemExit(
                    f"{dataset.name}: resolution {dataset.res} differs from "
                    f"{first.name} ({first.res}); cannot mosaic"
                )
            if dataset.transform.b != 0.0 or dataset.transform.d != 0.0:
                raise SystemExit(f"{dataset.name}: rotated affine unsupported")

        # Node grid origin: the northwest-most node across all tiles.
        origins = [node_origin(dataset) for dataset in datasets]
        grid_lon0 = min(lon for lon, _ in origins)
        grid_lat0 = max(lat for _, lat in origins)

        # Every tile must land on that shared grid at whole-pixel offsets.
        offsets = []
        for dataset, (lon, lat) in zip(datasets, origins):
            col = (lon - grid_lon0) / lon_step
            row = (lat - grid_lat0) / lat_step
            if abs(col - round(col)) > 1e-6 or abs(row - round(row)) > 1e-6:
                raise SystemExit(
                    f"{dataset.name}: node grid is offset from {first.name} by "
                    f"a fractional pixel ({col}, {row}); cannot mosaic"
                )
            offsets.append((int(round(row)), int(round(col))))

        # The node index range the bounding box needs, padded so that bilinear
        # interpolation at the very edge still has its four neighbours.
        col_lo = math.floor((west - grid_lon0) / lon_step) - pad_pixels
        col_hi = math.ceil((east - grid_lon0) / lon_step) + pad_pixels
        row_lo = math.floor((north - grid_lat0) / lat_step) - pad_pixels
        row_hi = math.ceil((south - grid_lat0) / lat_step) + pad_pixels

        width = col_hi - col_lo + 1
        height = row_hi - row_lo + 1
        mosaic = np.full((height, width), np.nan, dtype=np.float64)

        for dataset, (row_off, col_off) in zip(datasets, offsets):
            # Intersect the requested node range with this tile's node range.
            src_col_lo = max(col_lo - col_off, 0)
            src_col_hi = min(col_hi - col_off, dataset.width - 1)
            src_row_lo = max(row_lo - row_off, 0)
            src_row_hi = min(row_hi - row_off, dataset.height - 1)
            if src_col_lo > src_col_hi or src_row_lo > src_row_hi:
                continue
            window = Window.from_slices(
                (src_row_lo, src_row_hi + 1), (src_col_lo, src_col_hi + 1))
            block = dataset.read(1, window=window, masked=True)
            block = np.ma.filled(block.astype(np.float64), np.nan)
            dst_row = src_row_lo + row_off - row_lo
            dst_col = src_col_lo + col_off - col_lo
            target = mosaic[dst_row:dst_row + block.shape[0],
                            dst_col:dst_col + block.shape[1]]
            np.copyto(target, block, where=np.isnan(target))

        return DemMosaic(
            mosaic,
            grid_lon0 + col_lo * lon_step,
            grid_lat0 + row_lo * lat_step,
            lon_step,
            lat_step,
        )
    finally:
        for dataset in datasets:
            dataset.close()


def sample_bilinear(mosaic: DemMosaic, lon: np.ndarray,
                    lat: np.ndarray) -> np.ndarray:
    """Bilinearly interpolate the mosaic at the given node coordinates.

    Nearest neighbour would terrace a 30 m grid resampled to 29 m, and the fire
    model in B2 differentiates this surface.
    """
    col = (lon - mosaic.lon0) / mosaic.lon_step
    row = (lat - mosaic.lat0) / mosaic.lat_step
    height, width = mosaic.values.shape
    if (col.min() < 0.0 or col.max() > width - 1
            or row.min() < 0.0 or row.max() > height - 1):
        raise SystemExit(
            "the requested box falls outside the DEM tiles supplied; "
            f"needed columns {col.min():.2f}..{col.max():.2f} of {width - 1} "
            f"and rows {row.min():.2f}..{row.max():.2f} of {height - 1}"
        )

    col0 = np.clip(np.floor(col).astype(np.int64), 0, width - 2)
    row0 = np.clip(np.floor(row).astype(np.int64), 0, height - 2)
    tx = col - col0
    ty = row - row0

    v00 = mosaic.values[row0, col0]
    v10 = mosaic.values[row0, col0 + 1]
    v01 = mosaic.values[row0 + 1, col0]
    v11 = mosaic.values[row0 + 1, col0 + 1]
    top = v00 + (v10 - v00) * tx
    bottom = v01 + (v11 - v01) * tx
    return top + (bottom - top) * ty


def write_png_16(path: Path, samples: np.ndarray) -> None:
    """Write a 16-bit greyscale PNG without going through an image library."""
    height, width = samples.shape
    payload = samples.astype(">u2").tobytes()
    stride = width * 2
    raw = bytearray()
    for row in range(height):
        raw.append(0)  # filter type 0 (None)
        raw += payload[row * stride:(row + 1) * stride]

    def chunk(kind: bytes, data: bytes) -> bytes:
        return (struct.pack(">I", len(data)) + kind + data
                + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF))

    header = struct.pack(">IIBBBBB", width, height, 16, 0, 0, 0, 0)
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(bytes(raw), 9))
        + chunk(b"IEND", b"")
    )


def read_png_header(path: Path) -> tuple[int, int, int, int]:
    """Return (width, height, bit_depth, colour_type) straight out of IHDR."""
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n" or data[12:16] != b"IHDR":
        raise SystemExit(f"{path}: not a PNG")
    return struct.unpack(">IIBB", data[16:26])


def verify_png(path: Path, samples: np.ndarray) -> bool:
    from PIL import Image

    height, width = samples.shape
    if read_png_header(path) != (width, height, 16, 0):
        return False
    with Image.open(path) as image:
        read_back = np.asarray(image)
    if read_back.shape != samples.shape or read_back.dtype.itemsize < 2:
        return False
    return bool(np.array_equal(read_back.astype(np.uint16), samples))


def write_and_verify(path: Path, samples: np.ndarray) -> str:
    """Write the heightmap and prove off disk that it is 16-bit and unchanged.

    Pillow's PNG writer has silently produced 8-bit output for I;16 input in
    some versions, which would defeat the whole point of the asset while
    leaving every other check green.
    """
    from PIL import Image

    writer = f"Pillow {Image.__version__}"
    Image.fromarray(samples, mode="I;16").save(path, optimize=False)
    if not verify_png(path, samples):
        print(f"  Pillow {Image.__version__} did not preserve 16 bits; "
              f"rewriting with the built-in writer")
        writer = "built-in 16-bit PNG writer"
        write_png_16(path, samples)
        if not verify_png(path, samples):
            raise SystemExit(f"{path}: could not produce a faithful 16-bit PNG")
    return writer


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Convert a DEM to a 16-bit heightmap and pack numbers.")
    parser.add_argument("--dem", nargs="+", required=True, type=Path,
                        help="one or more GeoTIFF (or VRT) DEM tiles in EPSG:4326")
    parser.add_argument("--lat", required=True, type=float,
                        help="latitude of the box centre, degrees north")
    parser.add_argument("--lon", required=True, type=float,
                        help="longitude of the box centre, degrees east")
    parser.add_argument("--size", required=True, type=float,
                        help="box edge length in metres; becomes worldSize")
    parser.add_argument("--samples", type=int, default=1024,
                        help="output edge length in pixels (default 1024)")
    parser.add_argument("--out", required=True, type=Path,
                        help="output PNG, or a pack directory in which "
                             "terrain/heightmap.png is written")
    args = parser.parse_args(argv)

    if args.samples < 2:
        parser.error("--samples must be at least 2")
    if args.size <= 0.0:
        parser.error("--size must be positive")

    out = (args.out if args.out.suffix.lower() == ".png"
           else args.out / "terrain" / "heightmap.png")
    out.parent.mkdir(parents=True, exist_ok=True)

    for path in args.dem:
        if not path.exists():
            raise SystemExit(f"DEM tile not found: {path}")

    # The tactical box, in the same local ENU frame src/core/geo.cpp defines:
    # one metres-per-degree scale taken at the anchor and applied to every
    # offset, which is what geodetic_from_local does.
    scale = scale_at(args.lat)
    half = args.size / 2.0
    offsets = np.linspace(-half, half, args.samples)
    lon_axis = args.lon + offsets / scale.east
    # Row 0 of the heightmap is the SOUTH edge, not the north one: the renderer
    # samples with v = y / worldSize + 0.5 (src/render/terrain.cpp) and reads
    # texel row v * (height - 1), so v = 0 -- the first row in the file -- is
    # y = -worldSize/2. Writing a conventional north-up image would mirror the
    # terrain about the east-west axis.
    lat_axis = args.lat + offsets / scale.north
    lon_grid, lat_grid = np.meshgrid(lon_axis, lat_axis)

    print(f"Anchor           {args.lat:.4f} N, {args.lon:.4f} E")
    print(f"Metres/degree    north {scale.north:.4f}, east {scale.east:.4f}"
          f"  (scale_at, src/core/geo.cpp)")
    print(f"Bounding box     south {lat_axis[0]:.6f}, north {lat_axis[-1]:.6f}, "
          f"west {lon_axis[0]:.6f}, east {lon_axis[-1]:.6f}")
    print(f"Grid             {args.samples} x {args.samples} samples, "
          f"{args.size / (args.samples - 1):.2f} m spacing, row 0 = south edge")

    mosaic = build_mosaic(
        list(args.dem),
        west=float(lon_axis[0]), south=float(lat_axis[0]),
        east=float(lon_axis[-1]), north=float(lat_axis[-1]))
    lon_arcsec = abs(mosaic.lon_step) * 3600.0
    lat_arcsec = abs(mosaic.lat_step) * 3600.0
    print(f"DEM mosaic       {mosaic.values.shape[1]} x "
          f"{mosaic.values.shape[0]} nodes at {lon_arcsec:.3f} x "
          f"{lat_arcsec:.3f} arcsec from {len(args.dem)} tile(s)")

    holes = int(np.count_nonzero(~np.isfinite(mosaic.values)))
    if holes:
        raise SystemExit(
            f"the DEM window has {holes} missing samples; a hole would "
            f"quantise to a cliff. Supply a tile that covers the whole box.")

    elevations = sample_bilinear(mosaic, lon_grid, lat_grid)
    if not np.all(np.isfinite(elevations)):
        raise SystemExit("interpolation produced non-finite elevations")

    minimum = float(elevations.min())
    maximum = float(elevations.max())
    relief = maximum - minimum
    if relief <= 0.0:
        raise SystemExit(
            f"the box is flat (min {minimum}, max {maximum}); the bounding "
            f"box or the affine is wrong")

    quantised = np.rint(
        (elevations - minimum) / relief * 65535.0).astype(np.uint16)
    writer = write_and_verify(out, quantised)

    step_16 = relief / 65535.0
    step_8 = relief / 255.0
    print()
    print(f"Elevation range  {minimum:.2f} m .. {maximum:.2f} m "
          f"(EGM2008 orthometric)")
    print(f"Heightmap        {out.as_posix()} ({out.stat().st_size} bytes, "
          f"16-bit greyscale, written by {writer})")
    print(f"Quantisation     {step_16 * 100.0:.2f} cm per level at 16 bits, "
          f"against {step_8:.2f} m at 8 bits")
    print()
    print("Pack numbers (paste into pack.json and scenario.json):")
    print(f"  worldSize       {args.size:.0f}")
    print(f"  maxHeight       {relief:.2f}")
    print(f"  groundAltitude  {minimum:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
