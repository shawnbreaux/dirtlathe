"""An aerial photo of the site, to show under the live map: a drone orthophoto or any georeferenced image.

Accepted:

- **PNG or JPEG with a world file** beside it (`.pgw`, `.jgw`, `.pngw`, `.jpgw` or `.wld`, as OpenDroneMap, QGIS,
  Pix4D and most drone and GIS software write): the image is served as it is. Read with the standard library.
- **GeoTIFF** (an OpenDroneMap `odm_orthophoto.tif`, say): read with rasterio (the `raster` extra), thinned to at
  most `MAX_PX` on its longer side and served as PNG.

The photo must be in the site's own coordinates (as GeoJSON areas are), north up: a world file with rotation terms
is refused. Only the part over the site is drawn, so a photo larger than the site does no harm.
"""
from __future__ import annotations

import os
import struct
import zlib
from typing import Any

import numpy as np

MAX_PX = 4096              # longest side, in pixels, of a GeoTIFF photo as it is served
WORLD_EXT = (".pgw", ".pngw", ".jgw", ".jpgw", ".wld", ".tfw")


def _png_size(data: bytes) -> tuple[int, int]:
    """Width and height of a PNG, from its header."""
    if data[:8] != b"\x89PNG\r\n\x1a\n" or data[12:16] != b"IHDR":
        raise ValueError("not a PNG")
    w, h = struct.unpack(">II", data[16:24])
    return w, h


def _jpeg_size(data: bytes) -> tuple[int, int]:
    """Width and height of a JPEG, from its first start-of-frame segment."""
    if data[:2] != b"\xff\xd8":
        raise ValueError("not a JPEG")
    i = 2
    while i + 9 < len(data):
        if data[i] != 0xFF:
            i += 1
            continue
        marker = data[i + 1]
        # Start of image, TEM and the restart markers stand alone: no length and no body follow them.
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        seg = struct.unpack(">H", data[i + 2:i + 4])[0]
        # The start-of-frame markers: C0 to CF without C4 (Huffman tables), C8 (reserved) and CC (arithmetic coding).
        # In them the height and width follow the length (2 bytes) and the sample precision (1 byte).
        if marker in (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF):
            h, w = struct.unpack(">HH", data[i + 5:i + 9])
            return w, h
        i += 2 + seg
    raise ValueError("no image size in the JPEG")


def _world_file(path: str) -> list[float]:
    """The six numbers of the world file beside an image: pixel width, two rotation terms, pixel height (negative
    for north up), and the centre of the top-left pixel."""
    stem = os.path.splitext(path)[0]
    for ext in WORLD_EXT:
        for cand in (stem + ext, stem + ext.upper()):
            if os.path.isfile(cand):
                with open(cand, encoding="utf-8", errors="replace") as f:
                    vals = [float(v) for v in f.read().split()[:6]]
                if len(vals) == 6:
                    return vals
    raise ValueError(f"{path}: no world file beside it ({', '.join(WORLD_EXT)}); the photo cannot be placed")


def png(rgb: np.ndarray) -> bytes:
    """An RGB (or RGBA) uint8 image as PNG bytes, with zlib alone."""
    h, w, ch = rgb.shape
    # Each row starts with its filter type: 0, none.
    raw = b"".join(b"\x00" + rgb[r].tobytes() for r in range(h))

    def chunk(kind: bytes, body: bytes) -> bytes:
        """One PNG chunk: length, type, body, CRC."""
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))

    # 8 bits a channel; colour type 6 is RGBA and 2 is RGB; standard compression and filtering, not interlaced.
    head = struct.pack(">IIBBBBB", w, h, 8, 6 if ch == 4 else 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", head) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")


def load(path: str) -> dict[str, Any]:
    """The photo as {"data": bytes, "mime": str, "bounds": [x0, y0, x1, y1]} in site coordinates."""
    ext = os.path.splitext(path)[1].lower()
    if ext in (".tif", ".tiff"):
        try:
            import rasterio
        except ImportError:
            raise ValueError(f"{path}: a GeoTIFF needs rasterio (pip install rasterio); "
                             "or export the photo as PNG or JPEG with a world file") from None
        with rasterio.open(path) as src:
            t = src.transform
            if t.b or t.d:
                raise ValueError(f"{path}: the photo is rotated; export it north up")
            k = max(1, int(np.ceil(max(src.width, src.height) / MAX_PX)))
            bands = min(src.count, 4)
            a = src.read(list(range(1, bands + 1)), out_shape=(bands, src.height // k, src.width // k))
            bounds = [src.bounds.left, src.bounds.bottom, src.bounds.right, src.bounds.top]
        a = np.moveaxis(a, 0, -1)
        if a.dtype != np.uint8:                      # 16-bit or float imagery: stretch to 8 bits
            lo, hi = np.nanpercentile(a, 1), np.nanpercentile(a, 99)
            a = np.clip((a - lo) / max(hi - lo, 1e-9) * 255, 0, 255).astype(np.uint8)
        if a.shape[2] == 1:
            a = np.repeat(a, 3, axis=2)
        elif a.shape[2] == 2:
            a = np.concatenate([np.repeat(a[..., :1], 3, axis=2), a[..., 1:]], axis=2)
        return {"data": png(np.ascontiguousarray(a)), "mime": "image/png", "bounds": bounds}
    with open(path, "rb") as f:
        data = f.read()
    if ext == ".png":
        (w, h), mime = _png_size(data), "image/png"
    elif ext in (".jpg", ".jpeg"):
        (w, h), mime = _jpeg_size(data), "image/jpeg"
    else:
        raise ValueError(f"{path}: a site photo is a PNG, a JPEG or a GeoTIFF")
    a, rot1, rot2, e, c, f0 = _world_file(path)
    if rot1 or rot2:
        raise ValueError(f"{path}: the world file rotates the photo; export it north up")
    x0, y1 = c - a / 2, f0 - e / 2                   # the outer corner of the top-left pixel
    x1, y0 = x0 + a * w, y1 + e * h
    return {"data": data, "mime": mime, "bounds": [min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)]}


def find(folder: str) -> str | None:
    """A site photo in a folder: a PNG or JPEG with a world file, or a GeoTIFF whose name says it is an orthophoto.
    None if there is none."""
    names = sorted(os.listdir(folder))
    for n in names:
        p = os.path.join(folder, n)
        if os.path.splitext(n)[1].lower() in (".png", ".jpg", ".jpeg") and n != "simulation.png":
            stem = os.path.splitext(p)[0]
            if any(os.path.isfile(stem + e) or os.path.isfile(stem + e.upper()) for e in WORLD_EXT):
                return p
    for n in names:
        if os.path.splitext(n)[1].lower() in (".tif", ".tiff") and "ortho" in n.lower():
            return os.path.join(folder, n)
    return None
