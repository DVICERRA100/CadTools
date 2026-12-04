"""
_cg_render.py — In-process macOS CoreGraphics/ImageIO grid stitcher, pure-Python BMP stitcher,
and C-speed zero-scanline-skipping difference heatmap scanner.

Extracted from `cad_sdk.py` and `cad_parity.py` to keep modeling and parity modules compact
while maintaining 100% backward-compatible re-exports on both modules.
"""

from __future__ import annotations

import os
import struct
import sys
from typing import Sequence, Tuple

_CG_CACHE = None


def _load_macos_cg():
    """Lazily load and cache macOS CoreFoundation / CoreGraphics / ImageIO ctypes bindings."""
    global _CG_CACHE
    if _CG_CACHE is not None:
        return _CG_CACHE
    if sys.platform != "darwin":
        _CG_CACHE = False
        return False
    try:
        import ctypes
        from ctypes import c_bool, c_char_p, c_double, c_int, c_long, c_size_t, c_uint32, c_void_p

        class CGPoint(ctypes.Structure):
            _fields_ = [("x", c_double), ("y", c_double)]

        class CGSize(ctypes.Structure):
            _fields_ = [("width", c_double), ("height", c_double)]

        class CGRect(ctypes.Structure):
            _fields_ = [("origin", CGPoint), ("size", CGSize)]

        cf = ctypes.CDLL("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation")
        cg = ctypes.CDLL("/System/Library/Frameworks/CoreGraphics.framework/CoreGraphics")
        iio = ctypes.CDLL("/System/Library/Frameworks/ImageIO.framework/ImageIO")

        cf.CFURLCreateFromFileSystemRepresentation.argtypes = [c_void_p, c_char_p, c_long, c_bool]
        cf.CFURLCreateFromFileSystemRepresentation.restype = c_void_p
        cf.CFStringCreateWithCString.argtypes = [c_void_p, c_char_p, c_uint32]
        cf.CFStringCreateWithCString.restype = c_void_p
        cf.CFNumberCreate.argtypes = [c_void_p, c_long, c_void_p]
        cf.CFNumberCreate.restype = c_void_p
        cf.CFDictionaryCreate.argtypes = [c_void_p, ctypes.POINTER(c_void_p), ctypes.POINTER(c_void_p), c_long, c_void_p, c_void_p]
        cf.CFDictionaryCreate.restype = c_void_p
        cf.CFRelease.argtypes = [c_void_p]
        cf.CFRelease.restype = None

        cg.CGColorSpaceCreateDeviceRGB.argtypes = []
        cg.CGColorSpaceCreateDeviceRGB.restype = c_void_p
        cg.CGColorSpaceRelease.argtypes = [c_void_p]
        cg.CGColorSpaceRelease.restype = None
        cg.CGBitmapContextCreate.argtypes = [c_void_p, c_size_t, c_size_t, c_size_t, c_size_t, c_void_p, c_uint32]
        cg.CGBitmapContextCreate.restype = c_void_p
        cg.CGBitmapContextGetData.argtypes = [c_void_p]
        cg.CGBitmapContextGetData.restype = c_void_p
        cg.CGContextSetBlendMode.argtypes = [c_void_p, c_int]
        cg.CGContextSetBlendMode.restype = None
        cg.CGContextSetRGBFillColor.argtypes = [c_void_p, c_double, c_double, c_double, c_double]
        cg.CGContextSetRGBFillColor.restype = None
        cg.CGContextSetRGBStrokeColor.argtypes = [c_void_p, c_double, c_double, c_double, c_double]
        cg.CGContextSetRGBStrokeColor.restype = None
        cg.CGContextSetLineWidth.argtypes = [c_void_p, c_double]
        cg.CGContextSetLineWidth.restype = None
        cg.CGContextStrokeEllipseInRect.argtypes = [c_void_p, CGRect]
        cg.CGContextStrokeEllipseInRect.restype = None
        cg.CGContextMoveToPoint.argtypes = [c_void_p, c_double, c_double]
        cg.CGContextMoveToPoint.restype = None
        cg.CGContextAddLineToPoint.argtypes = [c_void_p, c_double, c_double]
        cg.CGContextAddLineToPoint.restype = None
        cg.CGContextStrokePath.argtypes = [c_void_p]
        cg.CGContextStrokePath.restype = None
        cg.CGContextFillRect.argtypes = [c_void_p, CGRect]
        cg.CGContextFillRect.restype = None
        cg.CGContextDrawImage.argtypes = [c_void_p, CGRect, c_void_p]
        cg.CGContextDrawImage.restype = None
        cg.CGBitmapContextCreateImage.argtypes = [c_void_p]
        cg.CGBitmapContextCreateImage.restype = c_void_p
        cg.CGImageGetWidth.argtypes = [c_void_p]
        cg.CGImageGetWidth.restype = c_size_t
        cg.CGImageGetHeight.argtypes = [c_void_p]
        cg.CGImageGetHeight.restype = c_size_t
        cg.CGImageRelease.argtypes = [c_void_p]
        cg.CGImageRelease.restype = None
        cg.CGContextRelease.argtypes = [c_void_p]
        cg.CGContextRelease.restype = None

        iio.CGImageSourceCreateWithURL.argtypes = [c_void_p, c_void_p]
        iio.CGImageSourceCreateWithURL.restype = c_void_p
        iio.CGImageSourceCreateImageAtIndex.argtypes = [c_void_p, c_size_t, c_void_p]
        iio.CGImageSourceCreateImageAtIndex.restype = c_void_p
        iio.CGImageDestinationCreateWithURL.argtypes = [c_void_p, c_void_p, c_size_t, c_void_p]
        iio.CGImageDestinationCreateWithURL.restype = c_void_p
        iio.CGImageDestinationAddImage.argtypes = [c_void_p, c_void_p, c_void_p]
        iio.CGImageDestinationAddImage.restype = None
        iio.CGImageDestinationFinalize.argtypes = [c_void_p]
        iio.CGImageDestinationFinalize.restype = c_bool

        utf8 = 0x08000100
        uti_jpg = cf.CFStringCreateWithCString(None, b"public.jpeg", utf8)
        uti_png = cf.CFStringCreateWithCString(None, b"public.png", utf8)
        qual_key = cf.CFStringCreateWithCString(None, b"kCGImageDestinationLossyCompressionQuality", utf8)
        key_cbs = ctypes.c_void_p.in_dll(cf, "kCFTypeDictionaryKeyCallBacks")
        val_cbs = ctypes.c_void_p.in_dll(cf, "kCFTypeDictionaryValueCallBacks")

        _CG_CACHE = (
            ctypes, cf, cg, iio, CGPoint, CGSize, CGRect,
            uti_jpg, uti_png, qual_key, ctypes.byref(key_cbs), ctypes.byref(val_cbs),
        )
        return _CG_CACHE
    except Exception:
        _CG_CACHE = False
        return False


def _stitch_images_cg(
    image_paths: Sequence[str],
    out_path: str,
    cols: int = 2,
    jpeg_quality: int = 82,
    divider_rgb: tuple = (70, 70, 70),
) -> bool:
    """
    In-process macOS CoreGraphics + ImageIO grid stitcher (~6 ms for 2x2 480x480 JPEG,
    zero subprocesses, zero BMP temp files, zero pip dependencies). Returns True on success.
    """
    if not image_paths:
        return False
    loaded = _load_macos_cg()
    if not loaded:
        return False
    ctypes, cf, cg, iio, CGPoint, CGSize, CGRect, uti_jpg, uti_png, qual_key, key_cbs_ptr, val_cbs_ptr = loaded

    imgs = []
    cs = ctx = out_img = dst = out_url = props = q_num = None
    try:
        for p in image_paths:
            pb = os.fsencode(os.path.abspath(p))
            url = cf.CFURLCreateFromFileSystemRepresentation(None, pb, len(pb), False)
            if not url:
                return False
            src = iio.CGImageSourceCreateWithURL(url, None)
            cf.CFRelease(url)
            if not src:
                return False
            im = iio.CGImageSourceCreateImageAtIndex(src, 0, None)
            cf.CFRelease(src)
            if not im:
                return False
            imgs.append(im)

        w = int(cg.CGImageGetWidth(imgs[0]))
        h = int(cg.CGImageGetHeight(imgs[0]))
        if w <= 0 or h <= 0:
            return False

        cols_eff = max(1, min(cols, len(imgs)))
        rows_eff = (len(imgs) + cols_eff - 1) // cols_eff
        W, H = w * cols_eff, h * rows_eff

        cs = cg.CGColorSpaceCreateDeviceRGB()
        ctx = cg.CGBitmapContextCreate(None, W, H, 8, W * 4, cs, 5)  # kCGImageAlphaNoneSkipLast
        if not ctx:
            return False

        cg.CGContextSetRGBFillColor(ctx, 0.94, 0.94, 0.94, 1.0)
        cg.CGContextFillRect(ctx, CGRect(CGPoint(0.0, 0.0), CGSize(float(W), float(H))))

        for idx, im in enumerate(imgs):
            gc = idx % cols_eff
            gr = idx // cols_eff
            x = float(gc * w)
            y = float((rows_eff - 1 - gr) * h)
            cg.CGContextDrawImage(ctx, CGRect(CGPoint(x, y), CGSize(float(w), float(h))), im)

        r, g, b = divider_rgb
        cg.CGContextSetRGBFillColor(ctx, r / 255.0, g / 255.0, b / 255.0, 1.0)
        for gc in range(1, cols_eff):
            cg.CGContextFillRect(ctx, CGRect(CGPoint(float(gc * w - 1), 0.0), CGSize(2.0, float(H))))
        for gr in range(1, rows_eff):
            cg.CGContextFillRect(ctx, CGRect(CGPoint(0.0, float(gr * h - 1)), CGSize(float(W), 2.0)))

        out_img = cg.CGBitmapContextCreateImage(ctx)
        if not out_img:
            return False

        ob = os.fsencode(os.path.abspath(out_path))
        out_url = cf.CFURLCreateFromFileSystemRepresentation(None, ob, len(ob), False)
        if not out_url:
            return False
        is_png = out_path.lower().endswith(".png")
        dst = iio.CGImageDestinationCreateWithURL(out_url, uti_png if is_png else uti_jpg, 1, None)
        if not dst:
            return False

        if not is_png:
            q_val = ctypes.c_double(max(0.1, min(1.0, float(jpeg_quality) / 100.0)))
            q_num = cf.CFNumberCreate(None, 13, ctypes.byref(q_val))
            if q_num:
                keys = (ctypes.c_void_p * 1)(qual_key)
                vals = (ctypes.c_void_p * 1)(q_num)
                props = cf.CFDictionaryCreate(None, keys, vals, 1, key_cbs_ptr, val_cbs_ptr)

        iio.CGImageDestinationAddImage(dst, out_img, props)
        return bool(iio.CGImageDestinationFinalize(dst))
    except Exception:
        return False
    finally:
        for im in imgs:
            cg.CGImageRelease(im)
        if out_img:
            cg.CGImageRelease(out_img)
        if ctx:
            cg.CGContextRelease(ctx)
        if cs:
            cg.CGColorSpaceRelease(cs)
        if dst:
            cf.CFRelease(dst)
        if out_url:
            cf.CFRelease(out_url)
        if props:
            cf.CFRelease(props)
        if q_num:
            cf.CFRelease(q_num)


def _stitch_tiles(
    tile_paths: Sequence[str],
    out_path: str,
    cols: int = 2,
    tile_size: int = 480,
    jpeg_quality: int = 82,
    keep_tiles: bool = False,
) -> str:
    """Stitch equal-sized tile images into `out_path` (in-process macOS CoreGraphics -> PIL -> sips fallback)."""
    if not tile_paths:
        raise ValueError("tile_paths must be non-empty")
    if len(tile_paths) == 1:
        src = tile_paths[0]
        same_ext = os.path.splitext(src)[1].lower() == os.path.splitext(out_path)[1].lower()
        if same_ext:
            if os.path.abspath(src) == os.path.abspath(out_path):
                return out_path
            if keep_tiles:
                import shutil
                shutil.copy2(src, out_path)
            else:
                os.replace(src, out_path)
            return out_path

    stitched = _stitch_images_cg(tile_paths, out_path, cols=cols, jpeg_quality=jpeg_quality)
    tmp_files = []
    try:
        if not stitched:
            try:
                from PIL import Image  # type: ignore

                imgs = [Image.open(p).convert("RGB") for p in tile_paths]
                tw, th = imgs[0].size
                cols_eff = max(1, min(cols, len(imgs)))
                rows_eff = (len(imgs) + cols_eff - 1) // cols_eff
                sheet = Image.new("RGB", (tw * cols_eff, th * rows_eff), imgs[0].getpixel((0, 0)))
                for idx, im in enumerate(imgs):
                    sheet.paste(im, ((idx % cols_eff) * tw, (idx // cols_eff) * th))
                sheet.save(out_path, quality=jpeg_quality)
                stitched = True
            except Exception:
                pass
        if not stitched and os.path.exists("/usr/bin/sips"):
            import subprocess

            sips_bin = "/usr/bin/sips"
            base = os.path.splitext(out_path)[0]
            bmps = [f"{base}__t{i}.bmp" for i in range(len(tile_paths))]
            tmp_files.extend(bmps)
            procs = [
                subprocess.Popen(
                    [sips_bin, "-s", "format", "bmp", src, "--out", dst],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                for src, dst in zip(tile_paths, bmps)
            ]
            if all(p.wait() == 0 for p in procs):
                sheet_bmp = f"{base}__sheet.bmp"
                tmp_files.append(sheet_bmp)
                _stitch_bmp_grid(bmps, sheet_bmp, cols=cols)
                fmt_out = "png" if out_path.lower().endswith(".png") else "jpeg"
                cmd = [sips_bin, "-s", "format", fmt_out]
                if fmt_out == "jpeg":
                    cmd += ["-s", "formatOptions", str(jpeg_quality)]
                cmd += [sheet_bmp, "--out", out_path]
                r_sips = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
                stitched = (r_sips.returncode == 0 and os.path.exists(out_path))
    finally:
        out_abs = os.path.abspath(out_path)
        for p in tmp_files:
            if os.path.exists(p) and os.path.abspath(p) != out_abs:
                os.remove(p)
        if stitched and not keep_tiles:
            for p in tile_paths:
                if os.path.exists(p) and os.path.abspath(p) != out_abs:
                    os.remove(p)
    return out_path if stitched else tile_paths[0]


def _stitch_bmp_grid(
    bmp_paths: Sequence[str],
    out_bmp: str,
    cols: int = 2,
    divider_bgr: tuple = (70, 70, 70),
) -> tuple:
    """
    Pure-Python (zero external dependency) grid stitcher for uncompressed BMP tiles of equal size.
    Writes a bottom-up BMP with subtle 2px dividers between quadrants and returns `(width, height)`.
    """
    if not bmp_paths:
        raise ValueError("bmp_paths must be non-empty")

    parsed = []
    for p in bmp_paths:
        with open(p, "rb") as f:
            d = f.read()
        off = struct.unpack_from("<I", d, 10)[0]
        w, h = struct.unpack_from("<ii", d, 18)
        bpp = struct.unpack_from("<H", d, 28)[0] // 8
        top_down = h < 0
        h = abs(h)
        row_stride = ((w * bpp + 3) // 4) * 4
        rows = [d[off + r * row_stride : off + r * row_stride + w * bpp] for r in range(h)]
        if not top_down:
            rows.reverse()
        parsed.append((w, h, bpp, rows))

    w, h, bpp, _ = parsed[0]
    for tw, th, tbpp, _ in parsed[1:]:
        if (tw, th, tbpp) != (w, h, bpp):
            raise ValueError(f"Mismatched BMP tile geometry: {(tw, th, tbpp)} vs {(w, h, bpp)}")

    cols = max(1, min(cols, len(parsed)))
    grid_rows = (len(parsed) + cols - 1) // cols
    W, H = w * cols, h * grid_rows
    bg_px = parsed[0][3][0][:bpp]
    blank_tile = [bg_px * w for _ in range(h)]
    div_px = bytes(list(divider_bgr) + ([255] if bpp == 4 else []))[:bpp]
    div_row = div_px * W

    out_rows = []
    for gr in range(grid_rows):
        row_tiles = []
        for gc in range(cols):
            idx = gr * cols + gc
            row_tiles.append(parsed[idx][3] if idx < len(parsed) else blank_tile)
        for r in range(h):
            line = bytearray()
            for gc, tile_rows in enumerate(row_tiles):
                seg = bytearray(tile_rows[r])
                if gc > 0:
                    seg[0:bpp] = div_px
                if gc < cols - 1:
                    seg[(w - 1) * bpp : w * bpp] = div_px
                line.extend(seg)
            out_rows.append(bytes(line))
        if gr < grid_rows - 1:
            out_rows[-1] = div_row
        if gr > 0:
            out_rows[gr * h] = div_row

    pad = (4 - (W * bpp) % 4) % 4
    pad_b = b"\x00" * pad
    pixel_data = b"".join(row + pad_b for row in reversed(out_rows))
    file_size = 54 + len(pixel_data)
    hdr = struct.pack("<2sIHHI", b"BM", file_size, 0, 0, 54)
    dib = struct.pack("<IiiHHIIiiII", 40, W, H, 1, bpp * 8, 0, len(pixel_data), 2835, 2835, 0, 0)
    with open(out_bmp, "wb") as f:
        f.write(hdr + dib + pixel_data)
    return (W, H)


def scan_rgba_diff_heatmap(
    raw_bytes: bytes,
    tile_w: int,
    tile_h: int,
    diff_threshold: int = 24,
    gain: float = 8.0,
    out_buf=None,
) -> Tuple[object, int, int, int]:
    """
    C-speed zero-scanline & 16-pixel-chunk-skipping difference heatmap scanner for RGBA
    `kCGBlendModeDifference` buffers. Uses zero-copy `memoryview` slices so clean parity views
    skip 95-100% of scanlines and identical 64-byte chunks in C `memcmp` while producing
    byte-identical output and cluster counts.
    When `out_buf` is provided (e.g. a ctypes `c_ubyte` array or preallocated `bytearray`),
    writes directly into `memoryview(out_buf)` with zero intermediate copy and returns `out_buf`.
    Returns `(out_rgba_buffer, raw_diff_px, cluster_diff_px, max_channel_diff)`.
    """
    stride = tile_w * 4
    n_px = tile_w * tile_h
    total_bytes = n_px * 4
    # CoreGraphics kCGBlendModeDifference on opaque RGBA leaves identical pixels as (0, 0, 0, 255)
    zero_row_opaque = b"\x00\x00\x00\xff" * tile_w
    zero_row_clear = b"\x00\x00\x00\x00" * tile_w
    chunk_px = 16
    chunk_bytes = chunk_px * 4
    zero_chunk_opaque = b"\x00\x00\x00\xff" * chunk_px
    zero_chunk_clear = b"\x00\x00\x00\x00" * chunk_px
    bg_full = bytes((20, 22, 26, 255)) * n_px

    if out_buf is None:
        result_buf = bytearray(bg_full)
        out_view = memoryview(result_buf)
    else:
        result_buf = out_buf
        out_view = memoryview(out_buf).cast("B")
        out_view[:total_bytes] = bg_full

    raw_view = memoryview(raw_bytes).cast("B")
    exceeds = bytearray(n_px)
    max_ch = 0
    raw_diff_px = 0
    active_rows = []
    can_skip_chunks = diff_threshold > 0
    limit_chunk = tile_w - chunk_px

    try:
        for y in range(tile_h):
            r0 = y * stride
            row = raw_view[r0 : r0 + stride]
            if row == zero_row_opaque or row == zero_row_clear:
                continue
            row_px_off = y * tile_w
            row_has_exceed = False
            x = 0
            if can_skip_chunks:
                while x <= limit_chunk:
                    c_off = x * 4
                    chunk = row[c_off : c_off + chunk_bytes]
                    if chunk == zero_chunk_opaque or chunk == zero_chunk_clear:
                        x += chunk_px
                        continue
                    end_x = x + chunk_px
                    while x < end_x:
                        off = x * 4
                        dr = row[off]
                        dg = row[off + 1]
                        db = row[off + 2]
                        m = dr if dr >= dg else dg
                        if db > m:
                            m = db
                        if m > max_ch:
                            max_ch = m
                        if m >= diff_threshold:
                            exceeds[row_px_off + x] = 1
                            raw_diff_px += 1
                            row_has_exceed = True
                            amp = min(255, int(m * gain))
                            g_off = r0 + off
                            out_view[g_off] = 255
                            out_view[g_off + 1] = max(40, 255 - amp // 2)
                            out_view[g_off + 2] = amp
                            out_view[g_off + 3] = 255
                        elif m > 0:
                            g_off = r0 + off
                            out_view[g_off] = 20 + (dr >> 2)
                            out_view[g_off + 1] = 22 + (dg >> 2)
                            out_view[g_off + 2] = 26 + (db >> 2)
                            out_view[g_off + 3] = 255
                        x += 1
            while x < tile_w:
                off = x * 4
                dr = row[off]
                dg = row[off + 1]
                db = row[off + 2]
                m = dr if dr >= dg else dg
                if db > m:
                    m = db
                if m > max_ch:
                    max_ch = m
                if m >= diff_threshold:
                    exceeds[row_px_off + x] = 1
                    raw_diff_px += 1
                    row_has_exceed = True
                    amp = min(255, int(m * gain))
                    g_off = r0 + off
                    out_view[g_off] = 255
                    out_view[g_off + 1] = max(40, 255 - amp // 2)
                    out_view[g_off + 2] = amp
                    out_view[g_off + 3] = 255
                elif m > 0:
                    g_off = r0 + off
                    out_view[g_off] = 20 + (dr >> 2)
                    out_view[g_off + 1] = 22 + (dg >> 2)
                    out_view[g_off + 2] = 26 + (db >> 2)
                    out_view[g_off + 3] = 255
                x += 1
            if row_has_exceed:
                active_rows.append(y)

        cluster_diff_px = 0
        if raw_diff_px > 0:
            w = tile_w
            for y in active_rows:
                if y <= 0 or y >= tile_h - 1:
                    continue
                row_off = y * w
                for x in range(1, w - 1):
                    if exceeds[row_off + x]:
                        nb = (
                            exceeds[row_off - w + x - 1] + exceeds[row_off - w + x] + exceeds[row_off - w + x + 1]
                            + exceeds[row_off + x - 1] + exceeds[row_off + x + 1]
                            + exceeds[row_off + w + x - 1] + exceeds[row_off + w + x] + exceeds[row_off + w + x + 1]
                        )
                        if nb >= 3:
                            cluster_diff_px += 1
                            off = (row_off + x) * 4
                            out_view[off] = 255
                            out_view[off + 1] = 35
                            out_view[off + 2] = 140
                            out_view[off + 3] = 255
    finally:
        out_view.release()
        raw_view.release()

    return result_buf, raw_diff_px, cluster_diff_px, max_ch
