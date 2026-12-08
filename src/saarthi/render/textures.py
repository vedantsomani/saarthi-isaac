"""Procedural, seeded textures (no external image assets, no licensing questions).

Textures carry real high-frequency detail so camera-based navigation has something to
track; flat colours would make optical flow meaningless. All are tileable, generated once
and cached per process.
"""
from __future__ import annotations

import functools
import zlib
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from panda3d.core import Texture


def _noise(size: int, seed: int, octaves: int = 5) -> np.ndarray:
    rng = np.random.default_rng(seed)
    out = np.zeros((size, size), np.float32)
    amp, total = 1.0, 0.0
    for o in range(octaves):
        cells = 4 * 2 ** o
        grid = rng.random((cells, cells)).astype(np.float32)
        # Tileable bilinear upsampling.
        idx = np.arange(size) * cells / size
        i0 = np.floor(idx).astype(int) % cells
        i1 = (i0 + 1) % cells
        f = (idx - np.floor(idx))[None, :]
        rows = grid[i0][:, i0] * (1 - f) + grid[i0][:, i1] * f
        rows1 = grid[i1][:, i0] * (1 - f) + grid[i1][:, i1] * f
        fy = f.T
        out += amp * (rows * (1 - fy) + rows1 * fy)
        total += amp
        amp *= 0.55
    return out / total


def _to_texture(name: str, rgb: np.ndarray) -> Texture:
    from panda3d.core import SamplerState, Texture
    rgb = np.clip(rgb, 0, 255).astype(np.uint8)
    h, w, _ = rgb.shape
    tex = Texture(name)
    tex.setup2dTexture(w, h, Texture.T_unsigned_byte, Texture.F_rgb)
    tex.setRamImageAs(np.ascontiguousarray(rgb[::-1]).tobytes(), "RGB")
    tex.setWrapU(SamplerState.WM_repeat)
    tex.setWrapV(SamplerState.WM_repeat)
    tex.setMinfilter(SamplerState.FT_linear_mipmap_linear)
    tex.setMagfilter(SamplerState.FT_linear)
    tex.setAnisotropicDegree(8)
    return tex


def _tint(n: np.ndarray, base, var) -> np.ndarray:
    return np.stack([base[i] + var[i] * (n - 0.5) * 2 for i in range(3)], -1)


def _stable_seed(kind: str) -> int:
    # Built-in str hash() is randomised per process (PYTHONHASHSEED), which made the nav-camera textures,
    # and therefore VO results, differ between processes. CRC32 is stable across processes and machines.
    return zlib.crc32(kind.encode("utf-8"))


@functools.lru_cache(maxsize=None)
def texture(kind: str) -> Texture:
    return _to_texture(kind, texture_rgb(kind))


def texture_rgb(kind: str, s: int = 512) -> np.ndarray:
    """Float RGB (0-255) array, s x s, row 0 = top. Pattern coordinates are expressed in 512-px tile
    units, so larger `s` gives the same layout at higher resolution (s = 512 is the nav-camera texture)."""
    h = _stable_seed(kind)
    n = _noise(s, h % 1000)
    fine = _noise(s, 7 + h % 97, octaves=3)
    yy, xx = _tile_coords(s)
    if kind.startswith("plaster_"):
        base = {"plaster_sand":(187,151,105), "plaster_rose":(172,110,91),
                "plaster_cream":(207,196,167)}[kind]
        rgb = _tint(n*.7+fine*.3,base,(18,16,14))
        rgb[((yy%512)>480)&(n>.5)] *= .78  # weathered lower wall
    elif kind in ("crop", "soil"):
        base = (98,112,43) if kind == "crop" else (113,85,53)
        rgb = _tint(n*.65+fine*.35,base,(22,24,14))
        rgb *= (0.87+0.13*np.cos(xx*2*np.pi/32.))[...,None]
    elif kind in ("grass", "campus"):
        speck = (np.random.default_rng(3).random((s, s)) > 0.985) * 40
        rgb = _tint(n * 0.7 + fine * 0.3, (78, 112, 52), (30, 34, 20)) + speck[..., None] * np.array([0.8, 0.7, 0.2])
    elif kind == "asphalt":
        grit = np.random.default_rng(5).random((s, s)) * 30
        rgb = _tint(n, (58, 58, 62), (14, 14, 14)) + grit[..., None]
    elif kind in ("concrete", "pillar", "wall", "drywall", "ceiling", "floor"):
        base = {"concrete": (150, 148, 140), "pillar": (170, 168, 160), "wall": (196, 190, 178),
                "drywall": (205, 205, 200), "ceiling": (120, 122, 126), "floor": (128, 120, 108)}[kind]
        rgb = _tint(n * 0.6 + fine * 0.4, base, (28, 28, 28))
        joints = ((xx % 128) < 2) | ((yy % 128) < 2)
        rgb[joints] *= 0.6
        if kind == "floor":  # floor markings/stains give indoor optical flow something to track
            stains = _noise(s, 99, 2) > 0.62
            rgb[stains] *= 0.75
    elif kind in ("academic_glass", "academic_windows", "hostel", "guest", "cafe", "sports", "warehouse", "hangar", "brick"):
        wall = {"academic_glass": (196, 186, 170), "academic_windows": (204, 176, 150), "hostel": (190, 160, 132),
                "guest": (214, 206, 190), "cafe": (180, 120, 90), "sports": (170, 176, 182), "warehouse": (150, 156, 160),
                "hangar": (140, 146, 150), "brick": (150, 82, 62)}[kind]
        rgb = _tint(n, wall, (20, 20, 20))
        if kind == "brick":
            course = (yy % 32) < 3
            bond = ((xx + (yy // 32 % 2) * 32) % 64) < 3
            rgb[course | bond] = (200, 196, 186)
        else:
            win = ((xx % 128) > 20) & ((xx % 128) < 108) & ((yy % 128) > 30) & ((yy % 128) < 100)
            glass = _tint(fine, (60, 86, 110), (25, 25, 30))
            rgb[win] = glass[win]
    elif kind.startswith("container"):
        base = {"container_red": (150, 44, 36), "container_blue": (38, 72, 130), "container_green": (46, 110, 64),
                "container_orange": (196, 110, 40)}[kind]
        ribs = (np.sin(xx / 512 * 2 * np.pi * 24) > 0.6)
        rgb = _tint(n, base, (18, 18, 18))
        rgb[ribs] *= 0.78
    elif kind == "foliage":
        rgb = _tint(fine * 0.6 + n * 0.4, (52, 92, 40), (36, 44, 26))
    elif kind == "trunk":
        rgb = _tint(fine, (86, 64, 46), (20, 16, 12))
    elif kind == "carbon":
        weave = ((xx // 8 + yy // 8) % 2).astype(np.float32)
        rgb = _tint(weave * 0.6 + fine * 0.4, (34, 35, 38), (16, 16, 18))
    elif kind in ("gate", "pole", "rack", "crate"):
        base = {"gate": (220, 180, 30), "pole": (210, 210, 210), "rack": (60, 90, 150), "crate": (160, 120, 70)}[kind]
        stripes = ((xx + yy) // 32 % 2 == 0) if kind == "gate" else np.zeros((s, s), bool)
        rgb = _tint(n, base, (20, 20, 20))
        rgb[stripes] = (30, 30, 30)
    elif kind == "pad":
        rgb = _tint(n, (70, 70, 74), (10, 10, 10))
        r = np.hypot(xx - 256, yy - 256)
        rgb[(r > 180) & (r < 196)] = (235, 235, 235)
        h_mark = ((abs(xx - 256) < 70) & (abs(yy - 256) < 12)) | ((abs(yy - 256) < 90) & (abs(abs(xx - 256) - 60) < 12))
        rgb[h_mark] = (235, 235, 235)
    else:
        rgb = _tint(n, (150, 150, 150), (30, 30, 30))
    return rgb


def _tile_coords(s: int):
    yy, xx = np.mgrid[0:s, 0:s]
    if s != 512:   # keep exact integer coordinates (and identical output) for the 512-px nav texture
        yy, xx = yy * (512.0 / s), xx * (512.0 / s)
    return yy, xx


GLASS_KINDS = ("academic_glass", "academic_windows", "hostel", "guest", "cafe", "sports", "warehouse", "hangar")


def window_mask(kind: str, s: int) -> np.ndarray:
    """Boolean mask of the glazing drawn by `texture_rgb` (for roughness/metal maps in high-quality views)."""
    yy, xx = _tile_coords(s)
    if kind not in GLASS_KINDS:
        return np.zeros((s, s), bool)
    return ((xx % 128) > 20) & ((xx % 128) < 108) & ((yy % 128) > 30) & ((yy % 128) < 100)
