"""Deterministic, SI-scale presentation assets. No Kit, physics or network imports."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import random
import struct
import zlib


ASSET_VERSION = 3


@dataclass(frozen=True)
class Surface:
    color: tuple[int, int, int]
    roughness: float
    tile_m: float
    relief: float


SURFACES = {
    "concrete": Surface((181, 176, 163), 0.84, 2.0, 0.12),
    "asphalt": Surface((56, 59, 60), 0.92, 2.0, 0.20),
    "grass": Surface((71, 92, 43), 0.96, 3.0, 0.26),
    "brick": Surface((163, 108, 77), 0.82, 2.4, 0.32),
    "pavers": Surface((146, 145, 134), 0.88, 2.4, 0.20),
    "wood": Surface((113, 77, 43), 0.71, 1.2, 0.14),
}


def png_rgb(width: int, height: int, rgb: bytes) -> bytes:
    """Encode RGB PNG with stdlib only; no timestamps or platform metadata."""
    if width <= 0 or height <= 0 or len(rgb) != width * height * 3:
        raise ValueError("invalid RGB dimensions")
    def chunk(kind, payload):
        return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", zlib.crc32(kind + payload))
    scanlines = b"".join(b"\0" + rgb[y * width * 3:(y + 1) * width * 3] for y in range(height))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(scanlines, 6)) + chunk(b"IEND", b""))


def texture_maps(name: str, size: int = 512) -> dict[str, bytes]:
    """Create periodic albedo, roughness and tangent-space normal maps."""
    if name not in SURFACES or not 16 <= size <= 1024:
        raise ValueError("unknown surface or texture size outside [16,1024]")
    surface = SURFACES[name]
    rng = random.Random(410 + list(SURFACES).index(name))
    height = []
    albedo, roughness = bytearray(), bytearray()
    for y in range(size):
        v = y / size
        for x in range(size):
            u = x / size
            grain = rng.uniform(-1.0, 1.0)
            broad = math.sin(math.tau * u * 3) * math.cos(math.tau * v * 4)
            shade = 1.0 + 0.07 * grain + 0.012 * broad
            relief = 0.5 + 0.10 * grain
            if name in {"brick", "pavers"}:
                rows, columns = (24, 8) if name == "brick" else (8, 8)
                row = int(v * rows)
                xx = (u * columns + (row % 2) * 0.5) % 1.0
                yy = (v * rows) % 1.0
                grout = xx < 0.035 or yy < (0.12 if name == "brick" else 0.035)
                if grout:
                    shade = 0.56 if name == "pavers" else 1.19
                    relief = 0.12
                else:
                    shade += 0.045 * math.sin((row * 11 + int(u * columns)) * 7.0)
            elif name == "grass":
                shade += 0.11 * grain
                relief += 0.12 * grain
            elif name == "wood":
                streak = math.sin(math.tau * (u * 32 + 0.12 * math.sin(math.tau * v * 3)))
                shade += 0.13 * streak
                relief += 0.08 * streak
            elif name == "asphalt":
                shade += 0.10 if grain > 0.72 else 0.0
            height.append(relief)
            albedo.extend(max(0, min(255, round(channel * shade))) for channel in surface.color)
            rough = max(0, min(255, round(255 * (surface.roughness + grain * 0.025))))
            roughness.extend((rough, rough, rough))
    normal = bytearray()
    for y in range(size):
        for x in range(size):
            dx = height[y * size + (x + 1) % size] - height[y * size + (x - 1) % size]
            dy = height[((y + 1) % size) * size + x] - height[((y - 1) % size) * size + x]
            nx, ny = -dx * surface.relief, -dy * surface.relief
            length = math.sqrt(nx * nx + ny * ny + 1.0)
            normal.extend(round(127.5 * (value / length + 1.0)) for value in (nx, ny, 1.0))
    return {"albedo": png_rgb(size, size, bytes(albedo)),
            "roughness": png_rgb(size, size, bytes(roughness)),
            "normal": png_rgb(size, size, bytes(normal))}


def sky_panorama(width=1024, height=512) -> bytes:
    """A seamless daylight dome, with a bright horizon and soft cloud variation."""
    rgb = bytearray()
    for y in range(height):
        elevation = math.cos(math.pi * y / (height - 1))
        for x in range(width):
            azimuth = math.tau * x / width
            if elevation < 0:
                color = (82, 91, 73)
            else:
                blend = elevation ** 0.55
                cloud = max(0.0, math.sin(azimuth * 3 + elevation * 8)
                            * math.cos(azimuth * 7 - elevation * 5) - 0.20) * 0.17
                color = tuple(round((1 - blend) * horizon + blend * zenith + 255 * cloud)
                              for horizon, zenith in zip((217, 226, 226), (97, 152, 209)))
            rgb.extend(max(0, min(255, c)) for c in color)
    return png_rgb(width, height, bytes(rgb))


def ensure_textures(directory: Path, size=512) -> dict[str, dict[str, Path]]:
    """Cache only generated assets under the caller's ignored output directory."""
    directory = Path(directory) / f"procedural_v{ASSET_VERSION}_{size}"
    directory.mkdir(parents=True, exist_ok=True)
    result = {}
    for name in SURFACES:
        paths = {kind: directory / f"{name}_{kind}.png" for kind in ("albedo", "roughness", "normal")}
        if not all(path.exists() for path in paths.values()):
            for kind, data in texture_maps(name, size).items():
                paths[kind].write_bytes(data)
        result[name] = paths
    sky = directory / "daylight_sky.png"
    if not sky.exists():
        sky.write_bytes(sky_panorama())
    result["sky"] = {"albedo": sky}
    return result


def box_mesh(size, uv_size=None, tile_m=1.0):
    """Six outward-facing quads with separate UVs; dimensions are in metres."""
    if len(size) != 3 or any(not math.isfinite(v) or v <= 0 for v in size) or not math.isfinite(tile_m) or tile_m <= 0:
        raise ValueError("box dimensions and texture scale must be positive finite")
    a, b, c = (value / 2 for value in size)
    faces = [
        ([(-a,-b,-c),(-a,b,-c),(a,b,-c),(a,-b,-c)], (0,0,-1), (0,1)),
        ([(-a,-b,c),(a,-b,c),(a,b,c),(-a,b,c)], (0,0,1), (0,1)),
        ([(-a,-b,-c),(a,-b,-c),(a,-b,c),(-a,-b,c)], (0,-1,0), (0,2)),
        ([(a,b,-c),(-a,b,-c),(-a,b,c),(a,b,c)], (0,1,0), (0,2)),
        ([(-a,b,-c),(-a,-b,-c),(-a,-b,c),(-a,b,c)], (-1,0,0), (1,2)),
        ([(a,-b,-c),(a,b,-c),(a,b,c),(a,-b,c)], (1,0,0), (1,2)),
    ]
    physical = uv_size or size
    points, normals, uv = [], [], []
    for vertices, normal, (u_axis, v_axis) in faces:
        points.extend(vertices)
        normals.extend([normal] * 4)
        u, v = physical[u_axis] / tile_m, physical[v_axis] / tile_m
        uv.extend(((0,0),(u,0),(u,v),(0,v)))
    return points, [4] * 6, list(range(24)), normals, uv


def yaw_xyzw(yaw_deg):
    """Isaac Lab 3 shape-spawner quaternion, distinct from controller WXYZ."""
    half = math.radians(yaw_deg) * 0.5
    return (0.0,0.0,math.sin(half),math.cos(half))


def canopy_mesh(seed: int, radius=1.8, rings=8, segments=12):
    """Irregular smooth broadleaf crown; modest mesh cost and stable seed."""
    rng = random.Random(seed)
    points, normals = [], []
    for ring in range(rings + 1):
        phi = math.pi * ring / rings
        for segment in range(segments):
            theta = math.tau * segment / segments
            direction = (math.sin(phi) * math.cos(theta), math.sin(phi) * math.sin(theta), math.cos(phi))
            r = radius * (0.88 + 0.20 * rng.random())
            points.append((direction[0] * r, direction[1] * r, direction[2] * r * 0.82))
            normals.append((direction[0], direction[1], direction[2] / 0.82))
    indices = []
    for ring in range(rings):
        for segment in range(segments):
            a = ring * segments + segment
            b = ring * segments + (segment + 1) % segments
            indices.extend((a, a + segments, b + segments, b))
    return points, [4] * (rings * segments), indices, normals


def foliage_mesh(seed: int, radius=1.8, leaves=180):
    """A compact crown plus individually shaded leaf silhouettes, without alpha cards."""
    points, counts, indices, normals = canopy_mesh(seed, radius)
    colors = [(0.08,0.16,0.025)] * len(points)
    rng = random.Random(seed + 1401)
    for _ in range(leaves):
        z = rng.uniform(-0.92,0.98)
        theta = rng.uniform(0,math.tau)
        nx, ny = math.sqrt(1-z*z)*math.cos(theta), math.sqrt(1-z*z)*math.sin(theta)
        normal = (nx,ny,z)
        tangent = (-math.sin(theta),math.cos(theta),0)
        bitangent = (-z*math.cos(theta),-z*math.sin(theta),math.sqrt(1-z*z))
        distance = radius * rng.uniform(0.96,1.13)
        center = (nx*distance,ny*distance,z*distance*0.82)
        length, width = rng.uniform(0.13,0.24), rng.uniform(0.06,0.10)
        start = len(points)
        for u,v in ((-length,0),(0,-width),(length,0),(0,width)):
            points.append(tuple(center[i] + tangent[i]*u + bitangent[i]*v for i in range(3)))
        counts.append(4)
        indices.extend(range(start,start+4))
        normals.extend([normal]*4)
        shade = rng.uniform(0.72,1.25)
        colors.extend([(0.13*shade,0.23*shade,0.035*shade)]*4)
    return points, counts, indices, normals, [], colors


def asset_hashes(textures):
    return {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
            for maps in textures.values() for path in maps.values()}
