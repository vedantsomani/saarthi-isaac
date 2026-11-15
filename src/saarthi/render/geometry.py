"""Mesh builders (Panda3D GeomNodes) with metre-scaled UVs and normals."""
from __future__ import annotations

import math

from panda3d.core import (Geom, GeomNode, GeomTriangles, GeomVertexData, GeomVertexFormat, GeomVertexWriter,
                          NodePath)


class MeshBuilder:
    def __init__(self, name: str) -> None:
        self.name = name
        self.vdata = GeomVertexData(name, GeomVertexFormat.get_v3n3c4t2(), Geom.UHStatic)
        self.v = GeomVertexWriter(self.vdata, "vertex")
        self.n = GeomVertexWriter(self.vdata, "normal")
        self.c = GeomVertexWriter(self.vdata, "color")
        self.t = GeomVertexWriter(self.vdata, "texcoord")
        self.tris = GeomTriangles(Geom.UHStatic)
        self.count = 0

    def vertex(self, p, n, uv, color=(1, 1, 1, 1)) -> int:
        self.v.addData3(*p); self.n.addData3(*n); self.t.addData2(*uv); self.c.addData4(*color)
        self.count += 1
        return self.count - 1

    def quad(self, a, b, c, d, n, uvs, color=(1, 1, 1, 1)) -> None:
        i = [self.vertex(p, n, uv, color) for p, uv in zip((a, b, c, d), uvs)]
        self.tris.addVertices(i[0], i[1], i[2]); self.tris.addVertices(i[0], i[2], i[3])

    def triangle(self, a, b, c, n, uvs, color=(1, 1, 1, 1)) -> None:
        i = [self.vertex(p, n, uv, color) for p, uv in zip((a, b, c), uvs)]
        self.tris.addVertices(*i)

    def node(self) -> NodePath:
        geom = Geom(self.vdata)
        geom.addPrimitive(self.tris)
        gn = GeomNode(self.name)
        gn.addGeom(geom)
        return NodePath(gn)


def prism(mb: MeshBuilder, polygon, base: float, top: float, tile: float = 4.0, roof=True, floor=False, color=(1, 1, 1, 1)):
    """Vertical prism from a CCW polygon (x, y) between z=base and z=top."""
    from saarthi.sim.bennett_replica import triangulate
    u = 0.0
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
        length = math.hypot(bx - ax, by - ay)
        if length < 1e-6:
            continue
        n = ((by - ay) / length, -(bx - ax) / length, 0.0)
        mb.quad((ax, ay, base), (bx, by, base), (bx, by, top), (ax, ay, top), n,
                [(u / tile, base / tile), ((u + length) / tile, base / tile), ((u + length) / tile, top / tile), (u / tile, top / tile)],
                color)
        u += length
    tris = triangulate(list(polygon))
    if roof:
        for t in tris:
            pts = [polygon[i] for i in t]
            mb.triangle(*[(x, y, top) for x, y in pts], (0, 0, 1), [(x / tile, y / tile) for x, y in pts], color)
    if floor:
        for t in tris:
            pts = [polygon[i] for i in reversed(t)]
            mb.triangle(*[(x, y, base) for x, y in pts], (0, 0, -1), [(x / tile, y / tile) for x, y in pts], color)


def cylinder(mb: MeshBuilder, cx, cy, radius, base, top, segments=16, tile=2.0, caps=True, color=(1, 1, 1, 1)):
    ring = [(cx + radius * math.cos(2 * math.pi * k / segments), cy + radius * math.sin(2 * math.pi * k / segments))
            for k in range(segments)]
    circ = 2 * math.pi * radius
    for k in range(segments):
        (ax, ay), (bx, by) = ring[k], ring[(k + 1) % segments]
        mid = 2 * math.pi * (k + 0.5) / segments
        n = (math.cos(mid), math.sin(mid), 0.0)
        u0, u1 = circ * k / segments / tile, circ * (k + 1) / segments / tile
        mb.quad((ax, ay, base), (bx, by, base), (bx, by, top), (ax, ay, top), n,
                [(u0, base / tile), (u1, base / tile), (u1, top / tile), (u0, top / tile)], color)
    if caps:
        for k in range(segments):
            (ax, ay), (bx, by) = ring[k], ring[(k + 1) % segments]
            mb.triangle((cx, cy, top), (ax, ay, top), (bx, by, top), (0, 0, 1), [(0.5, 0.5), (0, 0), (1, 0)], color)
            mb.triangle((cx, cy, base), (bx, by, base), (ax, ay, base), (0, 0, -1), [(0.5, 0.5), (1, 0), (0, 0)], color)


def box(mb: MeshBuilder, center, size, color=(1, 1, 1, 1), tile=1.0):
    cx, cy, cz = center
    sx, sy, sz = (s / 2 for s in size)
    poly = [(cx - sx, cy - sy), (cx + sx, cy - sy), (cx + sx, cy + sy), (cx - sx, cy + sy)]
    prism(mb, poly, cz - sz, cz + sz, tile=tile, roof=True, floor=True, color=color)


def ellipsoid(mb: MeshBuilder, center, radii, rings=8, segments=12, color=(1, 1, 1, 1)):
    cx, cy, cz = center
    rx, ry, rz = radii

    def point(i, j):
        th = math.pi * i / rings
        ph = 2 * math.pi * j / segments
        n = (math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th))
        return (cx + rx * n[0], cy + ry * n[1], cz + rz * n[2]), n

    for i in range(rings):
        for j in range(segments):
            (a, na), (b, nb), (c, nc), (d, nd) = point(i, j), point(i + 1, j), point(i + 1, j + 1), point(i, j + 1)
            ia = mb.vertex(a, na, (j / segments, i / rings), color)
            ib = mb.vertex(b, nb, (j / segments, (i + 1) / rings), color)
            ic = mb.vertex(c, nc, ((j + 1) / segments, (i + 1) / rings), color)
            idd = mb.vertex(d, nd, ((j + 1) / segments, i / rings), color)
            mb.tris.addVertices(ia, ib, ic)
            mb.tris.addVertices(ia, ic, idd)
