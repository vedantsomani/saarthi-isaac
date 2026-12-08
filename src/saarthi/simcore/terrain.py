"""Triangulated, metre-scale terrain shared by contact, range sensors and renderers."""
from dataclasses import dataclass
import math


def normal(tri):
    a, b, c = tri
    u, v = [b[k]-a[k] for k in range(3)], [c[k]-a[k] for k in range(3)]
    n = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
    length = math.sqrt(sum(x*x for x in n))
    return tuple(x/length for x in n)


@dataclass(frozen=True)
class HeightField:
    x0: float
    y0: float
    spacing: float
    heights: tuple[tuple[float, ...], ...]  # [north row][east column]
    material: str = "grass"

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.x0, self.y0, self.spacing)) or self.spacing <= 0:
            raise ValueError("Terrain coordinates and positive spacing must be finite")
        if len(self.heights) < 2 or len(self.heights[0]) < 2:
            raise ValueError("Terrain requires at least 2 x 2 samples")
        if any(len(row) != len(self.heights[0]) or any(not math.isfinite(h) or h < 0 for h in row)
               for row in self.heights):
            raise ValueError("Terrain must be rectangular, finite and above the ground plane")

    def cell_triangles(self, i, j):
        def p(dx, dy):
            return (self.x0+(i+dx)*self.spacing, self.y0+(j+dy)*self.spacing, self.heights[j+dy][i+dx])
        a,b,c,d = p(0,0),p(1,0),p(1,1),p(0,1)
        return ((a,b,c), (a,c,d))

    def triangles(self):
        for j in range(len(self.heights)-1):
            for i in range(len(self.heights[0])-1):
                yield from self.cell_triangles(i,j)

    def vertex_normals(self):
        """Smooth visual normals; contact still uses the exact triangle planes."""
        result = []
        for j,row in enumerate(self.heights):
            normals = []
            for i in range(len(row)):
                il,ir = max(0,i-1),min(len(row)-1,i+1)
                jb,jt = max(0,j-1),min(len(self.heights)-1,j+1)
                dx = (row[ir]-row[il])/((ir-il)*self.spacing)
                dy = (self.heights[jt][i]-self.heights[jb][i])/((jt-jb)*self.spacing)
                length = math.sqrt(dx*dx+dy*dy+1.)
                normals.append((-dx/length,-dy/length,1./length))
            result.append(normals)
        return result

    def height(self, x, y):
        u,v = (x-self.x0)/self.spacing, (y-self.y0)/self.spacing
        nx,ny = len(self.heights[0])-1,len(self.heights)-1
        if not (0 <= u <= nx and 0 <= v <= ny):
            return 0.0
        i,j = min(int(u),nx-1),min(int(v),ny-1)
        fx,fy = u-i,v-j
        a,b = self.heights[j][i:i+2]
        d,c = self.heights[j+1][i:i+2]
        return a+(b-a)*fx+(c-b)*fy if fx >= fy else a+(c-d)*fx+(d-a)*fy

    def sphere_contact(self, x, y, z, radius):
        # Closest triangle feature: plane projection if inside, otherwise nearest edge.
        # Search neighboring cells as well, so ridges are contacted before the centre crosses them.
        imin = max(0, math.floor((x-radius-self.x0)/self.spacing))
        imax = min(len(self.heights[0])-2, math.floor((x+radius-self.x0)/self.spacing))
        jmin = max(0, math.floor((y-radius-self.y0)/self.spacing))
        jmax = min(len(self.heights)-2, math.floor((y+radius-self.y0)/self.spacing))
        best = None
        p = (x,y,z)
        for j in range(jmin,jmax+1):
            for i in range(imin,imax+1):
                maximum = max(self.heights[j][i:i+2]+self.heights[j+1][i:i+2])
                if maximum == 0 or z-radius > maximum:
                    continue
                for tri in self.cell_triangles(i,j):
                    n = normal(tri)
                    signed = sum((p[k]-tri[0][k])*n[k] for k in range(3))
                    q = tuple(p[k]-signed*n[k] for k in range(3))
                    inside = all(sum(((b[(k+1)%3]-a[(k+1)%3])*(q[(k+2)%3]-a[(k+2)%3])
                                      -(b[(k+2)%3]-a[(k+2)%3])*(q[(k+1)%3]-a[(k+1)%3]))*n[k]
                                     for k in range(3)) >= -1e-8
                                 for a,b in zip(tri,tri[1:]+tri[:1]))
                    if inside:
                        depth, direction = radius-signed,n
                    else:
                        distance, direction = math.inf,n
                        for a,b in zip(tri,tri[1:]+tri[:1]):
                            edge = tuple(b[k]-a[k] for k in range(3))
                            t = max(0., min(1., sum((p[k]-a[k])*edge[k] for k in range(3))/sum(v*v for v in edge)))
                            delta = tuple(p[k]-a[k]-t*edge[k] for k in range(3))
                            length = math.sqrt(sum(v*v for v in delta))
                            if length < distance:
                                distance = length
                                direction = tuple(v/length for v in delta) if length > 1e-10 else n
                        depth = radius-distance
                    if depth > 0 and (best is None or depth > best[0]):
                        best = depth,direction
        return best
