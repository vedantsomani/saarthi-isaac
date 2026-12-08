"""Deterministic architectural detail manifest, in Unreal centimetres.

Detail is batched by material by the editor builder. `with_scenery` adds substantial
detail solids to reference contact and navigation-camera geometry. These are original
presentation environments, not surveyed sites or validated perception benchmarks.
"""
import math
import random

SCENE_VERSION = 3

PALETTE = {
    "ivory": ((0.63, 0.59, 0.49), .78, 0.),
    "charcoal": ((.045, .055, .065), .55, .15),
    "glass": ((.035, .10, .14), .12, .5),
    "metal": ((.12, .15, .17), .3, .8),
    "timber": ((.19, .095, .035), .7, 0.),
    "white": ((.75, .76, .69), .65, 0.),
    "yellow": ((.8, .48, .045), .68, 0.),
    "terracotta": ((.39, .16, .09), .85, 0.),
    "water": ((.018, .15, .19), .13, .45),
    "sand": ((.63, .49, .28), .95, 0.),
    "leaf": ((.07, .19, .035), .85, 0.),
    "solar": ((.018, .045, .09), .2, .4),
}


def details(manifest):
    boxes = []

    def box(kind, x, y, z, sx, sy, sz, yaw=0):
        boxes.append({"kind": kind, "center": [x, y, z], "size": [sx, sy, sz], "yaw": yaw})

    if manifest["world"] == "foothills":
        for solid in manifest["solids"]:
            if solid["type"] != "prism" or solid["top_cm"] < 300:
                continue
            pts,top = solid["points"],solid["top_cm"]
            cx,cy = (sum(p[k] for p in pts)/len(pts) for k in (0,1))
            for (ax,ay),(bx,by) in zip(pts,pts[1:]+pts[:1]):
                length = math.hypot(bx-ax,by-ay)
                nx,ny = (by-ay)/length,-(bx-ax)/length
                if nx*((ax+bx)/2-cx)+ny*((ay+by)/2-cy)<0:
                    nx,ny = -nx,-ny
                yaw = math.degrees(math.atan2(by-ay,bx-ax))
                box("ivory",(ax+bx)/2,(ay+by)/2,top+35,length,22,70,yaw)
                bays = max(1,int(length/320))
                for level in range(max(1,int(top/320))):
                    for k in range(bays):
                        f=(k+.5)/bays
                        x,y = ax+(bx-ax)*f+nx*9,ay+(by-ay)*f+ny*9
                        z = level*320+170
                        box("charcoal",x,y,z,146,20,166,yaw)
                        box("glass",x+nx*11,y+ny*11,z,123,9,145,yaw)
                        box("ivory",x+nx*40,y+ny*40,z+90,172,100,12,yaw)
                        box("timber",x+nx*18,y+ny*18,z,6,10,146,yaw)
                        if level==0 and solid["name"].startswith("market"):
                            box("terracotta",x+nx*115,y+ny*115,290,300,245,18,yaw)
                # Ground entrance on one frontage, with a recessed dark door and threshold.
                if ax==pts[0][0] and ay==pts[0][1]:
                    x,y=(ax+bx)/2+nx*15,(ay+by)/2+ny*15
                    box("timber",x,y,110,95,16,220,yaw)
                    box("ivory",x+nx*45,y+ny*45,10,140,110,20,yaw)
            box("charcoal",cx,cy,top+55,105,105,110)
            box("solar",cx+190,cy,top+30,220,125,12)

    # Roof slabs, parapets, recessed window bands, aluminium mullions and sunshades.
    for solid in manifest["solids"]:
        if manifest["world"] == "foothills":
            continue
        if solid["type"] != "prism" or solid["top_cm"] < 650 or solid["base_cm"] > 10:
            continue
        points, top = solid["points"], solid["top_cm"]
        if len(points) < 3:
            continue
        for (ax, ay), (bx, by) in zip(points, points[1:] + points[:1]):
            length = math.hypot(bx-ax, by-ay)
            if length < 250:
                continue
            yaw = math.degrees(math.atan2(by-ay, bx-ax))
            nx, ny = (by-ay)/length, -(bx-ax)/length
            # Determine the outward normal irrespective of polygon winding.
            cx = sum(p[0] for p in points)/len(points)
            cy = sum(p[1] for p in points)/len(points)
            if nx*((ax+bx)/2-cx) + ny*((ay+by)/2-cy) < 0:
                nx, ny = -nx, -ny
            mx, my = (ax+bx)/2, (ay+by)/2
            box("ivory", mx, my, top+35, length+18, 28, 70, yaw)
            for z in range(100, int(top)-180, 340):
                box("glass", mx+nx*8, my+ny*8, z+100, length-80, 14, 180, yaw)
                box("ivory", mx+nx*32, my+ny*32, z+210, length+10, 85, 14, yaw)
                for k in range(1, max(2, int(length/180))):
                    f = k/max(2, int(length/180))
                    box("metal", ax+(bx-ax)*f+nx*20, ay+(by-ay)*f+ny*20,
                        z+100, 6, 14, 186, yaw)
        cx = sum(p[0] for p in points)/len(points)
        cy = sum(p[1] for p in points)/len(points)
        # Modest rooftop equipment; deterministic and bounded per building.
        box("charcoal", cx, cy, top+35, 180, 150, 70)
        for j in range(3):
            box("solar", cx+300, cy+(j-1)*140, top+55, 240, 120, 12, 0)

    roads = [s for s in manifest["surfaces"] if s["type"] == "polyline"]
    for road in roads:
        width = road["width_cm"]
        for (ax, ay), (bx, by) in zip(road["points"], road["points"][1:]):
            length = math.hypot(bx-ax, by-ay)
            if length < 1:
                continue
            tx, ty = (bx-ax)/length, (by-ay)/length
            nx, ny, yaw = -ty, tx, math.degrees(math.atan2(ty, tx))
            for side in (-1, 1):
                box("ivory", (ax+bx)/2+nx*side*(width/2+18),
                    (ay+by)/2+ny*side*(width/2+18), 10, length, 30, 20, yaw)
            for d in range(120, int(length)-150, 800):
                box("white", ax+tx*d, ay+ty*d, 5, 350, 12, 2, yaw)
            for d in range(400, int(length)-400, 2400):
                # Twin streetlights, with an emissive face but no costly point-light shadows.
                for side in (-1, 1):
                    x, y = ax+tx*d+nx*side*(width/2+130), ay+ty*d+ny*side*(width/2+130)
                    box("metal", x, y, 300, 12, 12, 600)
                    box("metal", x-nx*side*80, y-ny*side*80, 590, 180, 12, 12, yaw+90)
                    box("white", x-nx*side*140, y-ny*side*140, 584, 65, 28, 8, yaw+90)
                    # Slatted bench along the promenade/sidewalk.
                    for slat in range(4):
                        box("timber", x+tx*250+nx*slat*12, y+ty*250+ny*slat*12,
                            44, 180, 9, 8, yaw)
                    for foot in (-65, 65):
                        box("metal", x+tx*(250+foot)+nx*18, y+ty*(250+foot)+ny*18,
                            20, 8, 44, 40, yaw)
    if manifest["world"] == "coastal":
        box("sand", 0, 8000, -8, 90000, 6500, 12)
        box("water", 0, 175000, -18, 400000, 330000, 10)
    return {"version": SCENE_VERSION, "boxes": boxes,
            "palette": PALETTE, "style": {"bennett": "campus", "test_range": "industrial",
                                          "coastal": "coastal", "indoor": "interior", "foothills":"foothill town"}[manifest["world"]]}


def leaf_triangles(palm=False, seed=17):
    """Leaf silhouettes, not a solid ellipsoid. Unit crown lies inside its proxy cylinder."""
    rng = random.Random(seed)
    triangles = []
    if palm:
        for frond in range(12):
            angle = frond*math.tau/12
            for j in range(1, 17):
                r = j/19
                z = .82 - .55*r*r
                for side in (-1, 1):
                    a = (r*math.cos(angle), r*math.sin(angle), z)
                    b = ((r+.10)*math.cos(angle), (r+.10)*math.sin(angle), z-.04)
                    c = (r*math.cos(angle)-side*.17*math.sin(angle),
                         r*math.sin(angle)+side*.17*math.cos(angle), z-.09)
                    triangles.append((a,b,c))
    else:
        for _ in range(650):
            phi, u = rng.random()*math.tau, rng.uniform(-1, 1)
            radius = rng.uniform(.4, .86)
            r = math.sqrt(1-u*u)*radius
            x,y,z = r*math.cos(phi), r*math.sin(phi), .5 + u*.43
            length, width = rng.uniform(.08,.15), rng.uniform(.025,.055)
            angle = rng.random()*math.tau
            dx,dy = length*math.cos(angle),length*math.sin(angle)
            wx,wy = -width*math.sin(angle),width*math.cos(angle)
            a,b,c,d = (x-dx,y-dy,z), (x+wx,y+wy,z+.018), (x+dx,y+dy,z-.025), (x-wx,y-wy,z+.018)
            triangles.extend(((a,b,c),(a,c,d)))
    return triangles
