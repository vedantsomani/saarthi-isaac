"""Bennett campus reconstruction from a scaled official plan and exterior photos.

Pure plan/mesh routines work without Kit. USD authoring imports pxr lazily.
Published-map tracing and estimated storey heights are not a survey accuracy claim.
"""
from __future__ import annotations

import hashlib
import json
import math
import random
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PLAN = ROOT / "configs/bennett_replica.json"


def signed_area(polygon):
    return sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(polygon,polygon[1:]+polygon[:1])) / 2


def point_inside(point, polygon):
    x,y = point
    inside = False
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        if (a[1] > y) != (b[1] > y) and x < (b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            inside = not inside
    return inside


def triangulate(polygon):
    """Ear clipping for simple CCW polygons; retain concave courtyard outlines."""
    if len(polygon) < 3 or signed_area(polygon) <= 0:
        raise ValueError("Expected nondegenerate CCW polygon")
    def cross(a,b,c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    indices = list(range(len(polygon)))
    result = []
    while len(indices) > 3:
        for k,i in enumerate(indices):
            previous, following = indices[k-1], indices[(k+1)%len(indices)]
            a,b,c = polygon[previous],polygon[i],polygon[following]
            if cross(a,b,c) <= 1e-9:
                continue
            if any(min(cross(a,b,polygon[j]),cross(b,c,polygon[j]),cross(c,a,polygon[j])) >= -1e-9
                   for j in indices if j not in (previous,i,following)):
                continue
            result.append((previous,i,following))
            indices.pop(k)
            break
        else:
            raise ValueError("Invalid or self-intersecting campus polygon")
    result.append(tuple(indices))
    return result


def load_plan(path=PLAN):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    scale = data["scale_bar"]["metres"] / data["scale_bar"]["pixels"]
    origin = data["origin_pixel"]
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("Plan scale must be positive")
    def convert(points):
        result = [((x-origin[0])*scale, (origin[1]-y)*scale) for x,y in points]
        return result if signed_area(result) > 0 else result[::-1]
    data["metres_per_trace_pixel"] = scale
    data["boundary_m"] = convert(data["boundary"])
    for item in data["buildings"]:
        item["polygon_m"] = convert(item["footprint"])
        triangulate(item["polygon_m"])
    for item in data["grounds"]:
        item["polygon_m"] = convert(item["polygon"])
    for item in data["roads"]:
        item["points_m"] = [((x-origin[0])*scale, (origin[1]-y)*scale) for x,y in item["points"]]
    return data


def extruded_polygon(polygon, height, base=0, tile_m=2):
    """Outward wall quads and triangulated roof; one UV metre scale everywhere."""
    if height <= 0 or tile_m <= 0:
        raise ValueError("Positive extrusion and tile scale required")
    points,counts,indices,normals,uv = [],[],[],[],[]
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        dx,dy = b[0]-a[0],b[1]-a[1]
        length = math.hypot(dx,dy)
        offset = len(points)
        points += [(a[0],a[1],base),(b[0],b[1],base),(b[0],b[1],base+height),(a[0],a[1],base+height)]
        normals += [(dy/length,-dx/length,0)]*4
        uv += [(0,0),(length/tile_m,0),(length/tile_m,height/tile_m),(0,height/tile_m)]
        counts.append(4); indices += list(range(offset,offset+4))
    for triangle in triangulate(polygon):
        offset = len(points)
        points += [(polygon[i][0],polygon[i][1],base+height) for i in triangle]
        uv += [(polygon[i][0]/tile_m,polygon[i][1]/tile_m) for i in triangle]
        normals += [(0,0,1)]*3
        counts.append(3); indices += list(range(offset,offset+3))
    return points,counts,indices,normals,uv


def _boxes(stage, path, specs, material):
    """Batch rotated detail boxes by material to keep campus draw calls bounded."""
    from .realism import _mesh
    from .visual_assets import box_mesh
    points,counts,indices,normals,uv = [],[],[],[],[]
    for size,center,yaw in specs:
        p,c,i,n,t = box_mesh(size, tile_m=2)
        co,si = math.cos(yaw),math.sin(yaw)
        def rotate(v): return (v[0]*co-v[1]*si,v[0]*si+v[1]*co,v[2])
        offset = len(points)
        points += [tuple(v+o for v,o in zip(rotate(q),center)) for q in p]
        counts += c; indices += [j+offset for j in i]
        normals += [rotate(q) for q in n]; uv += t
    if points:
        return _mesh(stage,path,(points,counts,indices,normals,uv),material)


def _edge_specs(a,b,width,height,z,offset=0):
    dx,dy = b[0]-a[0],b[1]-a[1]
    length = math.hypot(dx,dy)
    return ((length,width,height),((a[0]+b[0])/2+dy/length*offset,
                                   (a[1]+b[1])/2-dx/length*offset,z),math.atan2(dy,dx))


def _building(stage, root, building, materials, collision):
    from pxr import UsdPhysics
    from .realism import _mesh
    polygon,height,profile = building["polygon_m"],building["height_m"],building["profile"]
    path = root + "/Buildings/" + building["id"]
    body = _mesh(stage,path+"/Structure",extruded_polygon(polygon,height),materials["plaster"])
    body.GetPrim().SetCustomDataByKey("buildingLabel", building["label"])
    body.GetPrim().SetCustomDataByKey("heightSource", "ESTIMATED_FROM_VISIBLE_STOREYS")
    if collision:
        UsdPhysics.CollisionAPI.Apply(body.GetPrim())
        body.GetPrim().SetCustomDataByKey("presentationOnly",False)
    panes, frames, trim, accents, rooftop = [],[],[],[],[]
    pitch = 3.2 if profile == "hostel" else 4.2
    floor_pitch = height/building["floors"]
    for edge,(a,b) in enumerate(zip(polygon,polygon[1:]+polygon[:1])):
        dx,dy = b[0]-a[0],b[1]-a[1]; length = math.hypot(dx,dy)
        yaw = math.atan2(dy,dx); nx,ny = dy/length,-dx/length
        bays = max(1,int(length/pitch)); spacing = length/bays
        for floor in range(building["floors"]):
            z = (floor+.55)*floor_pitch
            for bay in range(bays):
                fraction = (bay+.5)/bays
                center = (a[0]+dx*fraction+nx*.05,a[1]+dy*fraction+ny*.05,z)
                glass = profile in {"academic_glass","sports","cafe"}
                pane_width = spacing*.94 if glass else min(1.35,spacing*.6)
                pane_height = floor_pitch*.89 if glass else 1.65
                panes.append(((pane_width,.10,pane_height),center,yaw))
                frames.append(((.055,.13,pane_height+.12),center,yaw))
                if glass:
                    frames.append(((pane_width,.13,.06),(center[0],center[1],z-pane_height/2),yaw))
                if profile == "hostel" and floor == 2 and bay%9 == 4:
                    accents.append(((spacing*.84,.12,floor_pitch*.88),center,yaw))
            if profile != "hostel":
                trim.append(_edge_specs(a,b,.19,.16,(floor+1)*floor_pitch,.10))
        trim.append(_edge_specs(a,b,.28,.75,height+.35))
        if profile == "academic_glass":
            for bay in range(max(2,int(length/14))+1):
                fraction = bay/max(2,int(length/14))
                framespec = ((1.1,1.0,height+.8),(a[0]+dx*fraction+nx*.55,a[1]+dy*fraction+ny*.55,(height+.8)/2),yaw)
                trim.append(framespec)
            trim.append(_edge_specs(a,b,1.8,.6,height+.15,.45))
        if profile == "academic_windows":
            for bay in range(bays+1):
                fraction = bay/bays
                trim.append(((.28,.75,floor_pitch*1.3),(a[0]+dx*fraction+nx*.35,a[1]+dy*fraction+ny*.35,floor_pitch*.65),yaw))
    _boxes(stage,path+"/BlueGlass",panes,materials["blueglass"])
    _boxes(stage,path+"/Mullions",frames,materials["metal"])
    _boxes(stage,path+"/PortalsAndParapets",trim,materials["plaster"])
    _boxes(stage,path+"/ColoredHostelPanels",accents,materials["accent"])
    center = tuple(sum(p[i] for p in polygon)/len(polygon) for i in (0,1))
    # Place rooftop service boxes only inside the footprint, away from courtyards.
    for x,y in polygon[::3]:
        p = (x*.75+center[0]*.25,y*.75+center[1]*.25)
        if point_inside(p,polygon):
            rooftop.append(((2.5,1.8,1.0),(*p,height+.5),0))
    _boxes(stage,path+"/RoofServices",rooftop,materials["metal"])


def _ring(stage,path,inner,outer,center,material):
    from .realism import _mesh
    points,counts,indices,normals,uv = [],[],[],[],[]
    for i in range(96):
        offset = len(points)
        for radius,angle in ((inner,i),(outer,i),(outer,i+1),(inner,i+1)):
            theta=angle*math.tau/96
            p=(center[0]+radius*math.cos(theta),center[1]+radius*math.sin(theta),center[2])
            points.append(p); uv.append((p[0]/2,p[1]/2));normals.append((0,0,1))
        counts.append(4);indices+=list(range(offset,offset+4))
    return _mesh(stage,path,(points,counts,indices,normals,uv),material)


def _nameplates(stage,root,plan,output_dir):
    """Generate sharp block labels from the plan; keep raster assets out of Git."""
    from PIL import Image,ImageDraw,ImageFont
    from .realism import _material,_mesh
    output_dir.mkdir(parents=True,exist_ok=True)
    font_paths=(Path("C:/Windows/Fonts/segoeuib.ttf"),Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"))
    font_path=next((p for p in font_paths if p.exists()),None)
    font=ImageFont.truetype(str(font_path),62) if font_path else ImageFont.load_default(size=62)
    hashes={}
    for building in plan["buildings"]:
        label=building["id"].replace("Block_","").replace("_"," / ")
        image=Image.new("RGB",(1024,192),(17,43,67));draw=ImageDraw.Draw(image)
        box=draw.textbbox((0,0),label,font=font)
        draw.text(((1024-box[2])/2,(192-(box[3]-box[1]))/2-box[1]),label,font=font,fill=(242,239,225))
        file=output_dir/(building["id"]+".png");image.save(file)
        hashes[file.name]=hashlib.sha256(file.read_bytes()).hexdigest()
        path=root+"/Labels/"+building["id"]
        material=_material(stage,path+"/Material",(1,1,1),.8,maps={"albedo":file})
        polygon=building["polygon_m"]
        a,b=max(zip(polygon,polygon[1:]+polygon[:1]),key=lambda ab:math.dist(*ab))
        dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy);nx,ny=dy/length,-dx/length
        center=((a[0]+b[0])/2+nx*.20,(a[1]+b[1])/2+ny*.20,3.3)
        width=min(6,length*.7);height=width*192/1024
        points=[(center[0]+dx/length*u,center[1]+dy/length*u,center[2]+v)
                for u,v in ((-width/2,-height/2),(width/2,-height/2),(width/2,height/2),(-width/2,height/2))]
        _mesh(stage,path+"/Sign",(points,[4],[0,1,2,3],[(nx,ny,0)]*4,[(0,0),(1,0),(1,1),(0,1)]),material)
    return hashes


def leaf_crown(seed, radius=2.6, leaves=2400):
    """Dense individually oriented leaves with a porous silhouette, shared by instances."""
    rng=random.Random(seed)
    points,counts,indices,normals,colors=[],[],[],[],[]
    for _ in range(leaves):
        z=rng.uniform(-.95,.98);angle=rng.uniform(0,math.tau)
        nx,ny=math.sqrt(1-z*z)*math.cos(angle),math.sqrt(1-z*z)*math.sin(angle)
        distance=radius*rng.uniform(.48,1.10)
        center=(nx*distance,ny*distance,z*distance*.85)
        tangent=(-math.sin(angle),math.cos(angle),0)
        bitangent=(-z*math.cos(angle),-z*math.sin(angle),math.sqrt(1-z*z))
        length,width=rng.uniform(.13,.25),rng.uniform(.05,.095)
        offset=len(points)
        for u,v in ((-length,0),(0,-width),(length,0),(0,width)):
            points.append(tuple(center[i]+tangent[i]*u+bitangent[i]*v for i in range(3)))
        counts.append(4);indices+=list(range(offset,offset+4));normals += [(nx,ny,z)]*4
        shade=rng.uniform(.7,1.25);colors += [(.07*shade,.16*shade,.025*shade)]*4
    return points,counts,indices,normals,[],colors


def create_bennett_replica(stage, *, output_dir=None, texture_size=1024, collision=False):
    """Author the public-reference campus in SI/Z-up, anchored at Zero Point Circle."""
    from pxr import Gf, UsdGeom, UsdLux, UsdShade, UsdPhysics
    from .realism import _material, _mesh, _box
    from .visual_assets import ensure_textures, foliage_mesh, asset_hashes
    plan=load_plan(); root="/World/BennettReplica"
    output_dir=Path(output_dir or ROOT/"logs/bennett_replica")
    textures=ensure_textures(output_dir/"textures",size=texture_size)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z);UsdGeom.SetStageMetersPerUnit(stage,1)
    UsdGeom.Xform.Define(stage,root)
    materials={name:_material(stage,root+"/Looks/"+name,(1,1,1),.8,maps=maps)
               for name,maps in textures.items() if name != "sky"}
    for name,color,roughness,metallic in (
        ("plaster",(.78,.77,.72),.69,0),("blueglass",(.018,.09,.17),.16,.25),
        ("metal",(.18,.20,.22),.45,.6),("accent",(.58,.20,.075),.75,0),
        ("paint",(.86,.85,.79),.75,0),("leaf",(.12,.21,.055),.86,0)):
        materials[name]=_material(stage,root+"/Looks/"+name,color,roughness,metallic)
    _box(stage,root+"/SurroundingGround",(1200,1200,.15),(0,0,-.105),materials["grass"])
    campus=_mesh(stage,root+"/CampusBoundarySurface",extruded_polygon(plan["boundary_m"],.04,-.04,3),materials["grass"])
    if collision: UsdPhysics.CollisionAPI.Apply(campus.GetPrim())
    for building in plan["buildings"]: _building(stage,root,building,materials,collision)
    signage_hashes=_nameplates(stage,root,plan,output_dir/"signage")
    road_specs,curbs,dashes,walks,trees,lamps=[],[],[],[],[],[]
    footprints=[x["polygon_m"] for x in plan["buildings"]]
    for road in plan["roads"]:
        width=road["width_m"]
        for a,b in zip(road["points_m"],road["points_m"][1:]):
            dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy);yaw=math.atan2(dy,dx)
            nx,ny=dy/length,-dx/length
            road_specs.append(_edge_specs(a,b,width,.08,.035))
            for side in (-1,1):
                curbs.append(_edge_specs(a,b,.24,.20,.1,side*(width/2+.1)))
                walks.append(_edge_specs(a,b,1.65,.08,.07,side*(width/2+1.05)))
            for step in range(6,int(length)-3,12):
                f=step/length
                dashes.append(((4,.12,.006),(a[0]+dx*f,a[1]+dy*f,.081),yaw))
            for step in range(12,int(length)-8,19):
                f=step/length
                for side in (-1,1):
                    p=(a[0]+dx*f+nx*side*(width/2+3.0),a[1]+dy*f+ny*side*(width/2+3.0))
                    if point_inside(p,plan["boundary_m"]) and not any(point_inside(p,x) for x in footprints):
                        trees.append(p)
                lamps.append((a[0]+dx*f+nx*(width/2+1),a[1]+dy*f+ny*(width/2+1)))
    _boxes(stage,root+"/Roads/Asphalt",road_specs,materials["asphalt"])
    _boxes(stage,root+"/Roads/Curbs",curbs,materials["plaster"])
    _boxes(stage,root+"/Roads/Footpaths",walks,materials["pavers"])
    _boxes(stage,root+"/Roads/LaneMarkings",dashes,materials["paint"])
    _ring(stage,root+"/ZeroPointCircle/Road",4.7,11.8,(0,0,.085),materials["asphalt"])
    _ring(stage,root+"/ZeroPointCircle/Curb",4.5,4.85,(0,0,.12),materials["plaster"])
    _ring(stage,root+"/ZeroPointCircle/Garden",0,4.5,(0,0,.14),materials["grass"])
    for ground in plan["grounds"]:
        polygon=ground["polygon_m"];path=root+"/Grounds/"+ground["id"]
        material=materials["pavers" if ground["kind"]=="parking" else "grass"]
        _mesh(stage,path+"/Surface",extruded_polygon(polygon,.025,.08,3),material)
        if ground["kind"]=="football":
            inset=[]
            center=tuple(sum(p[i] for p in polygon)/4 for i in (0,1))
            inset=[(center[0]+(p[0]-center[0])*.90,center[1]+(p[1]-center[1])*.90) for p in polygon]
            lines=[_edge_specs(a,b,.14,.006,.115) for a,b in zip(inset,inset[1:]+inset[:1])]
            short=0 if math.dist(inset[0],inset[1])<math.dist(inset[1],inset[2]) else 1
            long=(short+1)%4
            a=tuple((inset[long][i]+inset[(long+1)%4][i])/2 for i in (0,1))
            b=tuple((inset[(long+2)%4][i]+inset[(long+3)%4][i])/2 for i in (0,1))
            lines.append(_edge_specs(a,b,.14,.006,.115))
            _boxes(stage,path+"/PitchLines",lines,materials["paint"])
            _ring(stage,path+"/CentreCircle",8.9,9.05,(*center,.115),materials["paint"])
            ends=((inset[short],inset[(short+1)%4]),(inset[(short+2)%4],inset[(short+3)%4]))
            for end,(a,b) in enumerate(ends):
                dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy);yaw=math.atan2(dy,dx)
                midpoint=((a[0]+b[0])/2,(a[1]+b[1])/2)
                forward=(center[0]-midpoint[0],center[1]-midpoint[1])
                magnitude=math.hypot(*forward);forward=tuple(v/magnitude for v in forward)
                areas=[]
                for half_width,depth in ((20.16,16.5),(9.16,5.5)):
                    corners=[(midpoint[0]+dx/length*u+forward[0]*v,midpoint[1]+dy/length*u+forward[1]*v)
                             for u,v in ((-half_width,0),(-half_width,depth),(half_width,depth),(half_width,0))]
                    areas += [_edge_specs(p,q,.14,.006,.115) for p,q in zip(corners,corners[1:])]
                _boxes(stage,path+f"/PenaltyAreas{end}",areas,materials["paint"])
                goals=[((7.32,.10,.10),(*midpoint,2.44),yaw)]
                for side in (-1,1):
                    goals.append(((.10,.10,2.44),(midpoint[0]+side*3.66*dx/length,midpoint[1]+side*3.66*dy/length,1.22),0))
                _boxes(stage,path+f"/Goal{end}",goals,materials["paint"])
        if ground["kind"]=="parking":
            a,b=polygon[0],polygon[1];dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy);yaw=math.atan2(dy,dx)
            lines=[((.10,5,.006),(a[0]+dx*f+dy/length*3,a[1]+dy*f-dx/length*3,.115),yaw)
                   for f in [i/max(1,int(length/2.6)) for i in range(int(length/2.6)+1)]]
            _boxes(stage,path+"/ParkingLines",lines,materials["paint"])
    prototype=UsdGeom.Xform.Define(stage,root+"/TreePrototype")
    trunk=UsdGeom.Cylinder.Define(stage,str(prototype.GetPath())+"/Trunk")
    trunk.CreateRadiusAttr(.18);trunk.CreateHeightAttr(4);trunk.CreateAxisAttr("Z")
    trunk.AddTranslateOp().Set(Gf.Vec3d(0,0,2))
    UsdShade.MaterialBindingAPI.Apply(trunk.GetPrim()).Bind(materials["wood"])
    for i,(dx,dy,z,radius) in enumerate(((0,0,5,2.6),(-1.1,.3,4.5,2.2),(1.1,-.4,4.7,2.1))):
        crown=_mesh(stage,str(prototype.GetPath())+f"/Leaves{i}",leaf_crown(29+i,radius),materials["leaf"])
        crown.AddTranslateOp().Set(Gf.Vec3d(dx,dy,z))
    # Instances reference a visible prototype parked outside the campus; avoid inherited invisibility.
    prototype.AddTranslateOp().Set(Gf.Vec3d(900,900,0))
    for i,p in enumerate(trees):
        tree=UsdGeom.Xform.Define(stage,root+f"/Trees/Tree{i:03d}")
        tree.GetPrim().GetReferences().AddInternalReference(str(prototype.GetPath()))
        tree.GetPrim().SetInstanceable(True)
        # Override the prototype's translation op with the instance placement.
        UsdGeom.Xformable(tree).GetOrderedXformOps()[0].Set(Gf.Vec3d(*p,0))
    lamp_parts=[]
    for x,y in lamps:
        lamp_parts += [((.12,.12,6),(x,y,3),0),((1.1,.3,.16),(x+.45,y,6),0)]
    _boxes(stage,root+"/Roads/LampPosts",lamp_parts,materials["metal"])
    # Campus perimeter wall and rails follow the published boundary, not an invented rectangle.
    fence=[_edge_specs(a,b,.14,1.7,.85) for a,b in zip(plan["boundary_m"],plan["boundary_m"][1:]+plan["boundary_m"][:1])]
    _boxes(stage,root+"/BoundaryWall",fence,materials["plaster"])
    dome=UsdLux.DomeLight.Define(stage,root+"/Sky")
    dome.CreateTextureFileAttr(str(textures["sky"]["albedo"].resolve()));dome.CreateTextureFormatAttr("latlong");dome.CreateIntensityAttr(900)
    sun=UsdLux.DistantLight.Define(stage,root+"/Sun");sun.CreateIntensityAttr(2800);sun.CreateAngleAttr(1.1)
    sun.CreateColorAttr(Gf.Vec3f(1,.96,.9));sun.AddRotateXYZOp().Set(Gf.Vec3f(35,-24,-32))
    metadata={"schema_version":1,"style":"bennett_replica","source_url":plan["source_url"],"source_page":19,
              "plan_sha256":hashlib.sha256(PLAN.read_bytes()).hexdigest(),"building_groups":len(plan["buildings"]),
              "building_labels":[b["label"] for b in plan["buildings"]],"tree_instances":len(trees),
              "texture_size":texture_size,"texture_sha256":asset_hashes(textures),"signage_sha256":signage_hashes,
              "coordinate_origin":"ZERO_POINT_CIRCLE_LOCAL_METRES_NORTH_POSITIVE_Y",
              "geometry_status":"MANUALLY_TRACED_OFFICIAL_2024_PLAN",
              "height_status":plan["height_status"],"exact_replica_verified":False,"collision_authored":collision}
    output_dir.mkdir(parents=True,exist_ok=True)
    (output_dir/"reconstruction.json").write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8")
    return metadata
