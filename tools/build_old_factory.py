"""Build an original, deterministic, metre-scale factory set in local Blender.

Run with Blender's own Python, never the simulator interpreter. Generated models,
renders, and receipts live in ignored logs/old_factory_blender. This is a visual
environment, not surveyed reconstruction or physics/mission acceptance evidence.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import random
import struct
import sys
import time

import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[1]
RNG = random.Random(47)
OUT = ROOT / "logs" / "old_factory_blender"
COLLECTIONS = {}


def collection(name):
    if name not in COLLECTIONS:
        group = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(group)
        COLLECTIONS[name] = group
    return COLLECTIONS[name]


def move(obj, group):
    for old in list(obj.users_collection):
        old.objects.unlink(obj)
    collection(group).objects.link(obj)
    return obj


def material(name, color, metallic=0, roughness=.6):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    mat.diffuse_color = (*color, 1)
    return mat


def weathered(name, colors, scale=3, metallic=0, roughness=.8, bump=.06):
    mat = material(name, colors[0], metallic, roughness)
    nt = mat.node_tree
    nodes, links = nt.nodes, nt.links
    coord = nodes.new("ShaderNodeNewGeometry")
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = 5
    noise.inputs["Roughness"].default_value = .72
    links.new(coord.outputs["Position"], noise.inputs["Vector"])
    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = .27
    ramp.color_ramp.elements[0].color = (*colors[0], 1)
    ramp.color_ramp.elements[1].position = .74
    ramp.color_ramp.elements[1].color = (*colors[1], 1)
    links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], nodes.get("Principled BSDF").inputs["Base Color"])
    detail = nodes.new("ShaderNodeTexNoise")
    detail.inputs["Scale"].default_value = 65
    detail.inputs["Detail"].default_value = 3
    links.new(coord.outputs["Position"], detail.inputs["Vector"])
    relief = nodes.new("ShaderNodeBump")
    relief.inputs["Strength"].default_value = .45
    relief.inputs["Distance"].default_value = bump
    links.new(detail.outputs["Fac"], relief.inputs["Height"])
    links.new(relief.outputs["Normal"], nodes.get("Principled BSDF").inputs["Normal"])
    return mat


def brick_material():
    mat = weathered("Handmade brick | soot and erosion", ((.075,.029,.018),(.36,.15,.075)), .7)
    n, l = mat.node_tree.nodes, mat.node_tree.links
    geo = n.get("Geometry")
    sep = n.new("ShaderNodeSeparateXYZ")
    l.new(geo.outputs["Position"], sep.inputs[0])
    xyz = n.new("ShaderNodeCombineXYZ")
    l.new(sep.outputs["X"], xyz.inputs["X"])
    l.new(sep.outputs["Z"], xyz.inputs["Y"])
    xyz2 = n.new("ShaderNodeCombineXYZ")
    l.new(sep.outputs["Y"], xyz2.inputs["X"])
    l.new(sep.outputs["Z"], xyz2.inputs["Y"])
    normal = n.new("ShaderNodeSeparateXYZ")
    l.new(geo.outputs["Normal"], normal.inputs[0])
    absolute = n.new("ShaderNodeMath"); absolute.operation = "ABSOLUTE"
    l.new(normal.outputs["X"], absolute.inputs[0])
    mix = n.new("ShaderNodeMixRGB"); mix.blend_type = "MIX"
    l.new(absolute.outputs[0], mix.inputs[0])
    l.new(xyz.outputs[0], mix.inputs[1]); l.new(xyz2.outputs[0], mix.inputs[2])
    brick = n.new("ShaderNodeTexBrick")
    brick.inputs["Scale"].default_value = 1
    brick.inputs["Brick Width"].default_value = .34
    brick.inputs["Row Height"].default_value = .115
    brick.inputs["Mortar Size"].default_value = .009
    brick.inputs["Mortar Smooth"].default_value = .004
    brick.inputs["Color1"].default_value = (.27,.085,.038,1)
    brick.inputs["Color2"].default_value = (.11,.038,.024,1)
    brick.inputs["Mortar"].default_value = (.17,.145,.105,1)
    l.new(mix.outputs[0], brick.inputs["Vector"])
    multiply = n.new("ShaderNodeMixRGB"); multiply.blend_type = "MULTIPLY"
    multiply.inputs[0].default_value = .58
    l.new(brick.outputs["Color"], multiply.inputs[1])
    l.new(n.get("Color Ramp").outputs["Color"], multiply.inputs[2])
    bsdf = n.get("Principled BSDF")
    l.new(multiply.outputs[0], bsdf.inputs["Base Color"])
    streak_vector=n.new("ShaderNodeVectorMath"); streak_vector.operation="MULTIPLY"
    streak_vector.inputs[1].default_value=(1.4,1.4,.085)
    l.new(geo.outputs["Position"],streak_vector.inputs[0])
    streaks=n.new("ShaderNodeTexNoise"); streaks.inputs["Scale"].default_value=1.2
    streaks.inputs["Detail"].default_value=3
    l.new(streak_vector.outputs[0],streaks.inputs["Vector"])
    soot=n.new("ShaderNodeValToRGB")
    soot.color_ramp.elements[0].position=.3; soot.color_ramp.elements[0].color=(.12,.14,.11,1)
    soot.color_ramp.elements[1].position=.64; soot.color_ramp.elements[1].color=(.9,.83,.68,1)
    l.new(streaks.outputs["Fac"],soot.inputs[0])
    age=n.new("ShaderNodeMixRGB"); age.blend_type="MULTIPLY"; age.inputs[0].default_value=.7
    l.new(multiply.outputs[0],age.inputs[1]); l.new(soot.outputs[0],age.inputs[2])
    l.new(age.outputs[0],bsdf.inputs["Base Color"])
    relief = n.new("ShaderNodeBump")
    relief.inputs["Strength"].default_value = .65
    relief.inputs["Distance"].default_value = .018
    relief.invert = True
    l.new(brick.outputs["Fac"], relief.inputs["Height"])
    l.new(n.get("Bump").outputs["Normal"], relief.inputs["Normal"])
    l.new(relief.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def cube(name, loc, dims, mat, group="Architecture", bevel=0, rotation=None):
    x,y,z=(v/2 for v in dims)
    verts=[(-x,-y,-z),(-x,-y,z),(-x,y,-z),(-x,y,z),
           (x,-y,-z),(x,-y,z),(x,y,-z),(x,y,z)]
    obj=mesh(name,verts,[(2,6,4,0),(5,7,3,1),(4,5,1,0),
                       (3,7,6,2),(1,3,2,0),(6,7,5,4)],mat,group)
    obj.location=loc
    if rotation is not None: obj.rotation_euler = rotation
    if bevel:
        mod = obj.modifiers.new("Worn edge highlights", "BEVEL")
        mod.width = bevel; mod.segments = 2
        mod = obj.modifiers.new("Weighted surface normals", "WEIGHTED_NORMAL")
    return obj


def mesh(name, verts, faces, mat, group="Architecture"):
    data = bpy.data.meshes.new(name)
    data.from_pydata(verts, [], faces); data.update()
    obj = bpy.data.objects.new(name, data)
    collection(group).objects.link(obj); data.materials.append(mat)
    return obj


def cylinder(name, loc, radius, depth, mat, group="Industrial details", vertices=24):
    verts=[(radius*math.cos(i*math.tau/vertices),radius*math.sin(i*math.tau/vertices),z)
           for z in (-depth/2,depth/2) for i in range(vertices)]
    faces=[(i,(i+1)%vertices,(i+1)%vertices+vertices,i+vertices) for i in range(vertices)]
    faces += [tuple(reversed(range(vertices))),tuple(range(vertices,vertices*2))]
    obj=mesh(name,verts,faces,mat,group); obj.location=loc
    for face in obj.data.polygons: face.use_smooth = len(face.vertices) == 4
    return obj


def beam(name, a, b, radius, mat, group="Industrial details", square=False):
    a, b = Vector(a), Vector(b)
    mid = (a+b)/2
    obj = (cube(name, mid, (radius*2,radius*2,(b-a).length), mat, group)
           if square else cylinder(name, mid, radius, (b-a).length, mat, group))
    obj.rotation_euler = (b-a).to_track_quat("Z", "Y").to_euler()
    return obj


def curve(name, points, radius, mat, group="Industrial details"):
    data = bpy.data.curves.new(name, "CURVE"); data.dimensions = "3D"
    data.bevel_depth = radius; data.bevel_resolution = 2; data.resolution_u = 10
    spline = data.splines.new("POLY"); spline.points.add(len(points)-1)
    for p, co in zip(spline.points, points): p.co = (*co,1)
    obj = bpy.data.objects.new(name, data)
    collection(group).objects.link(obj); data.materials.append(mat)
    return obj


def torus(name, loc, major, minor, mat, rotation=None):
    verts=[]; faces=[]
    for i in range(32):
        a=i*math.tau/32
        for j in range(8):
            b=j*math.tau/8; r=major+minor*math.cos(b)
            verts.append((r*math.cos(a),r*math.sin(a),minor*math.sin(b)))
    for i in range(32):
        for j in range(8): faces.append((i*8+j,((i+1)%32)*8+j,((i+1)%32)*8+(j+1)%8,i*8+(j+1)%8))
    obj=mesh(name,verts,faces,mat,"Industrial details"); obj.location=loc
    if rotation: obj.rotation_euler = rotation
    for poly in obj.data.polygons: poly.use_smooth=True
    return obj


def window(center, width, height, axis, label):
    x,y,z=center
    # Actual wall openings; missing panes reveal trusses and interior space.
    def part(name,u,v,dims,mat):
        if axis=="Y":
            return cube(label+name,(x+u,y,z+v),dims,mat,"Windows")
        return cube(label+name,(x,y+u,z+v),(dims[1],dims[0],dims[2]),mat,"Windows")
    for side in (-1,1):
        part(" stone jamb",side*width/2,0,(.18,.35,height+.3),STONE)
        part(" metal edge",side*(width/2-.12),0,(.055,.14,height),STEEL)
    part(" sill",0,-height/2,(width+.45,.48,.19),STONE)
    part(" lintel",0,height/2,(width+.38,.34,.24),STONE)
    for i in range(1,4): part(" vertical glazing bar",(i/4-.5)*width,0,(.045,.12,height),STEEL)
    for j in range(1,4): part(" horizontal glazing bar",0,(j/4-.5)*height,(width,.12,.043),STEEL)
    for i in range(4):
        for j in range(4):
            u=((i+.5)/4-.5)*width; v=((j+.5)/4-.5)*height
            if RNG.random()<.16: continue
            part(" dusty pane",u,v,(width/4-.058,.027,height/4-.058),RNG.choice(GLASS))


def hall(label, cx,cy,w,d,h,bays):
    group="Architecture"
    cube(label+" interior concrete floor",(cx,cy,.14),(w,d,.28),CONCRETE,group)
    rise=w*.22; ridge=h+rise
    bayw=w/bays
    # Front and rear walls authored around openings rather than solid blocks.
    for face in (-1,1):
        y=cy+face*d/2
        for z,thickness in ((.6,1.2),(4.95,1.3),(h-.6,1.2)):
            cube(label+" horizontal brick course",(cx,y,z),(w,.65,thickness),BRICK)
        for i in range(bays+1):
            xx=cx-w/2+i*bayw
            cube(label+" facade pier",(xx,y,h/2),(.67,.82,h),BRICK,bevel=.025)
            cube(label+" stone pier cap",(xx,y,h-.35),(.87,1,.3),STONE)
        for i in range(bays):
            xx=cx-w/2+(i+.5)*bayw
            for z in (2.75,7.15):
                if z+1.5>h-.9: continue
                if face==-1 and i==bays//2 and z<4:
                    # Open loading bay, warm industrial lights inside.
                    for k in range(5):
                        cube(label+" rolled shutter",(xx,y-.36,4.08+k*.065),(bayw-.7,.18,.045),RUST)
                    continue
                window((xx,y+face*.06,z),bayw-.7,3.1,"Y",label)
        mesh(label+" gable",[(cx-w/2,y,h),(cx+w/2,y,h),(cx,y,ridge)],[(0,1,2)],BRICK)
        beam(label+" gable trim",(cx-w/2,y+face*.1,h),(cx,y+face*.1,ridge),.1,STONE,square=True)
        beam(label+" gable trim",(cx+w/2,y+face*.1,h),(cx,y+face*.1,ridge),.1,STONE,square=True)
        vent=cylinder(label+" circular gable vent",(cx,y+face*.07,h+rise*.48),.68,.1,DARK)
        vent.rotation_euler[0]=math.pi/2
        torus(label+" vent rim",(cx,y+face*.15,h+rise*.48),.7,.07,STONE,(math.pi/2,0,0))
        for i in range(-4,5):
            zz=h+rise*.48+i*.12
            length=2*math.sqrt(max(0,.65**2-(i*.12)**2))
            cube(label+" vent louvers",(cx,y+face*.2,zz),(length,.12,.035),STEEL)
    # Long side walls, alternating piers and two rows of windows.
    sidebays=round(d/4.5); stride=d/sidebays
    for face in (-1,1):
        x=cx+face*w/2
        for z,thickness in ((.6,1.2),(4.95,1.3),(h-.6,1.2)):
            cube(label+" side brick course",(x,cy,z),(.65,d,thickness),BRICK)
        for j in range(sidebays+1):
            yy=cy-d/2+j*stride
            cube(label+" side buttress",(x,yy,h/2),(.85,.65,h),BRICK,bevel=.03)
        for j in range(sidebays):
            yy=cy-d/2+(j+.5)*stride
            for z in (2.75,7.15):
                if z+1.5<h-.9:
                    window((x+face*.06,yy,z),stride-.7,3.1,"X",label)
        # Gutter and downpipes, with brackets and elbows.
        beam(label+" rusted gutter",(x,cy-d/2-.2,h),(x,cy+d/2+.2,h),.12,RUST)
        for yy in (cy-d/2+.8,cy+d/2-.8):
            curve(label+" downpipe",[(x+face*.5,yy,h),(x+face*.6,yy,h-.5),
                  (x+face*.6,yy,.5),(x+face*.9,yy,.25)],.085,RUST)
            for zz in (1,4,7): cube(label+" pipe bracket",(x+face*.42,yy,zz),(.45,.09,.09),STEEL)
    # Repeated roof sheets with subtle physical corrugation.
    angle=math.atan2(rise,w/2+.55); slope=math.hypot(w/2+.55,rise)
    for face in (-1,1):
        x=cx+face*(w/4+.275)
        for j in range(round(d/.9)):
            yy=cy-d/2+(j+.5)*d/round(d/.9)
            cube(label+" aged roof sheet",(x,yy,h+rise/2+.08),(slope+.25,d/round(d/.9)+.03,.09),
                 RNG.choice(ROOFS),"Roof sheets",rotation=(0,face*angle,0))
        for j in range(round(d/.23)):
            yy=cy-d/2+j*.23
            beam(label+" corrugated roof rib",(cx,yy,ridge+.14),(cx+face*(w/2+.55),yy,h+.12),.025,RNG.choice(ROOFS),"Roof sheets")
    beam(label+" ridge flashing",(cx,cy-d/2-.4,ridge+.15),(cx,cy+d/2+.4,ridge+.15),.12,RUST)
    # Visible interior structural steel and hanging warm lights.
    for yy in (cy-d/2+2,cy-4,cy+5,cy+d/2-2):
        for face in (-1,1): beam(label+" interior column",(cx+face*(w/2-1),yy,.2),(cx+face*(w/2-1),yy,h),.13,STEEL,square=True)
        beam(label+" truss chord",(cx-w/2+.8,yy,h-.5),(cx+w/2-.8,yy,h-.5),.1,STEEL,square=True)
        beam(label+" truss rafter",(cx-w/2+.8,yy,h-.5),(cx,yy,ridge-.4),.1,STEEL,square=True)
        beam(label+" truss rafter",(cx+w/2-.8,yy,h-.5),(cx,yy,ridge-.4),.1,STEEL,square=True)
        for k in range(6):
            xx=cx-w/2+1+k*(w-2)/6
            beam(label+" truss diagonal",(xx,yy,h-.5),(xx+(w-2)/6,yy,h+rise*(1-abs(xx-cx)/(w/2))-.5),.045,STEEL,square=True)
    for yy in (cy-10,cy,cy+10):
        cylinder(label+" pendant",(cx,yy,h-1.1),.27,.16,STEEL)
        light_data=bpy.data.lights.new(label+" warm work light","AREA")
        light_data.energy=170; light_data.color=(1,.45,.16); light_data.shape="DISK"; light_data.size=.7
        obj=bpy.data.objects.new(label+" warm work light",light_data)
        obj.location=(cx,yy,h-1.25); collection("Lighting").objects.link(obj)
    # Faded irregular plaster patches at the brick base.
    for i in range(24):
        xx=cx+RNG.uniform(-w/2+.8,w/2-.8); zz=RNG.uniform(.2,.95)
        ww=RNG.uniform(.2,1.4); hh=RNG.uniform(.1,.4); y=cy-d/2-.335
        verts=[(xx-ww/2,y,zz-hh/2),(xx+ww/2,y,zz-hh*.35),
               (xx+ww*.35,y,zz+hh*.45),(xx-ww*.28,y,zz+hh/2)]
        mesh(label+" flaking plaster",verts,[(0,1,2,3)],PLASTER,"Weathering")


def chimney(x,y,height,radius):
    # Tapered mesh with cylindrical UVs for circumferential metre-scale brickwork.
    n=64; verts=[]; faces=[]
    for z,r in ((.6,radius*1.3),(2.5,radius*1.15),(height-1,radius*.65),(height,radius*.73)):
        verts += [(x+r*math.cos(i*math.tau/n),y+r*math.sin(i*math.tau/n),z) for i in range(n)]
    for ring in range(3):
        for i in range(n): faces.append((ring*n+i,ring*n+(i+1)%n,(ring+1)*n+(i+1)%n,(ring+1)*n+i))
    obj=mesh("Tapered masonry smokestack",verts,faces,BRICK,"Chimneys")
    for p in obj.data.polygons: p.use_smooth=True
    cube("Chimney stone plinth",(x,y,.4),(radius*3.2,radius*3.2,.8),STONE,"Chimneys",bevel=.1)
    for z in (4,9,14,19,24,height-.9):
        if z>=height: continue
        r=radius*(1.17-.52*z/height)
        torus("Iron stack strengthening band",(x,y,z),r+.05,.065,STEEL)
    cylinder("Dark recessed chimney interior",(x,y,height-.32),radius*.64,.04,DARK,"Chimneys")
    # Ladder and safety hoops.
    for side in (-1,1): beam("Stack ladder stile",(x+side*.25,y-radius-.2,1),(x+side*.25,y-radius*.65-.2,height-1),.025,STEEL)
    for z in range(1,int(height),1): beam("Stack ladder rung",(x-.25,y-radius*(1-.35*z/height)-.2,z),(x+.25,y-radius*(1-.35*z/height)-.2,z),.021,STEEL)


def prop_drum(x,y,tilt=False):
    group="Courtyard props"
    obj=cylinder("Abandoned oil drum",(x,y,.46),.31,.9,RNG.choice((RUST,PAINT)),group,32)
    for z in (.09,.26,.68,.9): torus("Drum rolled seam",(x,y,z),.315,.023,STEEL)
    cylinder("Drum bung",(x+.12,y,.93),.045,.025,STEEL,group)


def weeds(x,y,count=8,scale=1):
    verts=[]; faces=[]
    for i in range(count):
        bx=x+RNG.uniform(-.3,.3)*scale; by=y+RNG.uniform(-.3,.3)*scale
        height=RNG.uniform(.14,.65)*scale
        a=RNG.random()*math.tau; dx=math.cos(a); dy=math.sin(a)
        width=.018*scale; lean=RNG.uniform(.08,.24)*scale
        start=len(verts)
        verts.extend([(bx-dy*width,by+dx*width,.018),(bx+dy*width,by-dx*width,.018),
                      (bx+dx*lean,by+dy*lean,height)])
        faces.append((start,start+1,start+2))
        for level in (.3,.55,.75):
            zz=height*level; length=height*.27
            start=len(verts)
            verts.extend([(bx+dx*lean*level,by+dy*lean*level,zz),
                          (bx+dx*length-dy*.025,by+dy*length+dx*.025,zz+.09),
                          (bx+dx*length*1.7,by+dy*length*1.7,zz+.04)])
            faces.append((start,start+1,start+2))
    return mesh("Weeds through courtyard cracks",verts,faces,RNG.choice(FOLIAGE),"Vegetation")


def setup_camera(name,location,target,lens):
    data=bpy.data.cameras.new(name); obj=bpy.data.objects.new(name,data)
    collection("Cameras").objects.link(obj); obj.location=location
    obj.rotation_euler=(Vector(target)-obj.location).to_track_quat("-Z","Y").to_euler()
    data.lens=lens; data.clip_end=1500
    data.dof.use_dof=False
    return obj


def build():
    global BRICK,STONE,CONCRETE,STEEL,RUST,DARK,PLASTER,GLASS,ROOFS,PAINT,FOLIAGE
    bpy.ops.object.select_all(action="SELECT"); bpy.ops.object.delete(use_global=False)
    scene=bpy.context.scene; scene.unit_settings.system="METRIC"; scene.unit_settings.scale_length=1
    scene.render.engine="CYCLES"
    scene.cycles.use_denoising=True; scene.cycles.use_adaptive_sampling=True
    scene.cycles.adaptive_threshold=.025; scene.cycles.max_bounces=8
    scene.cycles.transparent_max_bounces=8
    scene.render.image_settings.file_format="PNG"; scene.render.image_settings.color_mode="RGB"
    scene.view_settings.view_transform="AgX"
    BRICK=brick_material()
    STONE=weathered("Eroded sandstone sills",((.17,.145,.105),(.42,.36,.25)),5,bump=.025)
    CONCRETE=weathered("Cracked concrete and aggregate",((.065,.067,.06),(.27,.25,.205)),1.7,bump=.035)
    STEEL=weathered("Oxidised dark steel",((.028,.036,.034),(.12,.095,.06)),5,.7,.53,.02)
    RUST=weathered("Flaking rust",((.055,.029,.014),(.30,.12,.032)),4,.52,.67,.035)
    DARK=material("Unlit recesses",(.012,.014,.011),0,.95)
    PLASTER=weathered("Flaking limewash",((.12,.105,.068),(.27,.23,.15)),8,bump=.02)
    PAINT=weathered("Peeling industrial teal",((.018,.064,.063),(.115,.22,.19)),3,.45,.65)
    ROOFS=[weathered("Galvanized roof variation "+str(i),((.028+.008*i,.042+.007*i,.046+.006*i),(.24+.02*i,.115+.01*i,.046)),.8,.65,.62,.018) for i in range(4)]
    GLASS=[]
    for i in range(4):
        mat=weathered("Grimy glass "+str(i),((.03,.048,.046),(.10+.018*i,.13+.018*i,.115+.018*i)),3,0,.22+.07*i,.002)
        bsdf=mat.node_tree.nodes.get("Principled BSDF")
        bsdf.inputs["Transmission Weight"].default_value=.68-i*.12
        bsdf.inputs["IOR"].default_value=1.46
        GLASS.append(mat)
    FOLIAGE=[material("Wild grass "+str(i),c,0,.85) for i,c in enumerate(((.10,.13,.028),(.20,.19,.045),(.045,.078,.023)))]
    ground=weathered("Background dry earth",((.035,.030,.014),(.115,.092,.046)),.4,bump=.07)
    cube("Site earth",(0,0,-.36),(6000,6000,.5),ground,"Ground")
    cube("Courtyard concrete base",(0,-10,-.08),(102,103,.20),CONCRETE,"Ground")
    # Raised slabs, expansion seams and thin branching physical cracks.
    for ix in range(-7,8):
        for iy in range(-7,7):
            cube("Uneven concrete slab",(ix*6,iy*6,.025+RNG.uniform(-.008,.008)),(5.98,5.98,.045),CONCRETE,"Ground")
    for i in range(76):
        x=RNG.uniform(-42,43); y=RNG.uniform(-45,38)
        pts=[(x,y,.058)]
        for k in range(RNG.randint(3,7)):
            x+=RNG.uniform(-.65,.8); y+=RNG.uniform(.3,1.1)
            pts.append((x,y,.059))
        curve("Branching concrete fissure",pts,.008,DARK,"Ground")
        if i%3==0: weeds(x,y,5,.8)
    hall("Foundry A | ",-19,10,22,40,10,5)
    hall("Machine hall B | ",22,20,18,32,10,4)
    hall("Distant boiler house | ",-8,51,17,18,10,4)
    chimney(-37,35,37,2.1)
    chimney(35,39,28,1.65)
    # North-light roof monitors and industrial exhausts break up the roofline.
    for cx,cy,h,rise in ((-19,10,10,22*.22),(22,20,10,18*.22)):
        for yy in (cy-8,cy+7):
            cube("Raised north-light monitor",(cx,yy,h+rise+.7),(3.7,5,1.2),STEEL,"Roof sheets",bevel=.04)
            cube("Monitor dusty skylight",(cx,yy-2.52,h+rise+.7),(3.45,.035,.85),GLASS[1],"Roof sheets")
            for dx in (-1.3,-.65,0,.65,1.3): cube("Monitor glazing bars",(cx+dx,yy-2.55,h+rise+.7),(.045,.09,.95),STEEL,"Roof sheets")
            cube("Monitor flashing cap",(cx,yy,h+rise+1.4),(4.1,5.3,.16),RUST,"Roof sheets")
        for yy in (cy-13,cy+13):
            zz=h+rise*.5+.7
            cylinder("Factory roof exhaust",(cx+4,yy,zz),.35,1.6,RUST)
            cylinder("Exhaust mushroom cap",(cx+4,yy,zz+.88),.52,.16,STEEL)
    # Low masonry service annex with industrial doors and rooftop equipment.
    cube("Service annex",(-37,9,3.2),(11,19,6.4),BRICK,bevel=.06)
    cube("Annex concrete parapet",(-37,9,6.42),(11.7,19.7,.35),STONE)
    for x in (-39,-34.5):
        cube("Service steel door",(x,-.56,1.6),(3,.14,3.15),PAINT,bevel=.03)
        for z in (.8,1.6,2.4): cube("Door reinforcement",(x,-.65,z),(2.8,.06,.07),STEEL)
    for yy in (3,13):
        cube("Annex ventilation unit",(-37,yy,7.0),(3,2,1),STEEL,bevel=.08)
        for zz in range(6): cube("Vent grille",(-35.48,yy,6.67+zz*.11),(.035,1.75,.035),RUST)
    # Overhead service gantry crossing the courtyard: primary depth cue.
    for x in (-6,11):
        for yy in (6,9):
            beam("Gantry upright",(x,yy,.1),(x,yy,6.1),.12,STEEL,square=True)
            cube("Gantry anchor plate",(x,yy,.18),(.6,.6,.16),RUST)
        beam("Gantry transverse cap",(x,5.7,6),(x,9.3,6),.14,STEEL,square=True)
    for yy in (6,9):
        for zz in (5.1,6.05): beam("Gantry longitudinal chord",(-8,yy,zz),(14,yy,zz),.09,STEEL,square=True)
        for k in range(11):
            xx=-8+k*2
            beam("Gantry lattice",(xx,yy,5.1),(xx+2,yy,6.05),.045,RUST,square=True)
    for yy,r in ((6.6,.22),(7.5,.32),(8.5,.15)):
        beam("Overhead corroded process pipe",(-11,yy,5.85),(15,yy,5.85),r,RUST)
        for x in (-8,-2,4,10):
            obj=cylinder("Bolted pipe flange",(x,yy,5.85),r+.07,.11,STEEL)
            obj.rotation_euler[1]=math.pi/2
            for k in range(8):
                a=k*math.tau/8
                bolt=cylinder("Flange bolt",(x,yy+(r+.04)*math.cos(a),5.85+(r+.04)*math.sin(a)),.025,.14,STEEL,vertices=6)
                bolt.rotation_euler[1]=math.pi/2
    curve("Steam pipe riser",[(14,7.5,5.85),(15,7.5,5.85),(15.5,7.5,5.3),(15.5,7.5,1),(17,7.5,1)],.32,RUST)
    torus("Valve wheel",(15.5,6.9,2),.30,.028,PAINT,(math.pi/2,0,0))
    for a in range(4):
        angle=a*math.pi/2
        beam("Valve wheel spoke",(15.5,6.9,2),(15.5+.30*math.cos(angle),6.9,2+.30*math.sin(angle)),.018,STEEL)
    # Pipes along the visible main-hall side and exterior access stair.
    for z in (1.0,1.55): beam("Factory wall process pipe",(-7.35,-10,z),(-7.35,30,z),.17,RUST)
    for y in range(-8,30,5): cube("Pipe wall bracket",(-7.7,y,1.3),(.7,.12,.9),STEEL)
    for z in (5.4,5.95): beam("High-level process main",(-7.1,-10,z),(-7.1,29,z),.22,RUST)
    for yy in (-7,0,10,20,28): cube("High pipe steel cantilever",(-7.4,yy,5.7),(.9,.14,1.4),STEEL)
    for k in range(14):
        yy=-1+k*.26; zz=.3+k*.20
        cube("Service stair tread",(-5.6,yy,zz),(2,.28,.11),STEEL,"Industrial details")
    for x in (-6.55,-4.65):
        beam("Stair handrail",(x,-1,1.3),(x,2.7,4.1),.035,RUST)
        for k in (0,5,10,13): beam("Stair baluster",(x,-1+k*.26,.3+k*.2),(x,-1+k*.26,1.3+k*.2),.028,STEEL)
    cube("Stair landing",(-5.6,3.35,3.0),(2,1.6,.15),STEEL)
    # Old water tank and supports.
    cylinder("Riveted water tank",(38,15,7),2.4,4,PAINT,vertices=48)
    for z in (5.1,6,8,8.9): torus("Water tank hoop",(38,15,z),2.42,.06,STEEL)
    for x in (36.2,39.8):
        for y in (13.2,16.8): beam("Tank trestle",(x,y,.1),(x,y,5.2),.13,STEEL,square=True)
    beam("Tank trestle cross brace",(36.2,13.2,.5),(39.8,13.2,4.8),.065,RUST,square=True)
    # Rails embedded in the loading courtyard.
    for x in (1.8,3.3):
        cube("Disused loading rail",(x,-10,.10),(.09,66,.11),STEEL,"Ground")
    for yy in range(-42,24,2): cube("Rail sleeper",(2.55,yy,.064),(2.8,.22,.10),DARK,"Ground")
    for x,y in ((-10,-15),(-12,-16),(12,-6),(14,-5),(32,-1),(33,-2),(-35,-9)):
        prop_drum(x,y)
    wood=weathered("Aged pallet timber",((.065,.041,.022),(.24,.16,.078)),5,bump=.02)
    for x,y in ((-13,-18),(15,-8),(31,-4)):
        for level in range(3):
            for j in range(5): cube("Stacked wooden pallet board",(x,y+(j-2)*.22,.13+level*.18),(1.3,.18,.075),wood,"Courtyard props",bevel=.01)
            for j in (-1,1): cube("Pallet runner",(x+j*.46,y,.08+level*.18),(.13,1.2,.08),wood,"Courtyard props")
    # Foreground salvage props provide scale, surface detail and visual depth.
    for xx in (9,10,11):
        beam("Discarded pipe section",(xx,-25,.40),(xx,-20,.40),.32,RUST,"Courtyard props")
        torus("Pipe open rim",(xx,-25.025,.40),.32,.03,STEEL,(math.pi/2,0,0))
        end=cylinder("Pipe dark opening",(xx,-25.01,.40),.285,.018,DARK,"Courtyard props")
        end.rotation_euler[0]=math.pi/2
    cube("Abandoned loading trolley",(-9,-26,.45),(3.7,1.8,.22),STEEL,"Courtyard props",bevel=.06)
    for j in range(9): cube("Trolley timber deck",(-9+(j-4)*.39,-26,.6),(.34,1.72,.15),wood,"Courtyard props",bevel=.025)
    for xx in (-10.4,-7.6):
        for yy in (-26.8,-25.2):
            wheel=cylinder("Trolley cast-iron wheel",(xx,yy,.28),.27,.15,STEEL,"Courtyard props")
            wheel.rotation_euler[0]=math.pi/2
    for xx in (-10.6,-7.4): beam("Trolley back upright",(xx,-25.2,.55),(xx,-25.2,1.45),.05,RUST,"Courtyard props",square=True)
    beam("Trolley back rail",(-10.6,-25.2,1.45),(-7.4,-25.2,1.45),.055,RUST,"Courtyard props",square=True)
    for xx,yy in ((18,-19),(19,-19.5),(20,-18.6),(-11,-24)):
        prop_drum(xx,yy)
    for zz in (.13,.25,.37,.49,.61):
        for xx in (-.6,.6): cube("Weathered shipping crate plank",(-17+xx,-19,zz),(.11,1.4,.10),wood,"Courtyard props",bevel=.01)
        for yy in (-.65,.65): cube("Weathered shipping crate plank",(-17,-19+yy,zz),(1.2,.10,.10),wood,"Courtyard props",bevel=.01)
    for xx in (-17.52,-16.48): cube("Crate corner post",(xx,-19,.42),(.14,1.4,.85),wood,"Courtyard props")
    beam("Crate diagonal brace",(-17.5,-19.71,.15),(-16.5,-19.71,.76),.04,wood,"Courtyard props",square=True)
    for i in range(36):
        x=RNG.choice((-1,1))*RNG.uniform(11,39); y=RNG.uniform(-25,40)
        if -31<x<-7 and -10<y<30: continue
        if 13<x<31 and 4<y<36: continue
        obj=cube("Loose brick rubble",(x,y,.12),(RNG.uniform(.16,.4),.15,.15),BRICK,"Courtyard props",bevel=.018)
        obj.rotation_euler[2]=RNG.random()*math.tau
    # Shallow irregular puddles catch the sky and sunset, never a mirrored floor.
    water=material("Still rainwater",(.025,.033,.025),0,.065)
    water.node_tree.nodes.get("Principled BSDF").inputs["Transmission Weight"].default_value=.12
    water.node_tree.nodes.get("Principled BSDF").inputs["IOR"].default_value=1.333
    for x,y,sx,sy in ((-1,-28,4.5,1.8),(7,-17,3.1,1.2),(-14,-27,2.4,.9),(22,-15,1.8,.7)):
        verts=[]
        for i in range(48):
            a=i*math.tau/48; r=RNG.uniform(.8,1)
            verts.append((x+math.cos(a)*sx*r,y+math.sin(a)*sy*r,.061))
        mesh("Rain puddle",verts,[tuple(range(48))],water,"Ground")
    for i in range(240):
        if i<150:
            x=RNG.choice((-31,-7,13,31))+RNG.uniform(-.6,.6); y=RNG.uniform(-10,35)
        else: x=RNG.uniform(-43,43); y=RNG.choice((-41,37))+RNG.uniform(-1,1)
        weeds(x,y,RNG.randint(5,12),RNG.uniform(.5,1.3))
    # Ivy grows in thin branching patches across masonry and pipes.
    ivy=material("Dusty ivy leaves",(.075,.095,.025),0,.9)
    verts=[]; faces=[]
    for cluster in range(9):
        yy=RNG.uniform(-8,28); zz=RNG.uniform(.6,5)
        curve("Ivy tendril",[(-7.61,yy,.1),(-7.61,yy+.5,zz*.5),(-7.61,yy,zz)],.008,STEEL,"Vegetation")
        for k in range(45):
            y=yy+RNG.uniform(-.8,.8); z=RNG.uniform(.1,zz); x=-7.57+RNG.uniform(-.02,.05)
            size=RNG.uniform(.06,.15); start=len(verts)
            verts.extend([(x,y-size,z),(x+.025,y,z+size),(x,y+size,z),(x+.02,y,z-size)])
            faces.append((start,start+1,start+2,start+3))
    mesh("Climbing ivy patches",verts,faces,ivy,"Vegetation")
    # Boundary brick wall and wire mesh sections frame the industrial site.
    for x in (-47,47):
        cube("Site boundary wall",(x,5,1.0),(.5,96,2),BRICK)
        for yy in range(-41,54,8): cube("Boundary pier",(x,yy,1.3),(.8,.8,2.6),STONE)
    cube("Rear boundary wall",(0,57,1),(95,.5,2),BRICK)
    # Low rolling terrain supplies a plausible distant horizon.
    verts=[]; faces=[]
    for row in range(4):
        for i in range(61):
            x=-1500+i*50; y=160+row*140
            z=(math.sin(i*.32)+math.sin(i*.77)*.45+1.7)*(8+row*5)-3
            if row==0: z=-.1
            verts.append((x,y,z))
    for row in range(3):
        for i in range(60): faces.append((row*61+i,row*61+i+1,(row+1)*61+i+1,(row+1)*61+i))
    mesh("Distant rolling industrial hinterland",verts,faces,ground,"Backdrop")
    world=bpy.data.worlds.new("Late afternoon industrial sky"); scene.world=world; world.use_nodes=True
    n=world.node_tree.nodes; l=world.node_tree.links
    direction=n.new("ShaderNodeTexCoord"); elevation=n.new("ShaderNodeSeparateXYZ")
    l.new(direction.outputs["Normal"],elevation.inputs[0])
    remap=n.new("ShaderNodeMapRange")
    remap.inputs["From Min"].default_value=-.1; remap.inputs["From Max"].default_value=.75
    invert=n.new("ShaderNodeMath"); invert.operation="MULTIPLY"; invert.inputs[1].default_value=-1
    l.new(elevation.outputs["Z"],invert.inputs[0]); l.new(invert.outputs[0],remap.inputs["Value"])
    sky=n.new("ShaderNodeValToRGB")
    sky.color_ramp.elements[0].color=(.55,.42,.29,1)
    sky.color_ramp.elements[1].color=(.08,.17,.28,1)
    mid=sky.color_ramp.elements.new(.45); mid.color=(.29,.34,.38,1)
    l.new(remap.outputs["Result"],sky.inputs[0])
    clouds=n.new("ShaderNodeTexNoise"); clouds.inputs["Scale"].default_value=4.8
    clouds.inputs["Detail"].default_value=5; clouds.inputs["Roughness"].default_value=.68
    stretch=n.new("ShaderNodeVectorMath"); stretch.operation="MULTIPLY"
    stretch.inputs[1].default_value=(1,1,3.5)
    l.new(direction.outputs["Normal"],stretch.inputs[0]); l.new(stretch.outputs[0],clouds.inputs["Vector"])
    cloudmask=n.new("ShaderNodeValToRGB")
    cloudmask.color_ramp.elements[0].position=.49; cloudmask.color_ramp.elements[0].color=(0,0,0,1)
    cloudmask.color_ramp.elements[1].position=.7; cloudmask.color_ramp.elements[1].color=(.6,.6,.6,1)
    l.new(clouds.outputs["Fac"],cloudmask.inputs[0])
    cloudmix=n.new("ShaderNodeMixRGB"); cloudmix.inputs[2].default_value=(.59,.57,.51,1)
    l.new(cloudmask.outputs[0],cloudmix.inputs[0]); l.new(sky.outputs[0],cloudmix.inputs[1])
    l.new(cloudmix.outputs[0],n.get("Background").inputs["Color"])
    n.get("Background").inputs["Strength"].default_value=.8
    light_data=bpy.data.lights.new("Low warm sun","SUN")
    light_data.energy=4; light_data.angle=math.radians(1.2); light_data.color=(1,.83,.61)
    sun=bpy.data.objects.new("Low warm sun",light_data); collection("Lighting").objects.link(sun)
    sun.rotation_euler=Vector((38,55,-29)).to_track_quat("-Z","Y").to_euler()
    fill_data=bpy.data.lights.new("Broad cool courtyard fill","AREA")
    fill_data.energy=2500; fill_data.color=(.54,.67,.83); fill_data.shape="DISK"; fill_data.size=35
    fill=bpy.data.objects.new("Broad cool courtyard fill",fill_data)
    fill.location=(35,-32,24); fill.rotation_euler=(Vector((-3,10,4))-fill.location).to_track_quat("-Z","Y").to_euler()
    collection("Lighting").objects.link(fill)
    # Subtle bounded atmospheric volume creates depth without hiding the brickwork.
    haze=bpy.data.materials.new("Subtle courtyard atmosphere"); haze.use_nodes=True
    nodes=haze.node_tree.nodes; nodes.clear()
    output=nodes.new("ShaderNodeOutputMaterial"); vol=nodes.new("ShaderNodeVolumePrincipled")
    vol.inputs["Density"].default_value=.00045
    vol.inputs["Color"].default_value=(.60,.66,.72,1)
    vol.inputs["Anisotropy"].default_value=.25
    haze.node_tree.links.new(vol.outputs["Volume"],output.inputs["Volume"])
    cube("Bounded atmospheric haze",(0,5,40),(450,450,100),haze,"Atmosphere")
    # Human and drone viewpoints are retained as editable cameras.
    scene.camera=setup_camera("01 Cinematic factory establishing shot",(42,-57,12),(-1,14,13),31)
    setup_camera("02 Courtyard human viewpoint",(7,-40,3.1),(-6,12,9),30)
    setup_camera("03 Drone inspection overview",(68,-61,49),(0,12,5),46)
    setup_camera("04 Brick and machinery details",(9,-19,4.3),(-7,4,4),48)
    # Editable ten-second camera rise; still rendering remains at frame 1.
    camera=scene.camera
    for frame,loc,target,lens in ((1,(42,-57,12),(-1,14,13),31),
                                  (120,(55,-68,25),(0,14,11),37),
                                  (240,(68,-61,49),(0,12,8),46)):
        camera.location=loc
        camera.rotation_euler=(Vector(target)-camera.location).to_track_quat("-Z","Y").to_euler()
        camera.data.lens=lens
        camera.keyframe_insert("location",frame=frame)
        camera.keyframe_insert("rotation_euler",frame=frame)
        camera.data.keyframe_insert("lens",frame=frame)
    scene.render.fps=24; scene.frame_start=1; scene.frame_end=240; scene.frame_set(1)
    scene["asset_scope"]="ORIGINAL_VISUAL_FACTORY_SET_NOT_SURVEYED_OR_MISSION_ACCEPTED"
    scene["units"]="metres; Z up"
    scene["seed"]=47
    scene.view_settings.exposure=.8
    scene["intended_projects"]="Saarthi/PRAHARI Automata and C flight blackbox"
    # Save opening viewport in camera view with materials visible.
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type=="VIEW_3D":
                area.spaces.active.region_3d.view_perspective="CAMERA"
                area.spaces.active.shading.type="MATERIAL"
    bpy.ops.object.select_all(action="DESELECT")


def enable_gpu():
    prefs=bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type="OPTIX"; prefs.get_devices()
    selected=[]
    for device in prefs.devices:
        device.use=device.type=="OPTIX"
        if device.use: selected.append(device.name)
    bpy.context.scene.cycles.device="GPU" if selected else "CPU"
    return selected


def render(path,width,height,samples):
    scene=bpy.context.scene
    scene.render.resolution_x=width; scene.render.resolution_y=height
    scene.render.resolution_percentage=100; scene.cycles.samples=samples
    scene.render.filepath=str(path)
    bpy.ops.render.render(write_still=True)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--phase",choices=("preview","final"),default="preview")
    args=parser.parse_args(sys.argv[sys.argv.index("--")+1:] if "--" in sys.argv else [])
    OUT.mkdir(parents=True,exist_ok=True)
    started=time.time()
    if args.phase=="preview": build()
    else: bpy.ops.wm.open_mainfile(filepath=str(OUT/"old_factory.blend"))
    gpu=enable_gpu()
    if args.phase=="preview":
        render(OUT/"factory_preview.png",1280,720,32)
    else:
        render(OUT/"factory_cinematic_4k.png",3840,2160,128)
        bpy.context.scene.camera=bpy.data.objects["02 Courtyard human viewpoint"]
        render(OUT/"factory_courtyard_1440p.png",2560,1440,96)
        bpy.context.scene.camera=bpy.data.objects["01 Cinematic factory establishing shot"]
    scene=bpy.context.scene
    scene.render.resolution_x=3840; scene.render.resolution_y=2160
    scene.cycles.samples=128; scene.render.filepath=str(OUT/"factory_cinematic_4k.png")
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT/"old_factory.blend"))
    # USD is optional presentation interchange; render images remain the material authority.
    # Procedural Cycles materials require baking before faithful simulator interchange.
    stats={"schema_version":1,"scope":scene["asset_scope"],"blender":bpy.app.version_string,
           "units":"metres","up_axis":"Z","seed":47,"phase":args.phase,"gpu":gpu,
           "objects":len(scene.objects),"mesh_polygons":sum(len(o.data.polygons) for o in scene.objects if o.type=="MESH"),
           "elapsed_seconds":round(time.time()-started,2),"physics_acceptance":False,
           "camera_animation":{"frames":240,"fps":24,"rendered_video":False},
           "artifacts":{p.name:{"bytes":p.stat().st_size,"sha256":hashlib.sha256(p.read_bytes()).hexdigest(),
                                **({"resolution":list(struct.unpack(">II",p.read_bytes()[16:24]))} if p.suffix==".png" else {})}
                        for p in OUT.iterdir() if p.suffix in (".blend",".png")}}
    (OUT/(args.phase+"_receipt.json")).write_text(json.dumps(stats,indent=2)+"\n",encoding="utf-8")
    print("FACTORY_"+args.phase.upper()+"_PASS "+json.dumps(stats),flush=True)


if __name__=="__main__": main()
