"""Bake portable factory materials and export a metre-scale USD from Blender.

The original .blend is opened and never overwritten. This creates a separate
Isaac interchange asset in ignored logs/old_factory_isaac.
"""
from pathlib import Path
import json
import math
import sys

import bpy
from mathutils import Vector

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/"logs/old_factory_isaac"


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    textures=OUT/"textures"; textures.mkdir(exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=str(ROOT/"logs/old_factory_blender/old_factory.blend"))
    scene=bpy.context.scene
    # Distant backdrop, atmosphere and illumination are recreated by the simulator.
    for name in ("Backdrop","Atmosphere","Lighting","Cameras"):
        group=bpy.data.collections.get(name)
        if group:
            for obj in list(group.objects): bpy.data.objects.remove(obj,do_unlink=True)
    earth=bpy.data.objects.get("Site earth")
    if earth: bpy.data.objects.remove(earth,do_unlink=True)
    scene.camera=None
    # Unlink set geometry temporarily: only a single swatch is evaluated during baking.
    original=[(obj,list(obj.users_collection)) for obj in list(scene.objects)]
    for obj,groups in original:
        for group in groups: group.objects.unlink(obj)
    prefs=bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type="OPTIX"; prefs.get_devices()
    for device in prefs.devices: device.use=device.type=="OPTIX"
    scene.cycles.device="GPU"; scene.cycles.samples=8
    materials=set(mat for obj,_ in original if obj.type in {"MESH","CURVE"} for mat in obj.data.materials if mat)
    tiles={}
    for index,mat in enumerate(sorted(materials,key=lambda m:m.name)):
        bsdf=mat.node_tree.nodes.get("Principled BSDF") if mat.use_nodes else None
        if not bsdf: continue
        linked=bsdf.inputs["Base Color"].is_linked
        tile=(4.08,4.14) if mat.name.startswith("Handmade brick") else (4,4)
        tiles[mat.name]=tile
        color=tuple(bsdf.inputs["Base Color"].default_value)
        roughness=bsdf.inputs["Roughness"].default_value
        metal=bsdf.inputs["Metallic"].default_value
        if linked:
            # A vertical swatch preserves the material's world-position brick pattern.
            data=bpy.data.meshes.new("Bake swatch")
            data.from_pydata([(0,0,0),(tile[0],0,0),(tile[0],0,tile[1]),(0,0,tile[1])],[],[(0,1,2,3)])
            data.update(); uv=data.uv_layers.new(name="UVMap")
            for loop,coord in zip(uv.data,((0,0),(1,0),(1,1),(0,1))): loop.uv=coord
            obj=bpy.data.objects.new("Bake swatch",data); scene.collection.objects.link(obj)
            data.materials.append(mat); bpy.context.view_layer.objects.active=obj; obj.select_set(True)
            image=bpy.data.images.new(f"factory_{index:02d}",width=1024,height=1024,alpha=False)
            image.filepath_raw=str(textures/f"factory_{index:02d}_albedo.png"); image.file_format="PNG"
            node=mat.node_tree.nodes.new("ShaderNodeTexImage"); node.image=image
            mat.node_tree.nodes.active=node
            bpy.ops.object.bake(type="DIFFUSE",pass_filter={"COLOR"},use_clear=True,margin=8)
            image.save()
            bpy.data.objects.remove(obj,do_unlink=True)
            print("FACTORY_MATERIAL_BAKED",mat.name,flush=True)
        else: image=None
        # Simple USD Preview Surface-compatible material, with explicit UV image maps.
        nodes=mat.node_tree.nodes; nodes.clear()
        output=nodes.new("ShaderNodeOutputMaterial")
        shader=nodes.new("ShaderNodeBsdfPrincipled")
        shader.inputs["Base Color"].default_value=color
        shader.inputs["Roughness"].default_value=roughness
        shader.inputs["Metallic"].default_value=metal
        mat.node_tree.links.new(shader.outputs["BSDF"],output.inputs["Surface"])
        if image:
            texture=nodes.new("ShaderNodeTexImage"); texture.image=image; texture.extension="REPEAT"
            uvnode=nodes.new("ShaderNodeTexCoord")
            mat.node_tree.links.new(uvnode.outputs["UV"],texture.inputs["Vector"])
            mat.node_tree.links.new(texture.outputs["Color"],shader.inputs["Base Color"])
        if "glass" in mat.name.lower():
            shader.inputs["Metallic"].default_value=.12
            shader.inputs["Roughness"].default_value=.28
    for obj,groups in original:
        for group in groups: group.objects.link(obj)
    bpy.context.view_layer.update()
    # Bake world projection into real UV coordinates so texture scale remains in metres.
    for obj,_ in original:
        if obj.type!="MESH": continue
        data=obj.data
        uv=data.uv_layers.active or data.uv_layers.new(name="UVMap")
        for face in data.polygons:
            normal=(obj.matrix_world.to_3x3()@face.normal).normalized()
            axis=max(range(3),key=lambda a:abs(normal[a]))
            material=data.materials[face.material_index] if data.materials else None
            tile=tiles.get(material.name if material else "",(4,4))
            axes=(1,2) if axis==0 else (0,2) if axis==1 else (0,1)
            for loop_index in face.loop_indices:
                point=obj.matrix_world@data.vertices[data.loops[loop_index].vertex_index].co
                uv.data[loop_index].uv=(point[axes[0]]/tile[0],point[axes[1]]/tile[1])
    scene.unit_settings.scale_length=1
    bpy.ops.wm.usd_export(filepath=str(OUT/"factory_visual.usdc"),
                          selected_objects_only=False,export_animation=False,
                          export_materials=True,generate_preview_surface=True,
                          export_textures_mode="KEEP",overwrite_textures=True,
                          export_cameras=False,export_lights=False,
                          root_prim_path="/Factory")
    (OUT/"export.json").write_text(json.dumps({"units":"metres","up_axis":"Z",
        "source_blend":"logs/old_factory_blender/old_factory.blend",
        "scope":"BAKED_VISUAL_INTERCHANGE_REQUIRES_COLLISION_AUTHORING",
        "baked_textures":len(list(textures.glob("*.png"))),
        "material_limit":"Preview Surface approximates Blender glass and omits atmospheric volume"},indent=2)+"\n")
    print("FACTORY_USD_EXPORT_PASS",OUT/"factory_visual.usdc",flush=True)


if __name__=="__main__": main()
