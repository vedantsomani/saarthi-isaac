"""Static editor asset preview. Does not enter Play/Simulate or start a bridge."""
import json
import os
import time
import traceback

import unreal

world = os.environ["SAARTHI_PREVIEW_WORLD"]
output = os.environ["SAARTHI_PREVIEW_IMAGE"]
receipt = output + ".json"
poses = {"bennett": ((-13000,-13000,8500),(4000,2000,500)),
         "foothills": ((-23000,-24000,12500),(8000,0,2200)),
         "coastal": ((-19000,-8000,4000),(0,3500,800)),
         "test_range": ((-18000,-6500,2800),(-5000,0,300)),
         "indoor": ((-1400,-1800,500),(500,500,150)),
         "Earth": ((0,0,1800000000),(0,0,-637000000))}
if world == "foothills" and os.environ.get("SAARTHI_PREVIEW_DETAIL") == "1":
    poses[world] = ((-14500,-6500,2200),(5500,2000,1800))
state = {"start": time.monotonic(), "task": None, "frames": 0}


def end(ok, error=None):
    layers = []
    if world == "Earth":
        for actor in unreal.get_editor_subsystem(unreal.EditorActorSubsystem).get_all_level_actors():
            if isinstance(actor, unreal.Cesium3DTileset):
                layers.append({"label": actor.get_actor_label(),
                               "mesh_components": len(actor.get_components_by_class(unreal.StaticMeshComponent)),
                               "overlays": [{"class": c.get_class().get_name(), "active": c.is_active(),
                                             "auto_activate": c.get_editor_property("auto_activate")}
                                            for c in actor.get_components_by_class(unreal.CesiumRasterOverlay)]})
    if world == "Earth" and not any(layer["mesh_components"] > 0 for layer in layers):
        ok, error = False, "No Earth surface tiles rendered in the preview"
    with open(receipt,"w",encoding="utf-8") as f:
        json.dump({"ok":ok,"world":world,"image":output,"scope":"STATIC_EDITOR_ASSET_PREVIEW",
                   "flight_started":False,"error":error,"earth_layers":layers},f,indent=2)
    unreal.unregister_slate_post_tick_callback(state["handle"])
    unreal.SystemLibrary.quit_editor()


def tick(dt):
    try:
        state["frames"] += 1
        if state["frames"] == 1:
            target_map = f"/Game/Saarthi/Maps/Saarthi_{world}"
            current_world = unreal.EditorLevelLibrary.get_editor_world()
            if current_world is None or target_map not in current_world.get_path_name():
                unreal.get_editor_subsystem(unreal.LevelEditorSubsystem).load_level(target_map)
            if world == "Earth":
                unreal.get_editor_subsystem(unreal.LevelEditorSubsystem).editor_set_viewport_realtime(True)
                import saarthi_earth_editor
                saarthi_earth_editor.configure_real_world(require_connection=False)
            loc,target = [unreal.Vector(*p) for p in poses[world]]
            rotation = unreal.MathLibrary.find_look_at_rotation(loc,target)
            unreal.EditorLevelLibrary.set_level_viewport_camera_info(loc,rotation)
            state["camera"] = unreal.get_editor_subsystem(unreal.EditorActorSubsystem).spawn_actor_from_class(
                unreal.CameraActor,loc,rotation)
            state["camera"].camera_component.set_editor_property("field_of_view",70.)
            if world == "Earth":
                # Hidden asset-build windows have no visible editor camera for Cesium's
                # tile selection. Register the screenshot camera explicitly.
                manager = unreal.CesiumCameraManager.get_default_camera_manager(
                    unreal.EditorLevelLibrary.get_editor_world())
                manager.set_editor_property("additional_cameras", [unreal.CesiumCamera(
                    viewport_size=unreal.Vector2D(1600, 900), location=loc, rotation=rotation,
                    field_of_view_degrees=70.)])
            state["start"] = time.monotonic()  # Warm up the loaded level, not the editor startup screen.
        if state["task"] is None and time.monotonic()-state["start"] > 12:
            state["task"] = unreal.AutomationLibrary.take_high_res_screenshot(
                1600,900,output,camera=state["camera"],delay=2.)
        if os.path.exists(output) and os.path.getsize(output) > 10000:
            end(True)
        elif time.monotonic()-state["start"] > 60:
            end(False,"editor screenshot timeout")
    except Exception:
        end(False,traceback.format_exc())


state["handle"] = unreal.register_slate_post_tick_callback(tick)
