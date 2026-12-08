"""Offline native Unreal tools. No browser, Cesium account or flight startup."""
import json
from pathlib import Path
import sys
import unreal

ROOT = Path(__file__).resolve().parents[4]
if str(ROOT/"src") not in sys.path:
    sys.path.insert(0,str(ROOT/"src"))
from saarthi.ue.local_scenario import scenario_from_zones

LEVEL = "/Game/Saarthi/Maps/Saarthi_foothills"
TAG = "SAARTHI_LOCAL_GPS_DENIED"


def actors():
    return unreal.get_editor_subsystem(unreal.EditorActorSubsystem)


def require_world():
    if LEVEL not in unreal.EditorLevelLibrary.get_editor_world().get_path_name():
        raise ValueError("Open Saarthi_foothills to use the offline scenario tools")


def create_zone(name="GPS denied 1",location=(-4500.,0.,1200.),radius=30.):
    # Reuse only the local wireframe material helper; no Cesium API is called.
    from saarthi_earth_editor import zone_material
    actor = actors().spawn_actor_from_class(unreal.StaticMeshActor,unreal.Vector(*location))
    actor.set_actor_label(name)
    actor.set_folder_path("Scenario/GPS denied regions")
    actor.static_mesh_component.set_static_mesh(unreal.load_asset("/Engine/BasicShapes/Sphere.Sphere"))
    actor.static_mesh_component.set_material(0,zone_material())
    actor.static_mesh_component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    actor.static_mesh_component.set_cast_shadow(False)
    actor.set_actor_scale3d(unreal.Vector(radius*2,radius*2,radius*2))
    actor.set_actor_hidden_in_game(True)
    actor.tags = [TAG]
    return actor


def export_scenario(path=None):
    require_world()
    zones = []
    for actor in actors().get_all_level_actors():
        if TAG not in [str(t) for t in actor.tags]:
            continue
        p,s = actor.get_actor_location(),actor.get_actor_scale3d()
        zones.append({"name":actor.get_actor_label(),"location_cm":[p.x,p.y,p.z],"scale":[s.x,s.y,s.z]})
    cfg = scenario_from_zones(zones)
    target = Path(path) if path else ROOT/"configs/local/gnss_foothills.json"
    target.parent.mkdir(parents=True,exist_ok=True)
    temporary = target.with_suffix(".tmp")
    temporary.write_text(json.dumps(cfg,indent=2,allow_nan=False),encoding="utf-8")
    temporary.replace(target)
    return target


def focus():
    loc = unreal.Vector(-16500.,-14500.,8000.)
    unreal.EditorLevelLibrary.set_level_viewport_camera_info(loc,
        unreal.MathLibrary.find_look_at_rotation(loc,unreal.Vector(0.,0.,800.)))


def dispatch(action):
    try:
        require_world()
        if action=="zone":
            selected = actors().get_selected_level_actors()
            p = selected[0].get_actor_location() if selected else unreal.Vector(-4500.,0.,1200.)
            labels = {a.get_actor_label() for a in actors().get_all_level_actors()}
            index = 1
            while f"GPS denied {index}" in labels:
                index += 1
            actors().set_selected_level_actors([create_zone(f"GPS denied {index}",(p.x,p.y,p.z))])
        elif action=="focus":
            focus()
        elif action=="export":
            path = export_scenario()
            unreal.get_editor_subsystem(unreal.LevelEditorSubsystem).save_current_level()
            unreal.EditorDialog.show_message("GPS scenario saved",str(path),unreal.AppMsgType.OK)
    except Exception as error:
        unreal.EditorDialog.show_message("Saarthi World",str(error),unreal.AppMsgType.OK)


def install():
    menus = unreal.ToolMenus.get()
    main = menus.extend_menu("LevelEditor.MainMenu")
    menu = main.add_sub_menu("SaarthiWorld","Saarthi","SaarthiWorld","Saarthi World")
    for action,label in (("focus","Focus village"),("zone","Add GPS-denied sphere at selection"),
                         ("export","Save GPS scenario")):
        entry = unreal.ToolMenuEntry(name="SaarthiWorld_"+action,type=unreal.MultiBlockType.MENU_ENTRY)
        entry.set_label(label)
        entry.set_string_command(unreal.ToolMenuStringCommandType.PYTHON,"",
                                 f"import saarthi_world_editor as world; world.dispatch('{action}')")
        menu.add_menu_entry("Scenario",entry)
    menus.refresh_all_widgets()


def start():
    state = {}
    def ready(dt):
        world = unreal.EditorLevelLibrary.get_editor_world()
        if world is None or LEVEL not in world.get_path_name():
            return
        unreal.unregister_slate_post_tick_callback(state["handle"])
        install()
        focus()
        unreal.get_editor_subsystem(unreal.LevelEditorSubsystem).editor_set_viewport_realtime(True)
    state["handle"] = unreal.register_slate_post_tick_callback(ready)
