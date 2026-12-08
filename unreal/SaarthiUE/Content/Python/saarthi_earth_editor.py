"""Native Unreal editor tools for Earth imagery and editable GPS denial volumes."""
import json
import math
from pathlib import Path

import unreal

ROOT = Path(__file__).resolve().parents[4]
LEVEL = "/Game/Saarthi/Maps/Saarthi_Earth"
ZONE_TAG = "GNSS_DENIED_VISUAL_ONLY"


def actors():
    return unreal.get_editor_subsystem(unreal.EditorActorSubsystem)


def georeference():
    matches = [a for a in actors().get_all_level_actors() if isinstance(a, unreal.CesiumGeoreference)]
    if len(matches) != 1:
        raise RuntimeError("Open the Saarthi_Earth level first (one georeference is required).")
    return matches[0]


def add_component(actor, cls):
    existing = actor.get_component_by_class(cls)
    if existing:
        return existing
    subsystem = unreal.get_engine_subsystem(unreal.SubobjectDataSubsystem)
    handles = subsystem.k2_gather_subobject_data_for_instance(actor)
    handle, reason = subsystem.add_new_subobject(unreal.AddNewSubobjectParams(parent_handle=handles[0], new_class=cls))
    if str(reason):
        raise RuntimeError(str(reason))
    library = unreal.SubobjectDataBlueprintFunctionLibrary
    return library.get_object(library.get_data(handle))


def zone_material():
    path = "/Game/Saarthi/Earth/M_GPSDenied"
    material = unreal.load_asset(path)
    if material:
        return material
    material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        "M_GPSDenied", "/Game/Saarthi/Earth", unreal.Material, unreal.MaterialFactoryNew())
    material.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    material.set_editor_property("wireframe", True)
    material.set_editor_property("two_sided", True)
    color = unreal.MaterialEditingLibrary.create_material_expression(material, unreal.MaterialExpressionConstant3Vector)
    color.set_editor_property("constant", unreal.LinearColor(1., .12, .025, 1.))
    unreal.MaterialEditingLibrary.connect_material_property(color, "", unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    unreal.MaterialEditingLibrary.recompile_material(material)
    unreal.EditorAssetLibrary.save_loaded_asset(material)
    return material


def create_zone(name, center, radius_m):
    geo = georeference()
    point = unreal.Vector(center["longitude_deg"], center["latitude_deg"], center.get("altitude_m", 0.))
    actor = actors().spawn_actor_from_class(unreal.StaticMeshActor,
                                          geo.transform_longitude_latitude_height_position_to_unreal(point))
    actor.set_actor_label("GPS denied - " + name)
    actor.static_mesh_component.set_static_mesh(unreal.load_asset("/Engine/BasicShapes/Sphere.Sphere"))
    actor.static_mesh_component.set_material(0, zone_material())
    actor.static_mesh_component.set_collision_enabled(unreal.CollisionEnabled.NO_COLLISION)
    actor.set_actor_scale3d(unreal.Vector(*([2 * radius_m] * 3)))
    actor.tags = [ZONE_TAG]
    anchor = add_component(actor, unreal.CesiumGlobeAnchorComponent)
    anchor.move_to_longitude_latitude_height(point)
    return actor


def add_zone():
    geo = georeference()
    selected = actors().get_selected_level_actors()
    position = selected[0].get_actor_location() if selected else unreal.Vector(0., 0., 0.)
    point = geo.transform_unreal_position_to_longitude_latitude_height(position)
    count = sum(ZONE_TAG in [str(t) for t in a.tags] for a in actors().get_all_level_actors())
    zone = create_zone(f"Zone_{count + 1}", {"longitude_deg": point.x, "latitude_deg": point.y, "altitude_m": point.z}, 25.)
    actors().set_selected_level_actors([zone])
    return zone


def export_scenario(path=None):
    geo = georeference()
    source = ROOT / "assets/generated/ue/earth/scenario.json"
    cfg = json.loads(source.read_text(encoding="utf-8")) if source.exists() else {"schema": "saarthi.gnss.v1", "receiver": {}}
    origin = geo.get_origin_longitude_latitude_height()
    cfg["origin"] = dict(latitude_deg=origin.y, longitude_deg=origin.x, altitude_m=origin.z)
    cfg["denied"] = []
    for actor in actors().get_all_level_actors():
        if ZONE_TAG not in [str(t) for t in actor.tags]:
            continue
        scale = actor.get_actor_scale3d()
        if min(scale.x, scale.y, scale.z) <= 0 or not (math.isclose(scale.x, scale.y, rel_tol=1e-5)
                                                     and math.isclose(scale.x, scale.z, rel_tol=1e-5)):
            raise ValueError(f"{actor.get_actor_label()}: use uniform positive scale for a spherical denial region")
        p = geo.transform_unreal_position_to_longitude_latitude_height(actor.get_actor_location())
        cfg["denied"].append({"name": actor.get_actor_label(), "radius_m": scale.x / 2.,
                              "center": dict(latitude_deg=p.y, longitude_deg=p.x, altitude_m=p.z)})
    if len(cfg["denied"]) > 64:
        raise ValueError("Use at most 64 denial regions")
    names = [z["name"] for z in cfg["denied"]]
    if len(set(names)) != len(names) or any(len(n) > 100 for n in names):
        raise ValueError("Use unique region labels of at most 100 characters")
    target = Path(path) if path else ROOT / "configs/local/gnss_unreal.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(cfg, indent=2, allow_nan=False), encoding="utf-8")
    return target


def configure_real_world(require_connection=True):
    """Use the native Cesium project token, never copy it into scenario JSON/logs."""
    geo = georeference()
    server = unreal.CesiumIonServer.get_default_server()
    connected = bool(server.get_editor_property("default_ion_access_token"))
    if require_connection and not connected:
        raise RuntimeError("In Unreal's Cesium panel, connect to Cesium ion and select a project access token. "
                           "Then choose Saarthi Earth > Load terrain, imagery and buildings again.")
    if not connected:
        # Do not create empty globe-sized surfaces that can obscure the fallback,
        # or issue unauthenticated dataset requests during editor startup.
        return {"connection_configured": False, "planned_terrain_asset": 1,
                "planned_imagery_asset": 2, "planned_buildings_asset": 96188}
    result = {}
    for label, asset in (("Earth Terrain", 1), ("Earth Buildings", 96188)):
        matches = [a for a in actors().get_all_level_actors() if a.get_actor_label() == label]
        tiles = matches[0] if matches else actors().spawn_actor_from_class(unreal.Cesium3DTileset, unreal.Vector())
        tiles.set_actor_label(label)
        tiles.set_editor_property("georeference", geo)
        tiles.set_editor_property("maximum_screen_space_error", 8.)
        tiles.set_editor_property("maximum_cached_bytes", 256 * 1024 * 1024)
        tiles.set_editor_property("show_credits_on_screen", True)
        tiles.set_editor_property("create_physics_meshes", True)
        tiles.set_editor_property("suspend_update", False)
        tiles.set_editor_property("tileset_source", unreal.TilesetSource.FROM_CESIUM_ION)
        tiles.set_editor_property("ion_asset_id", asset)
        tiles.set_is_temporarily_hidden_in_editor(False)
        tiles.set_actor_hidden_in_game(False)
        if asset == 1:
            overlay = add_component(tiles, unreal.CesiumIonRasterOverlay)
            overlay.set_editor_property("auto_activate", True)
            overlay.set_editor_property("ion_asset_id", 2)  # Bing aerial, access subject to user's ion account.
            overlay.activate(True)
            result["imagery_component"] = overlay.get_class().get_name()
        result[label] = asset
    # The ellipsoid is a visible fallback until a data connection is configured.
    for actor in actors().get_all_level_actors():
        if "EARTH_ELLIPSOID" in [str(t) for t in actor.tags]:
            actor.set_is_temporarily_hidden_in_editor(connected)
            actor.set_actor_hidden_in_game(connected)
    result["connection_configured"] = connected
    return result


def focus_origin():
    georeference()
    position = unreal.Vector(0., -25000., 15000.)
    rotation = unreal.MathLibrary.find_look_at_rotation(position, unreal.Vector())
    unreal.EditorLevelLibrary.set_level_viewport_camera_info(position, rotation)


def dispatch(action):
    try:
        if action == "origin":
            actors().set_selected_level_actors([georeference()])
        elif action == "zone":
            add_zone()
        elif action == "terrain":
            configure_real_world()
        elif action == "focus":
            focus_origin()
        elif action == "export":
            path = export_scenario()
            unreal.get_editor_subsystem(unreal.LevelEditorSubsystem).save_current_level()
            unreal.EditorDialog.show_message("Scenario saved", f"Saved {path}\nMove/scale regions with the viewport tools. "
                                            "This exports the GPS scenario; it does not start a flight.", unreal.AppMsgType.OK)
    except Exception as error:
        unreal.EditorDialog.show_message("Saarthi Earth", str(error), unreal.AppMsgType.OK)


def install():
    menus = unreal.ToolMenus.get()
    main = menus.extend_menu("LevelEditor.MainMenu")
    menu = main.add_sub_menu("SaarthiEarth", "Saarthi", "SaarthiEarth", "Saarthi Earth")
    for action, title in (("origin", "Select geographic origin (Details)"),
                          ("terrain", "Load terrain, imagery and buildings"),
                          ("zone", "Add GPS-denied sphere at selection"),
                          ("focus", "Focus launch area"), ("export", "Save GPS scenario")):
        entry = unreal.ToolMenuEntry(name="SaarthiEarth_" + action, type=unreal.MultiBlockType.MENU_ENTRY)
        entry.set_label(title)
        entry.set_string_command(unreal.ToolMenuStringCommandType.PYTHON, "",
                                 f"import saarthi_earth_editor as earth; earth.dispatch('{action}')")
        menu.add_menu_entry("Earth", entry)
    menus.refresh_all_widgets()
    return menu


def start():
    """Install after the requested map has loaded, then leave control to the editor."""
    state = {}
    def ready(dt):
        world = unreal.EditorLevelLibrary.get_editor_world()
        if world is None or LEVEL not in world.get_path_name():
            return
        unreal.unregister_slate_post_tick_callback(state["handle"])
        try:
            unreal.get_editor_subsystem(unreal.LevelEditorSubsystem).editor_set_viewport_realtime(True)
            install()
            layers = configure_real_world(require_connection=False)
            result = {"ok": True, "menu": "Saarthi Earth", "data_layers": layers, "flight_started": False}
        except Exception as error:
            result = {"ok": False, "error": str(error), "flight_started": False}
            unreal.log_error(str(error))
        receipt = ROOT / "logs/ue/earth_editor_ready.json"
        receipt.parent.mkdir(parents=True, exist_ok=True)
        receipt.write_text(json.dumps(result, indent=2), encoding="utf-8")
    state["handle"] = unreal.register_slate_post_tick_callback(ready)
